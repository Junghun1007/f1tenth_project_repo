#include "auto_control/drive/core/boundary_return.hpp"
#include "auto_control/drive/core/cone_memory.hpp"

#include <algorithm>
#include <cmath>

namespace auto_control::drive {
namespace {

using Line = std::vector<Vec2>;
constexpr double kEdgeMemorySec = 1.1;
constexpr std::size_t kEdgeSamples = 32;
constexpr std::size_t kEdgeSnapshots = 5;
// The road centre is remembered longer than the edges: with the lane out of view, it is the only
// reference for the direction of the original lane.
constexpr double kRoadMemorySec = 3.0;
constexpr double kSideGate = 0.13;
// A shorter edge has too little length for its own heading: the remembered road gives the direction
// and the edge only its lateral position.
constexpr double kShortEdge = 0.35;
// The same for an edge seen only far ahead: its first heading would be continued back to the car.
constexpr double kFarEdge = 0.8;
constexpr double kAnchorGate = 0.20;
// Returning to the centre line waits until the car has come this much closer to it than at its farthest.
constexpr double kApproach = 0.03;

bool finite(const Vec2 & p) { return std::isfinite(p.x) && std::isfinite(p.y); }

double distance(const Vec2 & a, const Vec2 & b) { return std::hypot(a.x - b.x, a.y - b.y); }

Line local_line(const Line & world, const Pose2 & pose) {
  Line local;
  local.reserve(world.size());
  for (const auto & p : world) local.push_back(to_local(p, pose));
  return local;
}

struct Fragment {
  FrenetFrame frame;
  int raw_side;
  int side{0};
  double confidence{0};
  bool from_memory{false};
};

void collect(std::vector<Fragment> & fragments, const Line & points, const Pose2 & pose, int label) {
  std::vector<Line> chains;
  for (const auto & point : points) {
    if (!finite(point)) continue;
    Line * nearest = nullptr;
    double gap = 0.20;
    for (auto & chain : chains) {
      const double separation = distance(point, chain.back());
      if (separation < gap) {
        gap = separation;
        nearest = &chain;
      }
    }
    if (!nearest) chains.push_back({point});
    else if (gap > 1e-4) nearest->push_back(point);
  }
  // Only continuous lines enter the matcher. Interleaved labels can yield several lines.
  for (const auto & chain : chains) {
    if (chain.size() < 3) continue;
    const SimPath path(chain, 0.12);
    if (path.length() < 0.06) continue;
    const auto count = std::clamp<std::size_t>(static_cast<std::size_t>(std::ceil(path.length() / 0.042)) + 1,
      4, kEdgeSamples);
    Line samples;
    samples.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      samples.push_back(to_world(path.point(path.length() * i / (count - 1)), pose));
    }
    fragments.push_back({frenet_frame(smooth_center(samples)), label});
  }
}

double overlap(const FrenetFrame & current, const FrenetFrame & previous, double offset,
               double tolerance, double minimum_span) {
  if (current.arc.size() < 3 || previous.arc.size() < 3) return 0;
  double first = -1, last = 0, error = 0;
  int count = 0;
  for (std::size_t i = 0; i < current.center.size(); ++i) {
    const auto sl = project_sl(current.center[i], previous);
    const double d = std::abs(sl.y - offset);
    if (sl.x < 0 || sl.x > previous.arc.back() || d > tolerance) continue;
    const auto j = std::lower_bound(previous.arc.begin(), previous.arc.end(), sl.x) - previous.arc.begin();
    const auto & a = current.tang[i];
    const auto & b = previous.tang[j];
    if (a.x * b.x + a.y * b.y < 0.78) continue;
    if (first < 0) first = current.arc[i];
    last = current.arc[i];
    error += d;
    ++count;
  }
  return count >= 3 && last - first >= minimum_span ? last - first - 0.65 * error / count : 0;
}

double continuation_score(const FrenetFrame & current, const FrenetFrame & previous) {
  const auto & a = previous.center.back();
  const auto & b = current.center.front();
  const auto & old_heading = previous.tang.back();
  const auto & heading = current.tang.front();
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double along = dx * old_heading.x + dy * old_heading.y;
  const double across = std::abs(dx * old_heading.y - dy * old_heading.x);
  const double alignment = old_heading.x * heading.x + old_heading.y * heading.y;
  if (along < 0 || along > 0.65 || across > 0.14 || alignment < 0.90) return 0;
  return 0.22 - 0.8 * across - 0.07 * along - 0.3 * (1 - alignment);
}

double outer_offset(const Pose2 & pose, const FrenetFrame & road, double wheelbase) {
  const double front = project_sl({pose.x, pose.y}, road).y;
  const double rear = project_sl(to_world({-wheelbase, 0}, pose), road).y;
  return std::abs(front) > std::abs(rear) ? front : rear;
}

Line offset_center(const Fragment & edge, double half_width) {
  Line center;
  center.reserve(edge.frame.center.size());
  for (std::size_t i = 0; i < edge.frame.center.size(); ++i) {
    const auto & point = edge.frame.center[i];
    const auto & normal = edge.frame.norm[i];
    center.push_back({point.x - edge.side * half_width * normal.x, point.y - edge.side * half_width * normal.y});
  }
  return center;
}

// The side of the remembered road that a fragment lies on: +1 at the left edge, -1 at the right edge.
// Only a line running along the road counts; a crossing mark at the edge offset does not.
int memory_side(const FrenetFrame & fragment, const FrenetFrame & road, double half_width) {
  if (road.arc.size() < 2 || fragment.center.size() < 3) return 0;
  std::vector<Vec2> sl;
  for (const auto & point : fragment.center) {
    const auto q = project_sl(point, road);
    if (q.x >= road.arc.front() - 0.3 && q.x <= road.arc.back() + 1.5) sl.push_back(q);
  }
  if (sl.size() < 3) return 0;
  const double along = sl.back().x - sl.front().x;
  const double across = sl.back().y - sl.front().y;
  if (along < 0.10 || std::abs(across) > 0.35 * along) return 0;
  double l = 0;
  for (const auto & q : sl) l += q.y;
  l /= sl.size();
  if (std::abs(l - half_width) < kSideGate) return 1;
  if (std::abs(l + half_width) < kSideGate) return -1;
  return 0;
}

// The remembered road centre, moved sideways onto an edge too short (or too far ahead) for its own heading.
// Empty when they disagree.
Line anchored_center(const Fragment & edge, const FrenetFrame & road, double half_width) {
  if (road.arc.size() < 2 || !edge.side) return {};
  double shift = 0;
  int count = 0;
  for (const auto & point : edge.frame.center) {
    const auto q = project_sl(point, road);
    if (q.x < road.arc.front() - 0.3 || q.x > road.arc.back() + 1.0) continue;
    shift += q.y - edge.side * half_width;
    ++count;
  }
  if (count < 3) return {};
  shift /= count;
  if (std::abs(shift) > kAnchorGate) return {};
  Line center;
  center.reserve(road.center.size());
  for (std::size_t i = 0; i < road.center.size(); ++i) {
    center.push_back({road.center[i].x + shift * road.norm[i].x, road.center[i].y + shift * road.norm[i].y});
  }
  return center;
}

// Extend a local centre line in its own direction until it reaches `ahead` past the front axle.
Line extend_ahead(const Line & center, double ahead, double max_curvature) {
  if (center.size() < 3) return center;
  const auto road = frenet_frame(center);
  const double remaining = road.arc.back() - project_sl({0, 0}, road).x;
  if (remaining >= ahead) return center;
  return extend_forward_arc(center, ahead - std::max(0.0, remaining), 0.25, max_curvature);
}

double speed_cap(double distance_m, double speed, const ControlParams & c, double deceleration) {
  const double usable = std::max(0.0, distance_m - 0.22 - std::abs(speed) * c.latency);
  return std::min(c.obstacle_speed, std::sqrt(2 * std::max(0.0, deceleration) * usable));
}

}  // namespace

BoundaryReturnResult BoundaryReturn::observe(const LaneObservation & lane, const Pose2 & pose,
                                             const Line & approach, bool avoiding, const PlannerParams & p) {
  BoundaryReturnResult out;
  const double now = lane.capture_time;
  const double clearance = p.lane_half - p.width / 2;
  if (!std::isfinite(now) || now <= last_capture_ || clearance <= 0) return out;
  last_capture_ = now;
  // Away from the lane, the edge on the departure side and the road keep their odometry positions for the whole
  // departure: a lone line seen from outside is labelled against them, not by the side of the car it is on.
  for (std::size_t j = 0; j < edges_.size(); ++j) {
    if (departure_ && j == (departure_ > 0 ? 0u : 1u)) continue;
    auto & history = edges_[j];
    while (!history.empty() && now - history.front().time > kEdgeMemorySec) history.pop_front();
  }

  const bool memory_fresh = memory_road_.arc.size() >= 2 && (departure_ || now - memory_time_ <= kRoadMemorySec);
  if (!departure_ && avoiding) {
    // The paired road expires quickly. On a slow exit (braking along the guide) the car can leave the lane
    // after that, so the road kept from the edge seen last also tells which side it left on.
    const bool paired_fresh = !original_road_.arc.empty() && now - road_time_ <= kEdgeMemorySec;
    const FrenetFrame * road = paired_fresh ? &original_road_ : memory_fresh ? &memory_road_ : nullptr;
    if (road && (paired_fresh || project_sl({pose.x, pose.y}, *road).x <= road->arc.back() + 0.5)) {
      const double offset = outer_offset(pose, *road, p.wheelbase);
      if (std::abs(offset) >= clearance + 0.018) {
        departure_ = offset > 0 ? 1 : -1;
        peak_offset_ = std::abs(offset);
      }
    }
  }
  out.side = departure_;

  std::vector<Fragment> observed;
  collect(observed, lane.left, pose, 1);
  collect(observed, lane.right, pose, -1);
  const bool preserving = avoiding || departure_ != 0;
  const bool have_memory = !edges_[0].empty() || !edges_[1].empty() || departure_ != 0;
  const double max_curvature = 0.5 * std::tan(p.max_steer_rad) / std::max(0.05, p.wheelbase);
  const double ahead = p.s_max + 0.2;
  // No usable edge in view: return along the remembered road, continued in its own direction.
  // Only away from the lane (or with nothing in view): otherwise unassigned lines keep the detector's labels.
  const auto remember = [&]() {
    if (!preserving || !memory_fresh || (departure_ == 0 && !observed.empty())) return false;
    const auto here = project_sl({pose.x, pose.y}, memory_road_);
    if (here.x > memory_road_.arc.back() + 2.0 || std::abs(here.y) > p.lane_half + 0.8) return false;
    LaneObservation fixed;
    fixed.capture_time = now;
    fixed.stop_line_m = lane.stop_line_m;
    fixed.center = extend_ahead(local_line(memory_road_.center, pose), ahead, max_curvature);
    fixed.path = fixed.center;
    const auto road = frenet_frame(fixed.center);
    fixed.valid = fixed.center.size() >= 4 && road.arc.back() - project_sl({0, 0}, road).x >= 0.45;
    if (!fixed.valid) return false;
    out.corrected = std::move(fixed);
    out.uncertain = false;
    out.returning = departure_ != 0;
    out.decision = "remembered";
    return true;
  };
  for (auto & fragment : observed) {
    std::array<double, 2> scores{};
    for (std::size_t j = 0; j < edges_.size(); ++j) {
      for (const auto & known : edges_[j]) {
        scores[j] = std::max(scores[j], overlap(fragment.frame, known.frame, 0, 0.11, 0.08));
      }
    }
    if (preserving && std::max(scores[0], scores[1]) < 0.045) {
      // A clipped edge can reappear ahead of its last sample. Use the seam
      // to match the observation, without adding synthetic points to the path.
      for (std::size_t j = 0; j < edges_.size(); ++j) {
        if (!edges_[j].empty() && now - edges_[j].back().time <= 0.9) {
          scores[j] = continuation_score(fragment.frame, edges_[j].back().frame);
        }
      }
    }
    if (std::abs(scores[0] - scores[1]) >= 0.045) {
      fragment.side = scores[0] > scores[1] ? 1 : -1;
      fragment.confidence = std::max(scores[0], scores[1]);
    }
    // The edge history is short. Away from the lane, its geometry against the remembered
    // road still tells which edge a lone line is, whatever label the detector gave it.
    if (!fragment.side && preserving && memory_fresh) {
      fragment.side = memory_side(fragment.frame, memory_road_, p.lane_half);
      if (fragment.side) {
        fragment.confidence = 0.01;
        fragment.from_memory = true;
      }
    }
  }

  // With the car's centre past the edge it left over (against the remembered road), that edge lies between
  // the car and the road: a line there is that edge although it is on the road side of the car, where the
  // detector calls it the other one. Its position against the road decides, over the edge history.
  if (departure_ && memory_fresh) {
    const Vec2 middle = to_world({-p.wheelbase / 2, 0}, pose);
    const auto here = project_sl(middle, memory_road_);
    if (departure_ * here.y > p.lane_half && here.x <= memory_road_.arc.back() + 1.5) {
      for (auto & fragment : observed) {
        const int side = memory_side(fragment.frame, memory_road_, p.lane_half);
        if (!side) continue;
        fragment.side = side;
        fragment.confidence = 0.02;
        fragment.from_memory = true;
      }
    }
  }

  // Establish the physical left/right order at overlapping stations. A matched
  // observation may identify the other edge by the measured lane width. Two edges a lane apart are
  // ordered by where they are, not by the history: a history that holds the wrong edge would keep it.
  Fragment * paired_left = nullptr;
  Fragment * paired_right = nullptr;
  double pair_score = 0;
  for (auto & left : observed) {
    for (auto & right : observed) {
      if (&right == &left) continue;
      const auto score = overlap(right.frame, left.frame, -2 * p.lane_half, 0.16, 0.13);
      if (score <= 0) continue;
      const double ranked = score + left.confidence + right.confidence;
      if (ranked > pair_score) {
        paired_left = &left;
        paired_right = &right;
        pair_score = ranked;
      }
    }
  }
  if (paired_left) {
    if (paired_left->side < 0 || paired_right->side > 0) {
      edges_[0].clear();
      edges_[1].clear();
    }
    paired_left->side = 1;
    paired_right->side = -1;
  }

  std::array<const Fragment *, 2> selected{paired_left, paired_right};
  bool relabeled = false;
  bool discarded = false;
  for (const auto & fragment : observed) {
    if (!fragment.side) {
      discarded = true;
      continue;
    }
    relabeled |= fragment.side != fragment.raw_side;
    const std::size_t j = fragment.side > 0 ? 0 : 1;
    const auto * chosen = selected[j];
    if (!paired_left && (!chosen || fragment.frame.arc.back() + fragment.confidence >
                                    chosen->frame.arc.back() + chosen->confidence)) selected[j] = &fragment;
  }

  const auto * left = selected[0];
  const auto * right = selected[1];
  if (!left && !right) {
    inside_frames_ = 0;
    for (const auto & fragment : observed) out.unassigned.push_back(local_line(fragment.frame.center, pose));
    if (remember()) return out;
    out.uncertain = have_memory && preserving;
    if (out.uncertain) out.decision = "uncertain";
    return out;
  }

  for (std::size_t j = 0; j < selected.size(); ++j) {
    if (!selected[j]) continue;
    auto & history = edges_[j];
    // The bounded history retains a longer observation when the latest edge is clipped.
    if ((history.empty() || now - history.back().time >= 0.10) && selected[j]->frame.arc.back() >= 0.10) {
      if (history.size() == kEdgeSnapshots) history.pop_front();
      history.push_back({now, selected[j]->frame});
    }
  }

  // The reference edge is the longer one, less what it is missing next to the car: a centre line that starts
  // far ahead is continued back to the car along its first heading.
  const auto start = [&](const Fragment * edge) {
    return std::min(to_local(edge->frame.center.front(), pose).x, to_local(edge->frame.center.back(), pose).x);
  };
  const auto reach = [&](const Fragment * edge) { return edge->frame.arc.back() - std::max(0.0, start(edge) - 0.35); };
  const Fragment & reference = !right || (left && reach(left) >= reach(right)) ? *left : *right;
  auto center_world = offset_center(reference, p.lane_half);
  bool anchored = false;
  if (preserving && (reference.frame.arc.back() < kShortEdge || start(&reference) > kFarEdge) && memory_fresh) {
    auto center = anchored_center(reference, memory_road_, p.lane_half);
    if (!center.empty()) {
      center_world = std::move(center);
      anchored = true;
    }
  }
  const auto road = frenet_frame(extend_backward(center_world, 0.55));
  if (!reference.from_memory && !anchored && reference.frame.arc.back() >= 0.25) {
    memory_road_ = road;
    memory_time_ = now;
  }
  const double offset = outer_offset(pose, road, p.wheelbase);
  if (departure_) {
    peak_offset_ = std::max(peak_offset_, departure_ * offset);
    out.approaching = departure_ * offset < peak_offset_ - kApproach;
  }
  if (paired_left && std::abs(offset) < clearance - 0.035 && !(departure_ && guided_)) {
    if (!departure_ || ++inside_frames_ >= 3) {
      if (departure_) out.decision = "inside";
      departure_ = 0;
      inside_frames_ = 0;
      original_road_ = road;
      road_time_ = now;
    }
  } else {
    inside_frames_ = 0;
  }

  const bool departure_visible = departure_ > 0 ? left != nullptr : right != nullptr;
  out.returning = departure_ != 0 && departure_visible;
  const bool rebuild = relabeled || !lane.valid || (discarded && preserving) || out.returning;
  const bool expose = rebuild || (!paired_left && preserving);
  // When observed roles agree, preserve the detector's calibrated corner path.
  if (expose) {
    LaneObservation fixed;
    fixed.capture_time = now;
    fixed.stop_line_m = lane.stop_line_m;
    if (left) fixed.left = local_line(left->frame.center, pose);
    if (right) fixed.right = local_line(right->frame.center, pose);
    fixed.center = rebuild || lane.center.empty() ? local_line(center_world, pose) : lane.center;
    fixed.path = rebuild ? fixed.center : lane.path;
    // A clipped edge leaves a short centre line. Continue it rather than planning a path too short to follow.
    fixed.center = extend_ahead(fixed.center, ahead, max_curvature);
    fixed.path = extend_ahead(fixed.path, ahead, max_curvature);
    fixed.valid = fixed.path.size() >= 4 && (!rebuild || anchored || reference.frame.arc.back() >= 0.14);
    out.uncertain = !fixed.valid;
    out.corrected = std::move(fixed);
    for (const auto & fragment : observed) {
      if (&fragment != left && &fragment != right) out.unassigned.push_back(local_line(fragment.frame.center, pose));
    }
  }
  if (out.uncertain && remember()) return out;
  if (out.uncertain) out.decision = "uncertain";
  else if (departure_ && !departure_visible) {
    out.decision = "opposite-only";
    const auto & history = edges_[departure_ > 0 ? 0 : 1];
    if (!history.empty()) out.remembered = local_line(history.back().frame.center, pose);
  }
  else if (out.returning) out.decision = "assigned";
  else if (expose && !out.side) out.decision = "tracked";
  if (!out.side && !expose && !original_road_.arc.empty() && avoiding) {
    for (const auto & point : approach) {
      const auto sl = project_sl(to_world(point, pose), original_road_);
      if (sl.x <= original_road_.arc.back() && std::abs(sl.y) >= clearance + 0.05) {
        out.side = sl.y > 0 ? 1 : -1;
        out.decision = "intent";
        break;
      }
    }
  }
  return out;
}

std::optional<PlanResult> BoundaryReturn::plan(BoundaryReturnResult & observation, const Line & cones,
                                             const Pose2 & pose, double speed, double steer,
                                             const PlannerParams & p, const ControlParams & c,
                                             double deceleration) const {
  if (observation.uncertain || !observation.corrected || !observation.corrected->valid) return std::nullopt;
  const auto & lane = *observation.corrected;
  auto settings = p;
  settings.forward_extension = 0;
  FrenetFrame road;
  double horizon = p.s_max;
  if (observation.returning) {
    road = frenet_frame(extend_backward(lane.center, 0.55));
    horizon = std::min(p.s_max, road.arc.back() - project_sl({0, 0}, road).x);
    if (horizon < 0.45) {
      observation.decision = "short";
      return std::nullopt;
    }
    settings.s_max = horizon;
    settings.allow_free = false;
    settings.require_rollout = settings.force_search = true;
    settings.rollout_sec = std::min(p.rollout_sec, horizon / std::max({0.3, speed, c.obstacle_speed}));
  }

  AvoidancePlanner recovery(settings, c);
  auto out = recovery.plan(lane, cones, pose, speed, steer);
  if (observation.returning) observation.decision = "blocked";
  if (!out.rollout_ok || out.mode == PlanMode::Fallback || out.path_local.size() < 4) return std::nullopt;

  if (observation.returning) {
    const SimPath path(out.path_local, c.geometry_window);
    const double yaw = path.heading(path.length());
    const Pose2 end{out.path_local.back().x, out.path_local.back().y, yaw};
    if (std::abs(outer_offset(end, road, p.wheelbase)) > p.lane_half - p.width / 2) {
      return std::nullopt;
    }
    out.speed_cap = std::min(out.speed_cap, speed_cap(horizon, speed, c, deceleration));
    observation.decision = "return";
  }
  return out;
}
}  // namespace auto_control::drive
