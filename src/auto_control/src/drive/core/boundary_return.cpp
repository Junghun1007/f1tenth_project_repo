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
  for (auto & history : edges_) {
    while (!history.empty() && now - history.front().time > kEdgeMemorySec) history.pop_front();
  }

  if (!departure_ && avoiding && !original_road_.arc.empty() && now - road_time_ <= kEdgeMemorySec) {
    const double offset = outer_offset(pose, original_road_, p.wheelbase);
    if (std::abs(offset) >= clearance + 0.018) departure_ = offset > 0 ? 1 : -1;
  }
  out.side = departure_;

  std::vector<Fragment> observed;
  collect(observed, lane.left, pose, 1);
  collect(observed, lane.right, pose, -1);
  const bool preserving = avoiding || departure_ != 0;
  const bool have_memory = !edges_[0].empty() || !edges_[1].empty() || departure_ != 0;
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
  }

  // Establish the physical left/right order at overlapping stations. A matched
  // observation may identify the other edge by the measured lane width.
  Fragment * paired_left = nullptr;
  Fragment * paired_right = nullptr;
  double pair_score = 0;
  for (auto & left : observed) {
    if (left.side < 0) continue;
    for (auto & right : observed) {
      if (&right == &left || right.side > 0) continue;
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
    out.uncertain = have_memory && preserving;
    if (out.uncertain) {
      out.decision = "uncertain";
      for (const auto & fragment : observed) out.unassigned.push_back(local_line(fragment.frame.center, pose));
    }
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

  const Fragment & reference = !right || (left && left->frame.arc.back() >= right->frame.arc.back()) ? *left : *right;
  auto center_world = offset_center(reference, p.lane_half);
  const auto road = frenet_frame(extend_backward(center_world, 0.55));
  const double offset = outer_offset(pose, road, p.wheelbase);
  if (paired_left && std::abs(offset) < clearance - 0.035) {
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
    fixed.valid = fixed.path.size() >= 4 && (!rebuild || reference.frame.arc.back() >= 0.14);
    out.uncertain = !fixed.valid;
    out.corrected = std::move(fixed);
    for (const auto & fragment : observed) {
      if (&fragment != left && &fragment != right) out.unassigned.push_back(local_line(fragment.frame.center, pose));
    }
  }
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

PlanResult BoundaryReturn::retain(const Line & cones, const Pose2 & pose, double time, double speed,
                                  double steer, const PlannerParams & p, const ControlParams & c,
                                  double deceleration) const {
  PlanResult out;
  out.mode = PlanMode::Fallback;
  out.rollout_ok = false;
  out.speed_cap = 0;
  if (previous_world_.size() < 4 || time - previous_time_ > kEdgeMemorySec) return out;
  const auto path = local_line(previous_world_, pose);
  const auto road = frenet_frame(path);
  const auto available = road.arc.back() - project_sl({0, 0}, road).x;
  if (available <= 0.22) return out;
  Line local_cones = local_line(cones, pose);
  auto trial = p;
  trial.rollout_sec = std::min(p.rollout_sec, available / std::max(0.3, std::abs(speed)));
  if (!rollout_ok(trial, c, path, local_cones, speed, steer).ok) return out;
  out.path_local = path;
  out.rollout_ok = true;
  out.obstacle_active = !local_cones.empty();
  out.speed_cap = std::min(previous_cap_, speed_cap(available, speed, c, deceleration));
  return out;
}

PlanResult BoundaryReturn::plan(BoundaryReturnResult & observation, AvoidancePlanner & solver,
                                const LaneObservation & lane, const Line & cones, const Pose2 & pose,
                                double speed, double steer, const PlannerParams & p, const ControlParams & c,
                                double deceleration) {
  if (observation.uncertain) return retain(cones, pose, lane.capture_time, speed, steer, p, c, deceleration);
  auto settings = p;
  FrenetFrame road;
  double horizon = p.s_max;
  if (observation.corrected) settings.forward_extension = 0;
  if (observation.returning) {
    road = frenet_frame(extend_backward(lane.center, 0.55));
    horizon = std::min(p.s_max, road.arc.back() - project_sl({0, 0}, road).x);
    if (horizon < 0.45) {
      observation.decision = "short";
      return retain(cones, pose, lane.capture_time, speed, steer, p, c, deceleration);
    }
    settings.s_max = horizon;
    settings.allow_free = false;
    settings.require_rollout = settings.force_search = true;
    settings.rollout_sec = std::min(p.rollout_sec, horizon / std::max({0.3, speed, c.obstacle_speed}));
  }

  PlanResult out;
  if (observation.returning) {
    AvoidancePlanner recovery(settings, c);
    out = recovery.plan(lane, cones, pose, speed, steer);
  } else {
    solver.set_params(settings, c);
    out = solver.plan(lane, cones, pose, speed, steer);
    solver.set_params(p, c);
    if (observation.corrected && !out.rollout_ok) {
      return retain(cones, pose, lane.capture_time, speed, steer, p, c, deceleration);
    }
  }
  if (observation.returning) {
    observation.decision = "blocked";
    if (!out.rollout_ok || out.mode == PlanMode::Fallback || out.path_local.size() < 4) {
      return retain(cones, pose, lane.capture_time, speed, steer, p, c, deceleration);
    }
    const SimPath path(out.path_local, c.geometry_window);
    const double yaw = path.heading(path.length());
    const Pose2 end{out.path_local.back().x, out.path_local.back().y, yaw};
    if (std::abs(outer_offset(end, road, p.wheelbase)) > p.lane_half - p.width / 2) {
      return retain(cones, pose, lane.capture_time, speed, steer, p, c, deceleration);
    }
    out.speed_cap = std::min(out.speed_cap, speed_cap(horizon, speed, c, deceleration));
    observation.decision = "return";
  }
  if (out.rollout_ok && out.mode != PlanMode::Fallback && out.path_local.size() >= 4) {
    previous_world_.clear();
    previous_world_.reserve(out.path_local.size());
    for (const auto & point : out.path_local) previous_world_.push_back(to_world(point, pose));
    previous_cap_ = out.speed_cap;
    previous_time_ = lane.capture_time;
  }
  return out;
}
}  // namespace auto_control::drive
