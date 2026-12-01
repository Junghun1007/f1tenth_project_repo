#include "auto_control/drive/core/boundary_return.hpp"
#include "auto_control/drive/core/cone_memory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace auto_control::drive {
namespace {

using Line = std::vector<Vec2>;
constexpr double kHistorySeconds = 0.9;
constexpr double kMinimumOverlap = 0.14;
constexpr double kMatchDistance = 0.12;

std::vector<Line> fragments(const Line & points, const Pose2 & pose) {
  std::vector<Line> lines;
  for (const auto & point : points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) continue;
    const auto world = to_world(point, pose);
    auto nearest = lines.end();
    double gap = 0.22;
    // Input is sorted by forward distance, so distinct edges can interleave.
    for (auto line = lines.begin(); line != lines.end(); ++line) {
      const double distance = std::hypot(world.x - line->back().x, world.y - line->back().y);
      if (distance < gap) {
        nearest = line;
        gap = distance;
      }
    }
    if (nearest == lines.end()) lines.push_back({world});
    else nearest->push_back(world);
  }
  lines.erase(std::remove_if(lines.begin(), lines.end(), [](const Line & line) { return line.size() < 2; }), lines.end());
  return lines;
}

double parallel_overlap(const FrenetFrame & line, const FrenetFrame & prior,
                        double lateral, double tolerance, double minimum_overlap = kMinimumOverlap) {
  if (line.arc.size() < 4 || prior.arc.size() < 4) return 0;
  std::size_t first = line.arc.size(), last = 0;
  double error = 0;
  int count = 0;
  for (std::size_t i = 0; i < line.center.size(); ++i) {
    const auto sl = project_sl(line.center[i], prior);
    const double residual = std::abs(sl.y - lateral);
    if (sl.x < 0 || sl.x > prior.arc.back() || residual > tolerance) continue;
    auto station = std::lower_bound(prior.arc.begin(), prior.arc.end(), sl.x) - prior.arc.begin();
    const auto & tangent = prior.tang[station];
    if (tangent.x * line.tang[i].x + tangent.y * line.tang[i].y < 0.78) continue;
    first = std::min(first, i);
    last = i;
    error += residual;
    ++count;
  }
  if (count < 3 || line.arc[last] - line.arc[first] < minimum_overlap) return 0;
  return line.arc[last] - line.arc[first] - error / count;
}

double match_line(const FrenetFrame & line, const Line & remembered) {
  if (remembered.size() < 4) return 0;
  return parallel_overlap(line, frenet_frame(remembered), 0, kMatchDistance);
}

Line local_line(const Line & world, const Pose2 & pose) {
  Line local;
  local.reserve(world.size());
  for (const auto & point : world) local.push_back(to_local(point, pose));
  return local;
}

double nearest_forward(const Line & local) {
  double distance = std::numeric_limits<double>::infinity();
  for (const auto & point : local) {
    if (point.x >= 0) distance = std::min(distance, std::hypot(point.x, point.y));
  }
  return distance;
}

double axle_offset(const Pose2 & pose, const FrenetFrame & road, double wheelbase) {
  const double front = project_sl({pose.x, pose.y}, road).y;
  const double rear = project_sl(to_world({-wheelbase, 0}, pose), road).y;
  return std::abs(front) >= std::abs(rear) ? front : rear;
}

}  // namespace

BoundaryReturnResult BoundaryReturn::plan(const LaneObservation & lane, const Line & approach,
                                          const Line & cones, const Pose2 & pose, double speed, double steer,
                                          bool avoiding, const PlannerParams & p, const ControlParams & c,
                                          double deceleration) {
  const double now = lane.capture_time;
  if (!std::isfinite(now) || now <= last_capture_) return {};
  last_capture_ = now;
  const double clearance = p.lane_half - p.width / 2;
  if (clearance <= 0) return {};
  const auto left = fragments(lane.left, pose);
  const auto right = fragments(lane.right, pose);
  const auto & reference = lane.center.size() >= 4 ? lane.center : lane.path;
  if (!side_) {
    while (!history_.empty() && now - history_.front().time > kHistorySeconds) history_.pop_front();
    if (!avoiding || now - intent_time_ > 0.65) intent_side_ = 0;
    if (!history_.empty() && avoiding) {
      const auto & road = history_.back().center;
      const double offset = axle_offset(pose, road, p.wheelbase);
      if (std::abs(offset) >= clearance + 0.018) {
        side_ = offset > 0 ? 1 : -1;
        exited_ = true;
      } else {
        for (const auto & point : approach) {
          const auto sl = project_sl(to_world(point, pose), road);
          if (sl.x <= road.arc.back() && std::abs(sl.y) > clearance + 0.05) {
            intent_side_ = sl.y > 0 ? 1 : -1;
            intent_time_ = now;
            break;
          }
        }
        // The last paired observation still defines the lane when only its departure edge remains.
        if (intent_side_ && (left.empty() != right.empty())) side_ = intent_side_;
      }
    }
    if (!side_ && reference.size() >= 4 && !left.empty() && !right.empty()) {
      Line world;
      for (const auto & point : reference) {
        if (std::isfinite(point.x) && std::isfinite(point.y)) world.push_back(to_world(point, pose));
      }
      auto center = frenet_frame(extend_backward(world, 0.55));
      if (world.size() >= 4 && std::abs(axle_offset(pose, center, p.wheelbase)) < clearance - 0.022
          && (history_.empty() || now - history_.back().time >= 0.045)) {
        history_.push_back({now, std::move(center), left, right});
      }
    }
    if (!side_) return {intent_side_, intent_side_ ? "intent" : "inactive", std::nullopt};
  }

  BoundaryReturnResult out{side_, "unmatched", std::nullopt};
  struct Candidate {
    const Line * world;
    double score;
    double opposite_score;
    double distance;
  };
  std::vector<Candidate> candidates;
  for (const auto * side : {&left, &right}) {
    for (const auto & observed : *side) {
      const auto edge = frenet_frame(observed);
      double score = match_line(edge, matched_);
      for (const auto & road : history_) {
        for (const auto & remembered : side_ > 0 ? road.left : road.right) {
          score = std::max(score, match_line(edge, remembered));
        }
      }
      auto local = local_line(observed, pose);
      const double distance = nearest_forward(local);
      if (std::isfinite(distance)) {
        const double opposite_score = match_line(edge, matched_opposite_);
        candidates.push_back({&observed, score, opposite_score, distance});
      }
    }
  }
  if (candidates.empty()) {
    inside_frames_ = 0;
    return out;
  }
  const Candidate * best = nullptr;
  const Candidate * tracked_opposite = nullptr;
  for (const auto & candidate : candidates) {
    // An edge already identified on the other side retains that identity when it is
    // the only observation. It must not replace the edge crossed during departure.
    if (candidate.opposite_score > 0.05 && candidate.opposite_score > candidate.score + 0.04) {
      if (!tracked_opposite || candidate.opposite_score > tracked_opposite->opposite_score) {
        tracked_opposite = &candidate;
      }
      continue;
    }
    if (!best || candidate.score - 0.45 * candidate.distance > best->score - 0.45 * best->distance) {
      best = &candidate;
    }
  }
  if (!best) {
    inside_frames_ = 0;
    matched_opposite_ = *tracked_opposite->world;
    out.decision = "opposite-only";
    return out;
  }
  matched_ = *best->world;
  const auto edge = frenet_frame(smooth_center(matched_));
  const Candidate * opposite = tracked_opposite;
  if (!opposite) {
    double opposite_score = 0;
    for (const auto & candidate : candidates) {
      if (&candidate == best) continue;
      const auto curve = frenet_frame(smooth_center(*candidate.world));
      const double score = parallel_overlap(curve, edge, -side_ * 2 * p.lane_half, 0.17, 0.10);
      if (score > opposite_score) {
        opposite = &candidate;
        opposite_score = score;
      }
    }
  }
  out.decision = "assigned";
  if (!exited_ && !history_.empty()) {
    exited_ = side_ * axle_offset(pose, history_.back().center, p.wheelbase) >= clearance + 0.018;
    if (!exited_ && opposite && !avoiding) {
      reset();
      last_capture_ = now;
      return out;
    }
  }
  if (opposite && exited_) matched_opposite_ = *opposite->world;
  if (edge.arc.size() < 4) {
    inside_frames_ = 0;
    return out;
  }
  Line center_world;
  for (std::size_t i = 0; i < edge.center.size(); ++i) {
    const auto & point = edge.center[i];
    const auto & normal = edge.norm[i];
    center_world.push_back({point.x - side_ * p.lane_half * normal.x,
                            point.y - side_ * p.lane_half * normal.y});
  }
  const auto road = frenet_frame(extend_backward(center_world, 0.55));
  const double offset = axle_offset(pose, road, p.wheelbase);
  if (opposite && std::abs(offset) < clearance - 0.035) {
    if (++inside_frames_ >= 3) {
      reset();
      last_capture_ = now;
      out.decision = "inside";
      return out;
    }
  } else {
    inside_frames_ = 0;
  }

  if (!exited_) return out;
  out.decision = "blocked";
  const auto origin = project_sl({pose.x, pose.y}, road);
  const double horizon = std::min(p.s_max, road.arc.back() - origin.x);
  if (horizon < 0.45) {
    out.decision = "short";
    return out;
  }
  LaneObservation recovered = lane;
  recovered.path = recovered.center = local_line(center_world, pose);
  recovered.valid = true;
  auto settings = p;
  settings.s_max = horizon;
  settings.forward_extension = 0;
  settings.allow_free = false;
  settings.require_rollout = settings.force_search = true;
  settings.rollout_sec = std::min(p.rollout_sec, horizon / std::max({0.3, speed, c.obstacle_speed}));
  AvoidancePlanner planner(settings, c);
  auto result = planner.plan(recovered, cones, pose, speed, steer);
  if (!result.rollout_ok || result.mode == PlanMode::Fallback || result.path_local.size() < 4) return out;

  const SimPath path(result.path_local, c.geometry_window);
  const double yaw = path.heading(path.length());
  const auto front = result.path_local.back();
  const auto rear_axle = Vec2{front.x - p.wheelbase * std::cos(yaw), front.y - p.wheelbase * std::sin(yaw)};
  const double front_offset = project_sl(to_world(front, pose), road).y;
  const double rear_offset = project_sl(to_world(rear_axle, pose), road).y;
  // The candidate must bring both axles back inside before replacing the baseline.
  if (std::max(std::abs(front_offset), std::abs(rear_offset)) > clearance
      || side_ * origin.y < -0.06) return out;
  const double stopping_room = std::max(0.0, horizon - 0.22 - std::abs(speed) * c.latency);
  const double stopping_cap = std::sqrt(2 * std::max(0.0, deceleration) * stopping_room);
  result.speed_cap = std::min({result.speed_cap, c.obstacle_speed, stopping_cap});
  out.plan = std::move(result);
  out.decision = "return";
  return out;
}
}  // namespace auto_control::drive
