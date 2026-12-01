#include "auto_control/drive/core/adaptive_avoidance.hpp"

#include "auto_control/drive/core/path_utils.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

namespace auto_control::drive {
namespace {

constexpr double kConeKeepSeconds = 1.0;
constexpr double kLaneKeepSeconds = 2.0;
constexpr double kLaneCaptureInterval = 0.12;
constexpr double kMaxLaneSeam = 0.11;
constexpr double kMaxPointGap = 0.19;
constexpr double kMinContinuation = 0.20;

bool finite(Vec2 p) { return std::isfinite(p.x) && std::isfinite(p.y); }
std::vector<Vec2> clean_line(const std::vector<Vec2> & points) {
  std::vector<Vec2> line;
  for (const auto point : points) {
    if (!finite(point)) return {};
    if (!line.empty()) {
      const double gap = std::hypot(point.x - line.back().x, point.y - line.back().y);
      if (gap < 0.006) continue;
      if (gap > kMaxPointGap) break;
    }
    line.push_back(point);
  }
  return line;
}

// Join only geometrically consistent observed points beyond the seam.
std::vector<Vec2> continuation(const std::vector<Vec2> & center, const std::vector<Vec2> & samples) {
  if (center.size() < 4 || samples.size() < 4) return {};
  const auto measured = frenet_frame(center);
  const auto observed = frenet_frame(samples);
  const auto end = measured.center.back();
  const auto forward = measured.tang.back();
  const auto matching = project_sl(end, observed);
  if (matching.x < 0.06 || std::abs(matching.y) > kMaxLaneSeam ||
      observed.arc.back() - matching.x < kMinContinuation) return {};
  const auto aligned = from_frenet(matching.x, 0, observed);
  if (std::hypot(end.x - aligned.x, end.y - aligned.y) > kMaxLaneSeam) return {};
  const auto ahead = from_frenet(matching.x + 0.10, 0, observed);
  if ((ahead.x - aligned.x) * forward.x + (ahead.y - aligned.y) * forward.y < 0.075) return {};
  // Compare a point before the join as well, to reject a nearby parallel branch.
  const auto before = from_frenet(std::max(0.0, measured.arc.back() - 0.14), 0, measured);
  const auto prior = project_sl(before, observed);
  if (std::abs(prior.y) > kMaxLaneSeam || prior.x >= matching.x) return {};

  std::vector<Vec2> tail;
  Vec2 last = end;
  for (double s = matching.x + 0.05; s <= observed.arc.back(); s += 0.05) {
    auto point = from_frenet(s, 0, observed);
    const double blend = std::max(0.0, 1.0 - (s - matching.x) / 0.25);
    point.x += (end.x - aligned.x) * blend;
    point.y += (end.y - aligned.y) * blend;
    const double gap = std::hypot(point.x - last.x, point.y - last.y);
    if (gap > kMaxPointGap) break;
    if (gap >= 0.015) {
      tail.push_back(point);
      last = point;
    }
  }
  return tail.size() >= 4 ? tail : std::vector<Vec2>{};
}

std::vector<Vec2> boundary_center(const std::vector<Vec2> & boundary, double offset) {
  auto points = clean_line(boundary);
  if (points.size() < 4) return {};
  const auto f = frenet_frame(smooth_center(points));
  for (std::size_t i = 0; i < points.size(); ++i)
    points[i] = {f.center[i].x + offset * f.norm[i].x, f.center[i].y + offset * f.norm[i].y};
  return clean_line(points);
}

struct Corridor {
  FrenetFrame frame;
  double length;
};

Corridor corridor(const std::vector<Vec2> & points, double backward) {
  auto frame = frenet_frame(extend_backward(smooth_center(points), backward));
  const double origin = project_sl({0, 0}, frame).x;
  for (auto & s : frame.arc) s -= origin;
  const double length = frame.arc.back();
  return {std::move(frame), length};
}

bool lane_candidate(const PlanResult & result) {
  return result.rollout_ok && (result.mode == PlanMode::Lane || result.mode == PlanMode::LaneRelaxed);
}

Vec2 path_at(const std::vector<Vec2> & points, const FrenetFrame & road, double s) {
  auto nearest = project_sl(points.front(), road);
  for (const auto & point : points) {
    const auto sl = project_sl(point, road);
    if (std::abs(sl.x - s) < std::abs(nearest.x - s)) nearest = sl;
  }
  return nearest;
}

bool can_transition(const PlanResult & old, const PlanResult & next, const FrenetFrame & road,
                    double lane_width) {
  if (old.path_local.size() < 2 || next.path_local.size() < 2) return false;
  for (const double s : {0.25, 0.45, 0.65}) {
    const auto a = path_at(old.path_local, road, s);
    const auto b = path_at(next.path_local, road, s);
    if (std::abs(a.x - s) > 0.14 || std::abs(b.x - s) > 0.14 || std::abs(a.y - b.y) > lane_width / 6) return false;
  }
  return true;
}

LanePin pin_approach(const PlanResult & plan, const FrenetFrame & road, double limit) {
  LanePin pin;
  pin.tol = 0.05;
  for (const auto & point : plan.path_local) {
    const auto sl = project_sl(point, road);
    if (sl.x < -0.05 || sl.x > limit || (!pin.s.empty() && sl.x <= pin.s.back())) continue;
    pin.s.push_back(sl.x);
    pin.l.push_back(sl.y);
  }
  if (pin.s.size() >= 2) pin.end_s = pin.s.back();
  return pin;
}

}  // namespace

void AdaptiveAvoidance::set_params(const PlannerParams & planner, const ControlParams & control,
                                   const MemoryParams & memory, double deceleration) {
  planner_ = planner;
  control_ = control;
  deceleration_ = std::max(deceleration, 0.05);
  auto p = memory;
  // A dropped observation does not count as a miss for this supplemental tracker.
  p.ghost_timeout = kConeKeepSeconds;
  cones_.set_params(p);
}

void AdaptiveAvoidance::clear() {
  cones_.clear();
  last_cones_ = -1e9;
  clear_lane();
}

void AdaptiveAvoidance::observe_cones(const Pose2 & pose, double capture_time,
                                     const std::vector<ConeObservation> & observations) {
  if (!std::isfinite(capture_time) || capture_time <= last_cones_) return;
  if (capture_time - last_cones_ > kConeKeepSeconds) cones_.clear();
  last_cones_ = capture_time;
  std::vector<ConeObservation> cones;
  for (const auto & observation : observations) {
    const auto q = observation.center;
    if (observation.class_id != 0 || !finite(q) || q.x < -0.1 || q.x > 4.0 || std::abs(q.y) > 2.0) continue;
    if (std::none_of(cones.begin(), cones.end(), [&](const auto & other) {
      return std::hypot(q.x - other.center.x, q.y - other.center.y) < cones_.params().merge_distance;
    })) cones.push_back(observation);
  }
  cones_.update(pose, capture_time, cones, {});
}

std::vector<Vec2> AdaptiveAvoidance::cones(const Pose2 & pose, double now) const {
  std::vector<Vec2> result;
  const double tail = planner_.wheelbase + planner_.rear_overhang + planner_.cone_half;
  for (const auto & track : cones_.tracks()) {
    const double age = now - track.last_seen;
    if (age >= 0 && age <= kConeKeepSeconds && cones_.confirmed(track) &&
        to_local(track.world, pose).x >= -tail) result.push_back(track.world);
  }
  return result;
}

void AdaptiveAvoidance::observe_lane(const LaneObservation & lane, const Pose2 & pose) {
  if (!lane.valid || !std::isfinite(lane.capture_time)) return;
  if (!lanes_.empty() && lane.capture_time - lanes_.back().time < kLaneCaptureInterval) return;
  auto center = clean_line(lane.center);
  if (center.size() < 4) return;
  for (auto & point : center) point = to_world(point, pose);
  lanes_.push_back({lane.capture_time, pose, std::move(center)});
  while (!lanes_.empty() && lane.capture_time - lanes_.front().time > kLaneKeepSeconds) lanes_.pop_front();
}

std::vector<Vec2> AdaptiveAvoidance::reference(const LaneObservation & lane, const Pose2 & pose, double now) const {
  const auto center = clean_line(lane.center.size() >= 4 ? lane.center : lane.path);
  if (center.size() < 4 || corridor(center, planner_.backward_extension).length >= 2.2) return {};
  std::vector<Vec2> best;
  const auto consider = [&](const std::vector<Vec2> & points) {
    auto tail = continuation(center, points);
    if (tail.size() > best.size()) best = std::move(tail);
  };
  consider(boundary_center(lane.left, -planner_.lane_half));
  consider(boundary_center(lane.right, planner_.lane_half));
  for (auto it = lanes_.rbegin(); it != lanes_.rend(); ++it) {
    const auto & prior = *it;
    if (now - prior.time > kLaneKeepSeconds) break;
    if (prior.time >= lane.capture_time || std::hypot(prior.pose.x - pose.x, prior.pose.y - pose.y) > 1.8) continue;
    std::vector<Vec2> local;
    for (const auto point : prior.world) local.push_back(to_local(point, pose));
    consider(local);
  }
  if (best.empty()) return {};
  auto restored = center;
  restored.insert(restored.end(), best.begin(), best.end());
  return restored;
}

AdaptivePlan AdaptiveAvoidance::plan(PlanResult baseline, const LaneObservation & lane,
                                      const std::vector<Vec2> & cones_world, const Pose2 & pose,
                                      double speed, double steer, double now) const {
  AdaptivePlan out;
  out.plan = std::move(baseline);
  out.decision = "baseline";
  if (cones_world.empty() || !lane.valid) return out;
  const auto started = std::chrono::steady_clock::now();
  const auto choice = [&] {
    const auto observed = clean_line(lane.center.size() >= 4 ? lane.center : lane.path);
    if (observed.size() < 4) return;
    const bool isolated = cones_world.size() == 1;
    auto extended = isolated ? reference(lane, pose, now) : std::vector<Vec2>{};
    const auto trusted = corridor(extended.empty() ? observed : extended, planner_.backward_extension);
    out.restored_reference = !extended.empty();
    // A curve preview can influence the approach, but the commanded path must
    // end within the observed corridor and leave room to stop there.
    const auto & tail = trusted.frame.tang.back();
    const auto start = trusted.frame.tang.front();
    const auto end_point = trusted.frame.center.back();
    const bool clipped_curve = isolated && trusted.length < 1.8 && trusted.length >= 0.65 &&
      std::abs(end_point.y) >= cones_.params().bev_y_max * 0.70 &&
      std::abs(start.x * tail.y - start.y * tail.x) >= 0.22;
    std::vector<Vec2> predicted;
    if (clipped_curve) {
      const auto & measured = extended.empty() ? observed : extended;
      predicted = extend_forward_arc(smooth_center(measured), 0.8, 0.25,
        std::tan(planner_.max_steer_rad) / planner_.wheelbase);
    }
    const auto road = predicted.empty() ? trusted : corridor(predicted, planner_.backward_extension);
    const double far = std::min(road.length, std::max(planner_.s_max, 2.2));
    out.near_m = std::min(trusted.length, planner_.s_max);
    out.far_m = far;
    std::vector<Vec2> relevant;
    double unobserved = std::numeric_limits<double>::infinity();
    const double band = planner_.width / 2 + planner_.cone_half + planner_.soft_clearance + planner_.activation_margin;
    for (const auto & cone : cones_world) {
      const auto sl = project_sl(to_local(cone, pose), road.frame);
      if (sl.x < -0.12 || std::abs(sl.y) > band) continue;
      if (sl.x <= far + planner_.beyond_end_margin) relevant.push_back(sl);
      else if (road.length < sl.x && sl.x < 3.0) unobserved = std::min(unobserved, sl.x);
    }
    const auto slow_before = [&](double distance) {
      const double available = std::max(0.0, distance - 0.28 - std::abs(speed) * control_.latency);
      const double cap = std::sqrt(2 * deceleration_ * available);
      out.plan.speed_cap = std::min(out.plan.speed_cap, cap);
      out.plan.obstacle_active = true;
    };
    const auto hold = [&] {
      out.plan.path_local.clear();
      out.plan.mode = PlanMode::Fallback;
      out.plan.rollout_ok = false;
      out.plan.obstacle_active = true;
      out.plan.speed_cap = 0;
      out.decision = "hold";
    };
    if (relevant.empty()) {
      if (std::isfinite(unobserved)) {
        if (out.plan.mode == PlanMode::Free || !out.plan.rollout_ok) hold();
        else {
          slow_before(trusted.length);
          out.decision = "reference-limit";
        }
      }
      return;
    }
    std::sort(relevant.begin(), relevant.end(), [](auto a, auto b) { return a.x < b.x; });
    std::size_t end = 0;
    while (end + 1 < relevant.size()) {
      const auto & a = relevant[end];
      const auto & b = relevant[end + 1];
      const double space_to_switch = planner_.length + 2 * planner_.cone_half +
        0.18 * std::abs(speed) + std::abs(a.y - b.y) / 2;
      if (b.x - a.x > space_to_switch) break;
      ++end;
    }
    const double group_end = relevant[end].x + planner_.wheelbase + planner_.rear_overhang + planner_.cone_half;
    const double near = std::clamp(group_end + 0.15 + 0.12 * std::abs(speed), std::min(1.0, far), far);
    auto lane_trial = lane;
    if (!predicted.empty() || !extended.empty()) {
      lane_trial.center = predicted.empty() ? extended : predicted;
      lane_trial.path = lane_trial.center;
    }
    const auto trial = [&](double horizon, const LanePin * pin = nullptr) {
      auto params = planner_;
      params.s_max = horizon;
      params.forward_extension = 0;
      params.allow_free = false;
      params.require_rollout = true;
      AvoidancePlanner solver(params, control_);
      return solver.plan(lane_trial, cones_world, pose, speed, steer, pin);
    };
    const auto & first = relevant.front();
    const double stopping = 0.28 + std::abs(speed) * control_.latency + speed * speed / (2 * deceleration_);
    const bool baseline_lane = out.plan.rollout_ok &&
      (out.plan.mode == PlanMode::Center || lane_candidate(out.plan));
    const auto take = [&](PlanResult result, const char * decision) {
      out.plan = std::move(result);
      out.near_m = near;
      out.decision = decision;
    };

    auto far_plan = trial(far);
    if (!predicted.empty()) {
      if (lane_candidate(far_plan)) {
        auto & path = far_plan.path_local;
        const double last_trusted = std::max(0.0, trusted.length - 0.08);
        const auto limit = std::find_if(path.begin(), path.end(), [&](const auto & point) {
          const auto sl = project_sl(point, trusted.frame);
          return sl.x > last_trusted ||
            std::abs(sl.y) > planner_.lane_half - planner_.width / 2;
        });
        path.erase(limit, path.end());
        if (path.size() >= 4) {
          const double verified_end = std::min(last_trusted, project_sl(path.back(), trusted.frame).x);
          auto truncated = planner_;
          const double v_roll = std::max({0.3, speed, control_.obstacle_speed});
          truncated.rollout_sec = std::min(planner_.rollout_sec, verified_end / v_roll);
          std::vector<Vec2> local;
          for (const auto & cone : cones_world) local.push_back(to_local(cone, pose));
          if (verified_end >= 0.3 && rollout_ok(truncated, control_, path, local, v_roll, steer).ok) {
            take(std::move(far_plan), "curve-preview");
            out.near_m = verified_end;
            slow_before(verified_end);
            return;
          }
        }
      }
      if (out.plan.mode == PlanMode::Free || !out.plan.rollout_ok) hold();
      else {
        slow_before(trusted.length);
        out.decision = "reference-limit";
      }
      return;
    }

    if (lane_candidate(far_plan)) {
      if (!baseline_lane || (out.plan.mode == PlanMode::Center && first.x > 0.65) || out.restored_reference) {
        if (out.plan.mode != PlanMode::Free || out.restored_reference || can_transition(out.plan, far_plan, road.frame, planner_.width)) {
          take(std::move(far_plan), "preview-lane");
          return;
        }
      } else if (relevant.size() > 1 && first.x > 0.8 && out.plan.path_local.size() >= 2 &&
                 can_transition(out.plan, far_plan, road.frame, planner_.width)) {
        const auto a = path_at(out.plan.path_local, road.frame, first.x);
        const auto b = path_at(far_plan.path_local, road.frame, first.x);
        if (std::abs(a.x - first.x) < 0.12 && std::abs(b.x - first.x) < 0.12 &&
            (a.y - first.y) * (b.y - first.y) < 0) {
          const auto pin = pin_approach(out.plan, road.frame, group_end);
          if (pin.end_s > first.x && !trial(far, &pin).pinned) {
            take(std::move(far_plan), "connected-lane");
            return;
          }
        }
      }
      if (baseline_lane) return;
    }

    auto near_plan = near < far - 0.05 ? trial(near) : std::move(far_plan);
    const bool separate_far_group = end + 1 < relevant.size() && relevant[end + 1].x > near + 0.15;
    if (lane_candidate(near_plan) &&
        (isolated || separate_far_group || can_transition(out.plan, near_plan, road.frame, planner_.width))) {
      take(std::move(near_plan), "near-slow");
      slow_before(std::min(near, road.length));
      return;
    }
    // A failed far candidate does not justify going across the boundary now.
    if (first.x > stopping && baseline_lane) {
      slow_before(std::min(first.x, road.length));
      out.decision = "far-slow";
      return;
    }
    if (!isolated && (out.near_m <= near + 0.10 || end + 1 == relevant.size())) {
      // The nominal plan is already concerned with this same near group.
      return;
    }
    const bool close_and_covered = first.x <= stopping && group_end <= road.length && !out.restored_reference;
    if (close_and_covered && out.plan.mode == PlanMode::Free && out.plan.rollout_ok) {
      const double immediate = std::min(near, std::max(0.65,
        first.x + planner_.wheelbase + planner_.rear_overhang + planner_.cone_half + 0.2));
      if (immediate < near - 0.05) {
        auto local = trial(immediate);
        if (lane_candidate(local)) {
          take(std::move(local), "near-slow");
          out.near_m = immediate;
          slow_before(immediate);
          return;
        }
      }
      out.decision = "near-free";
      return;
    }
    if (!baseline_lane || first.x <= stopping) hold();
  };
  choice();
  out.plan.compute_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
  return out;
}

}  // namespace auto_control::drive
