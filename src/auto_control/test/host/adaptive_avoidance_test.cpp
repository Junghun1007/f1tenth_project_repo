#include "check.hpp"
#include "auto_control/drive/core/adaptive_avoidance.hpp"
#include "auto_control/drive/core/control_loop.hpp"
#include <string_view>

using namespace auto_control::drive;

namespace {

LaneObservation straight(double start, double end, double time = 0) {
  LaneObservation lane;
  lane.valid = true;
  lane.capture_time = time;
  for (double x = start; x <= end + 1e-9; x += 0.05) lane.center.push_back({x, 0});
  lane.path = lane.center;
  return lane;
}

bool inside_lane(const PlanResult & plan) {
  return plan.rollout_ok && (plan.mode == PlanMode::Lane || plan.mode == PlanMode::LaneRelaxed);
}

}  // namespace

TEST(adaptive_cone_survives_a_temporary_detection_gap) {
  AdaptiveAvoidance adaptive;
  adaptive.set_params({}, {}, {}, 0.45);
  ConeObservation observation;
  observation.center = {0.81, 0.94};
  observation.class_id = 0;
  adaptive.observe_cones({}, 1.00, {observation});
  adaptive.observe_cones({}, 1.03, {observation});
  adaptive.observe_cones({}, 1.06, {observation});
  adaptive.observe_cones({}, 1.09, {});
  CHECK(adaptive.cones({}, 1.84).size() == 1);
  CHECK(adaptive.cones({1.5, 0, 0}, 1.84).empty());
  CHECK(adaptive.cones({}, 2.07).empty());
  adaptive.clear();
  CHECK(adaptive.cones({}, 1.10).empty());
}

TEST(adaptive_reference_stitches_recent_aligned_observations_only) {
  AdaptiveAvoidance adaptive;
  adaptive.set_params({}, {}, {}, 0.45);
  adaptive.observe_lane(straight(0.3, 2.1, 1.0), {});
  const auto short_lane = straight(0.25, 0.85, 1.3);
  const auto extended = adaptive.reference(short_lane, {0.4, 0, 0}, 1.3);
  CHECK(!extended.empty());
  if (!extended.empty()) CHECK(extended.back().x > 1.4);
  CHECK(adaptive.reference(short_lane, {0.4, 0.4, 0}, 1.3).empty());
  CHECK(adaptive.reference(short_lane, {0.4, 0, 0}, 3.2).empty());
  CHECK(adaptive.reference(straight(0.25, 0.85, 0.9), {0.4, 0, 0}, 0.9).empty());

  auto right_observed = short_lane;
  for (double x = 0.25; x < 1.9; x += 0.05) right_observed.right.push_back({x, -0.325});
  adaptive.clear_lane();
  const auto from_right = adaptive.reference(right_observed, {}, 1.3);
  CHECK(!from_right.empty());
  if (!from_right.empty()) CHECK(from_right.back().x > 1.6);
}

TEST(adaptive_starts_lane_avoidance_beyond_the_nominal_near_distance) {
  PlannerParams p;
  p.s_max = 1.0;
  const ControlParams c;
  AdaptiveAvoidance adaptive;
  adaptive.set_params(p, c, {}, 0.45);
  AvoidancePlanner legacy(p, c);
  const auto lane = straight(0, 2.8, 1.0);
  const std::vector<Vec2> cones{{1.55, 0.22}};
  const auto baseline = legacy.plan(lane, cones, {}, 0.7, 0);
  CHECK(baseline.mode == PlanMode::Center);
  const auto result = adaptive.plan(baseline, lane, cones, {}, 0.7, 0, 1.0);
  CHECK(inside_lane(result.plan));
  CHECK(result.far_m > p.s_max);
  CHECK(std::string_view(result.decision) == "preview-lane");
}

TEST(adaptive_uses_near_lane_then_slows_at_a_distant_blockage) {
  PlannerParams p;
  p.s_max = 2.2;
  const ControlParams c;
  AdaptiveAvoidance adaptive;
  adaptive.set_params(p, c, {}, 0.45);
  AvoidancePlanner legacy(p, c);
  const auto lane = straight(0, 2.8, 1.0);
  const std::vector<Vec2> cones{{0.68, 0.21}, {2.15, -0.21}, {2.15, -0.08}, {2.15, 0.08}, {2.15, 0.21}};
  const auto baseline = legacy.plan(lane, cones, {}, 0.7, 0);
  CHECK(!inside_lane(baseline));
  const auto result = adaptive.plan(baseline, lane, cones, {}, 0.7, 0, 1.0);
  CHECK(inside_lane(result.plan));
  CHECK(result.near_m < result.far_m);
  CHECK(std::isfinite(result.plan.speed_cap));
  CHECK(std::string_view(result.decision) == "near-slow");
}

TEST(adaptive_opt_in_uses_rgb_history_and_leaves_ir_on_the_existing_planner) {
  ParamRegistry params;
  register_params(params);
  auto settings = settings_from(params);
  settings.obs_time_offset_s = 0;
  settings.ir_lane = settings.rgb_lane;
  settings.planner.s_max = 1.0;
  for (bool enabled : {false, true}) {
    RuntimeConfig rc;
    rc.adaptive_avoidance = enabled;
    ControlLoop loop(DriveMode::Detect, rc);
    loop.apply_settings(settings);
    RecordFrame last;
    loop.on_record = [&](const RecordFrame & frame) { last = frame; };
    loop.set_recording(true);

    ConeObservation cone;
    cone.class_id = 0;
    cone.center = {1.55, 0.22};
    constexpr double start = 10.0;
    for (int i = 0; i < 5; ++i) {
      const double time = start + 0.04 * i;
      loop.on_speed(0, time);
      loop.on_yaw_rate(0, time);
      DetectionFrame detection;
      detection.capture_time = time;
      detection.depth_time = time;
      detection.depth_valid = true;
      detection.cones = {cone};
      loop.on_detections(detection);
      CHECK(!loop.on_lane(straight(0, 2.8, time), time).publish);
    }
    if (enabled) {
      CHECK(std::string_view(last.adaptive_decision) == "preview-lane");
      CHECK(last.plan_mode == "lane" || last.plan_mode == "lane-tight");
      CHECK(last.rollout_ok);
    } else {
      CHECK(std::string_view(last.adaptive_decision) == "inactive");
      CHECK(last.plan_mode == "center");
    }
    loop.set_obstacles_suspended(true);
    loop.on_lane(straight(0, 2.8, start + 0.16), start + 0.17, LaneSource::IR);
    CHECK(std::string_view(last.adaptive_decision) == "inactive");
    CHECK(last.cones_world.empty());
  }
}
