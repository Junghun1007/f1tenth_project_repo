#include "check.hpp"
#include "auto_control/drive/core/boundary_return.hpp"

#include <string_view>

using namespace auto_control::drive;

namespace {
LaneObservation observation(double time, const Pose2 & pose, bool left, bool right, bool swapped = false) {
  LaneObservation lane;
  lane.capture_time = time;
  lane.valid = left || right;
  for (int i = 1; i <= 40; ++i) {
    const double x = 0.05 * i;
    lane.path.push_back({x, -pose.y});
    if (left) (swapped ? lane.right : lane.left).push_back({x, 0.325 - pose.y});
    if (right) (swapped ? lane.left : lane.right).push_back({x, -0.325 - pose.y});
  }
  lane.center = lane.path;
  return lane;
}
}  // namespace

TEST(boundary_return_does_not_swap_when_only_the_opposite_edge_remains) {
  for (const int side : {1, -1}) {
    const Pose2 centered{}, outside{0.12, side * 0.24, 0.0};
    const PlannerParams planner;
    const ControlParams control;
    BoundaryReturn tracker;
    const auto apply = [&](const LaneObservation & lane, const Pose2 & pose, bool avoiding) {
      return tracker.plan(lane, lane.path, {}, pose, 0.5, 0.0, avoiding, planner, control, 0.5);
    };

    CHECK(apply(observation(1.0, centered, true, true), centered, false).side == 0);
    const auto crossed = apply(observation(1.12, outside, side > 0, side < 0, true), outside, true);
    CHECK(crossed.side == side);
    CHECK(crossed.plan.has_value());
    CHECK(crossed.plan->rollout_ok);
    CHECK(crossed.plan->path_local.size() >= 4);
    CHECK(crossed.plan->speed_cap > 0.0 && crossed.plan->speed_cap <= control.obstacle_speed);

    CHECK(apply(observation(1.22, outside, true, true), outside, true).side == side);
    CHECK(apply(observation(1.35, outside, false, false), outside, true).side == side);
    const auto opposite = apply(observation(1.68, outside, side < 0, side > 0), outside, true);
    CHECK(opposite.side == side);
    CHECK(std::string_view(opposite.decision) == "opposite-only");
    CHECK(!opposite.plan.has_value());

    const auto regained = apply(observation(1.84, outside, side > 0, side < 0, true), outside, true);
    CHECK(regained.side == side);
    CHECK(regained.plan.has_value());
    tracker.reset();
    CHECK(apply(observation(1.90, outside, side < 0, side > 0), outside, true).side == 0);
  }
}
