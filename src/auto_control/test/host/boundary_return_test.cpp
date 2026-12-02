#include "check.hpp"
#include "auto_control/drive/core/boundary_return.hpp"
#include "auto_control/drive/core/cone_memory.hpp"

#include <string_view>

using namespace auto_control::drive;

namespace {
LaneObservation observation(double time, const Pose2 & pose, bool left, bool right, bool swapped = false) {
  LaneObservation lane;
  lane.capture_time = time;
  lane.valid = left || right;
  for (int i = 1; i <= 40; ++i) {
    const double x = 0.05 * i;
    lane.path.push_back({x, swapped ? 0.65 - pose.y : -pose.y});
    if (left) (swapped ? lane.right : lane.left).push_back({x, 0.325 - pose.y});
    if (right) (swapped ? lane.left : lane.right).push_back({x, -0.325 - pose.y});
  }
  lane.center = lane.path;
  return lane;
}
}  // namespace

TEST(boundary_identity_is_established_before_the_return) {
  for (const int side : {1, -1}) {
    const Pose2 centered{}, outside{0.12, side * 0.24, 0.0};
    const PlannerParams p;
    const ControlParams c;
    BoundaryReturn tracker;
    const auto initial = observation(1.0, centered, true, true);
    auto result = tracker.observe(initial, centered, {}, false, p);
    CHECK(result.side == 0);
    CHECK(!tracker.plan(result, {}, centered, 0.5, 0, p, c, 0.5));

    const auto visible_other = observation(1.08, centered, side < 0, side > 0, true);
    auto other = tracker.observe(visible_other, centered, {}, true, p);
    CHECK(other.side == 0);
    CHECK(other.corrected.has_value());
    CHECK((side > 0 ? other.corrected->left : other.corrected->right).empty());
    CHECK_NEAR(other.corrected->center.front().y, 0.0, 1e-9);

    const auto crossed = observation(1.12, outside, side > 0, side < 0, true);
    auto return_lane = tracker.observe(crossed, outside, {}, true, p);
    CHECK(return_lane.side == side);
    CHECK(return_lane.returning && return_lane.corrected.has_value());
    const auto return_path = tracker.plan(return_lane, {}, outside, .5, 0, p, c, .5);
    CHECK(return_path && return_path->rollout_ok && return_path->path_local.size() >= 4);
    CHECK(std::string_view(return_lane.decision) == "return");

    auto short_return = return_lane;
    short_return.corrected->center.resize(4);
    short_return.corrected->path = short_return.corrected->center;
    CHECK(!tracker.plan(short_return, {}, outside, .5, 0, p, c, .5));
    CHECK(std::string_view(short_return.decision) == "short");

    const auto near_cone = to_world({0.27, 0.0}, outside);
    CHECK(!tracker.plan(return_lane, {near_cone}, outside, .5, 0, p, c, .5));
    CHECK(std::string_view(return_lane.decision) == "blocked");

    const auto missing = observation(1.3, outside, false, false);
    auto hidden = tracker.observe(missing, outside, {}, true, p);
    CHECK(hidden.uncertain && hidden.side == side);
    CHECK(!tracker.plan(hidden, {}, outside, .5, 0, p, c, .5));

    const auto later_other = observation(1.55, outside, side < 0, side > 0, true);
    auto known = tracker.observe(later_other, outside, {}, true, p);
    CHECK(known.side == side && !known.returning);
    CHECK(std::string_view(known.decision) == "opposite-only");
  }
}
