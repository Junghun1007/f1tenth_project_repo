#include "check.hpp"
#include "auto_control/drive/core/boundary_return.hpp"
#include "auto_control/drive/core/cone_memory.hpp"

#include <cmath>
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

    // Nothing in view: return along the remembered road instead of losing the path.
    const auto missing = observation(1.3, outside, false, false);
    auto hidden = tracker.observe(missing, outside, {}, true, p);
    CHECK(!hidden.uncertain && hidden.side == side && hidden.returning);
    CHECK(std::string_view(hidden.decision) == "remembered");
    CHECK(hidden.corrected && hidden.corrected->valid);
    CHECK_NEAR(hidden.corrected->center[hidden.corrected->center.size() / 2].y, -side * 0.24, 0.03);
    CHECK(hidden.corrected->center.back().x >= p.s_max);
    const auto hidden_path = tracker.plan(hidden, {}, outside, .5, 0, p, c, .5);
    CHECK(hidden_path && hidden_path->rollout_ok);
    CHECK(hidden_path->path_local.back().y * side < 0);   // back toward the original lane

    const auto later_other = observation(1.55, outside, side < 0, side > 0, true);
    auto known = tracker.observe(later_other, outside, {}, true, p);
    CHECK(known.side == side && !known.returning);
    CHECK(std::string_view(known.decision) == "opposite-only");
  }
}

// Away from the lane, a lone edge keeps its side even when the detector labels it from the car's view.
TEST(lone_departure_edge_keeps_its_side_and_is_extended) {
  for (const int side : {1, -1}) {
    const Pose2 centered{}, outside{0.12, side * 0.24, 0.0};
    const PlannerParams p;
    BoundaryReturn tracker;
    tracker.observe(observation(1.0, centered, true, true), centered, {}, false, p);
    tracker.observe(observation(1.08, centered, true, true), centered, {}, true, p);
    // Outside the departure edge, the detector sees only that edge and labels it as the other side.
    auto lane = observation(1.16, outside, side > 0, side < 0, true);
    for (auto * line : {&lane.left, &lane.right}) {
      std::vector<Vec2> clipped;
      for (const auto & point : *line) if (point.x <= 0.5) clipped.push_back(point);
      *line = clipped;
    }
    auto result = tracker.observe(lane, outside, {}, true, p);
    CHECK(result.side == side && result.returning && result.corrected && result.corrected->valid);
    CHECK((side > 0 ? result.corrected->left : result.corrected->right).size() >= 3);
    CHECK((side > 0 ? result.corrected->right : result.corrected->left).empty());
    // The centre lies on the road side of the edge, and a clipped edge is continued ahead.
    CHECK(result.corrected->center.front().y * side < 0);
    CHECK(result.corrected->center.back().x >= p.s_max);
  }
}

TEST(crossing_mark_is_not_taken_for_an_edge) {
  const Pose2 centered{}, outside{0.12, 0.24, 0.0};
  const PlannerParams p;
  BoundaryReturn tracker;
  tracker.observe(observation(1.0, centered, true, true), centered, {}, false, p);
  tracker.observe(observation(1.08, centered, true, true), centered, {}, true, p);
  tracker.observe(observation(1.16, outside, true, false, true), outside, {}, true, p);
  // Edge history has expired; only the remembered road is left to identify a line.
  auto lane_at = [&](bool across) {
    LaneObservation lane;
    lane.capture_time = 2.3;
    lane.valid = true;
    for (int i = 0; i < 8; ++i) {
      // A short mark across the road centred on the right edge offset, or a line along that edge.
      lane.left.push_back(across ? Vec2{1.2, -0.22 - 0.24 - 0.03 * i} : Vec2{0.8 + 0.05 * i, -0.325 - 0.24});
    }
    for (int i = 1; i <= 40; ++i) lane.path.push_back({0.05 * i, -0.5});
    return lane;
  };
  BoundaryReturn along = tracker;
  const auto edge = along.observe(lane_at(false), outside, {}, true, p);
  CHECK(edge.corrected && edge.corrected->right.size() >= 3 && edge.corrected->left.empty());
  const auto mark = tracker.observe(lane_at(true), outside, {}, true, p);
  CHECK(!mark.corrected || mark.corrected->right.empty());
}

// Braking along the guide, the car can leave the lane more than a second after both edges were last seen.
// The road kept from the edge in view still tells which side it left on.
TEST(slow_exit_is_seen_on_the_remembered_road) {
  for (const int side : {1, -1}) {
    const Pose2 centered{};
    const PlannerParams p;
    BoundaryReturn tracker;
    tracker.observe(observation(1.0, centered, true, true), centered, {}, false, p);
    tracker.observe(observation(1.08, centered, true, true), centered, {}, true, p);
    BoundaryReturnResult result;
    for (int i = 0; i <= 14; ++i) {
      const double t = 1.2 + 0.1 * i;
      const Pose2 pose{0.0, side * 0.24 * i / 14.0, 0.0};
      result = tracker.observe(observation(t, pose, side > 0, side < 0), pose, {}, true, p);
    }
    CHECK(result.side == side);
  }
}

// A short piece of the departure edge has too little length for its own heading:
// the remembered road gives the direction and the piece only its lateral position.
TEST(short_edge_keeps_the_remembered_direction) {
  for (const int side : {1, -1}) {
    const Pose2 centered{}, outside{0.12, side * 0.24, 0.0};
    const PlannerParams p;
    BoundaryReturn tracker;
    tracker.observe(observation(1.0, centered, true, true), centered, {}, false, p);
    tracker.observe(observation(1.08, centered, true, true), centered, {}, true, p);
    tracker.observe(observation(1.16, outside, side > 0, side < 0, true), outside, {}, true, p);
    // 0.2 m of the edge, turned 15 degrees by detection noise, labelled from the car's view.
    auto lane = observation(1.24, outside, side > 0, side < 0, true);
    auto & edge = side > 0 ? lane.right : lane.left;
    std::vector<Vec2> piece;
    const double turn = 15.0 * M_PI / 180.0 * side;
    for (const auto & q : edge) {
      if (q.x < 0.3 || q.x > 0.5) continue;
      const double dx = q.x - 0.3;
      piece.push_back({0.3 + dx * std::cos(turn), q.y + dx * std::sin(turn)});
    }
    edge = piece;
    const auto result = tracker.observe(lane, outside, {}, true, p);
    CHECK(result.side == side && result.corrected && result.corrected->valid);
    // The original centre, 0.24 m to the road side of the car, also 1.5 m ahead.
    double y = 1e9;
    double best = 1e9;
    for (const auto & q : result.corrected->center) {
      if (std::abs(q.x - 1.5) < best) { best = std::abs(q.x - 1.5); y = q.y; }
    }
    CHECK(best < 0.1);
    CHECK_NEAR(y, -side * 0.24, 0.06);
  }
}
