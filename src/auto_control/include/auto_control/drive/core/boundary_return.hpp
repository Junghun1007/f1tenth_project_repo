#pragma once

#include "auto_control/drive/core/avoidance_planner.hpp"
#include "auto_control/drive/core/path_utils.hpp"

#include <deque>

namespace auto_control::drive {

struct BoundaryReturnResult {
  int side{0};  // +1: original left boundary, -1: original right boundary.
  const char * decision{"inactive"};
  std::optional<PlanResult> plan;
};

class BoundaryReturn {
public:
  // All lane and approach points are relative to the same capture pose.
  BoundaryReturnResult plan(const LaneObservation & lane, const std::vector<Vec2> & approach,
                            const std::vector<Vec2> & cones_world, const Pose2 & pose,
                            double speed, double steer, bool avoiding,
                            const PlannerParams & params, const ControlParams & control, double deceleration);
  void reset() { *this = {}; }

private:
  struct Road {
    double time;
    FrenetFrame center;
    std::vector<std::vector<Vec2>> left, right;
  };

  std::deque<Road> history_;
  std::vector<Vec2> matched_, matched_opposite_;
  double last_capture_{-std::numeric_limits<double>::infinity()};
  int intent_side_{0};
  double intent_time_{0};
  int side_{0};
  bool exited_{false};
  int inside_frames_{0};
};
}  // namespace auto_control::drive
