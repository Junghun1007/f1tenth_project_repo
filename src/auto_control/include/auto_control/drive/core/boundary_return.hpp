#pragma once

#include "auto_control/drive/core/avoidance_planner.hpp"
#include "auto_control/drive/core/path_utils.hpp"

#include <array>
#include <deque>

namespace auto_control::drive {

struct BoundaryReturnResult {
  int side{0};  // +1: the original left edge, -1: the original right edge.
  const char * decision{"inactive"};
  std::optional<LaneObservation> corrected;
  std::vector<Vec2> remembered;
  std::vector<std::vector<Vec2>> unassigned;
  bool uncertain{false};
  bool returning{false};
};

class BoundaryReturn {
public:
  // The previous approach and current observations are in the current capture frame.
  BoundaryReturnResult observe(const LaneObservation & lane, const Pose2 & pose,
                               const std::vector<Vec2> & approach, bool avoiding, const PlannerParams & params);
  PlanResult plan(BoundaryReturnResult & observation, AvoidancePlanner & solver, const LaneObservation & lane,
                  const std::vector<Vec2> & cones, const Pose2 & pose, double speed, double steer,
                  const PlannerParams & params, const ControlParams & control, double deceleration);
  void reset() { *this = {}; }

private:
  struct Edge {
    double time;
    FrenetFrame frame;
  };

  std::array<std::deque<Edge>, 2> edges_;
  FrenetFrame original_road_;
  double road_time_{-1e9};
  double last_capture_{-1e9};
  int departure_{0};
  int inside_frames_{0};
  std::vector<Vec2> previous_world_;
  double previous_cap_{std::numeric_limits<double>::infinity()};
  double previous_time_{-1e9};

  PlanResult retain(const std::vector<Vec2> & cones, const Pose2 & pose, double time, double speed,
                    double steer, const PlannerParams & params, const ControlParams & control,
                    double deceleration) const;
};
}  // namespace auto_control::drive
