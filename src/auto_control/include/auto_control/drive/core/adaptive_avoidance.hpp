#pragma once

#include <deque>
#include "auto_control/drive/core/avoidance_planner.hpp"
#include "auto_control/drive/core/cone_memory.hpp"

namespace auto_control::drive {

struct AdaptivePlan {
  PlanResult plan;
  double near_m{0}, far_m{0};
  bool restored_reference{false};
  const char * decision{"inactive"};
};

// The live experiment retains recent observations in odometry coordinates.
// The caller serializes sensor updates, invalidation and planning.
class AdaptiveAvoidance {
public:
  void set_params(const PlannerParams & planner, const ControlParams & control,
                  const MemoryParams & memory, double deceleration);
  void observe_cones(const Pose2 & pose, double capture_time, const std::vector<ConeObservation> & observations);
  std::vector<Vec2> cones(const Pose2 & pose, double now) const;

  void observe_lane(const LaneObservation & lane, const Pose2 & pose);
  std::vector<Vec2> reference(const LaneObservation & lane, const Pose2 & pose, double now) const;
  AdaptivePlan plan(PlanResult baseline, const LaneObservation & lane, const std::vector<Vec2> & cones,
                    const Pose2 & pose, double speed, double steer, double now) const;

  void clear_lane() { lanes_.clear(); }
  void clear();

private:
  struct LaneFrame {
    double time;
    Pose2 pose;
    std::vector<Vec2> world;
  };

  PlannerParams planner_;
  ControlParams control_;
  ConeMemory cones_;
  std::deque<LaneFrame> lanes_;
  double last_cones_{-1e9};
  double deceleration_{0.45};
};

}  // namespace auto_control::drive
