#pragma once

#include "auto_control/drive/core/avoidance_planner.hpp"
#include "auto_control/drive/core/path_utils.hpp"

#include <array>
#include <deque>
#include <optional>

namespace auto_control::drive {

struct BoundaryReturnResult {
  int side{0};  // +1: the original left edge, -1: the original right edge.
  const char * decision{"inactive"};
  std::optional<LaneObservation> corrected;
  std::vector<Vec2> remembered;
  std::vector<std::vector<Vec2>> unassigned;
  bool uncertain{false};
  bool returning{false};
  bool approaching{false};  // Away from the lane, the car is closer to the centre than at its farthest.
};

class BoundaryReturn {
public:
  // The previous approach and current observations are in the current capture frame.
  BoundaryReturnResult observe(const LaneObservation & lane, const Pose2 & pose,
                               const std::vector<Vec2> & approach, bool avoiding, const PlannerParams & params);
  // Only a validated correction replaces the normal planner's result for this frame.
  std::optional<PlanResult> plan(BoundaryReturnResult & observation, const std::vector<Vec2> & cones,
                                 const Pose2 & pose, double speed, double steer, const PlannerParams & params,
                                 const ControlParams & control, double deceleration) const;
  void reset() { *this = {}; }
  // 차선 이탈 중 나간 쪽 콘 줄에 붙어 가는 동안은 차선이 둘 다 보여도 이탈 방향을 풀지 않는다.
  // 차선 쪽에 아직 안 보인 콘이 있을 수 있어서, 복귀 시점은 콘 줄이 끝났는지로 정한다
  void set_guided(bool guided) { guided_ = guided; }

private:
  struct Edge {
    double time;
    FrenetFrame frame;
  };

  std::array<std::deque<Edge>, 2> edges_;
  FrenetFrame original_road_;
  FrenetFrame memory_road_;  // World centre of the original lane, kept while it is out of view.
  double memory_time_{-1e9};
  double road_time_{-1e9};
  double last_capture_{-1e9};
  int departure_{0};
  double peak_offset_{0};  // Farthest outward offset of this departure.
  int inside_frames_{0};
  bool guided_{false};
};
}  // namespace auto_control::drive
