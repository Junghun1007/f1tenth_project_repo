// Copied from src/cone_drive_test/include/cone_drive_test/core/avoidance_planner.hpp (1113ML) — auto_control로 옮김
// 제안 회피 계획 (planners.py ProposedPlanner.update의 계획 부분 이식). 기억 갱신은 포함하지 않는다.
#pragma once
#include <limits>
#include <optional>
#include <vector>
#include "auto_control/drive/core/frenet_planner.hpp"

namespace auto_control::drive {

enum class PlanMode { Center, Lane, LaneRelaxed, Free, Fallback };
const char * plan_mode_name(PlanMode m);   // "center" | "lane" | "lane-tight" | "free" | "fallback"

// ③ 방향 기준 여유의 판단 기록 (계획에는 영향 없음, 녹화 재생·디버깅용)
struct SideDecision {
  int side{0};                    // 피하는 방향 +1 왼쪽, -1 오른쪽, 0 = 안 씀
  int source{0};                  // 1 = 이미 차선 밖에 나가 있는 쪽, 2 = 직전 방향 유지, 3 = 1차 경로가 크게 벗어나는 쪽,
                                  // 4 = ①②에서 복귀 방향 유지 (cone_class 2 = 반대쪽 콘)
  bool flipped{false};            // 콘별 여유 경로가 반대쪽으로 넘어가 보통 ③ 경로를 씀
  std::vector<int> cone_class;    // cones_world 순서: 0 = 계획에 안 씀, 1 = 붙을 기준(바깥), 2 = 멀리할 콘(안쪽)
  std::vector<Vec2> first_path;   // 방향을 정한 1차 경로 (path_local과 같은 좌표)
};

struct PlanResult {
  std::vector<Vec2> path_local;    // 앞차축 기준 차량 좌표 (계획에 쓴 자세 기준)
  PlanMode mode{PlanMode::Center};
  bool rollout_ok{true};
  bool obstacle_active{false};     // 근처(s −0.6~3.0, |l|<1)에 기억 콘이 있음
  double speed_cap{std::numeric_limits<double>::infinity()};   // 롤아웃 실패 시 rollout_fail_speed
  double compute_ms{0};
  bool pinned{false};             // 고정 구간을 지킨 경로
  bool following{false};          // 관측 콘 줄 따라가기로 계획함
  int follow_seen{0};             // 이번 프레임에 보인 피하는 쪽(바깥) 콘 수 (앞쪽)
  SideDecision side;              // ③ 방향 기준 여유를 쓴 경우만 채움
};

class AvoidancePlanner {
public:
  AvoidancePlanner(const PlannerParams & p, const ControlParams & c) : p_(p), c_(c) {}
  void set_params(const PlannerParams & p, const ControlParams & c) { p_ = p; c_ = c; }
  // lane: 그 자세에서의 차선 관측, cones_world: 확정 기억 콘(odom), pose: lane 촬영 시점 odom 자세
  // pin: 고정 구간 (기억 방식 2). 고정을 지키는 경로가 없으면 고정 없이, 화면 밖 콘(blind_world)까지 넣고 다시 계획한다
  // cones_seen(있으면): cones_world 순서대로 최근 검출에 실제로 보였는지 (관측 콘 줄 따라가기에 씀)
  PlanResult plan(const LaneObservation & lane, const std::vector<Vec2> & cones_world, const Pose2 & pose,
                  double speed, double steer, const LanePin * pin = nullptr, const std::vector<Vec2> * blind_world = nullptr,
                  const std::vector<char> * cones_seen = nullptr);
  void reset() { last_path_world_.clear(); free_side_ = 0; hold_side_ = 0; hold_travel_ = 0; hold_active_ = false; have_pose_ = false; passed_world_.clear(); follow_hit_ = follow_miss_ = 0; follow_active_ = false; }
  int free_side() const { return free_side_; }   // ③ 방향 기준 여유에서 지금 피하는 방향 (+1 왼쪽, -1 오른쪽, 0 없음)
  int return_hold() const { return hold_active_ ? hold_side_ : 0; }   // ③ 밖에서 유지 중인 복귀 방향 (0 = 없음)
  double return_travel() const { return hold_travel_; }
  const std::vector<Vec2> & passed_cones() const { return passed_world_; }
  bool following() const { return follow_active_; }   // 관측 콘 줄 따라가기 중

private:
  PlannerParams p_;
  ControlParams c_;
  std::vector<Vec2> last_path_world_;
  int free_side_{0};   // ③이 이어지는 동안 피하는 방향을 유지해 프레임마다 뒤집히지 않게
  int hold_side_{0};   // 마지막 ③의 피하는 방향 (복귀 방향 유지용)
  double hold_travel_{0};   // ③이 끝난 뒤 간 거리 (m)
  bool hold_active_{false};
  std::vector<Vec2> passed_world_;
  int follow_hit_{0}, follow_miss_{0};   // 피하는 쪽 콘이 보인/안 보인 연속 프레임 수
  bool follow_active_{false};   // ③에서 지나친(안쪽) 콘 (odom). 복귀 방향 유지 중 이 콘만 넓게
  Pose2 last_pose_;
  bool have_pose_{false};
};

}  // namespace auto_control::drive
