#include "check.hpp"
#include "auto_control/drive/core/avoidance_planner.hpp"

using namespace auto_control::drive;

static LaneObservation straight_lane() {
  LaneObservation lane;
  for (double x = 0.0; x <= 3.0 + 1e-9; x += 0.05) { lane.path.push_back({x, 0.0}); lane.center.push_back({x, 0.0}); }
  lane.valid = true;
  return lane;
}

TEST(planner_center_mode_without_cones) {
  AvoidancePlanner pl{PlannerParams{}, ControlParams{}};
  const auto r = pl.plan(straight_lane(), {}, {0, 0, 0}, 1.0, 0.0);
  CHECK(r.mode == PlanMode::Center);
  CHECK(!r.obstacle_active);
  CHECK(r.path_local.size() >= 50);
  CHECK_NEAR(r.path_local.back().y, 0.0, 1e-9);
}

TEST(planner_avoids_cone_inside_lane) {
  AvoidancePlanner pl{PlannerParams{}, ControlParams{}};
  // 차량 좌표 = odom (자세 0): 왼쪽에서 21 cm 들어온 콘
  const auto r = pl.plan(straight_lane(), {{1.5, 0.21}}, {0, 0, 0}, 1.0, 0.0);
  CHECK(r.mode == PlanMode::Lane || r.mode == PlanMode::LaneRelaxed);
  CHECK(r.obstacle_active);
  double y_at = 0, best = 1e9;
  for (const auto & p : r.path_local) if (std::abs(p.x - 1.5) < best) { best = std::abs(p.x - 1.5); y_at = p.y; }
  CHECK(y_at < -0.02);
}

TEST(planner_uses_pose_for_world_cones) {
  AvoidancePlanner pl{PlannerParams{}, ControlParams{}};
  // 차가 odom (10, 5)에서 +y를 향함 → 차량 앞 1.5 m, 왼쪽 0.21 m 콘의 월드 좌표는 (10-0.21, 6.5)
  const auto r = pl.plan(straight_lane(), {{10.0 - 0.21, 6.5}}, {10.0, 5.0, M_PI / 2}, 1.0, 0.0);
  CHECK(r.obstacle_active);
  CHECK(r.mode != PlanMode::Center);
}

#include "auto_control/drive/core/path_lock.hpp"

static double y_near(const std::vector<Vec2> & path, double x) {
  double y = 0, best = 1e9;
  for (const auto & p : path) if (std::abs(p.x - x) < best) { best = std::abs(p.x - x); y = p.y; }
  return y;
}

TEST(pinned_path_is_kept_even_without_visible_cones) {   // 모드 2: 화면 밖 콘 옆에서는 중앙선으로 돌아가지 않는다
  AvoidancePlanner pl{PlannerParams{}, ControlParams{}};
  LanePin pin;
  for (double s = 0.0; s <= 1.2; s += 0.1) { pin.s.push_back(s); pin.l.push_back(-0.12); }
  pin.end_s = 0.9;
  const auto r = pl.plan(straight_lane(), {}, {0, 0, 0}, 1.0, 0.0, &pin);
  CHECK(r.mode != PlanMode::Center);
  CHECK(r.pinned);
  CHECK(r.obstacle_active);
  CHECK_NEAR(y_near(r.path_local, 0.6), -0.12, 0.035);
}

TEST(pin_gives_way_when_infeasible) {   // 고정 경로 위에 새 콘이 보이면 고정 없이 다시 계획
  AvoidancePlanner pl{PlannerParams{}, ControlParams{}};
  LanePin pin;
  for (double s = 0.0; s <= 1.5; s += 0.1) { pin.s.push_back(s); pin.l.push_back(0.0); }
  pin.end_s = 1.4;
  const auto r = pl.plan(straight_lane(), {{0.9, 0.12}}, {0, 0, 0}, 1.0, 0.0, &pin);   // 고정 경로(l=0) 위를 막는 콘
  CHECK(!r.pinned);
  CHECK(y_near(r.path_local, 0.9) < -0.05);
}

TEST(free_mode_cannot_leave_lane_far) {   // 차선 밖 회피도 free_max_excess까지만
  PlannerParams p;
  p.free_max_excess = 0.05;
  // 차선 한가운데를 막는 콘 두 개: 차선 안에는 틈이 없음
  const auto ls = frenet_dp(p, 0.0, {-0.33, 0.0}, {{1.5, 0.08}, {1.5, -0.08}, {1.5, 0.21}, {1.5, -0.21}}, 3.0, 0.0, false, false, DesiredOffset{});
  if (ls) {
    for (std::size_t i = 0; i < ls->s.size(); ++i) CHECK(std::abs(ls->l[i]) + p.width / 2 <= p.lane_half + p.free_max_excess + 0.06);
  }
}

TEST(path_lock_refresh_and_release) {
  PathLock lock;
  std::vector<Vec2> plan;
  for (double s = 0.0; s <= 3.0; s += 0.1) plan.push_back({s, s < 1.0 ? -0.1 : 0.0});
  lock.set_last_plan(plan);
  CHECK(!lock.active());
  lock.refresh(0.9);
  CHECK(lock.active());
  CHECK_NEAR(lock.remaining(), 0.9, 1e-9);
  lock.refresh(0.92);   // 같은 콘(조금 다른 끝)은 다시 고정하지 않음
  CHECK_NEAR(lock.remaining(), 0.9, 1e-9);
  lock.advance(0.5);
  CHECK_NEAR(lock.remaining(), 0.4, 1e-9);
  CHECK_NEAR(lock.pin()->l.front(), -0.1, 1e-9);
  CHECK_NEAR(lock.pin()->end_s, 0.4, 1e-9);
  lock.advance(0.5);
  CHECK(!lock.active());
  CHECK(lock.pin() == nullptr);
}

TEST(cones_outside_the_road_do_not_trigger_avoidance) {   // 도로 밖(차선선에서 30 cm 바깥) 콘 → 중앙선 그대로
  AvoidancePlanner pl{PlannerParams{}, ControlParams{}};
  const auto r = pl.plan(straight_lane(), {{0.8, 0.65}, {1.2, -0.70}}, {0, 0, 0}, 1.0, 0.0);
  CHECK(r.mode == PlanMode::Center);
  CHECK(!r.obstacle_active);
  // 차선선 바로 옆(0.40 m) 콘도 차체와 18 cm 떨어져 권장 여유 밖이면 계획을 켜지 않음 (아래 테스트에서 띠 안·밖을 확인)
}

TEST(avoidance_turns_on_only_for_cones_in_the_driving_corridor) {   // 차가 지나갈 폭(차체 반폭 + 권장 여유 + 콘 반폭 + 여유) 밖 콘은 계획을 켜지 않는다
  PlannerParams p;   // 반폭 0.15 + 권장 0.06 + 콘 0.065 + 여유 0.05 = 0.325 m
  AvoidancePlanner pl{p, ControlParams{}};
  CHECK(pl.plan(straight_lane(), {{1.2, 0.40}}, {0, 0, 0}, 1.0, 0.0).mode == PlanMode::Center);   // 차선 안이지만 띠 밖
  CHECK(pl.plan(straight_lane(), {{1.2, 0.25}}, {0, 0, 0}, 1.0, 0.0).mode != PlanMode::Center);   // 띠 안
}

TEST(cones_beyond_reference_end_do_not_block_the_lane) {   // 짧게 잘린 중앙선(0.5 m) 끝 너머 콘은 회피 계획에서 빠진다
  LaneObservation lane;
  for (double x = -0.1; x <= 0.5 + 1e-9; x += 0.05) { lane.center.push_back({x, 0}); lane.path.push_back({x, 0}); }
  lane.valid = true;
  AvoidancePlanner pl{PlannerParams{}, ControlParams{}};
  // 끝 방향 직선 위 0.75 m: 예전에는 차선 한가운데 콘으로 계산돼 회피가 켜졌다
  CHECK(pl.plan(lane, {{0.75, 0.0}}, {0, 0, 0}, 1.0, 0.0).mode == PlanMode::Center);
  PlannerParams off;
  off.beyond_end_margin = 100;
  AvoidancePlanner old{off, ControlParams{}};
  CHECK(old.plan(lane, {{0.75, 0.0}}, {0, 0, 0}, 1.0, 0.0).mode != PlanMode::Center);
}

TEST(free_side_clearance_hugs_the_cone_on_the_avoiding_side) {   // ③ 방향 기준 여유: 피하는 쪽(바깥) 콘에 붙고 안쪽 장애물에서 멀어진다
  PlannerParams p;
  p.free_soft_clearance = 0.05;
  // 차선과 왼쪽 바깥을 막는 벽 + 오른쪽 바깥 콘: 오른쪽 틈(0.52 m)으로만 지나갈 수 있다
  std::vector<Vec2> cones{{1.5, -0.85}};
  for (double l = -0.20; l <= 1.01; l += 0.15) cones.push_back({1.5, l});
  auto lateral_at = [](const PlanResult & r, double x) {
    for (std::size_t i = 1; i < r.path_local.size(); ++i)
      if (r.path_local[i].x >= x) return r.path_local[i].y;
    return 0.0;
  };
  AvoidancePlanner off(p, ControlParams{});
  const auto a = off.plan(straight_lane(), cones, {0, 0, 0}, 1.0, 0.0);
  p.side_clearance = true;
  AvoidancePlanner on(p, ControlParams{});
  const auto b = on.plan(straight_lane(), cones, {0, 0, 0}, 1.0, 0.0);
  CHECK(a.mode == PlanMode::Free && b.mode == PlanMode::Free);
  CHECK(on.free_side() == -1);
  CHECK(b.side.side == -1 && b.side.source == 3 && !b.side.flipped);   // 판단 기록: 1차 경로가 오른쪽으로 벗어남
  CHECK(b.side.cone_class.size() == cones.size() && b.side.cone_class[0] == 1);   // 오른쪽 바깥 콘 = 붙을 기준
  CHECK(b.side.cone_class[1] == 2 && !b.side.first_path.empty());                // 차선을 막는 벽 = 멀리할 콘
  CHECK(a.side.side == 0 && a.side.cone_class.empty());                           // 끄면 기록 없음
  CHECK(lateral_at(b, 1.5) < lateral_at(a, 1.5) - 0.01);   // 바깥(오른쪽) 콘 쪽으로
  CHECK(lateral_at(b, 1.5) > -0.85 + 0.065 + 0.15);        // 그래도 바깥 콘과 겹치지 않음
  const auto c = on.plan(straight_lane(), {}, {0, 0, 0}, 1.0, 0.0);   // 콘이 없어 ③을 벗어나면 방향 기억을 푼다
  CHECK(c.mode == PlanMode::Center && on.free_side() == 0);
}

TEST(return_hold_keeps_the_side_and_widens_the_passed_cones) {   // 복귀 방향 유지: ③ 뒤 ①②에서도 반대쪽 콘을 넓게
  PlannerParams p;
  p.free_soft_clearance = 0.05;
  p.side_clearance = true;
  std::vector<Vec2> wall{{1.5, -0.85}};
  for (double l = -0.20; l <= 1.01; l += 0.15) wall.push_back({1.5, l});
  const std::vector<Vec2> passed{{1.0, 0.24}};   // 복귀 중 왼쪽(지나치는) 콘: ③에서도 보여 안쪽으로 분류된다
  wall.push_back(passed[0]);
  auto lateral_at = [](const PlanResult & r, double x) {
    for (std::size_t i = 1; i < r.path_local.size(); ++i)
      if (r.path_local[i].x >= x) return r.path_local[i].y;
    return 0.0;
  };
  AvoidancePlanner plain(p, ControlParams{});
  CHECK(plain.plan(straight_lane(), wall, {0, 0, 0}, 1.0, 0.0).mode == PlanMode::Free);
  const auto a = plain.plan(straight_lane(), passed, {0, 0, 0}, 1.0, 0.0);
  CHECK(a.mode == PlanMode::Lane && plain.free_side() == 0 && plain.return_hold() == 0 && a.side.source == 0);   // 끄면 그대로
  p.return_hold_distance = 0.5;
  p.return_soft_clearance = 0.12;
  AvoidancePlanner hold(p, ControlParams{});
  const auto f = hold.plan(straight_lane(), wall, {0, 0, 0}, 1.0, 0.0);
  CHECK(f.mode == PlanMode::Free && hold.free_side() == -1 && f.side.cone_class.back() == 2);
  CHECK(hold.passed_cones().size() >= 1);
  const auto b = hold.plan(straight_lane(), passed, {0, 0, 0}, 1.0, 0.0);
  CHECK(b.mode == PlanMode::Lane && hold.return_hold() == -1 && hold.free_side() == -1);
  CHECK(b.side.source == 4 && b.side.side == -1 && b.side.cone_class.size() == 1 && b.side.cone_class[0] == 2);
  CHECK(lateral_at(b, 1.0) < lateral_at(a, 1.0) - 0.01);   // 지나치는(왼쪽) 콘에서 더 멀리
  const auto c = hold.plan(straight_lane(), {}, {1.0, 0, 0}, 1.0, 0.0);   // 0.5 m 넘게 가고 옆에 콘이 없으면 푼다
  CHECK(c.mode == PlanMode::Center && hold.return_hold() == 0 && hold.free_side() == 0 && hold.passed_cones().empty());
}

TEST(follow_observed_row_instead_of_returning_to_center) {   // 관측 콘 줄 따라가기: 보인 바깥 콘 줄이 이어지면 중앙선 복귀 안 함
  LaneObservation lane;   // 차가 차선 중앙에서 오른쪽으로 0.40 나가 있다 (중앙선 = 차량 좌표 y +0.40)
  for (double x = 0.0; x <= 3.0 + 1e-9; x += 0.05) { lane.path.push_back({x, 0.40}); lane.center.push_back({x, 0.40}); }
  lane.valid = true;
  std::vector<Vec2> row;   // 오른쪽 바깥 콘 줄 (l = -0.75)
  for (double x = 0.3; x <= 3.0 + 1e-9; x += 0.3) row.push_back({x, -0.35});
  std::vector<Vec2> blocked = row;   // 차선 쪽을 막는 벽 (l ≥ -0.25): 처음엔 ③으로만 지나갈 수 있다
  for (double l = -0.25; l <= 1.01; l += 0.15) blocked.push_back({1.2, l + 0.40 - 0.0});
  auto lateral_at = [](const PlanResult & r, double x) {
    for (std::size_t i = 1; i < r.path_local.size(); ++i)
      if (r.path_local[i].x >= x) return r.path_local[i].y;
    return 0.0;
  };
  PlannerParams p;
  p.side_clearance = true;
  AvoidancePlanner plain(p, ControlParams{});
  p.follow_observed = true;
  p.follow_min_seen = 2;
  p.follow_frames = 3;
  AvoidancePlanner follow(p, ControlParams{});
  const std::vector<char> seen_blocked(blocked.size(), 1), seen_row(row.size(), 1), unseen_row(row.size(), 0);
  for (int k = 0; k < 3; ++k) {
    const auto a = plain.plan(lane, blocked, {0, 0, 0}, 1.0, 0.0, nullptr, nullptr, &seen_blocked);
    const auto b = follow.plan(lane, blocked, {0, 0, 0}, 1.0, 0.0, nullptr, nullptr, &seen_blocked);
    CHECK(a.mode == PlanMode::Free && b.mode == PlanMode::Free && b.follow_seen >= 2);
  }
  CHECK(follow.following() && !plain.following());
  const auto a = plain.plan(lane, row, {0, 0, 0}, 1.0, 0.0, nullptr, nullptr, &seen_row);   // 벽이 사라짐: 보통은 중앙선으로
  const auto b = follow.plan(lane, row, {0, 0, 0}, 1.0, 0.0, nullptr, nullptr, &seen_row);
  CHECK(a.mode != PlanMode::Free && lateral_at(a, 2.0) > 0.2);
  CHECK(b.mode == PlanMode::Free && b.following && lateral_at(b, 2.0) < lateral_at(a, 2.0) - 0.1);   // 중앙선으로 돌아가지 않고 콘 줄 쪽
  CHECK(lateral_at(b, 2.0) > -0.35 + 0.065 + 0.15);                               // 콘 줄과 겹치지 않음
  for (int k = 0; k < 3; ++k) follow.plan(lane, row, {0, 0, 0}, 1.0, 0.0, nullptr, nullptr, &unseen_row);   // 더 안 보이면 푼다
  CHECK(!follow.following());
}

TEST(follow_observed_only_when_departed) {   // 차선 이탈 때만 콘 줄 따라가기: 차선 안 콘(지그재그)이나 차가 차선 안이면 켜지지 않는다
  auto shifted = [](double y) {
    LaneObservation lane;
    for (double x = 0.0; x <= 3.0 + 1e-9; x += 0.05) { lane.path.push_back({x, y}); lane.center.push_back({x, y}); }
    lane.valid = true;
    return lane;
  };
  std::vector<Vec2> row;
  for (double x = 0.3; x <= 3.0 + 1e-9; x += 0.3) row.push_back({x, -0.35});
  std::vector<Vec2> blocked = row;
  for (double l = -0.25; l <= 1.01; l += 0.15) blocked.push_back({1.2, l + 0.40});
  const std::vector<char> seen(blocked.size(), 1);
  PlannerParams p;
  p.side_clearance = true;
  p.follow_observed = true;
  p.follow_min_seen = 2;
  p.follow_frames = 3;
  // 차선 밖(0.40 나감) + 바깥 줄이 차선 밖: 켜진다
  AvoidancePlanner out(p, ControlParams{});
  for (int k = 0; k < 3; ++k) out.plan(shifted(0.40), blocked, {0, 0, 0}, 1.0, 0.0, nullptr, nullptr, &seen);
  CHECK(out.following());
  // 차가 차선 안으로 돌아오면 바로 푼다
  out.plan(shifted(0.0), row, {0, 0, 0}, 1.0, 0.0, nullptr, nullptr, &seen);
  CHECK(!out.following());
  // 같은 장면이라도 이탈 조건을 크게 잡으면(차체 0.225 m 나감 < 0.3) 켜지지 않는다
  p.follow_min_excess = 0.3;
  AvoidancePlanner strict(p, ControlParams{});
  for (int k = 0; k < 5; ++k) strict.plan(shifted(0.40), blocked, {0, 0, 0}, 1.0, 0.0, nullptr, nullptr, &seen);
  CHECK(!strict.following());
}
