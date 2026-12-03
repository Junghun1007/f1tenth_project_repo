// Copied from src/cone_drive_test/src/core/avoidance_planner.cpp (1113ML) — auto_control로 옮김
#include "auto_control/drive/core/avoidance_planner.hpp"
#include "auto_control/drive/core/cone_memory.hpp"
#include "auto_control/drive/core/path_utils.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>

namespace auto_control::drive {

namespace {
// 차선 밖으로 나간 쪽(side, 차량 좌표 왼쪽 +)의 장애물 줄 (차량 좌표): 차 옆(앞차축 뒤 0.6 ~ 앞 0.6 m)에서 그쪽으로
// 0.05 ~ 0.75 m 떨어진 콘부터, 줄 방향으로 0.6 m 안·방향 변화 40° 안에서 가장 가까운 콘을 차례로 잇는다.
// 통로의 차선 쪽 줄(차보다 안쪽)과 줄을 가로지르는 콘은 들어오지 않는다(출구에서 다음 콘이 아직 안 보일 때 반대쪽 줄로
// 건너뛰지 않게). 차선과 크게 꺾여도 줄 모양 그대로 따라간다
std::vector<Vec2> departure_row(const std::vector<Vec2> & local, int side, double reach) {
  std::vector<Vec2> beside;
  for (const auto & c : local)
    if (c.x >= -0.6 && c.x <= 0.6 && side * c.y > 0.05 && side * c.y <= 0.75) beside.push_back(c);
  std::sort(beside.begin(), beside.end(), [](const Vec2 & a, const Vec2 & b) { return a.x < b.x; });
  std::vector<Vec2> row;
  for (const auto & c : beside) {   // 같은 자리(앞뒤 0.15 m 안)에 둘이면 차에 가까운 쪽
    if (!row.empty() && c.x - row.back().x < 0.15) {
      if (side * c.y < side * row.back().y) row.back() = c;
      continue;
    }
    row.push_back(c);
  }
  if (row.empty()) return row;
  Vec2 dir{1.0, 0.0};
  if (row.size() >= 2) {
    const double dx = row.back().x - row[row.size() - 2].x, dy = row.back().y - row[row.size() - 2].y, n = std::hypot(dx, dy);
    if (n > 1e-6) dir = {dx / n, dy / n};
  }
  const double cos_turn = std::cos(40.0 * M_PI / 180.0);
  while (row.size() < 64 && std::hypot(row.back().x, row.back().y) <= reach) {
    const Vec2 last = row.back();
    const Vec2 * next = nullptr;
    double best = 0.6;
    for (const auto & c : local) {
      const double dx = c.x - last.x, dy = c.y - last.y, d = std::hypot(dx, dy);
      if (d < 0.1 || d > best || dx * dir.x + dy * dir.y < d * cos_turn) continue;
      best = d;
      next = &c;
    }
    if (!next) break;
    dir = {(next->x - last.x) / best, (next->y - last.y) / best};
    row.push_back(*next);
  }
  return row;
}

// 줄에서 차 쪽(나간 쪽 반대)으로 off만큼 떨어진 선. 뒤로 back, 앞으로 줄 끝 방향 그대로 ahead만큼 늘린다
std::vector<Vec2> hug_line(const std::vector<Vec2> & row, int side, double off, double back, double ahead) {
  const std::size_t n = row.size();
  std::vector<Vec2> line;
  for (std::size_t i = 0; i < n; ++i) {
    const auto & a = row[i == 0 ? 0 : i - 1];
    const auto & b = row[std::min(i + 1, n - 1)];
    double tx = b.x - a.x, ty = b.y - a.y;
    const double len = std::hypot(tx, ty);
    if (len < 1e-6) { tx = 1; ty = 0; } else { tx /= len; ty /= len; }
    line.push_back({row[i].x + side * off * ty, row[i].y - side * off * tx});   // 왼쪽 법선 (−ty, tx)의 −side배
  }
  line = extend_backward(smooth_center(line), back);
  const auto & e = line.back();
  const auto & d = line[line.size() - 2];
  const double ex = e.x - d.x, ey = e.y - d.y, el = std::max(std::hypot(ex, ey), 1e-9);
  const Vec2 end = e;
  for (double k = 0.05; k <= ahead + 1e-9; k += 0.05) line.push_back({end.x + ex / el * k, end.y + ey / el * k});
  return line;
}
}  // namespace

const char * plan_mode_name(PlanMode m) {
  switch (m) {
    case PlanMode::Center: return "center";
    case PlanMode::Lane: return "lane";
    case PlanMode::LaneRelaxed: return "lane-tight";
    case PlanMode::Free: return "free";
    default: return "fallback";
  }
}

PlanResult AvoidancePlanner::plan(const LaneObservation & lane, const std::vector<Vec2> & cones_world, const Pose2 & pose,
                                  double speed, double steer, const LanePin * pin,
                                  const std::vector<Vec2> * blind_world) {
  const auto t0 = std::chrono::steady_clock::now();
  PlanResult out;
  const auto & ref = lane.center.size() >= 4 ? lane.center : lane.path;
  if (ref.size() < 4 || lane.path.size() < 2) {
    out.mode = PlanMode::Fallback;
    out.rollout_ok = false;
    return out;
  }
  auto center = extend_backward(smooth_center(ref), p_.backward_extension);
  auto f = frenet_frame(center);
  Vec2 origin = project_sl({0.0, 0.0}, f);   // 앞차축의 s를 0으로
  // 코너에서 중앙선이 BEV 옆 끝에 잘려 계획 거리보다 짧으면 끝 곡률 그대로 원호로 늘린다.
  // 직선으로 늘리면(끝 방향 연장) 계속 꺾이는 길의 바깥 콘이 차선 한가운데로 계산돼 차선 밖으로 밀려났다
  const double short_by = p_.s_max - (f.arc.back() - origin.x);
  if (p_.forward_extension > 0 && short_by > 0.02) {
    const double max_k = std::tan(p_.max_steer_rad) / p_.wheelbase;
    center = extend_forward_arc(center, std::min(p_.forward_extension, short_by), 0.25, max_k);
    f = frenet_frame(center);
    origin = project_sl({0.0, 0.0}, f);
  }
  for (auto & a : f.arc) a -= origin.x;
  const double l0 = origin.y;
  std::vector<Vec2> mem_local, cones_sl;
  for (std::size_t i = 0; i < cones_world.size(); ++i) {
    mem_local.push_back(to_local(cones_world[i], pose));   // 롤아웃 충돌 검사: 모든 콘
    const Vec2 sl = project_sl(mem_local.back(), f);
    if (sl.x > f.arc.back() + p_.beyond_end_margin) continue;   // 기준선 끝 너머: 차선 좌표를 믿을 수 없음
    cones_sl.push_back(sl);
  }
  const Vec2 rear_sl = project_sl({-p_.wheelbase, 0.0}, f);
  const double s_end = std::min(p_.s_max, f.arc.back());
  // line_detactor 경로(코너 바깥 이동)를 기준선 대비 목표 오프셋으로
  const auto drive = smooth_center(lane.path);
  std::vector<Vec2> dsl;
  for (const auto & q : drive) dsl.push_back(project_sl(q, f));
  std::vector<std::size_t> order(dsl.size());
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return dsl[a].x < dsl[b].x; });
  DesiredOffset l_des;
  for (auto i : order) { l_des.s.push_back(dsl[i].x); l_des.l.push_back(dsl[i].y); }

  // 차가 실제로 지나갈 폭에 걸리는 콘만 회피 계획을 켠다: 지금 옆 위치(l0)와 따라갈 경로(l_des) 사이 띠에서
  // 차체 반폭 + 권장 여유 + 콘 반폭 + activation_margin 안. 그 밖의 콘은 비용이 0이라 계획해도 중앙선과 같은 결과
  // (예전: 차선 중앙선 ±(차선 반폭 + 허용 이탈 + 권장 여유 + …) ≈ 0.62 m → 코너에서 차선 밖 콘에도 계획이 켜졌다)
  const double reach = p_.width / 2 + p_.soft_clearance + p_.cone_half + p_.activation_margin;
  bool near = p_.force_search;
  for (const auto & c : cones_sl) {
    if (c.x <= -0.6 || c.x >= s_end + 0.3) continue;
    const double ld = l_des.s.empty() ? 0.0 : interp(c.x, l_des.s, l_des.l);
    const double lo = std::min(l0, ld) - reach, hi = std::max(l0, ld) + reach;
    if (c.y < lo || c.y > hi) continue;
    near = true;
    if (c.x < 3.0) out.obstacle_active = true;
  }
  // 차선 이탈: 차체(앞·뒤 차축 중 더 나간 쪽)가 차선 밖이면 그쪽을 기억하고, 차선 안으로 kInside 넘게 들어오면 푼다
  constexpr double kInside = 0.02;
  const double outer = std::abs(l0) >= std::abs(rear_sl.y) ? l0 : rear_sl.y;
  const double car_excess = std::abs(outer) + p_.width / 2 - p_.lane_half;
  if (!p_.depart_hug) depart_side_ = 0;
  else if (car_excess > 0) depart_side_ = outer > 0 ? 1 : -1;
  else if (car_excess < -kInside) depart_side_ = 0;
  // 나간 쪽 장애물 줄에 붙어 가기: 줄에서 (콘 반폭 + 차체 반폭 + 여유)만큼 차 쪽 선을 기준선으로 한 Frenet에서 계획한다.
  // 차선 기준선에서는 통로가 차선과 50° 넘게 꺾이는 곳(유도 경로 출구)을 기울기 한계 때문에 표현할 수 없어 경로가 끊겼다
  FrenetFrame hug_f;
  double hug_l0 = 0, hug_s_end = 0;
  Vec2 hug_rear{0, 0};
  std::vector<Vec2> hug_cones;
  bool hug_on = false;
  if (depart_side_) {
    const auto row = departure_row(mem_local, depart_side_, p_.s_max + 0.5);
    if (row.size() >= 2) {
      const double off = p_.cone_half + p_.width / 2 + p_.depart_hug_clearance;
      hug_f = frenet_frame(hug_line(row, depart_side_, off, p_.backward_extension + 0.6, p_.s_max + 0.5));
      const Vec2 o = project_sl({0.0, 0.0}, hug_f);
      for (auto & a : hug_f.arc) a -= o.x;
      hug_l0 = o.y;
      hug_rear = project_sl({-p_.wheelbase, 0.0}, hug_f);
      for (const auto & q : mem_local) {
        const auto sl = project_sl(q, hug_f);
        if (sl.x <= hug_f.arc.back() + p_.beyond_end_margin) hug_cones.push_back(sl);
      }
      hug_s_end = std::min(p_.s_max, hug_f.arc.back());
      hug_on = hug_s_end > 0.45;
    }
  }
  if (hug_on) { near = true; out.obstacle_active = true; }
  PlannerParams hug_p = p_;   // 줄 기준선: 차선 벌점 없음, 기준선(줄 옆 선)을 매끄러움 비용보다 강하게 따른다
  hug_p.lane_half = 100.0;
  hug_p.free_max_excess = 100.0;
  hug_p.w_lane = hug_p.w_lane_linear_free = 0.0;
  hug_p.free_soft_clearance = std::min(p_.free_soft_clearance, p_.depart_hug_clearance);   // 줄에서 밀어내지 않게
  hug_p.w_offset_free = 10 * p_.w_offset_free;
  const bool pin_active = pin && pin->s.size() >= 2 && pin->end_s > 0;
  if (pin_active) { near = true; out.obstacle_active = true; }   // 화면 밖 콘 옆을 지나는 중: 중앙선 추종으로 바꾸지 않음

  bool have = false;
  if (!near) {
    for (const auto & q : drive) if (q.x >= -0.05) out.path_local.push_back(q);
    out.mode = PlanMode::Center;
    have = true;
  } else {
    // 차선 안(기본 여유) → 차선 안(여유 축소) → 차선 밖. 차선 밖은 차가 지나갈 틈이 아예 없을 때만
    // 이탈한 쪽 장애물 줄이 있으면 그 줄을 따라가는 ③을 먼저 (중앙선 복귀보다 회피가 우선). 실패하면 보통 순서로
    struct Tier { bool lane_hard, relaxed; PlanMode mode; bool hug; };
    std::vector<Tier> tiers{{true, false, PlanMode::Lane, false}, {true, true, PlanMode::LaneRelaxed, false},
                            {false, false, PlanMode::Free, false}};
    if (hug_on) tiers.insert(tiers.begin(), {false, false, PlanMode::Free, true});
    const double v_roll = std::max(speed, c_.obstacle_speed);   // 곧 도달할 장애물 구간 속도까지 가정
    std::vector<const LanePin *> pins{pin_active ? pin : nullptr};
    if (pin_active) pins.push_back(nullptr);   // 고정을 지킬 수 없으면(새로 보인 콘과 충돌) 고정 없이 다시
    std::vector<Vec2> all_sl = cones_sl, all_local = mem_local;
    if (blind_world)
      for (const auto & w : *blind_world) { all_local.push_back(to_local(w, pose)); all_sl.push_back(project_sl(all_local.back(), f)); }
    for (const LanePin * use_pin : pins) {
      const auto & csl = use_pin || !pin_active ? cones_sl : all_sl;
      const auto & cloc = use_pin || !pin_active ? mem_local : all_local;
      for (const auto & tier : tiers) {
        if (!tier.lane_hard && !p_.allow_free) continue;
        // 여유를 늘려 가며 탐색: 롤아웃이 충돌을 예상하면 여유를 늘려 한 번 더
        struct Found { std::vector<Vec2> path; bool ok; };
        const auto search = [&]() {
          std::optional<Found> best;
          for (double extra : {0.0, p_.rollout_retry_margin}) {
            const auto ls = tier.hug ? frenet_dp(hug_p, hug_l0, hug_rear, hug_cones, hug_s_end, extra, false, false, DesiredOffset{})
                                     : frenet_dp(p_, l0, rear_sl, csl, s_end, extra, tier.lane_hard, tier.relaxed, l_des, use_pin);
            if (!ls) break;
            Found cand{{}, false};
            cand.path.reserve(ls->s.size());
            for (std::size_t i = 0; i < ls->s.size(); ++i) cand.path.push_back(from_frenet(ls->s[i], ls->l[i], tier.hug ? hug_f : f));
            cand.ok = rollout_ok(p_, c_, cand.path, cloc, v_roll, steer).ok;
            const bool ok = cand.ok;
            if (!best || ok) best = std::move(cand);
            if (ok) break;
          }
          return best;
        };
        auto found = search();
        if (!found || (p_.require_rollout && !found->ok)) continue;
        out.path_local = std::move(found->path);
        out.rollout_ok = found->ok;
        out.mode = tier.mode;
        out.pinned = use_pin != nullptr;
        out.hugging = tier.hug;
        have = true;
        break;
      }
      if (have) break;
    }
  }
  if (!have) {
    out.mode = PlanMode::Fallback;
    out.rollout_ok = false;
    if (!last_path_world_.empty()) {   // 계획 실패: 이전 경로 유지
      for (const auto & w : last_path_world_) out.path_local.push_back(to_local(w, pose));
    } else {
      for (std::size_t i = 0; i < f.center.size(); ++i) if (f.arc[i] >= 0) out.path_local.push_back(f.center[i]);
    }
  } else {
    last_path_world_.clear();
    for (const auto & q : out.path_local) last_path_world_.push_back(to_world(q, pose));
  }
  out.departed = depart_side_;
  hugging_ = hug_on;   // 줄에 붙는 경로를 못 찾은 프레임도 줄이 이어지는 동안은 복귀 보류
  if (!out.rollout_ok) out.speed_cap = c_.rollout_fail_speed;
  out.compute_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return out;
}

}  // namespace auto_control::drive
