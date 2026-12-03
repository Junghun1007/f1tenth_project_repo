// Copied from src/cone_drive_test/src/core/avoidance_planner.cpp (1113ML) — auto_control로 옮김
#include "auto_control/drive/core/avoidance_planner.hpp"
#include "auto_control/drive/core/cone_memory.hpp"
#include "auto_control/drive/core/path_utils.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>

namespace auto_control::drive {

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
  if (have_pose_) hold_travel_ += std::hypot(pose.x - last_pose_.x, pose.y - last_pose_.y);
  last_pose_ = pose;
  have_pose_ = true;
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
  std::vector<std::size_t> cones_index;   // cones_sl[i]가 cones_world의 몇 번째인지 (판단 기록용)
  for (std::size_t i = 0; i < cones_world.size(); ++i) {
    mem_local.push_back(to_local(cones_world[i], pose));   // 롤아웃 충돌 검사: 모든 콘
    const Vec2 sl = project_sl(mem_local.back(), f);
    if (sl.x > f.arc.back() + p_.beyond_end_margin) continue;   // 기준선 끝 너머: 차선 좌표를 믿을 수 없음
    cones_sl.push_back(sl);
    cones_index.push_back(i);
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
  // 복귀 방향 유지: ③에서 지나친 콘(안쪽으로 분류된 콘)만 기억해 넓게 둔다. 그 콘이 차 옆(앞차축~차 뒤)에 있으면 유지를 풀지 않는다
  const bool hold_on = p_.side_clearance && p_.return_hold_distance > 0 && hold_side_ != 0 && !passed_world_.empty();
  std::vector<char> passed(cones_sl.size(), 0);
  bool alongside = false, keep_free = false;
  if (hold_on)
    for (std::size_t i = 0; i < cones_sl.size(); ++i) {
      const auto & w = cones_world[cones_index[i]];
      for (const auto & q : passed_world_)
        if (std::hypot(w.x - q.x, w.y - q.y) < 0.1) { passed[i] = 1; break; }
      const auto & c = cones_sl[i];
      if (!passed[i] || std::abs(c.y - l0) > 0.6) continue;
      if (c.x > -(p_.wheelbase + p_.rear_overhang) - 0.1 && c.x < 0.3) alongside = true;
      if (p_.return_keep_free > 0 && c.x > -(p_.wheelbase + p_.rear_overhang) - 0.1 && c.x < p_.return_keep_free) keep_free = true;
    }
  const bool pin_active = pin && pin->s.size() >= 2 && pin->end_s > 0;
  if (pin_active) { near = true; out.obstacle_active = true; }   // 화면 밖 콘 옆을 지나는 중: 중앙선 추종으로 바꾸지 않음

  bool have = false;
  if (!near) {
    for (const auto & q : drive) if (q.x >= -0.05) out.path_local.push_back(q);
    out.mode = PlanMode::Center;
    have = true;
  } else {
    // 차선 안(기본 여유) → 차선 안(여유 축소) → 차선 밖. 차선 밖은 차가 지나갈 틈이 아예 없을 때만
    struct Tier { bool lane_hard, relaxed; PlanMode mode; };
    const Tier tiers[] = {{true, false, PlanMode::Lane}, {true, true, PlanMode::LaneRelaxed}, {false, false, PlanMode::Free}};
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
        // 복귀 중 지나친 콘이 차 옆~앞 return_keep_free 안에 남아 있으면 ①②로 돌아가지 않고 ③(방향 유지)으로 마저 지나간다
        if (tier.lane_hard && keep_free && p_.allow_free) continue;
        // ③ 방향 기준 여유: 차선을 벗어나는 쪽(피하는 방향)의 콘은 붙고(outer), 경로와 차선 중앙 사이 콘은 넓게(inner)
        std::vector<double> side_soft;
        int side = 0;
        SideDecision decision;
        if (!tier.lane_hard && p_.side_clearance && !csl.empty()) {
          const auto first = frenet_dp(p_, l0, rear_sl, csl, s_end, 0.0, false, false, l_des, use_pin);
          if (first) {
            const double out_now = std::max(std::abs(l0), std::abs(rear_sl.y)) + p_.width / 2 - p_.lane_half;
            if (out_now > 0) {                                                                                // 이미 나가 있는 쪽
              side = (std::abs(l0) >= std::abs(rear_sl.y) ? l0 : rear_sl.y) >= 0 ? 1 : -1;
              decision.source = 1;
            } else if (free_side_ != 0) {                                                                     // 직전 방향 유지
              side = free_side_;
              decision.source = 2;
            } else {                                                                                          // 첫 경로가 가장 크게 벗어나는 쪽
              double far = 0;
              for (double l : first->l) if (std::abs(l) > std::abs(far)) far = l;
              side = far >= 0 ? 1 : -1;
              decision.source = 3;
            }
            decision.cone_class.assign(cones_world.size(), 0);
            for (std::size_t i = 0; i < csl.size(); ++i) {
              const double lp = interp(csl[i].x, first->s, first->l);
              const bool outer = (csl[i].y - lp) * side > 0;
              side_soft.push_back(outer ? p_.free_soft_clearance_outer : p_.free_soft_clearance_inner);
              if (i < cones_index.size()) decision.cone_class[cones_index[i]] = outer ? 1 : 2;   // 화면 밖(blind) 콘은 기록 안 함
            }
            for (std::size_t i = 0; i < first->s.size(); ++i) decision.first_path.push_back(from_frenet(first->s[i], first->l[i], f));
          }
        }
        // ①② 복귀 방향 유지: 반대쪽(지나치는) 콘만 권장 여유를 return_soft_clearance 이상으로
        if (tier.lane_hard && hold_on && free_side_ != 0 && !csl.empty()) {
          const double base_soft = tier.relaxed ? p_.relaxed_soft_clearance : p_.soft_clearance;
          decision.source = 4;
          decision.cone_class.assign(cones_world.size(), 0);
          for (std::size_t i = 0; i < csl.size(); ++i) {
            const bool opp = i < passed.size() && passed[i];   // 화면 밖(blind) 콘은 기본 여유
            side_soft.push_back(opp ? std::max(base_soft, p_.return_soft_clearance) : base_soft);
            if (opp && i < cones_index.size()) decision.cone_class[cones_index[i]] = 2;
          }
        }
        // 여유를 늘려 가며 탐색: 롤아웃이 충돌을 예상하면 여유를 늘려 한 번 더. far = 기준선에서 가장 크게 벗어난 l
        struct Found { std::vector<Vec2> path; bool ok; double far; };
        const auto search = [&](const std::vector<double> * soft) {
          std::optional<Found> best;
          for (double extra : {0.0, p_.rollout_retry_margin}) {
            const auto ls = frenet_dp(p_, l0, rear_sl, csl, s_end, extra, tier.lane_hard, tier.relaxed, l_des, use_pin, soft);
            if (!ls) break;
            Found cand{{}, false, 0.0};
            cand.path.reserve(ls->s.size());
            for (std::size_t i = 0; i < ls->s.size(); ++i) {
              cand.path.push_back(from_frenet(ls->s[i], ls->l[i], f));
              if (std::abs(ls->l[i]) > std::abs(cand.far)) cand.far = ls->l[i];
            }
            cand.ok = rollout_ok(p_, c_, cand.path, cloc, v_roll, steer).ok;
            const bool ok = cand.ok;
            if (!best || ok) best = std::move(cand);
            if (ok) break;
          }
          return best;
        };
        const bool ret_hold = decision.source == 4;
        auto found = search(side_soft.empty() || ret_hold ? nullptr : &side_soft);
        // 복귀 방향 유지는 단계 선택을 바꾸지 않는다: 이 단계가 원래 통과할 때만 넓힌 여유로 다시 찾고,
        // 그 경로도 통과하고 롤아웃이 나빠지지 않을 때만 쓴다 (넓힌 여유 때문에 ②가 ③보다 먼저 뽑혀 반대쪽 콘에 붙는 것을 막음)
        if (ret_hold) {
          bool used = false;
          if (found && (!p_.require_rollout || found->ok)) {
            auto wide = search(&side_soft);
            if (wide && (wide->ok || !found->ok)) { found = std::move(wide); used = true; }
          }
          if (!used) decision = SideDecision{};
        }
        // 방향 기준 여유 때문에 반대쪽(바깥 콘이 없는 쪽)으로 넘어가면 방향이 뒤집힌 것: 보통 ③ 경로를 쓴다
        if (!side_soft.empty() && side != 0 && found && found->far * side < 0) {
          found = search(nullptr);
          side = 0;
          decision.flipped = true;
        }
        if (!found || (p_.require_rollout && !found->ok)) continue;
        out.path_local = std::move(found->path);
        out.rollout_ok = found->ok;
        out.mode = tier.mode;
        out.pinned = use_pin != nullptr;
        if (!tier.lane_hard && side != 0) free_side_ = side;
        if (!tier.lane_hard && (side != 0 || decision.flipped)) {
          decision.side = side;
          out.side = std::move(decision);
        } else if (decision.source == 4) {
          decision.side = free_side_;
          out.side = std::move(decision);
        }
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
  // ③을 벗어나면 방향 기억을 푼다. 복귀 방향 유지가 켜져 있으면 일정 거리를 더 가고 반대쪽 콘이 차 옆을 지날 때까지 유지
  if (out.mode == PlanMode::Free) {
    if (free_side_ != 0) { hold_side_ = free_side_; hold_travel_ = 0; }
    if (!hold_active_ && out.side.side == 0) passed_world_.clear();
    if (out.side.side != 0 && out.side.cone_class.size() == cones_world.size())   // 이번에 지나치는(안쪽) 콘을 더한다
      for (std::size_t i = 0; i < cones_world.size(); ++i) {
        if (out.side.cone_class[i] != 2) continue;
        bool dup = false;
        for (auto & q : passed_world_)
          if (std::hypot(q.x - cones_world[i].x, q.y - cones_world[i].y) < 0.1) { q = cones_world[i]; dup = true; break; }
        if (!dup && passed_world_.size() < 64) passed_world_.push_back(cones_world[i]);
      }
    hold_active_ = false;
  } else if (hold_on && (hold_travel_ < p_.return_hold_distance || alongside)) {
    free_side_ = hold_side_;
    hold_active_ = true;
  } else {
    free_side_ = 0;
    hold_side_ = 0;
    hold_active_ = false;
    passed_world_.clear();
  }
  if (!out.rollout_ok) out.speed_cap = c_.rollout_fail_speed;
  out.compute_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return out;
}

}  // namespace auto_control::drive
