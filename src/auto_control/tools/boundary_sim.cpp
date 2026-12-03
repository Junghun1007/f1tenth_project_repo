// 유도 경로(콘 통로)를 따라 차선 밖으로 나갔다 돌아오는 폐루프 시뮬레이션 (도구, 테스트 아님).
//
//   boundary_sim <params.yaml이 있는 녹화 폴더> side offset ramp hold start curvature gap seed [--speed m/s] [--drop p] [--trace out.csv] [--no-guard] [--hide-inner r]
//
// 가상 도로(직선 → 곡률 curvature 원호)에 통로를 놓고, 매 프레임 카메라에 보이는 차선·콘만 만들어
// ControlLoop::on_lane과 같은 순서(경계 관측 → 복귀 계획 → 기본 계획 → 직전 경로 유지)로 계획하고
// 실제 조향 법칙(sim_stanley)으로 따라간다. 검출기 흉내:
//   - 차선이 둘 다 보이면 라벨이 맞고, 하나만 보이면 차 기준 위치로 라벨을 붙인다 (차선 밖에서는 반대 라벨이 된다)
//   - 콘은 화각·거리 안에서, 앞 콘에 가려지지 않은 것만, 위치 잡음과 가끔 놓침을 넣어 관측
// 출력 한 줄: 계획 차선이 실제 차선과 반대편/엉뚱한 곳인 프레임, 계획 차선 점프, 콘 충돌, 정지, 복귀 여부.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <optional>
#include <random>
#include <string>
#include <vector>
#include "auto_control/drive/copied/control_core.hpp"
#include "auto_control/drive/core/avoidance_planner.hpp"
#include "auto_control/drive/core/boundary_return.hpp"
#include "auto_control/drive/core/cone_memory.hpp"
#include "auto_control/drive/core/params.hpp"
#include "auto_control/drive/core/path_utils.hpp"
#include "auto_control/drive/core/settings.hpp"

using namespace auto_control::drive;

namespace {

Settings load_settings(const std::string & dir) {
  ParamRegistry reg;
  register_params(reg);
  std::ifstream y(dir + "/params.yaml");
  std::string line;
  std::map<std::string, double> values;
  while (std::getline(y, line)) {
    const auto colon = line.find(':');
    if (colon == std::string::npos) continue;
    std::string key = line.substr(0, colon);
    key.erase(0, key.find_first_not_of(' '));
    if (!reg.has(key)) continue;
    try { values[key] = std::stod(line.substr(colon + 1)); } catch (...) {}
  }
  for (const auto & [k, v] : values) reg.apply({{k, v}});
  return settings_from(reg);
}

double smoothstep(double x) {
  x = std::clamp(x, 0.0, 1.0);
  return x * x * (3 - 2 * x);
}

// 차(원점)가 중앙선의 왼쪽이면 +. 중앙선이 차 옆을 지나지 않으면 NaN
double offset_from(const std::vector<Vec2> & center) {
  if (center.size() < 3) return NAN;
  const auto f = frenet_frame(extend_backward(center, 1.0));
  const auto sl = project_sl({0, 0}, f);
  if (sl.x < f.arc.front() + 0.05 || sl.x > f.arc.back() + 0.3) return NAN;
  return sl.y;
}

constexpr double kCamX = -0.09;
constexpr double kConeR = 0.065;

}  // namespace

int main(int argc, char ** argv) {
  if (argc < 10) {
    std::fprintf(stderr, "usage: boundary_sim <dir> side offset ramp hold start curvature gap seed [--speed v] [--drop p] [--trace f] [--no-guard] [--hide-inner r]\n");
    return 2;
  }
  const Settings s = load_settings(argv[1]);
  const int side = std::atoi(argv[2]);
  const double offset = std::atof(argv[3]), ramp = std::atof(argv[4]), hold = std::atof(argv[5]);
  const double start = std::atof(argv[6]), curvature = std::atof(argv[7]), gap = std::atof(argv[8]);
  const int seed = std::atoi(argv[9]);
  double top_speed = 0.9;
  double drop = 0.04;   // 한 프레임에 차선 하나를 통째로 놓칠 확률
  std::FILE * trace = nullptr;
  std::string trace_name;
  double hide_inner = 0;   // --hide-inner r: 통로 안쪽(차선 쪽) 줄 콘을 r(m)보다 가까워질 때까지 못 봄 (늦게 보이는 콘)
  bool guard = true;   // --no-guard: 유도 경로 중 복귀 막기·지나친 콘 다시 넣기 없이 (비교용)
  for (int i = 10; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--no-guard")) guard = false;
    if (!std::strcmp(argv[i], "--hide-inner") && i + 1 < argc) hide_inner = std::atof(argv[++i]);
    if (!std::strcmp(argv[i], "--speed") && i + 1 < argc) top_speed = std::atof(argv[++i]);
    if (!std::strcmp(argv[i], "--drop") && i + 1 < argc) drop = std::atof(argv[++i]);
    if (!std::strcmp(argv[i], "--trace") && i + 1 < argc) {
      trace_name = argv[++i];
      trace = std::fopen(trace_name.c_str(), "w");
    }
  }
  std::mt19937 rng(seed);
  std::normal_distribution<double> gauss(0, 1);
  std::uniform_real_distribution<double> uni(0, 1);

  auto pp = s.planner;
  pp.wheelbase = 0.33;
  pp.max_steer_rad = 30.0 * M_PI / 180.0;
  pp.steer_rate_rad_s = s.steering_rate_rad_s;
  const double half = pp.lane_half;

  // 도로: 3 m 직선 뒤 곡률 curvature 원호. s = 0이 출발점
  std::vector<Vec2> road_pts;
  {
    double x = -1.0, y = 0, yaw = 0;
    for (double d = -1.0; d <= 16.0; d += 0.02) {
      road_pts.push_back({x, y});
      if (d > 3.0) yaw += curvature * 0.02;
      x += 0.02 * std::cos(yaw);
      y += 0.02 * std::sin(yaw);
    }
  }
  const auto road = frenet_frame(road_pts);
  const auto world = [&](double s, double l) { return from_frenet(s + 1.0, l, road); };   // 출발점 = 도로 시작 + 1 m

  // 통로: start부터 바깥으로 ramp, hold 유지, ramp로 복귀. 통로 중심 offset(차선 중앙 기준), 두 줄 간격 2·gap
  const double begin = 2.0 + start, finish = begin + 2 * ramp + hold;
  const auto detour = [&](double s) {
    if (s < begin || s > finish) return 0.0;
    if (s < begin + ramp) return side * offset * smoothstep((s - begin) / ramp);
    if (s < begin + ramp + hold) return side * offset;
    return side * offset * (1 - smoothstep((s - begin - ramp - hold) / ramp));
  };
  std::vector<Vec2> cones;
  std::vector<char> inner;   // 통로의 차선 쪽 줄
  for (double q = begin; q <= finish + 1e-6; q += 0.30) {
    const double d = detour(q);
    for (const double l : {d - gap, d + gap}) {
      cones.push_back(world(q + 0.02 * gauss(rng), l + 0.02 * gauss(rng)));
      inner.push_back(side * (l - d) < 0);
    }
  }
  // 차선 안을 막는 콘 (통로를 벗어난 지름길·반대쪽 우회를 막음)
  for (double q = begin + 0.6 * ramp; q <= begin + ramp + hold + 0.4 * ramp; q += 0.3) {
    for (const double l : {0.0, -side * 0.22, -side * 0.45}) cones.push_back(world(q, l));
  }

  if (trace) {   // 콘·차선 위치 (그림용)
    std::FILE * w = std::fopen((trace_name + ".world").c_str(), "w");
    for (const auto & c : cones) std::fprintf(w, "cone,%.3f,%.3f\n", c.x, c.y);
    for (double q = -0.5; q < 15.0; q += 0.1) {
      for (const double l : {half, -half}) { const auto p = world(q, l); std::fprintf(w, "%s,%.3f,%.3f\n", l > 0 ? "left" : "right", p.x, p.y); }
    }
    std::fclose(w);
  }
  BoundaryReturn boundary;
  AvoidancePlanner planner(pp, s.control);
  ConeMemory memory(s.memory);
  const double dt = 1.0 / 30.0;
  Pose2 pose{0, 0, 0};
  {
    const auto p = world(0, 0);
    const auto p2 = world(0.05, 0);
    pose = {p.x, p.y, std::atan2(p2.y - p.y, p2.x - p.x)};
  }
  double speed = 0.3, steer = 0;
  PlanResult plan;
  Pose2 plan_pose = pose;
  LaneObservation lane_;
  Pose2 lane_pose = pose;
  double hold_since = -1;
  double last_used = NAN;
  int wrong = 0, jumps = 0, wrong_engaged = 0, jumps_engaged = 0, frames = 0, stop_frames = 0, no_path = 0, max_stop = 0, stop_run = 0;
  std::vector<int> hit(cones.size(), 0);
  double max_out = 0;
  bool done = false;
  const double end_s = finish + 2.5;
  for (int k = 0; k < 30 * 40 && !done; ++k) {
    const double now = 10.0 + k * dt;
    // --- 관측: 차선 ---
    LaneObservation lane;
    lane.capture_time = now;
    std::array<std::vector<Vec2>, 2> lines;
    for (int j = 0; j < 2; ++j) {
      const double l = j == 0 ? half : -half;
      if (uni(rng) < drop) continue;   // 가끔 통째로 놓침
      for (double q = -1.0; q < 16.0; q += 0.045) {
        const auto local = to_local(world(q, l), pose);
        const double bearing = std::atan2(local.y, local.x - kCamX);
        // 녹화의 차선 점 범위: 앞 0.28~2.5 m, 옆 ±0.6 m 정도 (차선 밖에서는 가까운 쪽 선이 짧게 잘려 보인다)
        if (local.x < 0.28 || local.x > 2.3 || std::abs(local.y) > 0.6 || std::abs(bearing) > 48 * M_PI / 180) continue;
        lines[j].push_back({local.x, local.y + 0.006 * gauss(rng)});
      }
      if (lines[j].size() < 4) lines[j].clear();
      if (lines[j].size() > 40) {   // 검출기처럼 최대 40점, 고르게 솎음
        std::vector<Vec2> thin;
        for (int i = 0; i < 40; ++i) thin.push_back(lines[j][i * (lines[j].size() - 1) / 39]);
        lines[j] = thin;
      }
    }
    const auto shift = [&](const std::vector<Vec2> & line, double d) {   // 차선 법선 방향으로 d만큼 (왼쪽 +)
      std::vector<Vec2> out;
      for (std::size_t i = 0; i < line.size(); ++i) {
        const auto & a = line[std::max<std::size_t>(i, 1) - 1];
        const auto & b = line[std::min(i + 1, line.size() - 1)];
        const double n = std::hypot(b.x - a.x, b.y - a.y) + 1e-9;
        out.push_back({line[i].x - d * (b.y - a.y) / n, line[i].y + d * (b.x - a.x) / n});
      }
      return out;
    };
    if (!lines[0].empty() && !lines[1].empty()) {
      lane.left = lines[0];
      lane.right = lines[1];
      for (double q = -1.0; q < 16.0; q += 0.05) {   // 두 선 사이 중앙선 (보이는 범위)
        const auto local = to_local(world(q, 0.0), pose);
        if (local.x < 0.28 || local.x > 2.3 || std::abs(local.y) > 0.6) continue;
        lane.path.push_back({local.x, local.y + 0.004 * gauss(rng)});
      }
    } else {
      const auto & one = lines[0].empty() ? lines[1] : lines[0];
      if (!one.empty()) {
        double mean = 0;
        for (const auto & q : one) mean += q.y;
        const bool left = mean / one.size() > 0;   // 검출기: 하나만 보이면 차 기준 위치로 라벨
        (left ? lane.left : lane.right) = one;
        lane.path = shift(one, left ? -half : half);
      }
    }
    lane.valid = lane.path.size() >= 2;
    // --- 관측: 콘 ---
    std::vector<ConeObservation> seen;
    {
      std::vector<std::pair<double, std::size_t>> order;
      for (std::size_t i = 0; i < cones.size(); ++i) {
        const auto q = to_local(cones[i], pose);
        order.push_back({std::hypot(q.x - kCamX, q.y), i});
      }
      std::sort(order.begin(), order.end());
      std::vector<std::pair<double, double>> shadows;   // (방위, 반각)
      for (const auto & [range, i] : order) {
        const auto q = to_local(cones[i], pose);
        const double bearing = std::atan2(q.y, q.x - kCamX);
        if (range < 0.25 || range > 2.8 || std::abs(bearing) > 38 * M_PI / 180) continue;
        bool hidden = false;
        for (const auto & [b, w] : shadows) hidden |= std::abs(bearing - b) < w;
        shadows.push_back({bearing, std::atan(kConeR / range) * 1.6});
        if (hidden || uni(rng) < 0.10) continue;
        if (hide_inner > 0 && i < inner.size() && inner[i] && range > hide_inner) continue;
        ConeObservation o;
        const double r = range + (0.01 + 0.02 * range) * gauss(rng);
        const double b = bearing + 0.01 * gauss(rng);
        o.center = {kCamX + r * std::cos(b), r * std::sin(b)};
        o.front = {kCamX + (r - kConeR) * std::cos(b), (r - kConeR) * std::sin(b)};
        o.range = r;
        o.bearing = b;
        o.score = 0.9f;
        seen.push_back(o);
      }
    }
    memory.update(pose, now, seen, [](const std::vector<Vec2> & centers, const Pose2 & p) {
      std::vector<int> idx;
      for (std::size_t i = 0; i < centers.size(); ++i) {
        const auto q = to_local(centers[i], p);
        const double range = std::hypot(q.x - kCamX, q.y), bearing = std::atan2(q.y, q.x - kCamX);
        if (range > 0.3 && range < 2.5 && std::abs(bearing) < 34 * M_PI / 180) idx.push_back(int(i));
      }
      return idx;
    });
    auto confirmed = memory.confirmed_world();
    if (guard) {   // ControlLoop: 플래너가 들고 있는 지나친 콘을 다시 넣는다
      const std::size_t n = confirmed.size();
      for (const auto & q : planner.passed_cones()) {
        bool known = false;
        for (std::size_t i = 0; i < n && !known; ++i) known = std::hypot(confirmed[i].x - q.x, confirmed[i].y - q.y) < 0.1;
        if (!known) confirmed.push_back(q);
      }
    }

    // --- 계획: ControlLoop::on_lane과 같은 순서 ---
    if (lane.valid) {
      lane_ = lane;
      lane_pose = pose;
    }
    std::vector<Vec2> approach;
    for (const auto & q : plan.path_local) approach.push_back(to_local(to_world(q, plan_pose), pose));
    const bool avoiding = plan.obstacle_active || plan.mode == PlanMode::Free;
    const auto guided_now = [&] {
      return guard && (planner.following() || planner.return_hold() != 0);
    };
    boundary.set_guided(guided_now());
    auto br = boundary.observe(lane, pose, approach, avoiding, pp);
    const double decel = s.lon.mode == 2 ? s.lon.duty_only.planning_deceleration_mps2 : s.planning_decel;
    auto corrected = boundary.plan(br, confirmed, pose, speed, steer, pp, s.control, decel);
    const bool use_corrected = br.corrected && br.corrected->valid;
    const PlanResult previous = plan;
    const Pose2 previous_pose = plan_pose;
    std::vector<Vec2> used_center;
    if (lane_.valid || use_corrected) {
      plan = planner.plan(use_corrected ? *br.corrected : lane_, confirmed,
                          use_corrected ? pose : lane_pose, speed, steer);
      plan_pose = use_corrected ? pose : lane_pose;
      const auto & u = use_corrected ? *br.corrected : lane_;
      for (const auto & q : (u.center.size() >= 4 ? u.center : u.path)) used_center.push_back(to_local(to_world(q, plan_pose), pose));
    }
    if (corrected && guided_now()) { corrected.reset(); br.decision = "guided"; }   // ControlLoop: 유도 경로가 끝나기 전에는 복귀 경로를 쓰지 않음
    if (corrected) {
      plan = std::move(*corrected);
      plan_pose = pose;
    }
    const auto followable = [&](const PlanResult & r, const Pose2 & from) {
      std::vector<Point> q;
      for (const auto & v : r.path_local) { const auto p = to_local(to_world(v, from), pose); q.push_back({p.x, p.y}); }
      return q.size() >= 4 && build_ordered_path(q, 4, 0.3, -0.5, 3.5, 0.25, 0.12).has_value();
    };
    if (followable(plan, plan_pose)) hold_since = -1;
    else if (!previous.path_local.empty() && followable(previous, previous_pose) && (hold_since < 0 || now - hold_since <= 0.5)) {
      if (hold_since < 0) hold_since = now;
      plan = previous;
      plan_pose = previous_pose;
    }

    // --- 판정: 계획 차선이 실제 차선과 맞는지 ---
    const auto here = project_sl({pose.x, pose.y}, road);
    const double l_true = here.y;
    const double s_here = here.x - 1.0;
    const double l_used = offset_from(used_center);
    ++frames;
    if (std::isfinite(l_used)) {
      // 경계 복귀가 관여한 프레임(판정 inactive 아님)만 따로 센다. inactive는 검출기 라벨 그대로 (실차는 검출기 쪽 추적이 따로 있다)
      const bool engaged_now = std::strcmp(br.decision, "inactive") != 0;
      if (std::abs(l_used - l_true) > 0.30) { ++wrong; wrong_engaged += engaged_now; }
      if (std::isfinite(last_used) && std::abs(l_used - last_used) > 0.25) { ++jumps; jumps_engaged += engaged_now; }
      last_used = l_used;
    }
    max_out = std::max(max_out, std::abs(l_true));

    // --- 제어: 경로 추종, 속도 ---
    std::vector<Point> control;
    std::vector<Vec2> local;
    for (const auto & v : plan.path_local) {
      const auto p = to_local(to_world(v, plan_pose), pose);
      control.push_back({p.x, p.y});
    }
    const auto ordered = control.size() >= 2 ? build_ordered_path(control, 4, 0.3, -0.5, 3.5, 0.25, 0.12) : std::nullopt;
    double target = std::min(top_speed, plan.speed_cap);
    if (ordered) {
      for (const auto & p : ordered->points) local.push_back({p.x, p.y});
      const SimPath path(local, s.control.geometry_window);
      const double want = sim_stanley(path, speed, s.control, pp.max_steer_rad);
      const double rate = pp.steer_rate_rad_s * dt;
      steer += std::clamp(want - steer, -rate, rate);
    } else {
      target = 0;
      ++no_path;
    }
    speed += std::clamp(target - speed, -2.5 * dt, 1.0 * dt);
    speed = std::max(0.0, speed);
    if (speed < 0.05) { ++stop_frames; max_stop = std::max(max_stop, ++stop_run); } else stop_run = 0;
    const Pose2 frame_pose = pose;
    // 앞차축 자전거 모델
    pose.yaw += speed * std::sin(steer) / pp.wheelbase * dt;
    pose.x += speed * std::cos(pose.yaw + steer) * dt;
    pose.y += speed * std::sin(pose.yaw + steer) * dt;
    // 충돌: 차체 직사각형(앞차축 기준 −0.45~+0.05, 폭 0.30) + 콘 반경
    for (std::size_t i = 0; i < cones.size(); ++i) {
      const auto q = to_local(cones[i], pose);
      if (q.x > -0.45 - kConeR && q.x < 0.05 + kConeR && std::abs(q.y) < 0.15 + kConeR) hit[i] = 1;
    }
    if (trace) {
      std::fprintf(trace, "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%s,%d,%s,%.3f,%.3f,%d,%d,", now, frame_pose.x, frame_pose.y, frame_pose.yaw, s_here, l_true,
                   br.decision, br.side, plan_mode_name(plan.mode), l_used, speed, int(confirmed.size()), int(confirmed.size()));
      for (const auto & q : local) std::fprintf(trace, "%.3f %.3f;", q.x, q.y);
      std::fprintf(trace, ",");
      for (const auto & q : confirmed) { const auto g = to_local(q, frame_pose); std::fprintf(trace, "%.3f %.3f;", g.x, g.y); }
      std::fprintf(trace, ",");
      for (const auto & q : used_center) std::fprintf(trace, "%.3f %.3f;", q.x, q.y);
      std::fprintf(trace, ",%d,%d,%d,%d,%d\n", int(lane.left.size()), int(lane.right.size()), int(lines[0].size()), int(lines[1].size()),
                   int(use_corrected));
    }
    if (s_here > end_s) done = true;
    if (max_stop > 90) break;   // 3 s 넘게 멈춤
  }
  const auto here = project_sl({pose.x, pose.y}, road);
  const bool back = std::abs(here.y) < half - pp.width / 2 + 0.05;
  int hits = 0;
  for (int h : hit) hits += h;
  std::printf("v=%.1f drop=%.2f side=%+d offset=%.2f ramp=%.2f hold=%.2f start=%.2f k=%+.2f gap=%.2f seed=%d | done=%d back=%d hits=%d wrong=%d jumps=%d wrongE=%d jumpsE=%d nopath=%d maxstop=%.1fs max_out=%.2f frames=%d\n",
              top_speed, drop, side, offset, ramp, hold, start, curvature, gap, seed, done, back, hits, wrong, jumps, wrong_engaged, jumps_engaged, no_path, max_stop * dt, max_out, frames);
  if (std::getenv("SIM_HIT_DETAIL")) {   // 부딪힌 콘: 통로 구간(진입 in / 유지 hold / 복귀 out / 차선 안 막는 콘 block)과 줄(안쪽 i, 바깥 o)
    for (std::size_t i = 0; i < cones.size(); ++i) {
      if (!hit[i]) continue;
      const double q = project_sl(cones[i], road).x - 1.0;
      const char * part = i >= inner.size() ? "block" : q < begin + ramp ? "in" : q < begin + ramp + hold ? "hold" : "out";
      std::fprintf(stderr, "hit %s%s s=%.2f\n", part, i < inner.size() ? (inner[i] ? ":i" : ":o") : "", q);
    }
  }
  if (trace) std::fclose(trace);
  return 0;
}
