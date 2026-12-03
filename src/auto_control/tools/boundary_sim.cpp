// 유도 경로(콘 통로)를 따라 차선 밖으로 나갔다 돌아오는 폐루프 시뮬레이션 (도구, 테스트 아님).
//
//   가상 통로: boundary_sim <params.yaml이 있는 녹화 폴더> side offset ramp hold start curvature gap seed [옵션]
//   주행 녹화: boundary_sim --log <녹화 폴더> t_from t_to seed [옵션]
//   옵션: [--speed m/s] [--drop p] [--trace out.csv] [--no-guard] [--hide-inner r] [--set key=value ...]
//         주행 녹화만: [--end x,y] [--drop-recorded-overlap]
//
// 가상 통로: 가상 도로(직선 → 곡률 curvature 원호)에 통로를 놓는다.
// 주행 녹화: 녹화의 한 구간(t_from ~ t_to, 첫 프레임 기준 초)에서 차선과 콘을 월드 좌표로 다시 만든다.
//   - 차선: 차가 차선 안에서 두 선을 다 보고 경계 복귀가 손대지 않은 프레임의 선·중앙선 점(앞 0.3 ~ 1.6 m)을 녹화 자세로
//     월드에 놓고, 주행 궤적을 따라 0.1 m마다 중앙값·±0.5 m 평균으로 중앙선과 좌우 선의 옆 위치를 구한다.
//     안 보인 곳(유도 경로 옆)은 이어 붙이고, 끝까지 없으면 ±차선 반폭
//   - 콘: cone_obs.csv의 월드 위치를 0.15 m 안에서 묶어 4번 이상 관측된 것
//   - 출발: t_from의 녹화 자세·속도에서, 끝: t_to에 녹화 차가 있던 곳(또는 --end 점)을 지나면
//   - --drop-recorded-overlap: 녹화 차가 t_from ~ t_to에 차체로 덮고 지나간 콘은 위치가 틀렸다고 보고 뺀다
// 이후는 둘 다 같다: 매 프레임 카메라에 보이는 차선·콘만 만들어 ControlLoop::on_lane과 같은 순서(경계 관측 → 복귀 계획
// → 기본 계획 → 직전 경로 유지)로 계획하고 실제 조향 법칙(sim_stanley)으로 따라간다. 검출기 흉내:
//   - 차선이 둘 다 보이면 라벨이 맞고, 하나만 보이면 차 기준 위치로 라벨을 붙인다 (차선 밖에서는 반대 라벨이 된다)
//   - 콘은 화각·거리 안에서, 앞 콘에 가려지지 않은 것만, 위치 잡음과 가끔 놓침을 넣어 관측
// 출력 한 줄: 계획 차선이 실제 차선과 반대편/엉뚱한 곳인 프레임, 계획 차선 점프, 콘 충돌, 정지, 복귀 여부.
// SIM_HIT_DETAIL=1이면 부딪힌 콘을 stderr로 낸다.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <optional>
#include <random>
#include <sstream>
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

Settings load_settings(const std::string & dir, const std::map<std::string, double> & extra) {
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
  for (const auto & [k, v] : extra) {
    if (!reg.has(k)) std::fprintf(stderr, "unknown parameter %s\n", k.c_str());
    values[k] = v;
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

// 시뮬레이션 세계: 월드 좌표 차선(좌·우·중앙, 도로 방향 순서)과 콘, 출발 상태
struct Scene {
  std::vector<Vec2> left, right, center;
  FrenetFrame road;                 // center의 Frenet (판정: 실제 차선 대비 옆 위치)
  std::vector<Vec2> cones;
  std::vector<std::string> label;   // 부딪힌 콘 표시용
  std::vector<char> inner;          // --hide-inner: 늦게 보이는 콘
  Pose2 start;
  double speed0{0.3}, steer0{0}, top_speed{0.9};
  double end_s{0};                  // 도로 s가 이 값을 넘으면 끝
  std::string name;
};

// ---- 가상 통로 ----
Scene synthetic_scene(int side, double offset, double ramp, double hold, double start, double curvature, double gap,
                      double half, std::mt19937 & rng) {
  std::normal_distribution<double> gauss(0, 1);
  Scene sc;
  // 도로: 3 m 직선 뒤 곡률 curvature 원호. s = 0이 출발점 (도로 시작 + 1 m)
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
  const auto world = [&](double s, double l) { return from_frenet(s + 1.0, l, road); };
  sc.road = road;
  for (double q = -1.0; q < 16.0; q += 0.045) { sc.left.push_back(world(q, half)); sc.right.push_back(world(q, -half)); }
  for (double q = -1.0; q < 16.0; q += 0.05) sc.center.push_back(world(q, 0.0));
  // 통로: start부터 바깥으로 ramp, hold 유지, ramp로 복귀. 통로 중심 offset(차선 중앙 기준), 두 줄 간격 2·gap
  const double begin = 2.0 + start, finish = begin + 2 * ramp + hold;
  const auto detour = [&](double s) {
    if (s < begin || s > finish) return 0.0;
    if (s < begin + ramp) return side * offset * smoothstep((s - begin) / ramp);
    if (s < begin + ramp + hold) return side * offset;
    return side * offset * (1 - smoothstep((s - begin - ramp - hold) / ramp));
  };
  for (double q = begin; q <= finish + 1e-6; q += 0.30) {
    const double d = detour(q);
    for (const double l : {d - gap, d + gap}) {
      const bool in = side * (l - d) < 0;
      sc.cones.push_back(world(q + 0.02 * gauss(rng), l + 0.02 * gauss(rng)));
      sc.inner.push_back(in);
      const char * part = q < begin + ramp ? "in" : q < begin + ramp + hold ? "hold" : "out";
      sc.label.push_back(std::string(part) + (in ? ":i" : ":o"));
    }
  }
  // 차선 안을 막는 콘 (통로를 벗어난 지름길·반대쪽 우회를 막음)
  for (double q = begin + 0.6 * ramp; q <= begin + ramp + hold + 0.4 * ramp; q += 0.3) {
    for (const double l : {0.0, -side * 0.22, -side * 0.45}) {
      sc.cones.push_back(world(q, l));
      sc.inner.push_back(0);
      sc.label.push_back("block");
    }
  }
  const auto p = world(0, 0), p2 = world(0.05, 0);
  sc.start = {p.x, p.y, std::atan2(p2.y - p.y, p2.x - p.x)};
  sc.end_s = 1.0 + finish + 2.5;
  char name[160];
  std::snprintf(name, sizeof name, "side=%+d offset=%.2f ramp=%.2f hold=%.2f start=%.2f k=%+.2f gap=%.2f", side, offset, ramp,
                hold, start, curvature, gap);
  sc.name = name;
  return sc;
}

// ---- 주행 녹화 ----
struct Csv {
  std::vector<std::string> head;
  std::vector<std::vector<std::string>> rows;
  int col(const std::string & k) const {
    for (std::size_t i = 0; i < head.size(); ++i) if (head[i] == k) return int(i);
    return -1;
  }
};
Csv read_csv(const std::string & path) {
  Csv c;
  std::ifstream in(path);
  std::string line;
  const auto split = [](const std::string & s) {
    std::vector<std::string> out;
    std::string cur;
    std::stringstream ss(s);
    while (std::getline(ss, cur, ',')) out.push_back(cur);
    if (!s.empty() && s.back() == ',') out.push_back("");
    return out;
  };
  if (std::getline(in, line)) c.head = split(line);
  while (std::getline(in, line)) c.rows.push_back(split(line));
  return c;
}
double num(const std::vector<std::string> & r, int i, double d = NAN) {
  if (i < 0 || i >= int(r.size()) || r[i].empty()) return d;
  try { return std::stod(r[i]); } catch (...) { return d; }
}
std::vector<Vec2> pts(const std::vector<std::string> & r, int i) {
  std::vector<Vec2> out;
  if (i < 0 || i >= int(r.size())) return out;
  std::stringstream ss(r[i]);
  std::string item;
  while (std::getline(ss, item, ';')) {
    double x, y;
    if (std::sscanf(item.c_str(), "%lf %lf", &x, &y) == 2) out.push_back({x, y});
  }
  return out;
}

// 점들을 기준 Frenet의 s로 bin 크기마다 묶어 중앙값 (s 순서), 앞뒤 smooth개 bin 이동 평균
std::vector<Vec2> binned(const std::vector<Vec2> & sl, double bin, int smooth) {
  std::map<long, std::vector<double>> b;
  for (const auto & q : sl) b[long(std::floor(q.x / bin))].push_back(q.y);
  std::vector<Vec2> raw;
  for (auto & [k, v] : b) {
    if (v.size() < 3) continue;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    raw.push_back({(k + 0.5) * bin, v[v.size() / 2]});
  }
  std::vector<Vec2> out;
  for (std::size_t i = 0; i < raw.size(); ++i) {
    double sum = 0;
    int n = 0;
    for (std::size_t j = 0; j < raw.size(); ++j) {
      if (std::abs(raw[j].x - raw[i].x) <= smooth * bin + 1e-9) { sum += raw[j].y; ++n; }
    }
    out.push_back({raw[i].x, sum / n});
  }
  return out;
}

std::optional<Scene> log_scene(const std::string & dir, double t_from, double t_to, double half, double wheelbase,
                               const std::optional<Vec2> & end_at, bool drop_overlap) {
  const Csv f = read_csv(dir + "/frames.csv");
  const int ct = f.col("t"), cx = f.col("pose_x"), cy = f.col("pose_y"), cyaw = f.col("pose_yaw"), cv = f.col("speed"),
            cyr = f.col("yaw_rate"), cl = f.col("left"), cr = f.col("right"), cc = f.col("center"), cp = f.col("path"),
            cmode = f.col("plan_mode"), cdec = f.col("boundary_return_decision");
  if (f.rows.empty() || ct < 0 || cx < 0 || cl < 0) return std::nullopt;
  const double t0 = num(f.rows[0], ct);
  std::vector<std::pair<double, Pose2>> traj;
  std::vector<const std::vector<std::string> *> win;
  for (const auto & r : f.rows) {
    const double t = num(r, ct) - t0;
    if (t < t_from - 0.5 || t > t_to + 4) continue;
    win.push_back(&r);
    traj.push_back({t, {num(r, cx), num(r, cy), num(r, cyaw)}});
  }
  if (traj.size() < 10) return std::nullopt;
  // 주행 궤적(대략 도로 방향)을 기준으로 차선 점을 묶는다
  std::vector<Vec2> tp;
  for (const auto & [t, p] : traj) if (tp.empty() || std::hypot(p.x - tp.back().x, p.y - tp.back().y) > 0.05) tp.push_back({p.x, p.y});
  const auto tf = frenet_frame(smooth_center(tp));
  std::vector<Vec2> center_sl, left_w, right_w;
  for (const auto * r : win) {
    const auto left = pts(*r, cl), right = pts(*r, cr);
    auto center = pts(*r, cc);
    if (center.size() < 4) center = pts(*r, cp);
    if (left.size() < 4 || right.size() < 4 || center.size() < 4) continue;
    const double off = offset_from(center);
    // 차선 안에서 두 선을 다 보고, 경계 복귀가 손대지 않은(검출기 라벨이 맞은) 보통 주행 프레임만
    if (!std::isfinite(off) || std::abs(off) > 0.08) continue;
    const std::string mode = cmode >= 0 && cmode < int(r->size()) ? (*r)[cmode] : "";
    const std::string dec = cdec >= 0 && cdec < int(r->size()) ? (*r)[cdec] : "inactive";
    if (dec != "inactive" || (mode != "center" && mode != "lane" && mode != "lane-tight")) continue;
    const Pose2 pose{num(*r, cx), num(*r, cy), num(*r, cyaw)};
    const auto add = [&](const std::vector<Vec2> & src, std::vector<Vec2> & dst, bool to_sl) {
      for (const auto & q : src) {
        if (q.x < 0.3 || q.x > 1.6) continue;
        const auto w = to_world(q, pose);
        dst.push_back(to_sl ? project_sl(w, tf) : w);
      }
    };
    add(center, center_sl, true);
    add(left, left_w, false);
    add(right, right_w, false);
  }
  const auto cb = binned(center_sl, 0.10, 5);
  if (cb.size() < 5) return std::nullopt;
  std::vector<Vec2> cpts;
  for (const auto & q : cb) cpts.push_back(from_frenet(q.x, q.y, tf));
  // 묶은 중앙선을 뒤로 1.5 m, 앞으로 3 m 늘려(끝 방향) 도로로 (녹화 차가 멈춘 구간은 그 앞 차선을 못 봤다)
  auto center_line = smooth_center(cpts);
  center_line = extend_backward(center_line, 1.5);
  {
    const auto g = frenet_frame(center_line);
    const auto & a = g.center.back();
    const auto & d = g.tang.back();
    for (double e = 0.05; e <= 3.0; e += 0.05) center_line.push_back({a.x + d.x * e, a.y + d.y * e});
  }
  Scene sc;
  sc.road = frenet_frame(center_line);
  std::vector<Vec2> lsl, rsl;
  for (const auto & w : left_w) { const auto q = project_sl(w, sc.road); if (q.y > 0.1 && q.y < 0.6) lsl.push_back(q); }
  for (const auto & w : right_w) { const auto q = project_sl(w, sc.road); if (q.y < -0.1 && q.y > -0.6) rsl.push_back(q); }
  const auto lb = binned(lsl, 0.10, 5), rb = binned(rsl, 0.10, 5);
  const auto lat = [&](const std::vector<Vec2> & b, double s, double def) {
    if (b.empty()) return def;
    std::vector<double> bs, bl;
    for (const auto & q : b) { bs.push_back(q.x); bl.push_back(q.y); }
    return interp(s, bs, bl);
  };
  for (double s = 0; s < sc.road.arc.back(); s += 0.045) {
    sc.left.push_back(from_frenet(s, lat(lb, s, half), sc.road));
    sc.right.push_back(from_frenet(s, lat(rb, s, -half), sc.road));
  }
  for (double s = 0; s < sc.road.arc.back(); s += 0.05) sc.center.push_back(from_frenet(s, 0.0, sc.road));
  // 콘: 중간 거리(0.45 ~ 1.5 m)에서 본 관측을 0.15 m 안에서 묶어 두 번 이상 본 것이 실제 콘이다.
  // 먼 관측(오도메트리·거리 오차로 실제 콘에서 0.2 ~ 0.3 m 벗어남)과 아주 가까운 관측(화면 끝에 잘려 차 쪽으로 당겨짐)은
  // 0.35 m 안의 실제 콘에 수만 더한다. 그렇지 않은 것은 따로 묶어, 6번 이상 보였고 실제 콘에서 0.4 m 넘게 떨어진
  // 것만 콘으로 둔다 (녹화 차가 가까이 가 보지 못한 콘). 이렇게 하지 않으면 없는 콘이 통로를 좁혔고, 녹화 차가 콘 위를
  // 지난 것처럼 보였다
  const Csv o = read_csv(dir + "/cone_obs.csv");
  const int ot = o.col("t_rgb"), ox = o.col("world_x"), oy = o.col("world_y"), ocls = o.col("class"), orange = o.col("range");
  struct Cluster {
    Vec2 sum;
    int n;
    Vec2 at() const { return {sum.x / n, sum.y / n}; }
  };
  const auto join = [](std::vector<Cluster> & list, const Vec2 & w, double radius, bool add) {
    Cluster * best = nullptr;
    for (auto & c : list) {
      const auto a = c.at();
      const double d = std::hypot(a.x - w.x, a.y - w.y);
      if (d < radius) { radius = d; best = &c; }
    }
    if (!best) {
      if (!add) return false;
      list.push_back({w, 1});
    } else {
      best->sum.x += w.x;
      best->sum.y += w.y;
      ++best->n;
    }
    return true;
  };
  std::vector<Cluster> real, other;
  std::vector<Vec2> rest;
  for (const auto & r : o.rows) {
    const double t = num(r, ot) - t0;
    if (t < t_from - 1 || t > t_to + 4 || num(r, ocls, 0) != 0) continue;
    const Vec2 w{num(r, ox), num(r, oy)};
    if (!std::isfinite(w.x) || !std::isfinite(w.y)) continue;
    const double range = num(r, orange, 9);
    if (range >= 0.45 && range < 1.5) join(real, w, 0.15, true);
    else rest.push_back(w);
  }
  real.erase(std::remove_if(real.begin(), real.end(), [](const Cluster & c) { return c.n < 2; }), real.end());
  for (const auto & w : rest) {
    bool near_real = false;
    for (const auto & c : real) near_real |= std::hypot(c.at().x - w.x, c.at().y - w.y) < 0.35;
    if (!near_real) join(other, w, 0.2, true);
  }
  std::vector<Vec2> found;
  for (const auto & c : real) found.push_back(c.at());
  for (const auto & c : other) {
    if (c.n < 6) continue;
    bool near_real = false;
    for (const auto & r : real) near_real |= std::hypot(r.at().x - c.at().x, r.at().y - c.at().y) < 0.4;
    if (!near_real) found.push_back(c.at());
  }
  for (const auto & w : found) {
    const auto q = project_sl(w, sc.road);
    sc.cones.push_back(w);
    sc.inner.push_back(std::abs(q.y) < half + 0.15);
    char b[64];
    std::snprintf(b, sizeof b, "s=%.2f,l=%+.2f", q.x, q.y);
    sc.label.push_back(b);
  }
  // --drop-recorded-overlap: 녹화 차가 t_from ~ t_to에 차체로 덮고 지나간 콘(중심이 차체 사각형 안)은 위치가 틀린 것으로 보고 뺀다
  if (drop_overlap) {
    std::vector<char> keep(sc.cones.size(), 1);
    for (const auto * r : win) {
      const double t = num(*r, ct) - t0;
      if (t < t_from || t > t_to) continue;
      const Pose2 pose{num(*r, cx), num(*r, cy), num(*r, cyaw)};
      for (std::size_t i = 0; i < sc.cones.size(); ++i) {
        const auto q = to_local(sc.cones[i], pose);
        if (q.x > -0.45 && q.x < 0.05 && std::abs(q.y) < 0.15) keep[i] = 0;
      }
    }
    std::size_t j = 0;
    for (std::size_t i = 0; i < sc.cones.size(); ++i) {
      if (!keep[i]) continue;
      sc.cones[j] = sc.cones[i];
      sc.inner[j] = sc.inner[i];
      sc.label[j] = sc.label[i];
      ++j;
    }
    sc.cones.resize(j);
    sc.inner.resize(j);
    sc.label.resize(j);
  }
  // 출발·끝
  const std::vector<std::string> * first = nullptr, * last = nullptr;
  double vsum = 0;
  int vn = 0;
  for (const auto * r : win) {
    const double t = num(*r, ct) - t0;
    if (!first && t >= t_from) first = r;
    if (t <= t_to) last = r;
    if (t >= t_from && t <= t_to) { vsum += num(*r, cv, 0); ++vn; }
  }
  if (!first || !last) return std::nullopt;
  sc.start = {num(*first, cx), num(*first, cy), num(*first, cyaw)};
  sc.speed0 = std::max(0.3, num(*first, cv, 0.3));
  sc.steer0 = std::atan(num(*first, cyr, 0) * wheelbase / sc.speed0);
  sc.top_speed = vn ? std::max(0.5, vsum / vn) : 0.9;
  sc.end_s = project_sl(end_at ? *end_at : Vec2{num(*last, cx), num(*last, cy)}, sc.road).x;
  char name[96];
  std::snprintf(name, sizeof name, "log t=%.1f~%.1f cones=%d", t_from, t_to, int(sc.cones.size()));
  sc.name = name;
  return sc;
}

}  // namespace

int main(int argc, char ** argv) {
  const bool from_log = argc >= 2 && !std::strcmp(argv[1], "--log");
  const int fixed = from_log ? 6 : 10;
  if (argc < fixed) {
    std::fprintf(stderr, "usage: boundary_sim <dir> side offset ramp hold start curvature gap seed [options]\n"
                         "       boundary_sim --log <dir> t_from t_to seed [options]\n"
                         "options: --speed v --drop p --trace f --no-guard --hide-inner r --set key=value\n");
    return 2;
  }
  const std::string dir = argv[from_log ? 2 : 1];
  const int seed = std::atoi(argv[fixed - 1]);
  double top_speed = NAN;
  double drop = 0.04;   // 한 프레임에 차선 하나를 통째로 놓칠 확률
  std::FILE * trace = nullptr;
  std::string trace_name;
  double hide_inner = 0;   // --hide-inner r: 통로 안쪽(차선 쪽) 줄 콘을 r(m)보다 가까워질 때까지 못 봄 (늦게 보이는 콘)
  bool guard = true;   // --no-guard: 이탈 중 붙어 가는 동안 복귀를 막지 않음 (비교용)
  std::map<std::string, double> extra;
  std::optional<Vec2> end_at;   // --end x,y (주행 녹화): 녹화 차가 멈춘 구간은 끝을 이 월드 점으로
  bool drop_overlap = false;    // --drop-recorded-overlap (주행 녹화): 녹화 차가 덮고 지나간 콘을 뺌
  for (int i = fixed; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--no-guard")) guard = false;
    if (!std::strcmp(argv[i], "--hide-inner") && i + 1 < argc) hide_inner = std::atof(argv[++i]);
    if (!std::strcmp(argv[i], "--speed") && i + 1 < argc) top_speed = std::atof(argv[++i]);
    if (!std::strcmp(argv[i], "--drop") && i + 1 < argc) drop = std::atof(argv[++i]);
    if (!std::strcmp(argv[i], "--drop-recorded-overlap")) drop_overlap = true;
    if (!std::strcmp(argv[i], "--end") && i + 1 < argc) {
      double x, y;
      if (std::sscanf(argv[++i], "%lf,%lf", &x, &y) == 2) end_at = Vec2{x, y};
    }
    if (!std::strcmp(argv[i], "--set") && i + 1 < argc) {
      const std::string kv = argv[++i];
      const auto eq = kv.find('=');
      if (eq != std::string::npos) extra[kv.substr(0, eq)] = std::atof(kv.c_str() + eq + 1);
    }
    if (!std::strcmp(argv[i], "--trace") && i + 1 < argc) {
      trace_name = argv[++i];
      trace = std::fopen(trace_name.c_str(), "w");
    }
  }
  const Settings s = load_settings(dir, extra);
  std::mt19937 rng(seed);
  std::normal_distribution<double> gauss(0, 1);
  std::uniform_real_distribution<double> uni(0, 1);

  auto pp = s.planner;
  pp.wheelbase = 0.33;
  pp.max_steer_rad = 30.0 * M_PI / 180.0;
  pp.steer_rate_rad_s = s.steering_rate_rad_s;
  const double half = pp.lane_half;

  Scene sc;
  if (from_log) {
    auto l = log_scene(dir, std::atof(argv[3]), std::atof(argv[4]), half, pp.wheelbase, end_at, drop_overlap);
    if (!l) { std::fprintf(stderr, "%s: cannot build the scene\n", dir.c_str()); return 3; }
    sc = std::move(*l);
  } else {
    sc = synthetic_scene(std::atoi(argv[2]), std::atof(argv[3]), std::atof(argv[4]), std::atof(argv[5]), std::atof(argv[6]),
                         std::atof(argv[7]), std::atof(argv[8]), half, rng);
  }
  if (!std::isfinite(top_speed)) top_speed = sc.top_speed;
  const auto & cones = sc.cones;

  if (trace) {   // 콘·차선 위치 (그림용)
    std::FILE * w = std::fopen((trace_name + ".world").c_str(), "w");
    for (const auto & c : cones) std::fprintf(w, "cone,%.3f,%.3f\n", c.x, c.y);
    for (const auto & p : sc.left) std::fprintf(w, "left,%.3f,%.3f\n", p.x, p.y);
    for (const auto & p : sc.right) std::fprintf(w, "right,%.3f,%.3f\n", p.x, p.y);
    std::fclose(w);
  }
  BoundaryReturn boundary;
  AvoidancePlanner planner(pp, s.control);
  ConeMemory memory(s.memory);
  const double dt = 1.0 / 30.0;
  Pose2 pose = sc.start;
  double speed = sc.speed0, steer = sc.steer0;
  PlanResult plan;
  Pose2 plan_pose = pose;
  LaneObservation lane_;
  Pose2 lane_pose = pose;
  double hold_since = -1;
  double last_used = NAN;
  int wrong = 0, jumps = 0, wrong_engaged = 0, jumps_engaged = 0, frames = 0, stop_frames = 0, no_path = 0, max_stop = 0, stop_run = 0;
  int fallback = 0, hug_frames = 0, out_frames = 0;
  std::vector<int> hit(cones.size(), 0);
  double max_out = 0, min_gap = 1e9;
  bool done = false;
  const std::array<const std::vector<Vec2> *, 2> edges{&sc.left, &sc.right};
  for (int k = 0; k < 30 * 40 && !done; ++k) {
    const double now = 10.0 + k * dt;
    // --- 관측: 차선 ---
    LaneObservation lane;
    lane.capture_time = now;
    std::array<std::vector<Vec2>, 2> lines;
    for (int j = 0; j < 2; ++j) {
      if (uni(rng) < drop) continue;   // 가끔 통째로 놓침
      for (const auto & p : *edges[j]) {
        const auto local = to_local(p, pose);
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
      for (const auto & p : sc.center) {   // 두 선 사이 중앙선 (보이는 범위)
        const auto local = to_local(p, pose);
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
        if (hide_inner > 0 && sc.inner[i] && range > hide_inner) continue;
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
    const bool hold_return = guard && planner.hugging();

    // --- 계획: ControlLoop::on_lane과 같은 순서 ---
    if (lane.valid) {
      lane_ = lane;
      lane_pose = pose;
    }
    std::vector<Vec2> approach;
    for (const auto & q : plan.path_local) approach.push_back(to_local(to_world(q, plan_pose), pose));
    const bool avoiding = plan.obstacle_active || plan.mode == PlanMode::Free;
    boundary.set_guided(hold_return);
    auto br = boundary.observe(lane, pose, approach, avoiding, pp);
    const double decel = s.lon.mode == 2 ? s.lon.duty_only.planning_deceleration_mps2 : s.planning_decel;
    auto corrected = boundary.plan(br, confirmed, pose, speed, steer, pp, s.control, decel);
    const bool use_corrected = br.corrected && br.corrected->valid;
    const PlanResult previous = plan;
    const Pose2 previous_pose = plan_pose;
    std::vector<Vec2> used_center;
    if (lane_.valid || use_corrected) {
      plan = planner.plan(use_corrected ? *br.corrected : lane_, confirmed, use_corrected ? pose : lane_pose, speed, steer
      );
      plan_pose = use_corrected ? pose : lane_pose;
      const auto & u = use_corrected ? *br.corrected : lane_;
      for (const auto & q : (u.center.size() >= 4 ? u.center : u.path)) used_center.push_back(to_local(to_world(q, plan_pose), pose));
    }
    // ControlLoop: 중앙선 복귀 경로는 가까워지는 중이고 나간 쪽 콘 줄이 끝났을 때만
    if (corrected && guard && br.side && (planner.hugging() || !br.approaching)) { corrected.reset(); br.decision = "guided"; }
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
    fallback += plan.mode == PlanMode::Fallback;
    hug_frames += plan.hugging;

    // --- 판정: 계획 차선이 실제 차선과 맞는지 ---
    const auto here = project_sl({pose.x, pose.y}, sc.road);
    const double l_true = here.y;
    const double s_here = here.x;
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
    out_frames += std::abs(l_true) + pp.width / 2 > half;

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
      const double gx = std::max({-0.45 - q.x, q.x - 0.05, 0.0}), gy = std::max(std::abs(q.y) - 0.15, 0.0);
      min_gap = std::min(min_gap, std::hypot(gx, gy) - kConeR);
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
    if (s_here > sc.end_s) done = true;
    if (max_stop > 90) break;   // 3 s 넘게 멈춤
  }
  const auto here = project_sl({pose.x, pose.y}, sc.road);
  const bool back = std::abs(here.y) < half - pp.width / 2 + 0.05;
  int hits = 0;
  for (int h : hit) hits += h;
  std::printf("v=%.1f drop=%.2f %s seed=%d | done=%d back=%d hits=%d wrong=%d jumps=%d wrongE=%d jumpsE=%d nopath=%d maxstop=%.1fs "
              "max_out=%.2f out=%d fallback=%d hug=%d min_gap=%.3f frames=%d\n",
              top_speed, drop, sc.name.c_str(), seed, done, back, hits, wrong, jumps, wrong_engaged, jumps_engaged, no_path, max_stop * dt,
              max_out, out_frames, fallback, hug_frames, min_gap, frames);
  if (std::getenv("SIM_HIT_DETAIL")) {   // 부딪힌 콘: 가상 통로는 구간(진입 in / 유지 hold / 복귀 out / 차선 안 막는 콘 block)과 줄(안쪽 i, 바깥 o)
    for (std::size_t i = 0; i < cones.size(); ++i) if (hit[i]) std::fprintf(stderr, "hit %s\n", sc.label[i].c_str());
  }
  if (trace) std::fclose(trace);
  return 0;
}
