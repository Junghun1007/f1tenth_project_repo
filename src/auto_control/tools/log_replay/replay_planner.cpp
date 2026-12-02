// 주행 녹화를 지금 auto_control 코드로 다시 계획한다 (도구, 테스트 아님). tools/log_replay/server.py가 빌드·실행한다.
//
//   replay_planner <녹화 폴더> [key=value ...] [c.key=value ...]
//
// 프레임마다 ControlLoop::on_lane과 같은 순서(경계 관측 → 복귀 계획 → 기본 계획 → 따라갈 수 없으면 직전 경로 유지)를
// 두 번 돌린다.
//   base: 지금 차량과 같은 계획 (콘별 여유 없음)
//   c:    방향 기준 여유를 켠 계획 (plan.side_clearance = 1). ③ 차선 밖에서 피하는 쪽 콘에 붙고 안쪽 콘과는 넓게
//         (c.key=value가 이쪽에만 더해진다)
// 파라미터: 녹화 params.yaml → param_changes.csv(/auto_drive, 시각 순) → key=value. 출력: 프레임마다 JSON 한 줄.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>
#include "auto_control/drive/copied/control_core.hpp"
#include "auto_control/drive/core/avoidance_planner.hpp"
#include "auto_control/drive/core/boundary_return.hpp"
#include "auto_control/drive/core/cone_memory.hpp"
#include "auto_control/drive/core/params.hpp"
#include "auto_control/drive/core/settings.hpp"

using namespace auto_control::drive;

namespace {

constexpr double kPlanHoldSec = 0.5;     // control_loop.cpp와 같은 값

std::vector<Vec2> parse_pts(const std::string & s) {
  std::vector<Vec2> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ';')) {
    double x, y;
    if (std::sscanf(item.c_str(), "%lf %lf", &x, &y) == 2) out.push_back({x, y});
  }
  return out;
}

std::vector<std::string> split_csv(const std::string & line) {
  std::vector<std::string> v;
  std::stringstream ss(line);
  std::string c;
  while (std::getline(ss, c, ',')) v.push_back(c);
  if (!line.empty() && line.back() == ',') v.push_back("");
  return v;
}

double num(const std::string & s, double fallback = 0) {
  try { return s.empty() ? fallback : std::stod(s); } catch (...) { return fallback; }
}

struct Csv {
  std::map<std::string, std::size_t> col;
  std::vector<std::vector<std::string>> rows;
  bool has(const std::string & k) const { return col.count(k) > 0; }
  const std::string & get(const std::vector<std::string> & r, const std::string & k) const {
    static const std::string empty;
    const auto it = col.find(k);
    return it == col.end() || it->second >= r.size() ? empty : r[it->second];
  }
};

Csv read_csv(const std::string & path) {
  Csv out;
  std::ifstream in(path);
  std::string line;
  if (!std::getline(in, line)) return out;
  if (!line.empty() && line.back() == '\r') line.pop_back();
  const auto head = split_csv(line);
  for (std::size_t i = 0; i < head.size(); ++i) out.col[head[i]] = i;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    auto r = split_csv(line);
    if (r.size() >= head.size()) out.rows.push_back(std::move(r));
  }
  return out;
}

std::map<std::string, double> read_yaml(const std::string & path, const ParamRegistry & reg) {
  std::map<std::string, double> values;
  std::ifstream y(path);
  std::string line;
  while (std::getline(y, line)) {
    const auto colon = line.find(':');
    if (colon == std::string::npos) continue;
    std::string key = line.substr(0, colon);
    key.erase(0, key.find_first_not_of(' '));
    if (!reg.has(key)) continue;
    try { values[key] = std::stod(line.substr(colon + 1)); } catch (...) {}
  }
  return values;
}

bool apply_all(ParamRegistry & reg, const std::map<std::string, double> & v) {
  // 하나씩 적용하면 순서 제약(최소 ≤ 권장)에 걸릴 수 있어 한 번에
  if (v.empty()) return true;
  const auto [ok, error] = reg.apply(v);
  if (!ok) std::fprintf(stderr, "parameters rejected: %s\n", error.c_str());
  return ok;
}

struct Variant {
  Settings s;
  PlannerParams pp;
  std::unique_ptr<AvoidancePlanner> planner;
  BoundaryReturn boundary;
  PlanResult plan;
  Pose2 plan_pose;
  double hold_since{-1};
  std::string source{"none"}, decision;
  bool side{false};

  void configure(const Settings & settings) {
    s = settings;
    pp = s.planner;
    pp.wheelbase = 0.33;
    pp.max_steer_rad = 30.0 * M_PI / 180.0;
    pp.steer_rate_rad_s = s.steering_rate_rad_s;
    pp.side_clearance = side;   // base = 끔, 방향 기준 = 켬 (녹화 설정과 상관없이 비교)
    if (planner) planner->set_params(pp, s.control);
    else planner = std::make_unique<AvoidancePlanner>(pp, s.control);
  }
};

void step(Variant & v, const LaneObservation & lane, const LaneObservation & lane_, const Pose2 & lane_pose,
          const Pose2 & pose, double speed, bool driving, bool boundary_on, const std::vector<Vec2> & cones) {
  v.decision.clear();
  v.source = "none";
  const bool allow_boundary = boundary_on && driving;
  if (boundary_on && !allow_boundary) v.boundary.reset();
  if (!lane_.valid) return;
  BoundaryReturnResult br;
  std::optional<PlanResult> corrected;
  if (allow_boundary) {
    std::vector<Vec2> approach;
    for (const auto & q : v.plan.path_local) approach.push_back(to_local(to_world(q, v.plan_pose), pose));
    const bool avoiding = v.plan.obstacle_active || v.plan.mode == PlanMode::Free;
    br = v.boundary.observe(lane, pose, approach, avoiding, v.pp);
    const double decel = v.s.lon.mode == 2 ? v.s.lon.duty_only.planning_deceleration_mps2 : v.s.planning_decel;
    corrected = v.boundary.plan(br, cones, pose, speed, 0.0, v.pp, v.s.control, decel);
    v.decision = br.decision;
  }
  const bool use_corrected = allow_boundary && br.corrected && br.corrected->valid;
  const PlanResult previous = v.plan;
  const Pose2 previous_pose = v.plan_pose;
  v.plan = v.planner->plan(use_corrected ? *br.corrected : lane_, cones, use_corrected ? pose : lane_pose, speed, 0.0,
                           nullptr, nullptr);
  v.plan_pose = use_corrected ? pose : lane_pose;
  v.source = use_corrected ? "corrected" : "lane";
  if (corrected) {
    v.plan = std::move(*corrected);
    v.plan_pose = pose;
    v.source = "recovery";
  }
  const auto followable = [&](const PlanResult & r, const Pose2 & from) {
    std::vector<Point> q;
    for (const auto & p : r.path_local) { const auto l = to_local(to_world(p, from), pose); q.push_back({l.x, l.y}); }
    return q.size() >= 4 && build_ordered_path(q, 4, 0.3, -0.5, 3.5, 0.25, 0.12).has_value();
  };
  if (followable(v.plan, v.plan_pose)) {
    v.hold_since = -1;
  } else if (!previous.path_local.empty() && followable(previous, previous_pose) &&
             (v.hold_since < 0 || lane.capture_time - v.hold_since <= kPlanHoldSec)) {
    if (v.hold_since < 0) v.hold_since = lane.capture_time;
    v.plan = previous;
    v.plan_pose = previous_pose;
    v.source = "hold";
  }
}

std::vector<Vec2> world_path(const Variant & v) {
  std::vector<Vec2> out;
  for (const auto & q : v.plan.path_local) out.push_back(to_world(q, v.plan_pose));
  return out;
}

// 제어기처럼 경로를 앞쪽 거리(x) 순으로 정렬해(build_ordered_path) 차체(사각형)를 놓았을 때 콘까지 최소 간격.
// 앞차축 앞 0~1.5 m만 (그 너머는 다음 프레임에서 다시 계획). 음수 = 겹침
double footprint_gap(const std::vector<Vec2> & path_world, const std::vector<Vec2> & cones_world, const PlannerParams & p,
                     const Pose2 & pose) {
  if (path_world.size() < 4 || cones_world.empty()) return NAN;
  std::vector<Point> q;
  for (const auto & w : path_world) { const auto l = to_local(w, pose); q.push_back({l.x, l.y}); }
  const auto ordered = build_ordered_path(q, 4, 0.3, -0.5, 3.5, 0.25, 0.12);
  if (!ordered) return NAN;
  std::vector<Vec2> pts, cones;
  for (const auto & pt : ordered->points) if (pt.x >= -0.05 && pt.x <= 1.5) pts.push_back({pt.x, pt.y});
  for (const auto & w : cones_world) cones.push_back(to_local(w, pose));
  if (pts.size() < 2) return NAN;
  const double center_off = p.length / 2 - p.rear_overhang - p.wheelbase;
  double best = INFINITY;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const auto & a = pts[i == 0 ? 0 : i - 1];
    const auto & b = pts[i == 0 ? 1 : i];
    const double yaw = std::atan2(b.y - a.y, b.x - a.x);
    const double cx = pts[i].x + center_off * std::cos(yaw), cy = pts[i].y + center_off * std::sin(yaw);
    best = std::min(best, rect_squares_min_gap(cx, cy, yaw, p.length / 2, p.width / 2, cones, p.cone_half));
  }
  return std::isfinite(best) ? best : NAN;
}

void put(std::ostream & o, double v, int prec = 4) {
  if (!std::isfinite(v)) { o << "null"; return; }
  char b[32];
  std::snprintf(b, sizeof b, "%.*f", prec, v);
  o << b;
}

void put_pts(std::ostream & o, const std::vector<Vec2> & v) {
  o << '[';
  for (std::size_t i = 0; i < v.size(); ++i) {
    if (i) o << ',';
    o << '[';
    put(o, v[i].x, 3);
    o << ',';
    put(o, v[i].y, 3);
    o << ']';
  }
  o << ']';
}

std::string esc(const std::string & s) {
  std::string o;
  for (char ch : s) if (ch != '"' && ch != '\\' && static_cast<unsigned char>(ch) >= 0x20) o += ch;
  return o;
}

// 차량 좌표 점열의 x에서 y (x 순 정렬, 끝값 고정)
double lat_at(std::vector<Vec2> pts, double x) {
  std::sort(pts.begin(), pts.end(), [](const Vec2 & a, const Vec2 & b) { return a.x < b.x; });
  if (pts.empty()) return 0;
  if (x <= pts.front().x) return pts.front().y;
  for (std::size_t i = 1; i < pts.size(); ++i)
    if (x <= pts[i].x) return pts[i - 1].y + (pts[i].y - pts[i - 1].y) * (x - pts[i - 1].x) / std::max(1e-9, pts[i].x - pts[i - 1].x);
  return pts.back().y;
}

// 콘을 이 경로 기준으로 나눈다.
//   side ≠ 0 (③ 피하는 방향을 알 때): 경로의 그쪽 편 = 바깥(피하는 쪽 줄), 반대편 = 안쪽(지나치는 줄).
//     유도 경로처럼 양쪽이 콘 줄인 통로에서는 차선 중앙선이 멀리 있어 아래 규칙이 맞지 않는다
//   side = 0: 경로와 차선 중앙 사이 = 안쪽, 나머지 = 바깥
void split_cones(const std::vector<Vec2> & path_world, const std::vector<Vec2> & center_local, const std::vector<Vec2> & cones,
                 const Pose2 & pose, int side, std::vector<Vec2> & inner, std::vector<Vec2> & outer) {
  std::vector<Vec2> path;
  for (const auto & w : path_world) path.push_back(to_local(w, pose));
  for (const auto & c : cones) {
    const auto l = to_local(c, pose);
    if (path.size() < 2 || l.x < -0.6 || l.x > 1.8) continue;
    if (side != 0) {   // 가장 가까운 경로 구간 기준 왼쪽(+)/오른쪽(-)
      double best = INFINITY;
      int left = 0;
      for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const double dx = path[i + 1].x - path[i].x, dy = path[i + 1].y - path[i].y, len2 = dx * dx + dy * dy;
        if (len2 < 1e-12) continue;
        const double t = std::clamp(((l.x - path[i].x) * dx + (l.y - path[i].y) * dy) / len2, 0.0, 1.0);
        const double d = std::hypot(l.x - path[i].x - t * dx, l.y - path[i].y - t * dy);
        if (d < best) { best = d; left = dx * (l.y - path[i].y) - dy * (l.x - path[i].x) > 0 ? 1 : -1; }
      }
      (left == side ? outer : inner).push_back(c);
      continue;
    }
    if (center_local.size() < 2) continue;
    const double yp = lat_at(path, l.x), yc = lat_at(center_local, l.x);
    ((l.y - yp) * (yc - yp) > 0 ? inner : outer).push_back(c);
  }
}

void put_variant(std::ostream & o, const Variant & v, const std::vector<Vec2> & center_local, const std::vector<Vec2> & cones,
                 const Pose2 & pose, int side) {
  const auto path = world_path(v);
  std::vector<Vec2> inner, outer;
  split_cones(path, center_local, cones, pose, side, inner, outer);
  o << "{\"mode\":\"" << plan_mode_name(v.plan.mode) << "\",\"ok\":" << (v.plan.rollout_ok ? 1 : 0)
    << ",\"active\":" << (v.plan.obstacle_active ? 1 : 0) << ",\"source\":\"" << v.source << "\",\"decision\":\""
    << esc(v.decision) << "\",\"side\":" << v.planner->free_side() << ",\"gapInner\":";
  put(o, footprint_gap(path, inner, v.pp, pose));
  o << ",\"gapOuter\":";
  put(o, footprint_gap(path, outer, v.pp, pose));
  o << ",\"path\":";
  put_pts(o, path);
  o << '}';
}

}  // namespace

int main(int argc, char ** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: replay_planner [--params] <recording> [key=value ...] [c.key=value ...]\n");
    return 2;
  }
  if (std::string(argv[1]) == "--params") {   // 녹화 당시 값으로 채운 파라미터 목록 (웹 파라미터 창과 같은 JSON)
    if (argc < 3) return 2;
    ParamRegistry reg;
    register_params(reg);
    apply_all(reg, read_yaml(std::string(argv[2]) + "/params.yaml", reg));
    std::fputs(reg.to_json().c_str(), stdout);
    return 0;
  }
  const std::string dir = argv[1];
  ParamRegistry reg;
  register_params(reg);
  std::map<std::string, double> common = read_yaml(dir + "/params.yaml", reg);
  std::map<std::string, double> cli, cli_c;
  for (int i = 2; i < argc; ++i) {
    std::string a = argv[i];
    const auto eq = a.find('=');
    if (eq == std::string::npos) continue;
    const bool c = a.rfind("c.", 0) == 0 && reg.has(a.substr(2, eq - 2));
    const std::string key = c ? a.substr(2, eq - 2) : a.substr(0, eq);
    if (!reg.has(key)) { std::fprintf(stderr, "unknown parameter %s\n", key.c_str()); return 2; }
    (c ? cli_c : cli)[key] = num(a.substr(eq + 1));
  }
  std::ifstream meta_in(dir + "/meta.json");
  const std::string meta((std::istreambuf_iterator<char>(meta_in)), std::istreambuf_iterator<char>());
  const bool boundary_on = meta.find("\"boundary_return\":true") != std::string::npos ||
                           meta.find("\"boundary_return\": true") != std::string::npos;

  const Csv frames = read_csv(dir + "/frames.csv");
  const Csv changes = read_csv(dir + "/param_changes.csv");
  for (const char * k : {"t", "pose_x", "pose_y", "pose_yaw", "left", "right", "path", "cones"})
    if (!frames.has(k)) { std::fprintf(stderr, "frames.csv: missing column %s\n", k); return 2; }

  Variant base, cv;
  cv.side = true;
  auto configure = [&]() {
    ParamRegistry b;
    register_params(b);
    apply_all(b, common);
    const bool ok = apply_all(b, cli);
    base.configure(settings_from(b));
    const bool ok_c = apply_all(b, cli_c);
    cv.configure(settings_from(b));
    return ok && ok_c;
  };
  if (!configure()) return 3;
  std::size_t change = 0;

  LaneObservation lane_;
  Pose2 lane_pose;
  for (const auto & r : frames.rows) {
    const double t = num(frames.get(r, "t"));
    bool reconfigure = false;
    while (change < changes.rows.size() && num(changes.get(changes.rows[change], "t")) <= t) {
      const auto & row = changes.rows[change++];
      const auto & name = changes.get(row, "name");
      if (changes.get(row, "node") == "/auto_drive" && reg.has(name) && !cli.count(name)) {
        common[name] = num(changes.get(row, "new"), common.count(name) ? common[name] : 0);
        reconfigure = true;
      }
    }
    if (reconfigure) configure();

    LaneObservation lane;
    lane.capture_time = t;
    lane.left = parse_pts(frames.get(r, "left"));
    lane.right = parse_pts(frames.get(r, "right"));
    lane.path = parse_pts(frames.get(r, "path"));
    lane.center = parse_pts(frames.get(r, "center"));
    lane.valid = lane.path.size() >= 2;
    const Pose2 pose{num(frames.get(r, "pose_x")), num(frames.get(r, "pose_y")), num(frames.get(r, "pose_yaw"))};
    const double speed = num(frames.get(r, "speed"));
    const std::string state = frames.get(r, "state");
    const bool driving = state == "DRIVING";
    const auto cones = parse_pts(frames.get(r, "cones"));
    if (lane.valid) {
      lane_ = lane;
      lane_pose = pose;
    }
    step(base, lane, lane_, lane_pose, pose, speed, driving, boundary_on, cones);
    step(cv, lane, lane_, lane_pose, pose, speed, driving, boundary_on, cones);
    std::vector<Vec2> center_local;   // 최근 차선 중앙선을 지금 자세 기준으로
    for (const auto & q : lane_.center.size() >= 2 ? lane_.center : lane_.path) center_local.push_back(to_local(to_world(q, lane_pose), pose));

    std::vector<Vec2> recorded;
    for (const auto & q : parse_pts(frames.get(r, "plan"))) recorded.push_back(to_world(q, pose));
    std::vector<Vec2> left, right;
    for (const auto & q : lane.left) left.push_back(to_world(q, pose));
    for (const auto & q : lane.right) right.push_back(to_world(q, pose));

    std::ostringstream o;
    o << "{\"t\":";
    put(o, t, 4);
    o << ",\"pose\":[";
    put(o, pose.x);
    o << ',';
    put(o, pose.y);
    o << ',';
    put(o, pose.yaw);
    o << "],\"speed\":";
    put(o, speed, 3);
    o << ",\"state\":\"" << esc(state) << "\",\"recMode\":\"" << esc(frames.get(r, "plan_mode"))
      << "\",\"recDecision\":\"" << esc(frames.get(r, "boundary_return_decision")) << "\",\"cones\":";
    put_pts(o, cones);
    o << ",\"left\":";
    put_pts(o, left);
    o << ",\"right\":";
    put_pts(o, right);
    o << ",\"recorded\":";
    put_pts(o, recorded);
    o << ",\"base\":";
    put_variant(o, base, center_local, cones, pose, cv.planner->free_side());   // 두 계획 모두 방향 기준의 피하는 방향으로 나눈다
    o << ",\"c\":";
    put_variant(o, cv, center_local, cones, pose, cv.planner->free_side());
    o << "}\n";
    std::fputs(o.str().c_str(), stdout);
  }
  std::fprintf(stderr, "%s: %zu frames, boundary_return %s\n", dir.c_str(), frames.rows.size(), boundary_on ? "on" : "off");
  return 0;
}
