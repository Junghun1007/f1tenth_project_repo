// 주행 녹화로 경계 복귀(boundary_return)와 회피 계획을 다시 돌려 본다 (도구, 테스트 아님).
//
//   boundary_replay <녹화 폴더> [출력.csv]
//
// frames.csv의 차선·자세·기억 콘으로 ControlLoop::on_lane과 같은 순서(경계 관측 → 복귀 계획 → 기본 계획)를 실행하고
// 프레임마다 판정, 계획에 넘긴 차선(좌우), 최종 경로, 그 경로가 제어 경로로 쓸 수 있는지(build_ordered_path)를 적는다.
// 파라미터는 녹화 폴더의 params.yaml (녹화 당시 값).
// 환경 변수: REPLAY_OLD = 고친 차선·경로 유지 끔, REPLAY_CONE_SHIFT="dx dy" = 기억 콘을 월드 좌표에서 옮김
#include <cmath>
#include <iomanip>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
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

std::string pts(const std::vector<Vec2> & v) {
  std::string s;
  char b[48];
  for (std::size_t i = 0; i < v.size(); ++i) {
    std::snprintf(b, sizeof b, "%s%.3f %.3f", i ? ";" : "", v[i].x, v[i].y);
    s += b;
  }
  return s;
}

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

}  // namespace

int main(int argc, char ** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: boundary_replay <recording> [out.csv]\n");
    return 2;
  }
  const std::string dir = argv[1];
  const Settings s = load_settings(dir);
  auto pp = s.planner;
  pp.wheelbase = 0.33;
  pp.max_steer_rad = 30.0 * M_PI / 180.0;
  pp.steer_rate_rad_s = s.steering_rate_rad_s;
  AvoidancePlanner planner(pp, s.control);
  BoundaryReturn boundary;

  std::ifstream in(dir + "/frames.csv");
  std::ofstream out(argc > 2 ? argv[2] : dir + "/replay.csv");
  out << "t,state,decision,side,returning,uncertain,source,mode,rollout_ok,obstacle,path_ok,span,"
         "used_left,used_right,used_center,plan\n";
  std::string line;
  std::getline(in, line);
  const auto head = split_csv(line);
  std::map<std::string, std::size_t> col;
  for (std::size_t i = 0; i < head.size(); ++i) col[head[i]] = i;

  Vec2 shift{0, 0};
  if (const char * e = std::getenv("REPLAY_CONE_SHIFT")) std::sscanf(e, "%lf %lf", &shift.x, &shift.y);

  PlanResult plan;
  Pose2 plan_pose;
  LaneObservation lane_;
  Pose2 lane_pose;
  int bad = 0, frames = 0;
  double hold_since = -1;
  LaneObservation used_lane;
  Pose2 used_pose;
  const bool fixed_mode = std::getenv("REPLAY_OLD") == nullptr;
  while (std::getline(in, line)) {
    const auto c = split_csv(line);
    if (c.size() < head.size()) continue;
    LaneObservation lane;
    lane.capture_time = std::stod(c[col["t"]]);
    lane.left = parse_pts(c[col["left"]]);
    lane.right = parse_pts(c[col["right"]]);
    lane.path = parse_pts(c[col["path"]]);
    lane.center = parse_pts(c[col["center"]]);
    lane.valid = lane.path.size() >= 2;
    const Pose2 pose{std::stod(c[col["pose_x"]]), std::stod(c[col["pose_y"]]), std::stod(c[col["pose_yaw"]])};
    const double speed = std::stod(c[col["speed"]]);
    auto cones = parse_pts(c[col["cones"]]);
    for (auto & q : cones) { q.x += shift.x; q.y += shift.y; }
    const std::string state = c[col["state"]];
    if (state != "DRIVING") {
      boundary.reset();
      planner.reset();
      plan = {};
      continue;
    }
    if (lane.valid) {
      lane_ = lane;
      lane_pose = pose;
    }
    BoundaryReturnResult br;
    std::optional<PlanResult> corrected;
    std::vector<Vec2> approach;
    for (const auto & q : plan.path_local) approach.push_back(to_local(to_world(q, plan_pose), pose));
    const bool avoiding = plan.obstacle_active || plan.mode == PlanMode::Free;
    br = boundary.observe(lane, pose, approach, avoiding, pp);
    const double decel = s.lon.mode == 2 ? s.lon.duty_only.planning_deceleration_mps2 : s.planning_decel;
    corrected = boundary.plan(br, cones, pose, speed, 0.0, pp, s.control, decel);
    std::string source = "none";
    const bool use_corrected = fixed_mode && br.corrected && br.corrected->valid;
    const PlanResult previous = plan;
    const Pose2 previous_pose = plan_pose;
    if (lane_.valid || use_corrected) {
      plan = planner.plan(use_corrected ? *br.corrected : lane_, cones, use_corrected ? pose : lane_pose, speed, 0.0);
      plan_pose = use_corrected ? pose : lane_pose;
      source = use_corrected ? "corrected" : "baseline";
    }
    const LaneObservation previous_lane = used_lane;
    const Pose2 previous_lane_pose = used_pose;
    used_lane = use_corrected ? *br.corrected : lane_;
    used_pose = use_corrected ? pose : lane_pose;
    if (corrected) {
      plan = std::move(*corrected);
      plan_pose = pose;
      source = "recovery";
      used_lane = *br.corrected;
      used_pose = pose;
    }
    const auto followable = [&](const PlanResult & r, const Pose2 & from) {
      std::vector<Point> q;
      for (const auto & v : r.path_local) { const auto p = to_local(to_world(v, from), pose); q.push_back({p.x, p.y}); }
      return q.size() >= 4 && build_ordered_path(q, 4, 0.3, -0.5, 3.5, 0.25, 0.12).has_value();
    };
    if (fixed_mode) {
      if (followable(plan, plan_pose)) hold_since = -1;
      else if (!previous.path_local.empty() && followable(previous, previous_pose) &&
               (hold_since < 0 || lane.capture_time - hold_since <= 0.5)) {
        if (hold_since < 0) hold_since = lane.capture_time;
        plan = previous;
        plan_pose = previous_pose;
        used_lane = previous_lane;
        used_pose = previous_lane_pose;
        source = "hold";
      }
    }
    // 제어 경로: 계획 자세 → 지금 자세, ControlLoop::control_step과 같은 검사
    std::vector<Point> control;
    std::vector<Vec2> control_local;
    for (const auto & q : plan.path_local) {
      const auto p = to_local(to_world(q, plan_pose), pose);
      control.push_back({p.x, p.y});
      control_local.push_back(p);
    }
    const auto ordered = control.size() >= 2 ? build_ordered_path(control, 4, 0.3, -0.5, 3.5, 0.25, 0.12) : std::nullopt;
    double span = 0;
    for (const auto & p : control) span = std::max(span, p.x);
    ++frames;
    if (!ordered) ++bad;
    auto to_now = [&](const std::vector<Vec2> & v) {
      std::vector<Vec2> o;
      for (const auto & q : v) o.push_back(to_local(to_world(q, used_pose), pose));
      return o;
    };
    LaneObservation used = used_lane;
    used.left = to_now(used.left);
    used.right = to_now(used.right);
    used.center = to_now(used.center);
    used.path = to_now(used.path);
    out << std::setprecision(10) << lane.capture_time << ',' << state << ',' << br.decision << ',' << br.side << ','
        << br.returning << ',' << br.uncertain << ',' << source << ',' << plan_mode_name(plan.mode) << ','
        << plan.rollout_ok << ',' << plan.obstacle_active << ',' << bool(ordered) << ',' << span << ','
        << pts(used.left) << ',' << pts(used.right) << ',' << pts(used.center.empty() ? used.path : used.center) << ','
        << pts(control_local) << '\n';
  }
  std::printf("%s: driving frames %d, unusable control path %d\n", dir.c_str(), frames, bad);
  return 0;
}
