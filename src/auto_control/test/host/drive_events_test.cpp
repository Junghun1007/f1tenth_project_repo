#include "check.hpp"
#include "auto_control/drive/core/drive_events.hpp"

using namespace auto_control::drive;

static TelemetryFrame driving(double v) {
  TelemetryFrame f;
  f.state = "DRIVING";
  f.plan_mode = "center";
  f.vehicle.speed = v;
  return f;
}

static std::string run(DriveEvents & e, const TelemetryFrame & f, const std::string & source = "RGB") {
  const auto event = e.update(f, source);
  return event ? *event : "";
}

TEST(red_light_stop_then_green_go) {
  DriveEvents e;
  auto f = driving(1.0);
  CHECK(run(e, f) == "");
  f.traffic.committed = true;
  CHECK(run(e, f) == "");                        // 아직 감속 중
  f.vehicle.speed = 0.0;
  CHECK(run(e, f) == "RED LIGHT STOP");
  CHECK(run(e, f) == "");                        // 한 번만
  f.traffic.committed = false;
  CHECK(run(e, f) == "");                        // 초록불이지만 아직 서 있음
  f.vehicle.speed = 0.4;
  CHECK(run(e, f) == "GREEN LIGHT GO");
  CHECK(run(e, f) == "");
}

TEST(tunnel_entry_and_exit_follow_the_lane_source) {
  DriveEvents e;
  const auto f = driving(1.0);
  CHECK(run(e, f, "IR") == "");                  // 처음 본 값은 기준
  CHECK(run(e, f, "RGB") == "TUNNEL EXIT");
  CHECK(run(e, f, "IR") == "TUNNEL ENTRY");
  CHECK(run(e, f, "IR") == "");
}

TEST(avoidance_start_only_when_leaving_centre_following) {
  DriveEvents e;
  auto f = driving(1.0);
  CHECK(run(e, f) == "");
  f.plan_mode = "lane";
  CHECK(run(e, f) == "AVOIDANCE START");
  f.plan_mode = "free";
  CHECK(run(e, f) == "");                        // 회피 중 계획 종류만 바뀜
  f.plan_mode = "center";
  CHECK(run(e, f) == "");
  f.plan_mode = "lane-tight";
  CHECK(run(e, f) == "AVOIDANCE START");
}

TEST(stopped_for_lead_then_lead_left) {
  DriveEvents e;
  auto f = driving(0.8);
  f.lead.active = true;
  CHECK(run(e, f) == "");
  f.lead.holding = true;
  f.vehicle.speed = 0.0;
  CHECK(run(e, f) == "STOPPED FOR LEAD");
  f.lead.holding = false;
  f.vehicle.speed = 0.6;                          // 앞차를 따라 출발
  CHECK(run(e, f) == "");
  f.lead.active = false;                          // 앞차가 도로를 벗어남
  CHECK(run(e, f) == "LEAD VEHICLE LEFT");
  CHECK(run(e, f) == "");
}

TEST(no_drive_events_while_not_driving) {
  DriveEvents e;
  auto f = driving(0.0);
  f.state = "READY";
  f.traffic.committed = true;
  f.lead.active = f.lead.holding = true;
  f.plan_mode = "lane";
  CHECK(run(e, f) == "");
  CHECK(run(e, f) == "");
}
