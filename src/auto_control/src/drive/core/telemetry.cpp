// Copied from src/cone_drive_test/src/core/telemetry.cpp (1113ML) — auto_control로 옮김
#include "auto_control/drive/core/telemetry.hpp"
#include "auto_control/drive/core/json_writer.hpp"
#include "auto_control/drive/core/mini_json.hpp"
#include <cmath>
#include <utility>

namespace auto_control::drive {

namespace {
void points(JsonWriter & w, const char * key, const std::vector<Vec2> & pts, std::size_t max_points) {
  w.key(key).begin_array();
  const std::size_t n = pts.size();
  const std::size_t m = std::min(n, max_points);
  for (std::size_t k = 0; k < m; ++k) {
    const std::size_t i = m <= 1 ? 0 : (k * (n - 1)) / (m - 1);   // 처음·끝 점 유지
    w.begin_array().value(pts[i].x, 3).value(pts[i].y, 3).end_array();
  }
  w.end_array();
}

// 상태·출발 점검 (모든 보기 공통)
void status_fields(JsonWriter & w, const TelemetryFrame & f) {
  w.key("t").value(f.t, 3).key("state").value(f.state).key("mode").value(f.mode).key("reason").value(f.reason);
  const auto & r = f.readiness;
  w.key("readiness").begin_object()
   .key("attitude_ok").value(r.attitude_ok).key("lane_model_ready").value(r.lane_model_ready)
   .key("yolo_model_ready").value(r.yolo_model_ready).key("vesc_connected").value(r.vesc_connected)
   .key("erpm_fresh").value(r.erpm_fresh).key("lane_fresh").value(r.lane_fresh).key("client_alive").value(r.client_alive);
  if (r.ir_model_used) w.key("ir_model_ready").value(r.ir_model_ready);
  if (r.imu_used) w.key("imu_calibrated").value(r.imu_calibrated);
  w.end_object();
  const auto & a = f.inspection;
  w.key("inspection").begin_object().key("attitude").begin_object()
   .key("status").value(a.attitude_status).key("height_m").value(a.height_m).key("roll_deg").value(a.roll_deg, 2)
   .key("pitch_down_deg").value(a.pitch_down_deg, 2).key("message").value(a.attitude_message).end_object()
   .key("models").begin_array();
  for (const auto & m : a.models)
    w.begin_object().key("name").value(m.name).key("status").value(m.status).key("stage").value(m.stage)
     .key("elapsed_s").value(m.elapsed_s, 1).key("message").value(m.message).end_object();
  w.end_array();
  if (!a.imu_status.empty())
    w.key("imu").begin_object().key("status").value(a.imu_status).key("message").value(a.imu_message).end_object();
  w.end_object();
  if (!f.stabilization.empty()) w.key("stabilization").value(f.stabilization);
}
}  // namespace

std::string telemetry_lite_json(const TelemetryFrame & f, std::size_t max_points) {
  JsonWriter w;
  w.begin_object();
  status_fields(w, f);
  w.key("lite").value(true);
  w.key("lane").begin_object();
  points(w, "path", f.lane_path, max_points);
  if (f.lane_age_s >= 0) w.key("age_s").value(f.lane_age_s, 2);
  w.end_object();
  w.key("plan").begin_object();
  points(w, "path", f.plan_path, max_points);
  w.key("mode").value(f.plan_mode).key("rollout_ok").value(f.rollout_ok).end_object();
  w.end_object();
  return w.str();
}

std::string telemetry_tesla_json(const TelemetryFrame & f, std::size_t max_points) {
  JsonWriter w;
  w.begin_object();
  status_fields(w, f);
  w.key("tesla").value(true);
  w.key("pose").begin_array().value(f.pose.x, 3).value(f.pose.y, 3).value(f.pose.yaw, 4).end_array();
  w.key("speed").value(f.vehicle.speed, 3).key("yaw_rate").value(f.yaw_rate, 4).key("steer_deg").value(f.vehicle.steer_deg, 2);
  points(w, "left", f.lane_left, max_points);
  points(w, "right", f.lane_right, max_points);
  points(w, "path", f.lane_path, max_points);
  points(w, "plan", f.plan_path, max_points);
  w.key("plan_mode").value(f.plan_mode);
  // 장애물: 계획이 쓰는 콘 메모리 (차량 좌표 [x, y])
  w.key("cones").begin_array();
  for (const auto & m : f.memory) w.begin_array().value(m.x, 3).value(m.y, 3).end_array();
  w.end_array();
  // 차량 검출: [x, y, 길이, 폭] (방향은 화면이 차선 방향으로 정함)
  bool light_seen = false;
  w.key("vehicles").begin_array();
  for (const auto & d : f.detections) {
    if (d.cls == "traffic_light") { light_seen = true; continue; }
    if (d.cls != "truck" && d.cls != "sedan") continue;
    w.begin_array().value(d.x, 3).value(d.y, 3).value(d.length, 3).value(d.width, 3).end_array();
  }
  w.end_array();
  w.key("lead").begin_object().key("active").value(f.lead.active).key("gap").value(f.lead.gap, 3).end_object();
  const char * signal = f.traffic.signal == TrafficSignal::Red ? "red" : f.traffic.signal == TrafficSignal::Green ? "green" : "none";
  w.key("traffic").begin_object().key("enabled").value(f.traffic_enabled).key("signal").value(signal)
   .key("light_seen").value(light_seen || f.traffic.signal != TrafficSignal::Unknown);
  // 앞범퍼 → 정지선 (m), 추적 중일 때만
  if (f.traffic.line_tracked && std::isfinite(f.traffic.line_m)) w.key("line_m").value(f.traffic.line_m, 3);
  w.key("stopping").value(f.traffic.committed).end_object();
  w.end_object();
  return w.str();
}

std::string telemetry_json(const TelemetryFrame & f, std::size_t max_points) {
  JsonWriter w;
  w.begin_object();
  status_fields(w, f);
  if (f.full) {
    const auto & v = f.vehicle;
    w.key("vehicle").begin_object().key("speed").value(v.speed, 3).key("target").value(v.target, 3)
     .key("steer_deg").value(v.steer_deg, 2).key("cte").value(v.cte, 4).key("duty").value(v.duty, 4).key("brake").value(v.brake, 2)
     .end_object();
    w.key("lane").begin_object();
    points(w, "left", f.lane_left, max_points);
    points(w, "right", f.lane_right, max_points);
    points(w, "path", f.lane_path, max_points);
    if (f.lane_age_s >= 0) w.key("age_s").value(f.lane_age_s, 2);
    w.end_object();
    w.key("plan").begin_object();
    points(w, "path", f.plan_path, max_points);
    w.key("mode").value(f.plan_mode).key("rollout_ok").value(f.rollout_ok).end_object();
    w.key("detections").begin_array();
    for (const auto & d : f.detections)
      w.begin_object().key("cls").value(d.cls).key("score").value(double(d.score), 2).key("x").value(d.x, 3).key("y").value(d.y, 3)
       .key("length").value(d.length, 3).key("width").value(d.width, 3).key("yaw").value(d.yaw, 3).end_object();
    w.end_array();
    w.key("memory_mode").value((long long)f.memory_mode);
    w.key("lock_m").value(f.lock_m);
    w.key("lon").begin_object().key("mode").value((long long)f.lon_mode).key("requested").value((long long)f.lon_mode_requested)
      .key("phase").value(f.lon_phase).end_object();
    w.key("traffic").begin_object().key("enabled").value(f.traffic_enabled).key("signal").value((long long)f.traffic.signal)
      .key("line").value(std::isfinite(f.traffic.line_m) ? f.traffic.line_m : -99.0).key("committed").value(f.traffic.committed)
      .key("holding").value(f.traffic.holding).key("cap").value(std::isfinite(f.traffic.cap) ? f.traffic.cap : -1.0)
      .key("red_pending").value(f.traffic.red_pending).key("passing").value(f.traffic.passing).end_object();
    w.key("lead").begin_object();
    w.key("active").value(f.lead.active);
    w.key("seen").value(f.lead.seen);
    w.key("holding").value(f.lead.holding);
    w.key("gap").value(f.lead.gap);
    w.key("speed").value(f.lead.lead_speed);
    w.key("cap").value(std::isfinite(f.lead.cap) ? f.lead.cap : -1.0);
    w.end_object();
    w.key("memory").begin_array();
    for (const auto & m : f.memory)
      w.begin_array().value(m.x, 3).value(m.y, 3).end_array();   // [x, y] (화면은 위치만 씀)
    w.end_array();
    w.key("stages").begin_array();
    for (const auto & s : f.stages) w.begin_object().key("name").value(s.stage).key("ms").value(s.avg_ms, 2).key("fps").value(s.fps, 1).end_object();
    w.end_array();
    w.key("usage").begin_object().key("cpu").value(f.usage.cpu_percent, 1).key("proc_cpu").value(f.usage.process_cpu_percent, 1)
     .key("mem").value(f.usage.mem_percent, 1).key("gpu");
    if (f.usage.gpu_percent) w.value(*f.usage.gpu_percent, 1); else w.null();
    w.end_object();
  }
  w.end_object();
  return w.str();
}

TcnTiming TunnelTcnTelemetry::update(const std::string & report, double received_sec) {
  TcnTiming timing;
  const auto parsed = parse_json(report);
  if (!parsed || parsed->kind != JsonValue::Object) return timing;
  const auto number_at = [&parsed](const char * key) -> std::optional<double> {
    const auto * value = parsed->get(key);
    if (value && value->kind == JsonValue::Number && std::isfinite(value->num) && value->num >= 0) return value->num;
    return std::nullopt;
  };
  timing = {number_at("inference_wall_ms"), number_at("processing_ms"), number_at("source_fps"), number_at("source_age_at_receive_ms")};
  const auto string_at = [](const JsonValue * object, const char * key) -> std::string {
    const auto * value = object ? object->get(key) : nullptr;
    return value && value->kind == JsonValue::String ? value->str : "";
  };
  const auto probability_at = [](const JsonValue * object, const char * key) -> std::optional<double> {
    const auto * value = object ? object->get(key) : nullptr;
    if (value && value->kind == JsonValue::Number && 0 <= value->num && value->num <= 1) return value->num;
    return std::nullopt;
  };
  const auto * scores = parsed->get("scores");
  const auto entry = probability_at(scores, "entry"), exit = probability_at(scores, "exit");
  if (!entry || !exit) return timing;
  const auto * event_info = parsed->get("event");
  auto event = string_at(event_info, "type");
  if (event != "entry" && event != "exit") event.clear();
  const auto * forced = event_info ? event_info->get("forced") : nullptr;
  samples_.push_back({received_sec, *entry, *exit, std::move(event), forced && forced->kind == JsonValue::Bool && forced->b});
  // A short overlap preserves 10 Hz reports when the SSE stream coalesces updates.
  if (samples_.size() > 16) samples_.pop_front();
  state_ = string_at(&*parsed, "state");
  status_ = string_at(&*parsed, "status");
  state_override_ = string_at(&*parsed, "state_override");
  threshold_ = probability_at(&*parsed, "threshold");
  return timing;
}

std::string TunnelTcnTelemetry::json(double now_sec) const {
  JsonWriter w;
  const char * status = samples_.empty() ? "WAITING" : "STALE";
  if (!samples_.empty() && now_sec - samples_.back().t <= 0.5) status = status_.c_str();
  w.begin_object().key("now").value(now_sec, 3).key("state").value(state_).key("status").value(status)
    .key("state_override").value(state_override_).key("threshold");
  if (threshold_) w.value(*threshold_); else w.null();
  w.key("samples").begin_array();
  for (const auto & s : samples_) {
    if (now_sec - s.t > 1.5) continue;
    w.begin_array().value(s.t, 3).value(s.entry).value(s.exit);
    if (!s.event.empty()) {
      w.value(s.event);
      if (s.forced) w.value(true);
    }
    w.end_array();
  }
  w.end_array().end_object();
  return w.str();
}

}  // namespace auto_control::drive
