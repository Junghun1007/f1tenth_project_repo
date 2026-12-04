#include "auto_control/drive/core/drive_events.hpp"

namespace auto_control::drive {

std::optional<std::string> DriveEvents::update(const TelemetryFrame & f, const std::string & lane_source) {
  std::optional<std::string> event;
  const auto fire = [&](const char * name) { if (!event) event = name; };
  const double v = f.vehicle.speed;
  const bool driving = f.state == "DRIVING" || f.state == "STOPPING";

  // 터널: 차선 입력이 바뀌는 순간 (처음 본 값은 기준으로만). 자율주행 중일 때만 알린다
  if (driving && !first_ && lane_source != source_) {
    if (lane_source == "IR") fire("TUNNEL ENTRY");
    else if (source_ == "IR") fire("TUNNEL EXIT");
  }
  source_ = lane_source;

  if (!driving) {   // 자율주행이 아닐 때는 정지·추종·회피 이벤트를 새로 시작한다
    red_stopped_ = lead_seen_ = avoiding_ = false;
  } else {
    // 신호: 빨간불 정지 유지 중 섰을 때, 그 뒤 정지가 풀리고 다시 움직일 때
    if (!red_stopped_ && f.traffic.committed && v < kStoppedMps) {
      red_stopped_ = true;
      fire("RED LIGHT STOP");
    } else if (red_stopped_ && !f.traffic.committed && v > kMovingMps) {
      red_stopped_ = false;
      fire("GREEN LIGHT GO");
    }
    // 회피: 중앙선 추종(center)·대체 경로가 아닌 계획으로 바뀌는 순간
    const bool avoiding = f.plan_mode != "center" && f.plan_mode != "fallback";
    if (avoiding && !avoiding_ && driving_ && f.t - avoid_last_t_ >= kAvoidGapS) {
      avoid_last_t_ = f.t;
      fire("AVOIDANCE START");
    }
    avoiding_ = avoiding;
    // 앞차: 찾은 순간 한 번, 그 차가 kLeadGoneS 동안 안 보이면 사라짐 (그 사이 다시 보여도 같은 차로 본다)
    if (f.lead.active) {
      lead_last_t_ = f.t;
      if (!lead_seen_) {
        lead_seen_ = true;
        fire("LEAD VEHICLE");
      }
    } else if (lead_seen_ && f.t - lead_last_t_ >= kLeadGoneS) {
      lead_seen_ = false;
      fire("LEAD VEHICLE LEFT");
    }
  }
  driving_ = driving;
  first_ = false;
  return event;
}

}  // namespace auto_control::drive
