// 테슬라 프리뷰 이벤트: 텔레메트리 프레임이 바뀌는 순간을 찾아 이름(영어)을 붙인다. 이벤트마다 카메라 원본을 한 장 남긴다.
// 자율주행 중(DRIVING·STOPPING)에만 낸다: 수동 조종·대기 중에는 어떤 이벤트도, 사진도 없다.
//  RED LIGHT STOP    빨간불로 정지선 앞에 섰다        GREEN LIGHT GO      그 뒤 초록불에 다시 출발했다
//  TUNNEL ENTRY      차선 입력이 RGB → IR             TUNNEL EXIT         IR → RGB
//  AVOIDANCE START   계획이 중앙선 추종에서 회피 경로로 (직전 회피 이벤트 뒤 kAvoidGapS 안에는 다시 내지 않음)
//  LEAD VEHICLE      앞차를 처음 찾았다 (그 차가 사라질 때까지 다시 내지 않음)
//  LEAD VEHICLE LEFT 그 앞차가 kLeadGoneS 동안 안 보였다 (그 뒤에야 다음 앞차를 다시 알린다)
#pragma once
#include <optional>
#include <string>
#include "auto_control/drive/core/telemetry.hpp"

namespace auto_control::drive {

class DriveEvents {
public:
  static constexpr double kStoppedMps = 0.05;   // 이보다 느리면 섰다고 본다
  static constexpr double kMovingMps = 0.15;    // 이보다 빠르면 다시 출발했다고 본다
  static constexpr double kAvoidGapS = 2.0;     // 회피 이벤트 사이 최소 간격 (회피를 자주 오가도 사진이 계속 바뀌지 않게)
  static constexpr double kLeadGoneS = 1.0;     // 앞차가 이만큼 계속 없어야 사라졌다고 본다 (잠깐 놓친 것은 무시)
  // f: full 텔레메트리, lane_source: "RGB" | "IR". 이번 프레임에 일어난 이벤트 (한 번에 하나)
  std::optional<std::string> update(const TelemetryFrame & f, const std::string & lane_source);

private:
  bool first_{true};
  std::string source_;
  bool driving_{false}, avoiding_{false};
  bool red_stopped_{false}, lead_seen_{false};
  double lead_last_t_{-1e9};
  double avoid_last_t_{-1e9};
};

}  // namespace auto_control::drive
