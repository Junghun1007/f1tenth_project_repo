// 테슬라 프리뷰 이벤트: 텔레메트리 프레임이 바뀌는 순간을 찾아 이름(영어)을 붙인다. 이벤트마다 카메라 원본을 한 장 남긴다.
//  RED LIGHT STOP    빨간불로 정지선 앞에 섰다        GREEN LIGHT GO      그 뒤 초록불에 다시 출발했다
//  TUNNEL ENTRY      차선 입력이 RGB → IR             TUNNEL EXIT         IR → RGB
//  AVOIDANCE START   계획이 중앙선 추종에서 회피 경로로
//  STOPPED FOR LEAD  앞차 때문에 섰다                 LEAD VEHICLE LEFT   그 앞차가 사라졌다
#pragma once
#include <optional>
#include <string>
#include "auto_control/drive/core/telemetry.hpp"

namespace auto_control::drive {

class DriveEvents {
public:
  static constexpr double kStoppedMps = 0.05;   // 이보다 느리면 섰다고 본다
  static constexpr double kMovingMps = 0.15;    // 이보다 빠르면 다시 출발했다고 본다
  // f: full 텔레메트리, lane_source: "RGB" | "IR". 이번 프레임에 일어난 이벤트 (한 번에 하나)
  std::optional<std::string> update(const TelemetryFrame & f, const std::string & lane_source);

private:
  bool first_{true};
  std::string source_;
  bool driving_{false}, avoiding_{false};
  bool red_stopped_{false}, lead_stopped_{false};
};

}  // namespace auto_control::drive
