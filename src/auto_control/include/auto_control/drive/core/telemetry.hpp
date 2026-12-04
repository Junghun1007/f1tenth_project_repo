// Copied from src/cone_drive_test/include/cone_drive_test/core/telemetry.hpp (1113ML) — auto_control로 옮김
// 브라우저 텔레메트리 JSON (web/app.js와 같은 필드). full=false면 상태·점검만 (프리뷰 꺼짐)
#pragma once
#include "auto_control/drive/core/lead_follower.hpp"
#include "auto_control/drive/core/traffic_stop.hpp"
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>
#include "auto_control/drive/core/drive_state.hpp"
#include "auto_control/drive/core/stage_stats.hpp"
#include "auto_control/drive/core/system_monitor.hpp"
#include "auto_control/drive/core/types.hpp"

namespace auto_control::drive {

struct InspectionModel { std::string name, status, stage, message; double elapsed_s{0}; };
struct InspectionInfo {
  std::string attitude_status{"WAITING"}, attitude_message;
  double height_m{0}, roll_deg{0}, pitch_down_deg{0};
  std::vector<InspectionModel> models;
  std::string imu_status, imu_message;   // IMU 영상 안정화 보정: "PASS"/"CALIBRATING", 안정화를 안 쓰면 빈 문자열
};
struct VehicleInfo { double speed{0}, target{0}, steer_deg{0}, cte{0}, duty{0}, brake{0}; };
struct DetectionInfo { std::string cls; float score{0}; double x{0}, y{0}, length{0}, width{0}, yaw{0}; };
struct MemoryInfo { double x{0}, y{0}; bool confirmed{false}; std::uint32_t id{0}; };

struct TelemetryFrame {
  bool full{true};
  double t{0};
  std::string state, mode, reason;
  Readiness readiness;
  InspectionInfo inspection;
  std::string stabilization;   // IMU 영상 안정화 적용률 (비어 있으면 보내지 않음: auto_control은 camera_driver가 안정화)
  VehicleInfo vehicle;
  Pose2 pose;            // odom 좌표 앞차축 (차선·경로 점의 기준)
  double yaw_rate{0};    // 영점 뺀 요레이트 (rad/s)
  std::vector<Vec2> lane_left, lane_right, lane_path, plan_path;
  double lane_age_s{-1};   // 마지막으로 받아들인 차선 뒤 경과 시간 (s). <0 = 차선 없음
  std::string plan_mode{"center"};
  bool rollout_ok{true};
  std::vector<DetectionInfo> detections;
  std::vector<MemoryInfo> memory;
  int memory_mode{0};
  double lock_m{0};
  LeadState lead;   // 차량 추종 상태
  TrafficState traffic;   // 신호등 정지 상태
  bool traffic_enabled{false};
  int lon_mode{1};          // 실제 적용 중인 종방향 모드 (1 staged, 2 duty-only)
  int lon_mode_requested{1};
  std::string lon_phase;   // 모드 2: 남은 경로 고정 거리 (m)
  std::vector<StageStats::Row> stages;
  SystemUsage usage;
};

std::string telemetry_json(const TelemetryFrame & f, std::size_t max_points = 40);
// 라이트 보기: 상태·출발 점검 + 중앙 경로·회피 경로만 (차선 검출점·콘·속도·통계·사용률 없음). f는 full로 만든 프레임
std::string telemetry_lite_json(const TelemetryFrame & f, std::size_t max_points = 20);
// 테슬라 프리뷰: 상태·출발 점검 + 위치(odom)·속도·조향, 차선 양쪽·중앙, 계획 경로, 장애물(콘 메모리)·차량 위치,
// 선행차 추종, 정지선 거리·신호 (신호등 위치는 화면이 정지선·차선으로 계산). f는 full로 만든 프레임
std::string telemetry_tesla_json(const TelemetryFrame & f, std::size_t max_points = 24);

// TCN 결과 한 건의 연산 시간 (tunnel_tcn_test 보고: inference_wall_ms, processing_ms, source_fps, source_age_at_receive_ms)
struct TcnTiming {
  std::optional<double> infer_ms, processing_ms, source_fps, source_age_ms;
};

class TunnelTcnTelemetry {
public:
  TcnTiming update(const std::string & report, double received_sec);
  std::string json(double now_sec) const;

private:
  struct Sample {
    double t, entry, exit;
    std::string event;
    bool forced;
  };
  std::deque<Sample> samples_;
  std::string state_, status_, state_override_;
  std::optional<double> threshold_;
};

}  // namespace auto_control::drive
