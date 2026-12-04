// auto_control 주행 컴포넌트 (cone_drive_test/src/drive_node.cpp에서 시작).
// 카메라·BEV·차선 컨테이너(bev_processor_container)에 함께 로드해 영상·깊이·차선 결과를 복사 없이 받는다.
//   차선: line_detactor LaneResult (intra-process) → ControlLoop (콘 기억·회피·신호등·추종·duty_only·상태기계)
//   검출: camera_driver 직접 전달 NV12 → YOLOX → 신호등 색, CAM_A 정렬 깊이 → 콘·차량 위치
//   출력: <ns>/auto_drive/auto/{duty,brake_current,servo_position} → safety_node (vesc/*의 유일한 발행자)
//   웹: http://<jetson-ip>:8765 (SSE 텔레메트리, BEV·카메라 MJPEG, 명령·파라미터)
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_event.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <line_detactor_msgs/msg/lane_result.hpp>
#include <bev_handoff/direct_bev_handoff.hpp>
#include <bev_handoff/direct_camera_handoff.hpp>
#include <bev_handoff/device_frame_handoff.hpp>
#include <bev_handoff/direct_obstacle_handoff.hpp>
#include <bev_handoff/imu_calibration_status.hpp>
#include <bev_handoff/ir_camera_settings.hpp>
#include <bev_handoff/lane_control_hints.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <cctype>
#include <csignal>
#include <cstdlib>
#include <ctime>
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <limits>
#include <optional>
#include <regex>
#include <sstream>
#include "auto_control/drive/core/control_loop.hpp"
#include "auto_control/drive/core/drive_events.hpp"
#include "auto_control/drive/core/json_writer.hpp"
#include "auto_control/drive/core/lane_input.hpp"
#include "auto_control/drive/core/lane_model_status.hpp"
#include "auto_control/drive/core/system_monitor.hpp"
#include "auto_control/drive/core/telemetry.hpp"
#include "auto_control/drive/runtime/detector.hpp"
#include "auto_control/drive/runtime/web_server.hpp"

using namespace std::chrono_literals;
namespace acd = auto_control::drive;

namespace auto_control {

namespace {
double steady_sec(std::chrono::steady_clock::time_point t) { return std::chrono::duration<double>(t.time_since_epoch()).count(); }
std::string home() { return std::getenv("HOME") ? std::getenv("HOME") : "/tmp"; }
std::string json_escape(const std::string & s) {
  std::string o;
  for (char c : s) { if (c == '"' || c == '\\') o += '\\'; if (static_cast<unsigned char>(c) >= 0x20) o += c; }
  return o;
}
bool is_tcn_param(const std::string & name) { return name.rfind("tcn.", 0) == 0; }

// ROS 파라미터 값 → YAML 스칼라/목록 (녹화 폴더의 ros_params.yaml·param_changes.csv용)
std::string param_yaml(const rclcpp::ParameterValue & v) {
  using T = rclcpp::ParameterType;
  const auto str = [](const std::string & x) { return "\"" + json_escape(x) + "\""; };
  const auto num = [](double d) {
    if (std::isnan(d)) return std::string(".nan");
    if (std::isinf(d)) return std::string(d > 0 ? ".inf" : "-.inf");
    std::ostringstream o;
    o << std::setprecision(17) << d;
    auto t = o.str();
    if (t.find_first_of(".e") == std::string::npos) t += ".0";   // 정수처럼 보여도 실수로 다시 읽히게
    return t;
  };
  const auto list = [](const auto & xs, const auto & one) {
    std::string o = "[";
    for (std::size_t i = 0; i < xs.size(); ++i) o += (i ? ", " : "") + one(xs[i]);
    return o + "]";
  };
  switch (v.get_type()) {
    case T::PARAMETER_BOOL: return v.get<bool>() ? "true" : "false";
    case T::PARAMETER_INTEGER: return std::to_string(v.get<std::int64_t>());
    case T::PARAMETER_DOUBLE: return num(v.get<double>());
    case T::PARAMETER_STRING: return str(v.get<std::string>());
    case T::PARAMETER_BYTE_ARRAY: return list(v.get<std::vector<std::uint8_t>>(), [](std::uint8_t b) { return std::to_string(b); });
    case T::PARAMETER_BOOL_ARRAY: return list(v.get<std::vector<bool>>(), [](bool b) { return std::string(b ? "true" : "false"); });
    case T::PARAMETER_INTEGER_ARRAY: return list(v.get<std::vector<std::int64_t>>(), [](std::int64_t i) { return std::to_string(i); });
    case T::PARAMETER_DOUBLE_ARRAY: return list(v.get<std::vector<double>>(), num);
    case T::PARAMETER_STRING_ARRAY: return list(v.get<std::vector<std::string>>(), str);
    default: return "~";
  }
}

std::string csv_field(const std::string & s) {   // 쉼표·따옴표가 있어도 한 칸으로
  if (s.find_first_of(",\"\n") == std::string::npos) return s;
  std::string o = "\"";
  for (char c : s) { if (c == '"') o += '"'; o += c; }
  return o + "\"";
}

std::string number_text(double d) { std::ostringstream o; o << std::setprecision(10) << d; return o.str(); }

std::string camera_exposure_json() {
  acd::JsonWriter w;
  const auto now = std::chrono::steady_clock::now();
  auto reading = [&](const std::shared_ptr<const bev_handoff::CameraExposureObservation> & obs, bool live) {
    w.key("ms");
    if (obs && obs->exposure_us > 0) w.value(obs->exposure_us / 1000.0, 3); else w.null();
    w.key("iso");
    if (obs && obs->iso > 0) w.value(static_cast<long long>(obs->iso)); else w.null();
    if (live) w.key("stale").value(obs && (now < obs->captured_at || now - obs->captured_at > 750ms));
  };
  auto stereo = [&](const char * key, const auto & obs) {
    w.key(key).begin_object();
    reading(obs, true);
    w.end_object();
  };
  const auto rgb_mode = bev_handoff::latestRgbExposureControl();
  const char * mode = "auto";
  switch (rgb_mode) {
    case bev_handoff::RgbExposureControl::automatic: break;
    case bev_handoff::RgbExposureControl::manual: mode = "manual"; break;
    case bev_handoff::RgbExposureControl::restoring: mode = "restoring"; break;
    case bev_handoff::RgbExposureControl::auto_pending: mode = "auto_pending"; break;
    case bev_handoff::RgbExposureControl::fixed_iso: mode = "fixed_iso"; break;
  }
  w.begin_object().key("rgb").begin_object().key("mode").value(mode);
  reading(bev_handoff::latestCameraExposure(false), true);
  w.end_object().key("rgb_startup").begin_object();
  reading(bev_handoff::rgbStartupExposure(), false);
  w.end_object();
  stereo("ir_left", bev_handoff::latestCameraExposure(true));
  stereo("ir_right", bev_handoff::latestRightIrExposure());
  w.key("ir_flood");
  if (const auto intensity = bev_handoff::latestIrFloodIntensity()) w.value(*intensity, 2); else w.null();
  w.end_object();
  return w.str();
}
}  // namespace

class AutoDriveNode : public rclcpp::Node {
  using ForceIr = std_srvs::srv::SetBool;

public:
  static double as_number(const rclcpp::Parameter & p) {   // 실수·정수·bool 모두 숫자로 (YAML에 1, 1.0, true 어느 쪽으로 써도 됨)
    switch (p.get_type()) {
      case rclcpp::ParameterType::PARAMETER_DOUBLE: return p.as_double();
      case rclcpp::ParameterType::PARAMETER_INTEGER: return double(p.as_int());
      case rclcpp::ParameterType::PARAMETER_BOOL: return p.as_bool() ? 1.0 : 0.0;
      default: throw std::invalid_argument("parameter '" + p.get_name() + "' must be a number");
    }
  }

  explicit AutoDriveNode(const rclcpp::NodeOptions & options) : Node("auto_drive", options) {
    acd::register_params(registry_);
    rcl_interfaces::msg::ParameterDescriptor any_number;
    any_number.dynamic_typing = true;
    for (const auto & p : registry_.list()) declare_parameter(p.name, rclcpp::ParameterValue(p.value), any_number);
    std::map<std::string, double> start;
    for (const auto & p : registry_.list()) start[p.name] = as_number(get_parameter(p.name));
    const auto applied = registry_.apply(start);
    if (!applied.first) throw std::invalid_argument("parameter file: " + applied.second);
    // 서보 센터는 수동 주행과 같이 쓰는 값: 마지막으로 저장한 파일 값이 YAML보다 우선
    if (std::ifstream f(servo_center_path()); f) {
      double v = 0.0;
      if (f >> v && std::isfinite(v)) registry_.apply({{"drive.servo_center", v}});
    }

    const auto share = ament_index_cpp::get_package_share_directory("auto_control");
    const auto mode = declare_parameter<std::string>("mode", "drive");
    if (mode != "detect" && mode != "drive") throw std::invalid_argument("mode must be detect or drive");
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    rc_.boundary_return = declare_parameter<bool>("boundary_return", false, startup_only);
    rc_.wheelbase = declare_parameter<double>("vehicle.wheelbase_m", 0.33);
    rc_.wheel_diameter_m = declare_parameter<double>("vehicle.wheel_diameter_m", 0.1095);
    rc_.motor_pole_pairs = int(declare_parameter<int>("vehicle.motor_pole_pairs", 2));
    rc_.motor_pinion_teeth = int(declare_parameter<int>("vehicle.motor_pinion_teeth", 13));
    rc_.spur_gear_teeth = int(declare_parameter<int>("vehicle.spur_gear_teeth", 54));
    rc_.differential_pinion_teeth = int(declare_parameter<int>("vehicle.differential_pinion_teeth", 13));
    rc_.differential_ring_teeth = int(declare_parameter<int>("vehicle.differential_ring_teeth", 37));
    rc_.erpm_direction_sign = declare_parameter<double>("vehicle.erpm_direction_sign", 1.0);
    rc_.speed_scale_correction = declare_parameter<double>("vehicle.speed_scale_correction", 1.0);
    rc_.steering.max_steer_rad = declare_parameter<double>("vehicle.maximum_steering_deg", 30.0) * M_PI / 180.0;
    rc_.steering.servo_left = declare_parameter<double>("vehicle.servo_left", 1.0);
    rc_.steering.servo_center = registry_.get("drive.servo_center");
    rc_.steering.servo_right = declare_parameter<double>("vehicle.servo_right", 0.0);
    rc_.steering.inverted = declare_parameter<bool>("vehicle.steering_servo_inverted", true);
    camera_yaw_deg_ = declare_parameter<double>("camera.yaw_deg", 0.0);
    // 웹 단계별 연산의 목표 FPS (launch가 camera_config.yaml·perception.yaml 값을 넘김)
    target_rgb_fps_ = declare_parameter<double>("camera.sensor_fps", 60.0);
    target_imu_hz_ = declare_parameter<double>("camera.imu_rate_hz", 200.0);
    target_depth_fps_ = declare_parameter<double>("camera.depth_fps", 30.0);
    // camera_driver의 1.25배 확대는 BEV에서만 쓰는 가상 확대다. bev_processor가 공유하는 fx·fy는 확대 영상 기준이고
    // YOLO가 받는 원본 NV12는 확대 전이므로 fx·fy를 이 값으로 나눠 쓴다 (cx·cy는 확대 중심이라 그대로, cone_drive_test와 같음)
    fixed_view_zoom_ = declare_parameter<double>("camera.fixed_view_zoom", 1.25);
    if (!(fixed_view_zoom_ >= 1.0 && fixed_view_zoom_ <= 3.0)) throw std::invalid_argument("camera.fixed_view_zoom must be 1..3");
    rc_.camera.roi_height_ratio = registry_.get("yolo.roi_height_percent") / 100.0;

    models_.yolo_model = declare_parameter<std::string>("model.yolo_path", share + "/models/multiclass_yolox_tiny_512x320_holdout10.onnx");
    const auto cache = declare_parameter<std::string>("model.engine_cache_dir", home() + "/.cache/auto_control");
    std::filesystem::create_directories(cache);
    models_.yolo_precision = declare_parameter<std::string>("model.yolo_precision", "fp16");
    models_.yolo_backend = declare_parameter<std::string>("model.yolo_backend", "TENSORRT");   // CPU: 개발 PC 확인용
    models_.yolo_engine_cache = cache + "/yolo_" + models_.yolo_precision + ".engine";
    const std::array<std::string, 3> seg_precisions{"fp32", "fp16", "int8"};
    for (std::size_t i = 0; i < seg_models_.size(); ++i) {
      const auto & precision = seg_precisions[i];
      seg_models_[i] = {
        declare_parameter<std::string>("model.seg_" + precision + "_path",
          share + "/models/yolo11n_seg_rotation." + precision + ".onnx"),
        cache + "/yolo11n_seg_rotation." + precision, precision};
    }
    params_save_path_ = declare_parameter<std::string>("params_save_path", cache + "/auto_drive_saved.yaml");
    camera_reset_path_ = declare_parameter<std::string>("camera_reset_path", "");
    camera_reset_vesc_required_ = declare_parameter<bool>("camera_reset_vesc_required", true);
    lane_model_node_ = declare_parameter<std::string>("inspection.lane_model_node", "line_detactor");
    // 웹 lane.model (RGB·IR 공통) 번호별 {RGB 모델, IR 모델}. 기존 모델 경로·방식은 launch가 넘긴다.
    // 경로가 비면 그 검출기는 실행 때 모델을 유지한다 (터널 끔이면 IR 검출기가 없다).
    const auto rgb_baseline = declare_parameter<std::string>("model.lane_baseline_path", "");
    const auto rgb_baseline_precision = declare_parameter<std::string>("model.lane_baseline_precision", "");
    const auto v5 = declare_parameter<std::string>("model.lane_v5_path",
      share + "/models/fast_scnn_stop_line_v5_120x300_batch_1.int8.qdq.onnx");
    const auto c3_int8 = declare_parameter<std::string>("model.lane_c3_int8_path",
      share + "/models/lane_c3_120x300.int8.qdq.onnx");
    const auto c3_fp32 = declare_parameter<std::string>("model.lane_c3_fp32_path", share + "/models/lane_c3_120x300.onnx");
    const auto ir_baseline = declare_parameter<std::string>("model.ir_lane_baseline_path", "");
    const auto ir_baseline_precision = declare_parameter<std::string>("model.ir_lane_baseline_precision", "");
    lane_models_ = {{
      {rgb_baseline, rgb_baseline_precision, ir_baseline, ir_baseline_precision},
      {v5, "int8", ir_baseline, ir_baseline_precision},
      {c3_int8, "int8", c3_int8, "int8"},
      {c3_fp32, "fp32", c3_fp32, "fp32"}}};
    tunnel_enabled_ = declare_parameter<bool>("tunnel.enabled", false);
    publish_tunnel_runtime_settings();
    ir_model_nodes_ = declare_parameter<std::vector<std::string>>("inspection.ir_model_nodes",
                                                                   std::vector<std::string>{"ir_line_detactor", "tunnel_tcn_test"});

    loop_ = std::make_unique<acd::ControlLoop>(mode == "drive" ? acd::DriveMode::Drive : acd::DriveMode::Detect, rc_);
    loop_->set_model_status(0, {"차선 (line_detactor)", "WAITING", "", "", 0});
    if (tunnel_enabled_) loop_->set_model_status(2, {"터널 IR 차선", "WAITING", "", "", 0});
    // 콘 관측 기록: <log.dir>/cone_obs_<시각>.csv, 주행 시작마다 새 파일 (분석: tools/analyze_cone_obs.py)
    cone_log_enabled_ = declare_parameter<bool>("log.cone_observations", true);
    log_dir_ = declare_parameter<std::string>("log.dir", "");
    if (log_dir_.empty()) log_dir_ = home() + "/auto_control_data";
    if (cone_log_enabled_)
      loop_->on_cone_log = [this](const std::vector<acd::ConeLogRow> & rows) {
        std::lock_guard<std::mutex> l(cone_log_m_);
        if (!cone_log_) return;
        auto & o = *cone_log_;
        for (const auto & r : rows)
          o << r.t_rgb << ',' << r.t_depth << ',' << r.t_pose << ',' << r.id << ',' << r.class_id << ',' << r.local_x << ',' << r.local_y << ','
            << r.front_x << ',' << r.front_y << ',' << r.range << ',' << r.bearing << ',' << r.pose_x << ',' << r.pose_y << ',' << r.pose_yaw << ','
            << r.speed << ',' << r.yaw_rate << ',' << r.gyro_bias << ',' << r.world_x << ',' << r.world_y << ',' << r.mem_x << ',' << r.mem_y << ','
            << r.hits << '\n';
        o.flush();
      };
    detect_ = std::make_unique<acd::DetectWorker>(*loop_);
    apply_settings();

    // ---- 출력 (safety_node로) ----
    const auto command_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    const auto state_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    // 콜백 그룹: 멀티스레드 컨테이너에서 서로 기다리지 않게 나눈다
    //   imu      400 Hz 요레이트 (오도메트리 락만 씀 → 회피 계획 중에도 바로 처리)
    //   vehicle  ERPM·VESC·안전 전환·조이스틱 (제어 락을 잠깐 잡음)
    //   control  차선 결과 → 계획·제어, 감시 타이머 (순서 보장)
    //   status   시작 측정·모델 상태·터널 상태, 카메라 장착값 대기
    //   web      텔레메트리 JSON
    auto group = [this] { return create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive); };
    imu_group_ = group(); vehicle_group_ = group(); control_group_ = group(); status_group_ = group(); web_group_ = group();
    auto in = [](const rclcpp::CallbackGroup::SharedPtr & g) { rclcpp::SubscriptionOptions o; o.callback_group = g; return o; };
    // 컨테이너가 intra-process를 켜도 래치(transient_local) 구독은 intra-process로 받을 수 없다 → 이 구독만 끈다
    auto latched_in = [&in](const rclcpp::CallbackGroup::SharedPtr & g) {
      auto o = in(g);
      o.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      return o;
    };
    const auto vehicle = in(vehicle_group_), vehicle_latched = latched_in(vehicle_group_);
    const auto control = in(control_group_), status_latched = latched_in(status_group_);
    refit_pub_ = create_publisher<std_msgs::msg::String>(
      declare_parameter<std::string>("topics.refit_request", "/bev_processor/refit_request"), rclcpp::QoS(1).reliable());
    duty_pub_ = create_publisher<std_msgs::msg::Float32>(declare_parameter<std::string>("topics.auto_duty", "auto_drive/auto/duty"), command_qos);
    brake_pub_ = create_publisher<std_msgs::msg::Float32>(declare_parameter<std::string>("topics.auto_brake_current", "auto_drive/auto/brake_current"), command_qos);
    servo_pub_ = create_publisher<std_msgs::msg::Float32>(declare_parameter<std::string>("topics.auto_servo_position", "auto_drive/auto/servo_position"), command_qos);
    request_pub_ = create_publisher<std_msgs::msg::String>(declare_parameter<std::string>("topics.handover_request", "auto_drive/handover/request"),
                                                           rclcpp::QoS(rclcpp::KeepLast(5)).reliable());
    // ---- 차량 입력 ----
    erpm_sub_ = create_subscription<std_msgs::msg::Int32>(declare_parameter<std::string>("topics.measured_erpm", "vesc/measured_erpm"), command_qos,
      [this](std_msgs::msg::Int32::ConstSharedPtr m) { on_uart_erpm(m->data); }, vehicle);
    // 새 경로 (erpm_source:=can): VESC CAN 상태 메시지의 수신 시각이 찍힌 ERPM. 비어 있으면 기존 UART만 쓴다.
    // 둘 다 들어오면 CAN을 쓰고, CAN이 erpm.can_fallback_sec 넘게 끊기면 UART로 넘어간다 (같은 ERPM을 두 번 넣지 않음)
    const auto erpm_stamped_topic = declare_parameter<std::string>("topics.measured_erpm_stamped", "");
    can_fallback_sec_ = declare_parameter<double>("erpm.can_fallback_sec", 0.2);
    if (!std::isfinite(can_fallback_sec_) || can_fallback_sec_ <= 0.0) throw std::invalid_argument("erpm.can_fallback_sec must be positive");
    if (!erpm_stamped_topic.empty()) {
      erpm_stamped_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(erpm_stamped_topic, rclcpp::SensorDataQoS(),
        [this](geometry_msgs::msg::Vector3Stamped::ConstSharedPtr m) { on_can_erpm(*m); }, vehicle);
      RCLCPP_INFO(get_logger(), "ERPM source: CAN %s (UART fallback after %.2f s)", erpm_stamped_topic.c_str(), can_fallback_sec_);
    }
    connected_sub_ = create_subscription<std_msgs::msg::Bool>(declare_parameter<std::string>("topics.vesc_connected", "vesc/connected"), state_qos,
      [this](std_msgs::msg::Bool::ConstSharedPtr m) { loop_->on_vesc_connected(m->data, acd::now_sec()); }, vehicle_latched);
    mode_sub_ = create_subscription<std_msgs::msg::String>(declare_parameter<std::string>("topics.handover_mode", "auto_drive/handover/mode"), state_qos,
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        loop_->on_handover_mode(m->data, acd::now_sec());
        std::lock_guard<std::mutex> l(status_m_);
        handover_mode_ = m->data;
      }, vehicle_latched);
    // 조이스틱 버튼 (8BitDo SDL 배치, vehicle_bringup/config/controller_keymap.yaml): A=주행 시작, B=Refit, X=정지.
    // X는 safety_node에서도 제동 → MANUAL 전환을 한다 (여기서는 주행 상태기계도 정지로)
    joy_start_button_ = int(declare_parameter<int>("joy.start_button", 0));
    joy_refit_button_ = int(declare_parameter<int>("joy.refit_button", 1));
    joy_stop_button_ = int(declare_parameter<int>("joy.stop_button", 2));
    joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(declare_parameter<std::string>("topics.joy", "joy"), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Joy::ConstSharedPtr m) { on_joy(*m); }, vehicle);
    // IMU (camera_driver IMU 브리지, 카메라 좌표 자이로) → 차량 요레이트 (오도메트리)
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(declare_parameter<std::string>("topics.imu", "/camera/imu"),
      rclcpp::SensorDataQoS().keep_last(20), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { on_imu(*m); }, in(imu_group_));

    // ---- 차선 ----
    const auto lane_topic = declare_parameter<std::string>("topics.lane_result", "/line_detactor/result");
    const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
    if (tunnel_enabled_) {   // 터널 선택기가 카메라별 결과를 따로 낸다 (/rgb, /ir)
      lane_sub_ = create_subscription<line_detactor_msgs::msg::LaneResult>(lane_topic + "/rgb", sensor_qos,
        [this](line_detactor_msgs::msg::LaneResult::ConstSharedPtr m) { on_lane(*m, acd::LaneSource::RGB); }, control);
      ir_lane_sub_ = create_subscription<line_detactor_msgs::msg::LaneResult>(lane_topic + "/ir", sensor_qos,
        [this](line_detactor_msgs::msg::LaneResult::ConstSharedPtr m) { on_lane(*m, acd::LaneSource::IR); }, control);
      tunnel_sub_ = create_subscription<std_msgs::msg::String>(declare_parameter<std::string>("topics.tunnel_state", "/tunnel/state"), state_qos,
        [this](std_msgs::msg::String::ConstSharedPtr m) { on_tunnel_state(m->data); }, status_latched);
      auto tcn_options = in(web_group_);
      tcn_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      tcn_sub_ = create_subscription<std_msgs::msg::String>("/tunnel_tcn/result", rclcpp::QoS(10).reliable(),
        [this](std_msgs::msg::String::ConstSharedPtr m) {
          const double t = acd::now_sec();
          const auto timing = tcn_telemetry_.update(m->data, t - t_start_);
          auto & stats = loop_->stats();   // TCN 보고는 추론마다 한 번 (10 Hz)
          if (timing.infer_ms) stats.record("tcn_infer", t, t + *timing.infer_ms * 1e-3);
          if (timing.processing_ms) stats.record("tcn_proc", t, t + *timing.processing_ms * 1e-3);
          if (timing.source_age_ms) stats.record("tcn_age", t - *timing.source_age_ms * 1e-3, t);
          if (timing.source_fps) { tcn_source_fps_ = *timing.source_fps; tcn_source_t_ = t; }
        }, tcn_options);
      rclcpp::PublisherOptions tcn_publisher_options;
      tcn_publisher_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      tcn_tuning_pub_ = create_publisher<std_msgs::msg::String>("/tunnel/tcn_tuning", state_qos, tcn_publisher_options);
      publish_tcn_tuning();
      force_ir_sub_ = create_subscription<std_msgs::msg::Bool>("/tunnel/force_ir_enabled", state_qos,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) { force_ir_enabled_.store(m->data); }, status_latched);
      force_ir_client_ = create_client<ForceIr>("/tunnel/set_force_ir");
      // 터널 안 웹 "BEV 원본": RGB BEV 대신 IR BEV (shared_ir_bev, mono8 120×300). 켰을 때만 1/15 s 복사
      ir_bev_sub_ = create_subscription<sensor_msgs::msg::Image>(declare_parameter<std::string>("topics.ir_bev_image", "/camera/image_bev_ir"),
        sensor_qos, [this](sensor_msgs::msg::Image::ConstSharedPtr m) { on_ir_bev(*m); }, in(status_group_));
    } else {
      lane_sub_ = create_subscription<line_detactor_msgs::msg::LaneResult>(lane_topic, sensor_qos,
        [this](line_detactor_msgs::msg::LaneResult::ConstSharedPtr m) { on_lane(*m, acd::LaneSource::RGB); }, control);
    }

    // ---- 출발 전 점검: 카메라 자세(bev_processor 시작 측정), 모델 상태 ----
    startup_sub_ = create_subscription<std_msgs::msg::String>(declare_parameter<std::string>("topics.startup_status", "/bev_processor/startup_status"),
      state_qos, [this](std_msgs::msg::String::ConstSharedPtr m) { on_startup_status(m->data); }, status_latched);
    lane_model_sub_ = create_subscription<std_msgs::msg::String>("/" + lane_model_node_ + "/model_status", state_qos,
      [this](std_msgs::msg::String::ConstSharedPtr m) { on_model_status(0, "차선 (line_detactor)", m->data); }, status_latched);
    if (tunnel_enabled_)
      for (std::size_t i = 0; i < ir_model_nodes_.size(); ++i) {
        ir_model_status_.push_back("WAITING");
        ir_model_subs_.push_back(create_subscription<std_msgs::msg::String>("/" + ir_model_nodes_[i] + "/model_status", state_qos,
          [this, i](std_msgs::msg::String::ConstSharedPtr m) { on_ir_model_status(i, m->data); }, status_latched));
      }

    // ---- 웹 ----
    acd::WebCallbacks cb;
    cb.start = [this] { return start_drive(acd::now_sec()); };
    cb.force_ir = [this](bool enabled) { return request_force_ir(enabled); };
    cb.stop = [this] { loop_->request_stop("stop button", acd::now_sec()); };
    // Refit: 정지(주행 중이면 먼저 세움) → 실시간 깊이로 카메라 높이·기울기 다시 측정(bev_processor) → BEV·영상 안정화 기준 갱신,
    // 끝나면 콘·차량 기억을 모두 비운다 (실패해도 이전 보정 유지 + 기억 비움)
    cb.refit = [this] { return request_refit(acd::now_sec()); };
    cb.camera_reset = [this] { return request_camera_reset(); };
    cb.mode = [this](const std::string & m) {
      if (m != "drive" && m != "detect") return acd::Reply{false, "mode must be drive or detect"};
      return loop_->request_mode(m == "drive" ? acd::DriveMode::Drive : acd::DriveMode::Detect, acd::now_sec());
    };
    cb.params = [this](const std::map<std::string, double> & c) { return apply_tuning(c); };
    cb.params_save = [this] {
      std::unique_lock<std::mutex> lock(tuning_m_, std::try_to_lock);
      if (!lock) return acd::Reply{false, "파라미터 적용 중입니다"};
      std::ofstream out(params_save_path_);
      out << registry_.to_yaml("auto_drive");
      return out ? acd::Reply{true, params_save_path_} : acd::Reply{false, "cannot write " + params_save_path_};
    };
    cb.heartbeat = [this](const std::string & id) { loop_->on_heartbeat(id, acd::now_sec()); };
    cb.record_start = [this](const std::string & label, bool perf) { return record_start(label, perf); };
    cb.record_stop = [this] { return record_stop(); };
    loop_->on_record = [this](const acd::RecordFrame & f) { record_frame(f); };
    loop_->on_control_record = [this](const acd::ControlRecord & r) { record_control(r); };
    web_ = std::make_unique<acd::WebServer>(declare_parameter<std::string>("web.root", share + "/web"),
                                            declare_parameter<std::string>("web.bind", "0.0.0.0"),
                                            int(declare_parameter<int>("web.port", 8765)), registry_, cb);
    web_->start();
    RCLCPP_INFO(get_logger(), "auto_control web: http://<jetson-ip>:%d  mode=%s  tunnel=%s", web_->port(), mode.c_str(),
                tunnel_enabled_ ? "on" : "off");
    // 수동·자동 공통 서보 센터 → 액추에이터 노드(safety_node, 수동 조향·중립)도 같은 값을 씀.
    // latched(transient_local)는 컨테이너의 intra-process와 같이 못 쓰므로 끈다. 웹을 켠 뒤에 만들고, 실패해도 주행 노드는 계속 뜬다
    try {
      rclcpp::PublisherOptions servo_center_options;
      servo_center_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      servo_center_pub_ = create_publisher<std_msgs::msg::Float32>(declare_parameter<std::string>("topics.servo_center", "/servo_center"),
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(), servo_center_options);
      publish_servo_center(false);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "servo center publisher failed (manual steering keeps its own centre): %s", e.what());
    }

    // ---- 같은 프로세스 영상·깊이 ----
    detect_->camera_wanted = [this] { return web_->stream_wanted("camera", acd::now_sec()); };
    detect_->publish_camera_jpeg = [this](std::vector<std::uint8_t> j) { web_->publish_jpeg("camera", std::move(j)); };
    camera_consumer_ = bev_handoff::registerDirectCameraConsumer([this](std::shared_ptr<const bev_handoff::DirectCameraFrame> f) {
      auto frame = std::make_shared<acd::Nv12Frame>();
      frame->nv12 = f->nv12; frame->size = f->size; frame->stride = f->stride;
      frame->width = f->width; frame->height = f->height; frame->t = steady_sec(f->captured_at);
      frame->owner = f;   // 카메라 버퍼를 붙잡는다 (최신 1장만)
      loop_->stats().record("cam_rgb", frame->t, acd::now_sec());   // 촬영 → 주행 노드 도착, 도착 FPS
      if (tesla_wanted_.load()) { std::lock_guard<std::mutex> l(event_m_); latest_rgb_ = f; }   // 테슬라 프리뷰 이벤트 사진용 최신 1장
      detect_->push_frame(std::move(frame));
    });
    // camera_driver 공유 업로드(gpu_shared_upload_enabled)가 켜져 있으면 GPU 원본으로 추론 (업로드 1회, BEV와 공유)
    device_consumer_ = bev_handoff::registerDeviceNv12Consumer([this](std::shared_ptr<const bev_handoff::DeviceNv12Frame> f) {
      auto frame = std::make_shared<acd::Nv12Frame>();
      frame->device = f->device; frame->device_pitch = f->pitch;
      frame->width = f->width; frame->height = f->height; frame->t = steady_sec(f->captured_at);
      frame->device_owner = f;
      detect_->push_device_frame(std::move(frame));
    });
    depth_thread_ = std::thread([this] { depth_loop(); });
    bev_handoff::setDirectBevPreviewTap([this](std::shared_ptr<const bev_handoff::DirectBevFrame> f) {   // 웹 "BEV 원본" (켰을 때만 1/15 s)
      const double t = acd::now_sec();
      if (!bev_wanted_.load() || t - last_bev_tap_t_ < 1.0 / 15.0) return;
      if (tunnel_view_.load() && t - last_ir_bev_t_.load() < 0.5) return;   // 터널 안: IR BEV를 보여 주는 중
      last_bev_tap_t_ = t;
      std::lock_guard<std::mutex> l(bev_m_);
      bev_pending_ = std::move(f);
      bev_cv_.notify_one();
    });
    bev_thread_ = std::thread([this] { bev_jpeg_loop(); });

    on_set_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & ps) {   // ros2 param set도 같은 경로
      std::map<std::string, double> c;
      for (const auto & p : ps) if (registry_.has(p.get_name())) c[p.get_name()] = as_number(p);
      rcl_interfaces::msg::SetParametersResult res;
      res.successful = true;
      if (c.empty()) return res;
      const auto r = apply_tuning(c);
      res.successful = r.first;
      res.reason = r.second;
      return res;
    });
    // 녹화 중 다른 노드(bev_processor, line_detactor, 카메라 등)의 파라미터 변경도 기록. 이 노드 것은 apply_tuning에서 기록
    param_events_sub_ = create_subscription<rcl_interfaces::msg::ParameterEvent>("/parameter_events", rclcpp::ParameterEventsQoS(),
      [this](rcl_interfaces::msg::ParameterEvent::ConstSharedPtr e) { on_parameter_event(*e); }, in(status_group_));

    // 고정 100 Hz 제어: 차선 결과 사이(약 20 ms, 늦으면 40 ms 이상)에도 마지막 계획 경로를 지금 자세로 옮겨 조향·duty를 갱신.
    // 차선 결과가 막 나가게 한 명령(8 ms 안)과는 겹치지 않게 건너뜀. 차선이 끊겨도 정지·제동이 이어진다
    control_timer_ = create_wall_timer(10ms, [this] {
      const double now = acd::now_sec();
      if (now - last_publish_t_.load() >= 0.008) publish(loop_->tick(now));
    }, control_group_);
    watchdog_ = create_wall_timer(20ms, [this] {
      drive_refit(acd::now_sec());
      drive_camera_reset(acd::now_sec());
      update_imu_calibration();
      bev_wanted_ = web_->stream_wanted("bev", acd::now_sec());
    }, control_group_);
    telemetry_ = create_wall_timer(33ms, [this] { send_telemetry(); }, web_group_);
    setup_timer_ = create_wall_timer(100ms, [this] { connect_reference(); }, status_group_);
    perf_usage_timer_ = create_wall_timer(1s, [this] { log_perf_usage(); }, status_group_);   // 퍼포먼스 로그 중에만 씀
    // 터널 안 웹 "카메라": YOLO가 쉬는 동안 IR 카메라(CAM_B 왼쪽 흑백, 차선 입력 원본)를 보여 준다
    if (tunnel_enabled_) ir_camera_timer_ = create_wall_timer(66ms, [this] { publish_ir_camera(); }, web_group_);   // bev_processor 시작 측정이 끝나야 카메라 장착값이 생김
    inspect_thread_ = std::thread([this] { load_yolo(); });
  }

  ~AutoDriveNode() override {
    stopping_ = true;
    loop_->stats().set_sink({});   // 검출 스레드 등이 파일이 닫힌 뒤 기록하지 않게
    bev_handoff::setDirectBevPreviewTap({});
    if (camera_consumer_) bev_handoff::unregisterDirectCameraConsumer(camera_consumer_);
    if (device_consumer_) bev_handoff::unregisterDeviceNv12Consumer(device_consumer_);
    bev_handoff::publishLaneControlHints(nullptr);
    bev_cv_.notify_all();
    if (inspect_thread_.joinable()) inspect_thread_.join();
    if (param_dump_thread_.joinable()) param_dump_thread_.join();
    if (depth_thread_.joinable()) depth_thread_.join();
    if (bev_thread_.joinable()) bev_thread_.join();
    web_->stop();
    detect_->stop();
  }

private:
  // ------------------------------------------------------------------ 입력
  double steady_from_stamp(const builtin_interfaces::msg::Time & stamp) {
    // camera_driver는 촬영 시각(steady)을 ROS 시각으로 바꿔 헤더에 넣는다 → 지금 두 시계 차이로 되돌린다
    const double ros_now = now().seconds();
    const double ros_t = stamp.sec + stamp.nanosec * 1e-9;
    if (ros_t <= 0) return acd::now_sec();
    return acd::now_sec() - std::max(0.0, ros_now - ros_t);
  }

  void on_lane(const line_detactor_msgs::msg::LaneResult & m, acd::LaneSource source) {
    const double t_in = acd::now_sec();
    const double capture = steady_from_stamp(m.header.stamp);
    acd::LanePixels px;
    px.source_width = int(m.source_width);
    px.padding_left = int(m.padding_left);
    px.bev_width_m = m.centerline_bev_width_m > 0 ? m.centerline_bev_width_m : 1.2;
    px.bev_height_m = m.centerline_bev_height_m > 0 ? m.centerline_bev_height_m : 3.0;
    px.centerline_valid = m.centerline_valid;
    px.stop_line_m = m.stop_line_distance_m;
    auto copy = [](const std::vector<geometry_msgs::msg::Point32> & in, std::vector<acd::LanePixels::P> & out) {
      out.reserve(in.size());
      for (const auto & p : in) out.push_back({p.x, p.y});
    };
    copy(m.centerline_points, px.centerline);
    copy(m.reference_centerline_points, px.reference);
    copy(m.left_points, px.left);
    copy(m.right_points, px.right);
    const auto lane = acd::lane_from_pixels(px, capture);
    const bool is_ir = source == acd::LaneSource::IR;
    const char * source_name = is_ir ? "IR" : "RGB";
    {
      std::lock_guard<std::mutex> l(status_m_);
      if (lane_source_ != source_name) {
        lane_source_ = source_name;
        lane_source_changed_s_ = t_in - t_start_;
        RCLCPP_INFO(get_logger(), "lane source: %s", source_name);
      }
      if (is_ir) {
        last_ir_lane_t_ = t_in;
        last_ir_lane_valid_ = lane.valid;
      }
      // 상태 문자열에 정밀도가 없을 때(예전 검출기)는 결과에 실린 값을 쓴다
      auto & live = lane_live_[is_ir ? 1 : 0];
      if (live.precision.empty()) live.precision = m.engine_precision;
    }
    auto & stats = loop_->stats();   // RGB와 IR(터널) 차선은 따로 집계
    const std::string p = is_ir ? "ir_" : "";
    stats.record(p + "lane_latency", capture, t_in);
    stats.record(p + "lane_pre", t_in, t_in + m.h2d_preprocess_nanoseconds * 1e-9);
    stats.record(p + "lane_infer", t_in, t_in + m.pure_inference_nanoseconds * 1e-9);
    stats.record(p + "lane_geom", t_in, t_in + m.lane_geometry_nanoseconds * 1e-9);
    last_lane_t_ = acd::now_sec();
    publish(loop_->on_lane(lane, acd::now_sec(), source));
    publish_hints();   // 다음 프레임의 기준 중앙선 요청 (콘이 근처일 때만)
  }

  // ---- ERPM 입력 (기존 UART / 새 CAN) ----
  void on_uart_erpm(int erpm) {
    const double t = acd::now_sec();
    last_uart_erpm_rx_.store(t);
    if (erpm_stamped_sub_ && t - last_can_erpm_rx_.load() <= can_fallback_sec_) return;   // CAN이 살아 있으면 CAN만
    if (erpm_stamped_sub_) set_erpm_source("UART fallback");
    loop_->on_erpm(erpm, t);
  }

  void on_can_erpm(const geometry_msgs::msg::Vector3Stamped & m) {
    if (!std::isfinite(m.vector.x)) return;
    last_can_erpm_rx_.store(acd::now_sec());
    set_erpm_source("CAN");
    // 측정 시각 = CAN 수신 시각 (UART는 도착 시각). 늦게 도착한 역순 표본은 필터가 스스로 건너뛴다
    loop_->on_erpm(static_cast<int>(std::lround(m.vector.x)), steady_from_stamp(m.header.stamp));
  }

  void set_erpm_source(const char * source) {
    if (erpm_source_ == source) return;
    RCLCPP_INFO(get_logger(), "ERPM source: %s -> %s", erpm_source_.empty() ? "-" : erpm_source_.c_str(), source);
    erpm_source_ = source;
  }

  // Web and joystick cannot arm the car while a tunnel override request is in flight.
  bool force_ir_request_pending() {
    if (!force_ir_request_) return false;
    if (force_ir_request_->wait_for(0s) != std::future_status::ready) return true;
    const auto response = force_ir_request_->get();
    force_ir_request_.reset();
    if (response->success) force_ir_enabled_.store(force_ir_requested_value_);
    return false;
  }

  acd::Reply request_force_ir(bool enabled) {
    if (!force_ir_client_) return {false, "터널 기능이 꺼져 있습니다"};
    std::unique_lock<std::mutex> command(drive_command_m_, std::try_to_lock);
    if (!command || force_ir_request_pending() || camera_reset_at_.load() > 0.0)
      return {false, "다른 주행 요청을 처리 중입니다"};
    // 전환 안전 정책 제거: 주행 중에도 강제 IR을 켜고 끌 수 있다 (선택기가 바로 전환)
    if (!force_ir_client_->service_is_ready()) return {false, "터널 차선 선택기가 준비 중입니다"};
    auto request = std::make_shared<ForceIr::Request>();
    request->data = enabled;
    force_ir_requested_value_ = enabled;
    force_ir_request_.emplace(force_ir_client_->async_send_request(request));
    if (force_ir_request_->wait_for(2s) != std::future_status::ready) {
      return {false, "터널 차선 선택기의 응답을 기다리는 중입니다"};
    }
    const auto response = force_ir_request_->get();
    force_ir_request_.reset();
    if (response->success) force_ir_enabled_.store(enabled);
    return {response->success, response->message};
  }

  acd::Reply start_drive(double now) {
    std::unique_lock<std::mutex> command(drive_command_m_, std::try_to_lock);
    if (!command || force_ir_request_pending()) return {false, "다른 주행 요청을 처리 중입니다"};
    if (camera_reset_at_.load() > 0.0) return {false, "카메라 초기화 중입니다"};
    // 전환 안전 정책 제거: 강제 IR 중이어도 IR 차선이 들어왔는지 확인하지 않고 출발한다
    auto result = loop_->request_start(now);
    if (result.first && !recording()) open_cone_log(log_dir_, "");
    return result;
  }

  acd::Reply request_refit(double now) {
    std::unique_lock<std::mutex> command(drive_command_m_, std::try_to_lock);
    if (!command) return {false, "다른 주행 요청을 처리 중입니다"};
    return loop_->request_refit(now);
  }

  acd::Reply request_camera_reset() {
    if (camera_reset_path_.empty()) return {false, "이 실행에서는 카메라 초기화를 지원하지 않습니다"};
    std::unique_lock<std::mutex> command(drive_command_m_, std::try_to_lock);
    if (!command || force_ir_request_pending() || camera_reset_at_.load() > 0.0)
      return {false, "다른 주행 요청을 처리 중입니다"};
    if (!loop_->camera_reset_allowed(acd::now_sec(), camera_reset_vesc_required_))
      return {false, "수동 모드에서 정지가 확인된 뒤 초기화할 수 있습니다"};
    try {
      std::lock_guard<std::mutex> l(tuning_m_);
      const auto [valid, yaml] = registry_.yaml_with_changes("auto_drive", {});
      if (!valid) return {false, yaml};
      acd::write_parameter_yaml(camera_reset_path_, yaml, true);
      camera_reset_at_.store(acd::now_sec() + 0.3);   // Return HTTP success before shutting down the container.
    } catch (const std::exception & e) {
      return {false, e.what()};
    }
    return {true, "카메라 재시작과 시작 보정을 요청했습니다"};
  }

  void drive_camera_reset(double now) {
    const auto reset_at = camera_reset_at_.load();
    if (reset_at <= 0.0 || now < reset_at) return;
    if (!loop_->camera_reset_allowed(now, camera_reset_vesc_required_)) {
      std::error_code error;
      std::filesystem::remove(camera_reset_path_, error);
      camera_reset_at_.store(0.0);
      RCLCPP_WARN(get_logger(), "Camera reset cancelled because the vehicle is no longer confirmed stopped");
      return;
    }
    RCLCPP_INFO(get_logger(), "Stopping the perception container for camera reset");
    camera_reset_at_.store(std::numeric_limits<double>::infinity());
    std::raise(SIGINT);
  }

  void on_joy(const sensor_msgs::msg::Joy & m) {
    const double now = acd::now_sec();
    last_joy_t_ = now;
    auto rising = [&](int button, bool & was) {
      const bool pressed = button >= 0 && std::size_t(button) < m.buttons.size() && m.buttons[std::size_t(button)] != 0;
      const bool edge = pressed && !was;
      was = pressed;
      return edge;
    };
    if (rising(joy_stop_button_, joy_stop_was_)) {
      loop_->request_stop("joystick X", now);
      RCLCPP_INFO(get_logger(), "joystick X: stop");
    }
    if (rising(joy_start_button_, joy_start_was_)) {
      const auto r = start_drive(now);
      RCLCPP_INFO(get_logger(), "joystick A: start -> %s %s", r.first ? "ok" : "refused", r.second.c_str());
    }
    if (rising(joy_refit_button_, joy_refit_was_)) {
      const auto r = request_refit(now);
      RCLCPP_INFO(get_logger(), "joystick B: refit -> %s %s", r.first ? "ok" : "refused", r.second.c_str());
    }
  }

  void on_imu(const sensor_msgs::msg::Imu & m) {
    loop_->stats().record("imu", steady_from_stamp(m.header.stamp), acd::now_sec());   // IMU 측정 → 도착, 수신 Hz
    std::shared_ptr<const bev_handoff::ObstacleReference> ref;
    { std::lock_guard<std::mutex> l(status_m_); ref = reference_; }
    if (!ref) return;
    const cv::Vec3d gyro(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z);
    loop_->on_yaw_rate((ref->rotation_vehicle_from_camera * gyro)[2], steady_from_stamp(m.header.stamp));   // 차량 z축(위) 요레이트
  }

  void depth_loop() {   // CAM_A 정렬 깊이 → 검출 워커 (최근 8장)
    std::uint64_t revision = 0;
    while (!stopping_) {
      const auto d = bev_handoff::waitDirectDepth(revision, 100ms);
      if (!d || d->captured_at <= last_depth_) continue;
      last_depth_ = d->captured_at;
      auto img = std::make_shared<acd::DepthImage>();
      img->owner = d; img->data = d->data; img->stride = d->stride; img->width = d->width; img->height = d->height;
      img->t = steady_sec(d->captured_at);
      img->fx = d->intrinsics[0]; img->fy = d->intrinsics[1]; img->cx = d->intrinsics[2]; img->cy = d->intrinsics[3];
      loop_->stats().record("cam_depth", img->t, acd::now_sec());
      detect_->push_depth(std::move(img));
    }
  }

  void on_ir_bev(const sensor_msgs::msg::Image & m) {
    const double t = acd::now_sec();
    if (!tunnel_view_.load() || !bev_wanted_.load() || t - last_ir_bev_t_.load() < 1.0 / 15.0) return;
    if (m.encoding != "mono8" || m.width == 0 || m.height == 0 || m.step < m.width || m.data.size() < std::size_t(m.step) * m.height) return;
    last_ir_bev_t_ = t;
    cv::Mat img = cv::Mat(int(m.height), int(m.width), CV_8UC1, const_cast<std::uint8_t *>(m.data.data()), m.step).clone();
    std::lock_guard<std::mutex> l(bev_m_);
    ir_bev_pending_ = std::move(img);
    bev_cv_.notify_one();
  }

  void publish_ir_camera() {   // 웹 스레드: 최신 IR 한 장 → 640 폭 JPEG (켰을 때·터널 안일 때만)
    if (!tunnel_view_.load() || !web_->stream_wanted("camera", acd::now_sec())) return;
    const auto f = bev_handoff::latestDirectIr();
    if (!f || f->mono.empty() || f->captured_at == last_ir_camera_at_) return;
    last_ir_camera_at_ = f->captured_at;
    cv::Mat view;
    const double scale = 640.0 / f->mono.cols;
    cv::resize(f->mono, view, {}, scale, scale, cv::INTER_AREA);
    cv::cvtColor(view, view, cv::COLOR_GRAY2BGR);
    std::ostringstream label;
    label << "IR (CAM_B) " << f->mono.cols << 'x' << f->mono.rows << " | "
          << std::fixed << std::setprecision(2) << f->exposure_us / 1000.0 << " ms | ISO " << f->sensitivity_iso;
    cv::putText(view, label.str(), {8, 22}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0, 255, 255}, 2);
    std::vector<std::uint8_t> jpeg;
    if (cv::imencode(".jpg", view, jpeg, {cv::IMWRITE_JPEG_QUALITY, 70})) web_->publish_jpeg("camera", std::move(jpeg));
  }

  void bev_jpeg_loop() {   // BEV 원본 다운로드·인코딩 (BEV·차선 스레드를 막지 않게 따로)
    while (!stopping_) {
      std::shared_ptr<const bev_handoff::DirectBevFrame> f;
      cv::Mat ir;
      {
        std::unique_lock<std::mutex> l(bev_m_);
        bev_cv_.wait_for(l, 200ms, [this] { return bev_pending_ != nullptr || !ir_bev_pending_.empty() || stopping_; });
        f = std::move(bev_pending_);
        bev_pending_.reset();
        ir = std::move(ir_bev_pending_);
        ir_bev_pending_ = cv::Mat();
      }
      if (!ir.empty()) {   // IR BEV 120×300 → 2배 확대
        cv::Mat big;
        cv::resize(ir, big, {}, 2.0, 2.0, cv::INTER_NEAREST);
        std::vector<std::uint8_t> jpeg;
        if (cv::imencode(".jpg", big, jpeg, {cv::IMWRITE_JPEG_QUALITY, 80})) web_->publish_jpeg("bev", std::move(jpeg));
      }
      if (!f) continue;
      const cv::Mat bgr = !f->bgr.empty() ? f->bgr : (f->download_bgr ? f->download_bgr() : cv::Mat());
      f.reset();
      std::vector<std::uint8_t> jpeg;
      if (!bgr.empty() && cv::imencode(".jpg", bgr, jpeg, {cv::IMWRITE_JPEG_QUALITY, 70})) web_->publish_jpeg("bev", std::move(jpeg));
    }
  }

  // ------------------------------------------------------------------ 점검
  // 상태기계가 REFITTING이 되면(정차 확인 뒤) bev_processor에 다시 측정을 요청하고, 결과(~/startup_status)를 기다린다
  void drive_refit(double now) {
    if (!loop_->refit_pending()) { refit_sent_ = false; return; }
    if (!refit_sent_) {
      refit_sent_ = true;
      refit_t0_ = now;
      { std::lock_guard<std::mutex> l(status_m_); refit_failure_.clear(); }
      std_msgs::msg::String m;
      m.data = "refit";
      refit_pub_->publish(m);
      RCLCPP_INFO(get_logger(), "Refit requested: re-measuring camera pose from live depth, obstacle memory will be cleared");
    } else if (now - refit_t0_ > 25.0) {   // bev_processor 응답 없음
      loop_->on_refit_done(false, "camera re-measurement did not answer (25 s)", now);
    }
  }

  void on_startup_status(const std::string & s) {
    // bev_processor: "READY | height=0.201m roll=-0.4deg pitch_down=13.2deg source=..." / "FAILED | ..." / 측정 중
    //               Refit: "MEASURING | refit ..." → "READY | ..." 또는 "REFIT_FAILED | 이유" 뒤 이전 값으로 "READY | ..."
    std::lock_guard<std::mutex> l(status_m_);
    std::smatch mt;
    if (s.rfind("REFIT_FAILED", 0) == 0) {
      const auto bar = s.find(" | ");
      refit_failure_ = bar == std::string::npos ? "refit failed" : s.substr(bar + 3);
      return;
    }
    if (s.rfind("READY", 0) == 0 &&
        std::regex_search(s, mt, std::regex(R"(height=([-0-9.eE]+)m roll=([-0-9.eE]+)deg pitch_down=([-0-9.eE]+)deg)"))) {
      pose_ = Pose{std::stod(mt[1]), std::stod(mt[2]), std::stod(mt[3])};
      loop_->set_attitude({true, pose_->height, pose_->roll, pose_->pitch, "PASS", ""});
      if (auto ref = bev_handoff::obstacleReference()) reference_ = ref;   // Refit이면 카메라 회전이 바뀜
      update_mount();
      if (refit_sent_ && loop_->refit_pending()) {   // Refit 끝 (실패면 이전 보정을 다시 알린 것): 콘 기억도 여기서 비워짐
        if (refit_failure_.empty() && bev_handoff::imuCalibrationState() != bev_handoff::ImuCalibrationState::disabled) {
          // 카메라 IMU 재보정 시작 확인 전 출발 금지: READY가 되기 전에 점검값부터 내려 둔다 (watchdog 다음 주기 기다리지 않음)
          imu_refit_hold_until_.store(acd::now_sec() + 1.0);
          loop_->set_imu_calibration(true, false, "Refit 뒤 IMU 재보정 확인 중 · 차를 움직이지 마세요");
        }
        loop_->on_refit_done(refit_failure_.empty(), refit_failure_, acd::now_sec());
        RCLCPP_INFO(get_logger(), "Refit %s: height %.3f m, roll %.2f deg, pitch %.2f deg%s", refit_failure_.empty() ? "done" : "failed",
                    pose_->height, pose_->roll, pose_->pitch, refit_failure_.empty() ? "" : (" (" + refit_failure_ + ")").c_str());
      }
    } else if (refit_sent_ && s.rfind("MEASURING", 0) == 0) {
      loop_->set_attitude({false, 0, 0, 0, "MEASURING", "Refit: 카메라 높이·기울기 다시 측정 중 — 차를 움직이지 마세요"});
    } else if (s.rfind("FAIL", 0) == 0) {
      const auto bar = s.find(" | ");
      loop_->set_attitude({false, 0, 0, 0, "FAIL",
                           "측정 실패 (평평한 바닥·정지 상태 확인 후 재실행): " + (bar == std::string::npos ? s : s.substr(bar + 3))});
    } else {
      loop_->set_attitude({false, 0, 0, 0, "MEASURING", "카메라 높이·기울기 측정 중 — 차를 평평한 바닥에 세우고 움직이지 마세요"});
    }
    check_inspection();
  }

  void connect_reference() {   // bev_processor가 공유하는 카메라 모델 (fx·fy·cx·cy, 차량 기준 위치·회전)
    auto ref = bev_handoff::obstacleReference();
    if (!ref) return;
    setup_timer_->cancel();
    std::lock_guard<std::mutex> l(status_m_);
    reference_ = ref;
    update_mount();
    RCLCPP_INFO(get_logger(), "camera reference: fx=%.1f fy=%.1f %dx%d position=(%.3f, %.3f, %.3f)", ref->fx, ref->fy,
                ref->source_width, ref->source_height, ref->position_vehicle_m[0], ref->position_vehicle_m[1], ref->position_vehicle_m[2]);
  }

  void update_mount() {   // status_m_ 잡은 채로
    if (!reference_ || !pose_) return;
    const auto & r = *reference_;
    const double fx = r.fx / fixed_view_zoom_, fy = r.fy / fixed_view_zoom_;   // 원본(확대 전) 영상 기준
    detect_->set_mount({r.position_vehicle_m[0], r.position_vehicle_m[1], pose_->height, pose_->roll * M_PI / 180.0,
                        pose_->pitch * M_PI / 180.0, camera_yaw_deg_ * M_PI / 180.0},
                       {fx, fy, r.cx, r.cy});
    auto g = loop_->camera_geometry();
    g.camera_x = r.position_vehicle_m[0];
    g.height = pose_->height;
    g.pitch_rad = pose_->pitch * M_PI / 180.0;
    acd::set_field_of_view(g, fx, fy, r.source_width, r.source_height);   // 검출 영상(원본, 확대 전) 화각
    g.roi_height_ratio = registry_.get("yolo.roi_height_percent") / 100.0;
    loop_->set_camera_geometry(g);
  }

  static acd::InspectionModel parse_model(const std::string & name, const std::string & s, double elapsed) {
    // bev_handoff::ModelLoadStatus: "READY | ..." / "LOADING | <단계> | elapsed=..." / "FAILED | <이유>"
    const auto bar = s.find(" | ");
    const std::string head = s.substr(0, bar);
    std::string rest = bar == std::string::npos ? "" : s.substr(bar + 3);
    rest = rest.substr(0, rest.find(" | "));
    if (head == "READY") {   // 실행 중 모델 교체: "READY | model=... | swap=LOADING <파일> | <단계>"
      const auto swap = s.find(" | swap=");
      std::string stage = "ready";
      if (swap != std::string::npos) {
        const auto end = s.find(" | elapsed=", swap);
        stage = "ready · 교체 " + s.substr(swap + 8, end == std::string::npos ? std::string::npos : end - swap - 8);
      }
      return {name, "READY", stage, "", elapsed};
    }
    if (head == "FAILED") return {name, "FAILED", "", rest, elapsed};
    return {name, "LOADING", rest, "", elapsed};
  }

  void on_model_status(int index, const std::string & name, const std::string & s) {
    loop_->set_model_status(index, parse_model(name, s, acd::now_sec() - t_start_));
    std::lock_guard<std::mutex> l(status_m_);
    if (index == 0) acd::apply_model_status(lane_live_[0], s);
    check_inspection();
  }

  void on_ir_model_status(std::size_t i, const std::string & s) {
    std::lock_guard<std::mutex> l(status_m_);
    ir_model_status_[i] = s.substr(0, s.find(" | "));
    if (ir_model_nodes_[i].find("line_detactor") != std::string::npos) acd::apply_model_status(lane_live_[1], s);
    std::string worst = "READY", detail;
    for (std::size_t k = 0; k < ir_model_status_.size(); ++k) {
      if (ir_model_status_[k] == "READY") continue;
      if (worst != "FAILED") worst = ir_model_status_[k] == "FAILED" ? "FAILED" : "LOADING";
      detail += (detail.empty() ? "" : ", ") + ir_model_nodes_[k];
    }
    loop_->set_model_status(2, {"터널 IR 차선", worst, worst == "READY" ? "ready" : detail, worst == "FAILED" ? detail : "",
                                acd::now_sec() - t_start_});
    check_inspection();
  }

  // 웹 "차선 모델" 패널: 고른 번호와 RGB·IR 검출기가 지금 쓰는 모델·정밀도 (터널 끔이면 IR 없음)
  std::string lane_models_json() {
    const auto selected = std::size_t(std::clamp(std::lround(registry_.get("lane.model")), 0L, long(lane_models_.size()) - 1));
    const auto & want = lane_models_[selected];
    acd::JsonWriter w;
    std::lock_guard<std::mutex> l(status_m_);
    w.begin_object().key("selected").value((long long)selected).key("rgb");
    acd::write_lane_model_json(w, lane_live_[0], want.rgb_path, want.rgb_precision);
    if (tunnel_enabled_) {
      w.key("ir");
      acd::write_lane_model_json(w, lane_live_[1], want.ir_path, want.ir_precision);
    }
    w.end_object();
    return w.str();
  }

  void check_inspection() {   // status_m_ 잡은 채로. 자세·YOLO가 준비되면 점검 단계 끝 (차선·VESC 등은 출발 때 상태기계가 확인)
    if (inspection_done_ || !pose_ || !yolo_ready_) return;
    inspection_done_ = true;
    detect_->start();
    loop_->on_inspection_done(true, "", acd::now_sec());
    RCLCPP_INFO(get_logger(), "inspection done: camera attitude PASS, YOLO READY");
  }

  std::string detector_name(int variant, std::size_t precision) const {
    if (variant == 0) return "YOLOX-tiny 512×320 · " + models_.yolo_precision;
    static constexpr std::array<const char *, 3> labels{"FP32", "FP16", "INT8"};
    return std::string("회전 학습 YOLO11n-seg 640×320 · ") + labels.at(precision);
  }

  void load_selected_detector(int variant, std::size_t precision, const std::string & previous = "") {
    const double t0 = acd::now_sec();
    const auto name = detector_name(variant, precision);
    const auto progress = [this, t0, name, previous](const std::string & stage) {
      loop_->set_model_status(1, {previous.empty() ? name : previous, "LOADING",
        previous.empty() ? stage : name + " · " + stage, "", acd::now_sec() - t0});
    };
    if (variant == 0) detect_->load_model(models_, progress, !previous.empty());
    else detect_->load_segmentation(seg_models_.at(precision), models_.workspace_bytes, progress, !previous.empty());
    loop_->set_model_status(1, {name, "READY", "ready", "", acd::now_sec() - t0});
  }

  void load_yolo() {
    const int variant = int(registry_.get("yolo.model_variant"));
    const auto precision = std::size_t(registry_.get("yolo.precision"));
    try {
      load_selected_detector(variant, precision);
      std::lock_guard<std::mutex> l(status_m_);
      yolo_ready_ = true;
      check_inspection();
    } catch (const std::exception & e) {
      loop_->set_model_status(1, {detector_name(variant, precision), "FAILED", "", e.what(), 0});
      loop_->on_inspection_done(false, std::string("YOLO load failed: ") + e.what(), acd::now_sec());
      RCLCPP_ERROR(get_logger(), "YOLO load failed: %s", e.what());
    }
  }

  // ------------------------------------------------------------------ 터널
  // camera_driver IMU 안정화 보정 → 출발 전 점검. Refit 뒤 보정 중에 출발하면 터널 IR 입력이 모두 버려져 터널에서 멈춘다
  void update_imu_calibration() {   // 제어 스레드(watchdog, 20 ms)
    using State = bev_handoff::ImuCalibrationState;
    const auto state = bev_handoff::imuCalibrationState();
    const double now = acd::now_sec();
    // Refit 성공 직후: 카메라가 새 지면 기준으로 보정을 다시 시작했다고 알리기 전(수십 ms)에 출발하지 않게 잠깐 붙잡는다.
    // 기준이 같아 다시 보정하지 않으면 1 s 뒤 풀린다
    const double hold_until = imu_refit_hold_until_.load();
    if (hold_until > 0.0 && (state == State::calibrating || now >= hold_until)) imu_refit_hold_until_.store(0.0);
    const bool holding = imu_refit_hold_until_.load() > 0.0;
    // 터널을 켜면 camera_driver가 IMU 안정화를 반드시 쓴다 → 상태를 아직 못 받았으면(시작·카메라 초기화 직후) 기다린다
    const bool waiting = state == State::unknown && tunnel_enabled_;
    const bool used = waiting || holding || state == State::calibrating || state == State::ready;
    const bool calibrated = state == State::ready && !holding;
    std::string message;
    if (waiting) {
      message = "카메라 IMU 상태 대기";
    } else if (holding) {
      message = "Refit 뒤 IMU 재보정 확인 중 · 차를 움직이지 마세요";
    } else if (state == State::calibrating) {
      std::ostringstream m;
      m << std::fixed << std::setprecision(1);
      if (const auto p = bev_handoff::imuCalibrationProgress()) {
        m << (p->discarding ? "시작 표본 버리는 중 " : "보정 ") << p->elapsed_sec << '/' << p->target_sec << " s · ";
        if (!p->reason.empty()) m << "다시 시작(" << p->reason << ") · ";
      }
      m << "차를 움직이지 마세요";
      message = m.str();
    } else if (state == State::ready) {
      message = "보정 완료";
    }
    if (used != last_imu_used_ || calibrated != last_imu_calibrated_ || message != last_imu_message_) {
      loop_->set_imu_calibration(used, calibrated, message);
      if (calibrated != last_imu_calibrated_ && used) {
        RCLCPP_INFO(get_logger(), "IMU stabilization %s", calibrated ? "calibrated" : "not calibrated: keep the vehicle still");
      }
      last_imu_used_ = used;
      last_imu_calibrated_ = calibrated;
      last_imu_message_ = message;
    }
  }

  void on_tunnel_state(const std::string & s) {
    if (s != "OUTSIDE" && s != "ENTERING" && s != "INSIDE" && s != "EXITING") return;
    // ENTERING(실험 기능: 사전 준비·유효 경로 대기)은 아직 RGB로 달리므로 터널 밖처럼 둔다. EXITING은 아직 IR
    const bool inside = s == "INSIDE" || s == "EXITING";
    {
      std::lock_guard<std::mutex> l(status_m_);
      tunnel_state_ = s;
      if (inside == tunnel_inside_) return;
      tunnel_inside_ = inside;
    }
    // 터널 안: YOLO를 쉬고 콘·차량 기억을 비우며 신호등·앞차 추종을 끈다 (차선만 따라감). 나오면 새 관측부터 다시
    detect_->set_paused(inside);
    tunnel_view_ = inside;
    loop_->set_obstacles_suspended(inside);
    apply_settings();
    RCLCPP_INFO(get_logger(), "tunnel %s: obstacles/traffic/lead %s", s.c_str(), inside ? "suspended" : "restored");
  }

  // ------------------------------------------------------------------ 설정·출력
  acd::Reply apply_tuning(const std::map<std::string, double> & changes) {
    std::unique_lock<std::mutex> lock(tuning_m_, std::try_to_lock);
    if (!lock || stopping_) return {false, "다른 파라미터를 적용 중이거나 종료 중입니다"};
    if (camera_reset_at_.load() > 0.0) return {false, "카메라 초기화 중입니다"};
    const int old_model = int(registry_.get("yolo.model_variant"));
    const double old_precision = registry_.get("yolo.precision");
    auto value = [&changes](const char * key, double fallback) {
      const auto it = changes.find(key);
      return it == changes.end() ? fallback : it->second;
    };
    const double model = value("yolo.model_variant", old_model);
    const double precision = value("yolo.precision", old_precision);
    const bool switch_model = model != old_model || (model == 1 && precision != old_precision);
    std::unique_lock<std::mutex> command(drive_command_m_, std::defer_lock);
    if (switch_model) {
      const auto validated = registry_.yaml_with_changes("auto_drive", changes);
      if (!validated.first) return validated;
      if (!command.try_lock() || force_ir_request_pending() || !loop_->detector_switch_allowed())
        return {false, "모델 교체는 수동 상태에서 차량이 정차했을 때 가능합니다"};
      if (!detect_->ready()) return {false, "현재 객체 검출기가 준비 중입니다"};
      const auto previous = detector_name(old_model, std::size_t(old_precision));
      try {
        load_selected_detector(int(model), std::size_t(precision), previous);
      } catch (const std::exception & e) {
        loop_->set_model_status(1, {previous, "READY", "교체 실패", e.what(), 0});
        RCLCPP_ERROR(get_logger(), "Detector switch failed: %s", e.what());
        return {false, e.what()};
      }
    }
    std::map<std::string, double> before;
    for (const auto & change : changes) if (registry_.has(change.first)) before[change.first] = registry_.get(change.first);
    const auto result = registry_.apply(changes);
    if (!result.first) return result;
    for (const auto & change : changes) if (change.first == "drive.servo_center") publish_servo_center(true);
    for (const auto & [name, old_value] : before) {
      const double now_value = registry_.get(name);
      if (now_value != old_value) log_param_change(get_fully_qualified_name(), name, number_text(old_value), number_text(now_value));
    }
    bool tcn_changed = false, tunnel_changed = false, drive_changed = false;
    for (const auto & change : changes) {
      if (is_tcn_param(change.first)) tcn_changed = true;
      else if (change.first.rfind("tunnel.", 0) == 0) tunnel_changed = true;
      else drive_changed = true;
    }
    if (drive_changed) apply_settings();
    if (tcn_changed) publish_tcn_tuning();
    if (tunnel_changed) publish_tunnel_runtime_settings();
    return result;
  }

  static std::string servo_center_path() { return home() + "/auto_control_data/servo_center.txt"; }

  void publish_servo_center(bool save) {
    std_msgs::msg::Float32 m;
    m.data = float(registry_.get("drive.servo_center"));
    if (servo_center_pub_) servo_center_pub_->publish(m);
    if (!save) return;
    std::error_code ec;
    std::filesystem::create_directories(home() + "/auto_control_data", ec);
    std::ofstream f(servo_center_path());
    f << registry_.get("drive.servo_center") << '\n';
    if (!f) RCLCPP_WARN(get_logger(), "servo center not saved to %s", servo_center_path().c_str());
  }

  void publish_tunnel_runtime_settings() {
    if (!tunnel_enabled_) return;
    auto settings = std::make_shared<bev_handoff::TunnelRuntimeSettings>();
    settings->validation_mode = registry_.get("tunnel.validation_mode") == 1;
    bev_handoff::publishTunnelRuntimeSettings(std::move(settings));
  }

  void publish_tcn_tuning() {
    if (!tcn_tuning_pub_) return;
    acd::JsonWriter w;
    w.begin_object();
    for (const auto & p : registry_.list()) {
      if (!is_tcn_param(p.name)) continue;
      const auto name = p.name.substr(4);
      w.key(name.c_str()).value(p.value, 9);
    }
    w.end_object();
    std_msgs::msg::String message;
    message.data = w.str();
    tcn_tuning_pub_->publish(message);
  }

  void apply_settings() {
    std::lock_guard<std::mutex> settings_lock(apply_settings_m_);
    auto s = acd::settings_from(registry_);
    bool inside;
    { std::lock_guard<std::mutex> l(status_m_); inside = tunnel_inside_; }
    if (inside) { s.traffic.enabled = false; s.lead.enabled = false; }
    loop_->apply_settings(s);
    detect_->set_settings(s);
    const auto rgb_camera = bev_handoff::rgbCameraSettings();
    if (!rgb_camera || !(*rgb_camera == s.rgb_camera))
      bev_handoff::publishRgbCameraSettings(std::make_shared<const bev_handoff::RgbCameraSettings>(s.rgb_camera));
    publish_ir_camera(s.ir_camera);
    {
      std::lock_guard<std::mutex> l(status_m_);
      hint_base_.rgb = s.rgb_lane;
      hint_base_.ir = s.ir_lane;
      hint_base_.rgb.side_tracking = s.lane_check_mode != 0 && s.rgb_lane.side_tracking;
      hint_base_.ir.side_tracking = s.lane_check_mode != 0 && s.ir_lane.side_tracking;
      // 새 코너 경로 계획이 켜져 있으면 line_detactor는 코너 바깥 이동 없는 중앙선을 보낸다 (계획의 기준선)
      if (s.corner_plan.enabled) hint_base_.rgb.corner_outer_enabled = false;
      const auto & lane_model = lane_models_.at(std::size_t(std::lround(registry_.get("lane.model"))));
      hint_base_.rgb_model_path = lane_model.rgb_path;
      hint_base_.rgb_engine_precision = lane_model.rgb_precision;
      hint_base_.ir_model_path = lane_model.ir_path;
      hint_base_.ir_engine_precision = lane_model.ir_precision;
      update_mount();   // ROI 비율이 바뀌었을 수 있음
    }
    hint_version_++;
    publish_hints();
  }

  // 웹 "IR 카메라" 값 → camera_driver (같은 프로세스). 바뀐 경우에만 새로 내서 장치 명령을 줄인다
  void publish_ir_camera(const acd::Settings::IrCamera & c) {
    auto conv = [](const acd::Settings::IrCameraProfile & p) {
      return bev_handoff::IrCameraProfile{p.exposure_us, p.iso, p.dot, p.flood};
    };
    const auto cur = bev_handoff::irCameraSettings();
    const auto in = conv(c.inside), out = conv(c.outside);
    if (cur && cur->inside == in && cur->outside == out && cur->use_400p_ir_output == c.use_400p_ir_output) return;
    auto s = std::make_shared<bev_handoff::IrCameraSettings>();
    s->inside = in;
    s->outside = out;
    s->use_400p_ir_output = c.use_400p_ir_output;
    bev_handoff::publishIrCameraSettings(std::move(s));
    const std::string out_exposure = out.exposure_us > 0 ? std::to_string(out.exposure_us) + "us" : std::string("AE");
    RCLCPP_INFO(get_logger(), "IR camera: inside %dus ISO%d dot%.2f flood%.2f | outside %s ISO%d dot%.2f flood%.2f",
                in.exposure_us, in.iso, in.dot_intensity, in.flood_intensity,
                out_exposure.c_str(), out.iso, out.dot_intensity, out.flood_intensity);
  }

  void publish_hints() {   // 바뀐 것이 있을 때만 새로 만들어 교체 (매 프레임 할당 없음). 제어·웹·상태 스레드에서 호출
    std::lock_guard<std::mutex> hl(hint_m_);
    const bool want = loop_->cones_nearby();
    const unsigned v = hint_version_.load();
    if (want == last_hint_want_ && v == last_hint_version_) return;
    auto h = std::make_shared<bev_handoff::LaneControlHints>();
    { std::lock_guard<std::mutex> l(status_m_); *h = hint_base_; }
    h->want_reference = want;
    bev_handoff::publishLaneControlHints(std::move(h));
    last_hint_want_ = want;
    last_hint_version_ = v;
  }

  void publish(const acd::StepOutput & o) {
    last_publish_t_ = acd::now_sec();   // 제어 한 번이 돌았음 (100 Hz 타이머가 바로 다시 돌지 않게)
    if (!o.handover_request.empty()) {
      std_msgs::msg::String m;
      m.data = o.handover_request;
      request_pub_->publish(m);
    }
    if (!o.publish) return;
    std_msgs::msg::Float32 v;
    if (o.brake_mode) { v.data = float(o.brake_current); brake_pub_->publish(v); }   // 제동 해제 주기는 0 A
    else { v.data = float(o.duty); duty_pub_->publish(v); }
    v.data = float(o.servo);
    servo_pub_->publish(v);
  }

  // 테슬라 프리뷰 이벤트 사진: 최신 컬러(1초 안)·IR(1초 안) 원본을 JPEG로 (이벤트 때만, 웹 타이머 스레드).
  // 터널 안(차선 입력 IR)에서는 IR 한 장만: 컬러 카메라도 IR과 같은 장면이라 두 장이 겹쳐 보인다
  void capture_event(const std::string & label, const std::string & lane_source, double now) {
    constexpr int kW = 640;   // 화면에 최대 600 px로 보여 준다
    const bool ir_only = lane_source == "IR" || tunnel_view_.load();
    std::vector<std::uint8_t> rgb_jpeg, ir_jpeg;
    std::shared_ptr<const bev_handoff::DirectCameraFrame> rgb;
    if (!ir_only) { std::lock_guard<std::mutex> l(event_m_); rgb = latest_rgb_; }
    if (rgb && rgb->nv12 && rgb->width > 0 && now - steady_sec(rgb->captured_at) <= 1.0) {
      const int h = int(std::lround(double(kW) * rgb->height / rgb->width)) & ~1;
      const cv::Mat y(rgb->height, rgb->width, CV_8UC1, const_cast<std::uint8_t *>(rgb->nv12), rgb->stride);
      const cv::Mat uv(rgb->height / 2, rgb->width / 2, CV_8UC2, const_cast<std::uint8_t *>(rgb->nv12) + rgb->height * rgb->stride, rgb->stride);
      cv::Mat y_small, uv_small, bgr;
      cv::resize(y, y_small, {kW, h}, 0, 0, cv::INTER_AREA);
      cv::resize(uv, uv_small, {kW / 2, h / 2}, 0, 0, cv::INTER_NEAREST);
      cv::cvtColorTwoPlane(y_small, uv_small, bgr, cv::COLOR_YUV2BGR_NV12);
      cv::imencode(".jpg", bgr, rgb_jpeg, {cv::IMWRITE_JPEG_QUALITY, 80});
    }
    const auto ir = bev_handoff::latestDirectIr();
    if (ir && !ir->mono.empty() && now - steady_sec(ir->captured_at) <= 1.0) {
      cv::Mat small;
      cv::resize(ir->mono, small, {kW, int(std::lround(double(kW) * ir->mono.rows / ir->mono.cols))}, 0, 0, cv::INTER_AREA);
      cv::imencode(".jpg", small, ir_jpeg, {cv::IMWRITE_JPEG_QUALITY, 80});
    }
    event_rgb_ = !rgb_jpeg.empty();
    event_ir_ = !ir_jpeg.empty();
    ++event_id_;
    if (event_rgb_ || event_ir_) web_->publish_shot(event_id_, label, rgb_jpeg, ir_jpeg);   // SSE로 바로 (요청 왕복 없음)
    web_->set_snapshot("rgb", std::move(rgb_jpeg));   // 놓친 클라이언트용
    web_->set_snapshot("ir", std::move(ir_jpeg));
    event_label_ = label;
    event_t_ = now;
    RCLCPP_INFO(get_logger(), "drive event: %s (rgb %s, ir %s)", label.c_str(), event_rgb_ ? "yes" : "no", event_ir_ ? "yes" : "no");
  }

  // ------------------------------------------------------------------ 텔레메트리
  void send_telemetry() {
    const double now = acd::now_sec();
    // 라이트 보기: 상태·출발 점검·중앙/회피 경로만 초당 10회, 라이트 전용 SSE로만 보낸다
    if (web_->wants(now, true) && now - last_lite_t_ >= 0.1) {
      last_lite_t_ = now;
      auto lite = loop_->telemetry(true, now);
      std::string j = acd::telemetry_lite_json(lite);
      if (!j.empty() && j.back() == '}') {
        const std::string rec = record_status_json();   // 라이트 모드에서도 주행 녹화 버튼·상태 (status_m_ 밖에서)
        std::lock_guard<std::mutex> l(status_m_);
        j.pop_back();
        j += ",\"handover\":\"" + json_escape(handover_mode_) + "\",\"joystick\":" + (now - last_joy_t_.load() < 1.0 ? "true" : "false");
        j += ",\"record\":" + rec + "}";
      }
      web_->publish_telemetry(std::move(j), true);
    }
    // 테슬라 프리뷰: 3D 장면에 필요한 것만 텔레메트리 타이머마다 (약 30 Hz)
    // (차선·경로·장애물·차량·정지선·신호, 영상·통계 없음). 이벤트가 생기면 그 순간의 컬러·IR 원본을 한 장씩 남긴다
    const bool tesla = web_->wants_tesla(now);
    tesla_wanted_ = tesla;
    if (!tesla) { std::lock_guard<std::mutex> l(event_m_); latest_rgb_.reset(); }
    if (tesla && now - last_tesla_t_ >= 0.03) {
      last_tesla_t_ = now;
      const auto frame = loop_->telemetry(true, now);
      std::string source;
      { std::lock_guard<std::mutex> l(status_m_); source = lane_source_; }
      if (const auto event = events_.update(frame, source)) capture_event(*event, source, now);
      std::string j = acd::telemetry_tesla_json(frame);
      if (!j.empty() && j.back() == '}') {
        const bool can_reset_camera = !camera_reset_path_.empty() && loop_->camera_reset_allowed(now, camera_reset_vesc_required_);
        std::lock_guard<std::mutex> l(status_m_);
        j.pop_back();
        j += ",\"handover\":\"" + json_escape(handover_mode_) + "\",\"joystick\":" + (now - last_joy_t_.load() < 1.0 ? "true" : "false");
        j += ",\"tunnel\":{\"enabled\":" + std::string(tunnel_enabled_ ? "true" : "false") + ",\"source\":\"" + lane_source_ +
             "\",\"state\":\"" + json_escape(tunnel_state_) + "\"}";
        j += ",\"camera_reset_supported\":" + std::string(!camera_reset_path_.empty() ? "true" : "false") +
             ",\"camera_reset_allowed\":" + (can_reset_camera ? "true" : "false") +
             ",\"camera_reset_pending\":" + (camera_reset_at_.load() > 0.0 ? "true" : "false");
        if (event_id_ > 0) {
          std::ostringstream e;
          e << std::fixed << std::setprecision(2) << ",\"event\":{\"id\":" << event_id_ << ",\"label\":\"" << event_label_
            << "\",\"age_s\":" << now - event_t_ << ",\"rgb\":" << (event_rgb_ ? "true" : "false")
            << ",\"ir\":" << (event_ir_ ? "true" : "false") << "}";
          j += e.str();
        }
        j += "}";
      }
      web_->publish_tesla(std::move(j));
    }
    if (!web_->wants(now, false)) return;   // 일반 보기가 없으면 아무것도 만들지 않음
    const bool full = web_->preview_wanted(now);
    if (!full && now - last_status_t_ < 0.5) return;   // 프리뷰 꺼짐: 상태만 초당 2회
    last_status_t_ = now;
    auto f = loop_->telemetry(full, now);
    if (full) {
      if (now - last_usage_t_ >= 1.0) { usage_ = sysmon_.sample(now); last_usage_t_ = now; }
      f.usage = usage_;
    }
    const double t0 = acd::now_sec();
    std::string j = acd::telemetry_json(f);
    const bool can_force_ir = tunnel_enabled_;   // 전환 안전 정책 제거: 정지 여부와 무관
    const bool can_reset_camera = !camera_reset_path_.empty() && loop_->camera_reset_allowed(now, camera_reset_vesc_required_);
    if (!j.empty() && j.back() == '}') {   // auto_control 추가 항목
      std::ostringstream x;
      const auto tunnel_settings = bev_handoff::tunnelRuntimeSettings();
      {
        std::lock_guard<std::mutex> l(status_m_);
        x << ",\"handover\":\"" << json_escape(handover_mode_) << "\",\"joystick\":" << (now - last_joy_t_.load() < 1.0 ? "true" : "false")
          << ",\"tunnel\":{\"enabled\":" << (tunnel_enabled_ ? "true" : "false") << ",\"source\":\"" << lane_source_
          << "\",\"state\":\"" << json_escape(tunnel_state_) << "\"";
        if (lane_source_changed_s_) {
          x << ",\"source_changed_s\":" << std::fixed << std::setprecision(3) << *lane_source_changed_s_
            << std::defaultfloat << std::setprecision(6);
        }
        if (lane_source_ == "IR") {
          const char * ir = now - last_ir_lane_t_ > 0.5 ? "stale" : last_ir_lane_valid_ ? "valid" : "invalid";
          x << ",\"ir_lane\":\"" << ir << "\"";
        }
        if (tunnel_settings) x << ",\"validation_mode\":" << (tunnel_settings->validation_mode ? "true" : "false");
        x << ",\"force_ir\":" << (force_ir_enabled_.load() ? "true" : "false")
          << ",\"force_ir_change_allowed\":" << (can_force_ir ? "true" : "false") << "}"
          << ",\"yolo\":{\"fps\":" << detect_->fps() << ",\"signal_score\":" << detect_->last_signal_score() << "}"
          << ",\"refit_supported\":true,\"camera_reset_supported\":" << (!camera_reset_path_.empty() ? "true" : "false")
          << ",\"camera_reset_allowed\":" << (can_reset_camera ? "true" : "false")
          << ",\"camera_reset_pending\":" << (camera_reset_at_.load() > 0.0 ? "true" : "false");
      }
      {   // ERPM 통신 방식 (웹 헤더 칩): 설정(uart/can)과 지금 실제로 쓰는 경로, 마지막 수신 뒤 경과 ms
        const double can_age = now - last_can_erpm_rx_.load(), uart_age = now - last_uart_erpm_rx_.load();
        const bool can_mode = static_cast<bool>(erpm_stamped_sub_);
        const char * active = erpm_active(now);
        x << ",\"erpm\":{\"mode\":\"" << (can_mode ? "can" : "uart") << "\",\"active\":\"" << active << "\"";
        if (can_mode && can_age < 1e6) x << ",\"can_age_ms\":" << std::lround(can_age * 1000.0);
        if (uart_age < 1e6) x << ",\"uart_age_ms\":" << std::lround(uart_age * 1000.0);
        x << "}";
      }
      x << ",\"lane_models\":" << lane_models_json();
      if (tunnel_enabled_) x << ",\"tcn\":" << tcn_telemetry_.json(now - t_start_);
      x << ",\"camera_exposure\":" << camera_exposure_json();
      {   // 단계별 연산의 목표 FPS와 TCN 입력 FPS (TCN 노드가 잰 값, 1초 넘게 보고가 없으면 null)
        const double yolo = std::min(registry_.get("yolo.max_fps"), target_rgb_fps_);
        x << ",\"stage_targets\":{\"rgb\":" << target_rgb_fps_ << ",\"rgb_inside\":30,\"depth\":" << target_depth_fps_
          << ",\"imu\":" << target_imu_hz_ << ",\"yolo\":" << yolo << ",\"tcn_input\":30,\"tcn_infer\":10,\"ir\":30,\"web\":30}"
          << ",\"tcn_source_fps\":";
        if (tunnel_enabled_ && now - tcn_source_t_ <= 1.0) x << tcn_source_fps_; else x << "null";
      }
      if (drive_t0_ > 0 && f.state == "DRIVING") x << ",\"drive_s\":" << (now - drive_t0_);
      x << ",\"record\":" << record_status_json() << "}";
      j.pop_back();
      j += x.str();
    }
    if (f.state == "DRIVING") { if (drive_t0_ <= 0) drive_t0_ = now; } else drive_t0_ = 0;
    web_->publish_telemetry(std::move(j));
    if (full) loop_->stats().record("web", t0, acd::now_sec());
  }

  // ------------------------------------------------------------------ 기록 (콘 관측·수동 주행 녹화)
  static std::string time_string(const char * fmt) {
    char b[64];
    const std::time_t now = std::time(nullptr);
    std::strftime(b, sizeof(b), fmt, std::localtime(&now));
    return b;
  }

  void open_cone_log(const std::string & dir, std::string name) {   // name이 비면 cone_obs_<시각>.csv
    if (!cone_log_enabled_) return;
    std::lock_guard<std::mutex> l(cone_log_m_);
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if (name.empty()) name = time_string("cone_obs_%Y-%m-%d_%H%M%S.csv");
    cone_log_ = std::make_unique<std::ofstream>(dir + "/" + name);
    if (!*cone_log_) { RCLCPP_WARN(get_logger(), "cannot write cone log in %s", dir.c_str()); cone_log_.reset(); return; }
    *cone_log_ << std::setprecision(10)
               << "t_rgb,t_depth,t_pose,id,class,local_x,local_y,front_x,front_y,range,bearing,pose_x,pose_y,pose_yaw,"
                  "speed,yaw_rate,gyro_bias,world_x,world_y,mem_x,mem_y,hits\n";
    RCLCPP_INFO(get_logger(), "cone observation log: %s/%s", dir.c_str(), name.c_str());
  }

  bool recording() { std::lock_guard<std::mutex> l(rec_m_); return bool(rec_); }
  bool perf_active() { std::lock_guard<std::mutex> l(perf_m_); return bool(perf_log_); }

  // <log.dir>/manual/<시각>_<상황>/ meta.json, params.yaml(auto_control), ros_params.yaml(모든 노드), param_changes.csv(녹화 중 변경),
  //   frames.csv, cone_obs.csv, control.csv
  //   perf=true면 추가로 perf.csv(모든 단계 기록 한 줄씩: 웹 스테이지 표와 같은 값), usage.csv(1초마다 CPU·GPU·메모리)
  //   → tools/analyze_perf.py 로 단계별 p50/p90/p99
  acd::Reply record_start(std::string label, bool perf = false) {
    for (auto & ch : label) if (!std::isalnum(static_cast<unsigned char>(ch)) && ch != '-' && ch != '_') ch = '_';
    if (label.empty()) label = "run";
    std::string dir;
    {
      std::lock_guard<std::mutex> l(rec_m_);
      if (rec_) return {false, "이미 녹화 중: " + rec_dir_};
      dir = log_dir_ + "/manual/" + time_string("%Y-%m-%d_%H%M%S") + "_" + label;
      std::error_code ec;
      std::filesystem::create_directories(dir, ec);
      rec_ = std::make_unique<std::ofstream>(dir + "/frames.csv");
      if (!*rec_) { rec_.reset(); return {false, "폴더를 만들 수 없음: " + dir}; }
      *rec_ << std::setprecision(10)
            << "t,pose_x,pose_y,pose_yaw,speed,yaw_rate,state,plan_mode,rollout_ok,obstacle_active,left,right,path,plan,cones,center";
      if (rc_.boundary_return) *rec_ << ",boundary_return_side,boundary_return_decision";
      *rec_ << '\n';
      rec_dir_ = dir;
      rec_t0_ = acd::now_sec();
      rec_frames_ = 0;
      param_log_ = std::make_unique<std::ofstream>(dir + "/param_changes.csv");
      *param_log_ << "t,node,name,old,new\n";
      // 제어 주기마다: 종방향 명령·속도 상한·신호등·정지선 (tools/analyze_stops.py)
      control_log_ = std::make_unique<std::ofstream>(dir + "/control.csv");
      *control_log_ << std::setprecision(10)
                    << "t,state,phase,speed,raw_speed,target,plan_target,cap_plan,cap_lead,cap_traffic,duty,brake_current,"
                       "brake_mode,publish,signal,red_pending,line_tracked,committed,holding,passing,line_m,"
                       "stop_line_raw_m,stop_line_raw_t,odom_distance,erpm_source\n";
      control_rows_ = 0;
      loop_->set_recording(true);
    }
    if (perf) start_perf_log(dir);
    double camera_x = 0;
    { std::lock_guard<std::mutex> l(status_m_); if (reference_) camera_x = reference_->position_vehicle_m[0]; }
    {
      std::ofstream y(dir + "/params.yaml");
      y << registry_.to_yaml("auto_drive");
      std::ofstream m(dir + "/meta.json");
      m << "{\"label\":\"" << label << "\",\"started\":\"" << time_string("%Y-%m-%d %H:%M:%S") << "\",\"camera_x\":" << camera_x
        << ",\"wheelbase\":" << rc_.wheelbase << ",\"vehicle_length\":" << registry_.get("plan.vehicle_length_m")
        << ",\"vehicle_width\":" << registry_.get("plan.vehicle_width_m") << ",\"rear_overhang\":" << registry_.get("plan.vehicle_rear_overhang_m")
        << ",\"cone_size\":" << registry_.get("object.cone_size_m") << ",\"memory_mode\":" << registry_.get("memory.mode");
      if (rc_.boundary_return) m << ",\"boundary_return\":true";
      if (perf) m << ",\"perf_log\":true";
      m << "}\n";
    }
    open_cone_log(dir, "cone_obs.csv");
    if (param_dump_thread_.joinable()) param_dump_thread_.join();   // 직전 녹화의 덤프가 아직 돌고 있으면 끝날 때까지
    param_dump_thread_ = std::thread([this, dir] { dump_all_params(dir + "/ros_params.yaml"); });
    RCLCPP_INFO(get_logger(), "manual recording start: %s%s", dir.c_str(), perf ? " (+perf)" : "");
    return {true, dir};
  }

  acd::Reply record_stop() {
    std::string dir;
    int frames = 0;
    {
      std::lock_guard<std::mutex> l(rec_m_);
      if (!rec_) return {false, "녹화 중이 아님"};
      loop_->set_recording(false);
      rec_->flush();
      rec_.reset();
      param_log_.reset();
      if (control_log_) { control_log_->flush(); control_log_.reset(); }
      dir = rec_dir_;
      frames = rec_frames_;
      rec_last_ = dir;
    }
    { std::lock_guard<std::mutex> l(cone_log_m_); cone_log_.reset(); }
    stop_perf_log();
    RCLCPP_INFO(get_logger(), "manual recording saved: %s (%d frames)", dir.c_str(), frames);
    return {true, dir + " (" + std::to_string(frames) + " 프레임)"};
  }

  // 퍼포먼스 로그: StageStats에 들어오는 모든 기록(차선 지연·추론, 계획, 제어, YOLO, 깊이 대기, 카메라·IMU 도착 …)을 그대로 남긴다.
  // t_end는 control.csv의 t와 같은 시계(now_sec). yolo_boxes는 ms 칸에 개수(개)가 들어간다
  void start_perf_log(const std::string & dir) {
    {
      std::lock_guard<std::mutex> l(perf_m_);
      perf_log_ = std::make_unique<std::ofstream>(dir + "/perf.csv");
      usage_log_ = std::make_unique<std::ofstream>(dir + "/usage.csv");
      if (!*perf_log_ || !*usage_log_) {
        perf_log_.reset();
        usage_log_.reset();
        RCLCPP_WARN(get_logger(), "perf log: cannot write %s", dir.c_str());
        return;
      }
      *perf_log_ << std::setprecision(10) << "t_end,stage,ms\n";
      *usage_log_ << std::setprecision(10) << "t,cpu_percent,process_cpu_percent,mem_percent,gpu_percent\n";
      perf_rows_ = 0;
      perf_sysmon_.sample(acd::now_sec());   // 첫 표본의 CPU % 기준점
    }
    loop_->stats().set_sink([this](const std::string & stage, double start, double end) {
      std::lock_guard<std::mutex> l(perf_m_);
      if (!perf_log_) return;
      *perf_log_ << end << ',' << stage << ',' << (end - start) * 1000.0 << '\n';
      if (++perf_rows_ % 500 == 0) perf_log_->flush();
    });
  }

  void stop_perf_log() {
    loop_->stats().set_sink({});
    std::lock_guard<std::mutex> l(perf_m_);
    perf_log_.reset();
    usage_log_.reset();
  }

  void log_perf_usage() {
    std::lock_guard<std::mutex> l(perf_m_);
    if (!usage_log_) return;
    const double now = acd::now_sec();
    const auto u = perf_sysmon_.sample(now);
    *usage_log_ << now << ',' << u.cpu_percent << ',' << u.process_cpu_percent << ',' << u.mem_percent << ',';
    if (u.gpu_percent) *usage_log_ << *u.gpu_percent;
    *usage_log_ << '\n';
    usage_log_->flush();
  }

  static void put_pts(std::ostream & o, const std::vector<acd::Vec2> & v, std::size_t max_n) {
    const std::size_t stride = std::max<std::size_t>(1, (v.size() + max_n - 1) / std::max<std::size_t>(1, max_n));
    for (std::size_t i = 0; i < v.size(); i += stride) o << (i ? ";" : "") << std::fixed << std::setprecision(3) << v[i].x << ' ' << v[i].y;
    o << std::defaultfloat << std::setprecision(10);
  }

  void record_frame(const acd::RecordFrame & f) {
    std::lock_guard<std::mutex> l(rec_m_);
    if (!rec_) return;
    auto & o = *rec_;
    o << f.t << ',' << f.pose.x << ',' << f.pose.y << ',' << f.pose.yaw << ',' << f.speed << ',' << f.yaw_rate << ',' << f.state << ','
      << f.plan_mode << ',' << int(f.rollout_ok) << ',' << int(f.obstacle_active) << ',';
    put_pts(o, f.left, 40); o << ',';
    put_pts(o, f.right, 40); o << ',';
    put_pts(o, f.path, 40); o << ',';
    put_pts(o, f.plan_path, 40); o << ',';
    put_pts(o, f.cones_world, 60); o << ',';
    put_pts(o, f.center, 40);
    if (rc_.boundary_return) o << ',' << f.boundary_return_side << ',' << f.boundary_return_decision;
    o << '\n';
    if (++rec_frames_ % 30 == 0) o.flush();
  }

  void record_control(const acd::ControlRecord & r) {
    const char * source = erpm_active(acd::now_sec());   // 락 밖 원자값만 읽음
    std::lock_guard<std::mutex> l(rec_m_);
    if (!control_log_) return;
    auto & o = *control_log_;
    const auto num = [&o](double v) { if (std::isfinite(v)) o << v; o << ','; };   // NaN·inf는 빈칸
    o << r.t << ',' << r.state << ',' << r.phase << ',';
    num(r.speed); num(r.raw_speed); num(r.target); num(r.plan_target); num(r.cap_plan); num(r.cap_lead); num(r.cap_traffic);
    num(r.duty); num(r.brake_current);
    o << int(r.brake_mode) << ',' << int(r.publish) << ',' << r.signal << ',' << int(r.red_pending) << ',' << int(r.line_tracked) << ','
      << int(r.committed) << ',' << int(r.holding) << ',' << int(r.passing) << ',';
    num(r.line_m); num(r.stop_line_raw_m); num(r.stop_line_raw_t); num(r.odom_distance);
    o << source << '\n';
    if (++control_rows_ % 100 == 0) o.flush();
  }

  // 지금 오도메트리에 들어가는 ERPM 경로 (웹 칩·control.csv 공용)
  const char * erpm_active(double now) const {
    const double can_age = now - last_can_erpm_rx_.load(), uart_age = now - last_uart_erpm_rx_.load();
    const bool can_mode = static_cast<bool>(erpm_stamped_sub_);
    return can_mode && can_age <= can_fallback_sec_ ? "CAN" : uart_age <= 0.5 ? (can_mode ? "UART_FALLBACK" : "UART") : "NONE";
  }

  void log_param_change(const std::string & node, const std::string & name, const std::string & old_value, const std::string & new_value) {
    std::lock_guard<std::mutex> l(rec_m_);
    if (!param_log_) return;
    *param_log_ << std::fixed << std::setprecision(3) << acd::now_sec() - rec_t0_ << std::defaultfloat << ',' << csv_field(node) << ','
                << csv_field(name) << ',' << csv_field(old_value) << ',' << csv_field(new_value) << '\n';
    param_log_->flush();
  }

  void on_parameter_event(const rcl_interfaces::msg::ParameterEvent & e) {
    if (e.node == get_fully_qualified_name()) return;   // 이 노드는 apply_tuning에서 이전 값과 함께 기록
    if (!recording()) return;
    for (const auto & p : e.new_parameters) log_param_change(e.node, p.name, "", param_yaml(rclcpp::ParameterValue(p.value)));
    for (const auto & p : e.changed_parameters) log_param_change(e.node, p.name, "", param_yaml(rclcpp::ParameterValue(p.value)));
    for (const auto & p : e.deleted_parameters) log_param_change(e.node, p.name, "", "(deleted)");
  }

  // 녹화 시작 시점 ROS 그래프의 모든 노드 파라미터를 ros2 param dump 형식으로 저장 (별도 스레드, 응답은 MT 실행기가 처리)
  void dump_all_params(const std::string & path) {
    auto nodes = get_node_names();
    std::sort(nodes.begin(), nodes.end());
    nodes.erase(std::unique(nodes.begin(), nodes.end()), nodes.end());
    std::ostringstream y;
    y << "# 녹화 시작 시점의 모든 노드 파라미터. 응답이 없던 노드는 주석으로 남김\n";
    int ok = 0, failed = 0;
    for (const auto & node : nodes) {
      if (stopping_) return;
      if (node.rfind("/_ros2cli", 0) == 0) continue;
      auto client = std::make_shared<rclcpp::AsyncParametersClient>(this, node);
      if (!client->wait_for_service(500ms)) { y << "# " << node << ": 파라미터 서비스 없음\n"; ++failed; continue; }
      auto listed = client->list_parameters({}, rcl_interfaces::srv::ListParameters::Request::DEPTH_RECURSIVE);
      if (listed.wait_for(2s) != std::future_status::ready) { y << "# " << node << ": 목록 응답 없음\n"; ++failed; continue; }
      auto names = listed.get().names;
      std::sort(names.begin(), names.end());
      std::vector<rclcpp::Parameter> values;
      if (!names.empty()) {
        auto got = client->get_parameters(names);
        if (got.wait_for(2s) != std::future_status::ready) { y << "# " << node << ": 값 응답 없음\n"; ++failed; continue; }
        values = got.get();
      }
      y << node << ":\n  ros__parameters:" << (values.empty() ? " {}" : "") << '\n';
      for (const auto & p : values) y << "    " << p.get_name() << ": " << param_yaml(p.get_parameter_value()) << '\n';
      ++ok;
    }
    std::ofstream out(path);
    out << y.str();
    if (out) RCLCPP_INFO(get_logger(), "recording params: %s (%d nodes, %d no reply)", path.c_str(), ok, failed);
    else RCLCPP_WARN(get_logger(), "recording params: cannot write %s", path.c_str());
  }

  std::string record_status_json() {
    const bool perf = perf_active();   // rec_m_ 밖에서 (락 중첩 없이)
    std::lock_guard<std::mutex> l(rec_m_);
    std::ostringstream s;
    s << "{\"active\":" << (rec_ ? "true" : "false") << ",\"dir\":\"" << json_escape(rec_ ? rec_dir_ : rec_last_) << "\",\"seconds\":"
      << (rec_ ? acd::now_sec() - rec_t0_ : 0.0) << ",\"frames\":" << rec_frames_ << ",\"perf\":" << (perf ? "true" : "false") << "}";
    return s.str();
  }

  struct Pose { double height, roll, pitch; };

  acd::ParamRegistry registry_;
  acd::RuntimeConfig rc_;
  acd::ModelConfig models_;
  std::array<acd::SegModelConfig, 3> seg_models_;
  double camera_yaw_deg_{0}, fixed_view_zoom_{1.25};
  std::string params_save_path_, lane_model_node_;
  struct LaneModelChoice { std::string rgb_path, rgb_precision, ir_path, ir_precision; };
  std::array<LaneModelChoice, 4> lane_models_;   // lane.model 0..3 (settings.cpp 옵션과 같은 순서)
  std::array<acd::LaneModelLive, 2> lane_live_;   // 실제로 쓰는 모델: [0] RGB line_detactor, [1] IR ir_line_detactor (status_m_)
  std::string camera_reset_path_;
  bool camera_reset_vesc_required_{true};
  std::atomic<double> camera_reset_at_{0.0};
  std::vector<std::string> ir_model_nodes_;
  bool last_imu_used_{false}, last_imu_calibrated_{true};   // 제어 스레드(watchdog)만
  std::string last_imu_message_;
  std::atomic<double> imu_refit_hold_until_{0.0};   // Refit 성공 직후 IMU 재보정 확인 (상태 스레드가 씀)
  std::vector<std::string> ir_model_status_;
  bool tunnel_enabled_{false};
  std::unique_ptr<acd::ControlLoop> loop_;
  std::unique_ptr<acd::DetectWorker> detect_;
  std::unique_ptr<acd::WebServer> web_;
  acd::SystemMonitor sysmon_;
  acd::SystemUsage usage_;
  acd::TunnelTcnTelemetry tcn_telemetry_;   // web_group_에서만 갱신·조회
  double tcn_source_fps_{0}, tcn_source_t_{-1e9};   // web_group_에서만 (TCN 구독·텔레메트리 모두 web_group_)
  double target_rgb_fps_{60}, target_imu_hz_{200}, target_depth_fps_{30};
  double last_usage_t_{0}, last_status_t_{0}, last_lite_t_{0}, last_tesla_t_{0}, drive_t0_{0};
  const double t_start_{acd::now_sec()};
  // 점검·상태 (status_m_)
  std::mutex status_m_;
  std::mutex apply_settings_m_;
  std::mutex tuning_m_;
  std::mutex drive_command_m_;
  std::optional<rclcpp::Client<ForceIr>::FutureAndRequestId> force_ir_request_;
  bool force_ir_requested_value_{false};
  std::atomic<bool> force_ir_enabled_{false};
  std::optional<Pose> pose_;
  std::shared_ptr<const bev_handoff::ObstacleReference> reference_;
  bool yolo_ready_{false}, inspection_done_{false}, tunnel_inside_{false};
  std::string handover_mode_{"-"}, lane_source_{"RGB"}, tunnel_state_{"OUTSIDE"};
  std::optional<double> lane_source_changed_s_;
  double last_ir_lane_t_{-1e9};
  bool last_ir_lane_valid_{false};
  bev_handoff::LaneControlHints hint_base_;
  std::atomic<unsigned> hint_version_{0};
  std::mutex hint_m_;   // last_hint_*
  unsigned last_hint_version_{~0u};
  bool last_hint_want_{false};
  std::atomic<double> last_lane_t_{0}, last_joy_t_{-1e9}, last_publish_t_{-1e9};
  int joy_start_button_{0}, joy_refit_button_{1}, joy_stop_button_{2};
  bool joy_start_was_{false}, joy_refit_was_{false}, joy_stop_was_{false};
  // 영상·깊이
  std::uint64_t camera_consumer_{0}, device_consumer_{0};
  std::chrono::steady_clock::time_point last_depth_{};
  std::atomic<bool> stopping_{false}, bev_wanted_{false};
  double last_bev_tap_t_{0};
  std::mutex bev_m_;
  std::condition_variable bev_cv_;
  std::shared_ptr<const bev_handoff::DirectBevFrame> bev_pending_;
  cv::Mat ir_bev_pending_;                                  // 터널 안 IR BEV (bev_m_)
  std::atomic<bool> tunnel_view_{false};                    // 터널 안: 웹 카메라·BEV 원본을 IR로
  std::atomic<double> last_ir_bev_t_{-1e9};
  std::chrono::steady_clock::time_point last_ir_camera_at_{};
  // 테슬라 프리뷰 이벤트 (웹 타이머 스레드에서만 쓴다, latest_rgb_만 카메라 스레드와 나눔)
  acd::DriveEvents events_;
  std::atomic<bool> tesla_wanted_{false};
  std::mutex event_m_;
  std::shared_ptr<const bev_handoff::DirectCameraFrame> latest_rgb_;
  long long event_id_{0};
  std::string event_label_;
  double event_t_{-1e9};
  bool event_rgb_{false}, event_ir_{false};
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr ir_bev_sub_;
  rclcpp::TimerBase::SharedPtr ir_camera_timer_;
  std::thread inspect_thread_, depth_thread_, bev_thread_, param_dump_thread_;
  // 기록
  std::mutex rec_m_;
  std::unique_ptr<std::ofstream> rec_;
  std::unique_ptr<std::ofstream> control_log_;   // rec_m_ 로 보호
  std::uint64_t control_rows_{0};
  std::unique_ptr<std::ofstream> param_log_;   // 녹화 중 파라미터 변경 (rec_m_)
  rclcpp::Subscription<rcl_interfaces::msg::ParameterEvent>::SharedPtr param_events_sub_;
  std::string rec_dir_, rec_last_;
  std::mutex perf_m_;   // 퍼포먼스 로그 (perf.csv, usage.csv)
  std::unique_ptr<std::ofstream> perf_log_, usage_log_;
  std::uint64_t perf_rows_{0};
  acd::SystemMonitor perf_sysmon_;   // 텔레메트리용 sysmon_과 따로 (다른 스레드)
  double rec_t0_{0};
  int rec_frames_{0};
  bool cone_log_enabled_{true};
  std::string log_dir_;
  std::mutex cone_log_m_;
  std::unique_ptr<std::ofstream> cone_log_;
  // ROS
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr duty_pub_, brake_pub_, servo_pub_, servo_center_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr request_pub_, refit_pub_, tcn_tuning_pub_;
  std::atomic<bool> refit_sent_{false};   // 제어 스레드(watchdog)가 쓰고 상태 스레드가 읽음
  double refit_t0_{0};
  std::string refit_failure_;   // status_m_
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr erpm_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr erpm_stamped_sub_;
  double can_fallback_sec_{0.2};
  std::atomic<double> last_can_erpm_rx_{-1e9}, last_uart_erpm_rx_{-1e9};   // ERPM 콜백이 쓰고 웹 텔레메트리가 읽음
  std::string erpm_source_;   // 로그용 (vehicle 콜백 그룹에서만)
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr connected_sub_, force_ir_sub_;
  rclcpp::Client<ForceIr>::SharedPtr force_ir_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_, startup_sub_, lane_model_sub_, tunnel_sub_, tcn_sub_;
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> ir_model_subs_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<line_detactor_msgs::msg::LaneResult>::SharedPtr lane_sub_, ir_lane_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_, watchdog_, telemetry_, setup_timer_, perf_usage_timer_;
  rclcpp::CallbackGroup::SharedPtr imu_group_, vehicle_group_, control_group_, status_group_, web_group_;
  OnSetParametersCallbackHandle::SharedPtr on_set_;
};

}  // namespace auto_control

RCLCPP_COMPONENTS_REGISTER_NODE(auto_control::AutoDriveNode)
