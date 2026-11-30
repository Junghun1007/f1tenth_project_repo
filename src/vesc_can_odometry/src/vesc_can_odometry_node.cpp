// VESC CAN 상태 메시지(STATUS 1) → 수신 시각이 찍힌 ERPM + 카메라 IMU 안정화용 차량 가속도.
// auto_drive.launch.py erpm_source:=can 일 때만 올라간다. 기존 UART(vesc_bridge) 경로와 Python
// vehicle_dynamics_monitor는 건드리지 않는다 (CAN 경로가 검증되면 그쪽을 정리한다).
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <set>
#include <thread>

#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"
#include "vesc_can_odometry/can_backend.hpp"
#include "vesc_can_odometry/speed_estimator.hpp"
#include "vesc_can_odometry/vesc_can.hpp"

namespace vesc_can_odometry
{

using namespace std::chrono_literals;

class VescCanOdometryNode : public rclcpp::Node
{
public:
  explicit VescCanOdometryNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("vesc_can_odometry", options), estimator_(readEstimatorConfig())
  {
    backend_name_ = declare_parameter<std::string>("backend", "slcan");
    const auto interface = declare_parameter<std::string>("can_interface", "can0");
    const auto device = declare_parameter<std::string>("slcan_channel", "/dev/ttyACM0");
    const int bitrate = static_cast<int>(declare_parameter<int>("slcan_bitrate", 500000));
    // -1 = 자동: 처음 STATUS 1을 보낸 VESC 번호로 고정 (여러 대면 경고)
    const int controller = static_cast<int>(declare_parameter<int>("can_controller_id", -1));
    if (controller < -1 || controller > 255) {throw std::invalid_argument("can_controller_id must be -1 (auto) or 0..255");}
    controller_auto_ = controller < 0;
    controller_id_.store(controller);
    if (backend_name_ == "socketcan") {
      backend_ = makeSocketCanBackend(interface);
    } else if (backend_name_ == "slcan") {
      backend_ = makeSlcanBackend(device, bitrate);
    } else {
      throw std::invalid_argument("backend must be slcan or socketcan");
    }

    frame_id_ = declare_parameter<std::string>("vehicle_frame_id", "base_link");
    imu_yaw_axis_ = declare_parameter<std::string>("imu_yaw_axis", "y");
    imu_yaw_sign_ = declare_parameter<double>("imu_yaw_rate_sign", -1.0);
    imu_yaw_bias_ = declare_parameter<double>("imu_yaw_rate_bias_radps", 0.0);
    if ((imu_yaw_axis_ != "x" && imu_yaw_axis_ != "y" && imu_yaw_axis_ != "z") || !std::isfinite(imu_yaw_sign_) ||
      imu_yaw_sign_ == 0.0 || !std::isfinite(imu_yaw_bias_))
    {
      throw std::invalid_argument("invalid IMU yaw axis/sign/bias");
    }
    const bool publish_dynamics = declare_parameter<bool>("publish_dynamics", true);

    const auto sensor = rclcpp::SensorDataQoS();
    erpm_stamped_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
      declare_parameter<std::string>("erpm_stamped_topic", "/vesc/can/erpm_stamped"), sensor);
    erpm_pub_ = create_publisher<std_msgs::msg::Int32>(
      declare_parameter<std::string>("erpm_topic", "/vesc/can/measured_erpm"), sensor);
    if (publish_dynamics) {
      acceleration_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
        declare_parameter<std::string>("acceleration_topic", "/vehicle/dynamics/acceleration"), sensor);
      speed_pub_ = create_publisher<std_msgs::msg::Float32>(
        declare_parameter<std::string>("speed_topic", "/vehicle/dynamics/speed_mps"), sensor);
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        declare_parameter<std::string>("imu_topic", "/camera/imu"), rclcpp::SensorDataQoS().keep_last(20),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {onImu(*m);});
    }
    const double status_period = declare_parameter<double>("status_log_period_sec", 2.0);
    if (!std::isfinite(status_period) || status_period <= 0.0) {
      throw std::invalid_argument("status_log_period_sec must be positive");
    }
    status_timer_ = create_wall_timer(std::chrono::duration<double>(status_period), [this]() {logStatus();});
    RCLCPP_INFO(get_logger(), "VESC CAN odometry: %s, controller %s, gear ratio %.4f, dynamics %s",
      backend_->describe().c_str(), controller_auto_ ? "auto" : std::to_string(controller).c_str(),
      estimator_.totalGearRatio(), publish_dynamics ? "on" : "off");
    reader_ = std::thread([this]() {readLoop();});
  }

  ~VescCanOdometryNode() override
  {
    stop_.store(true);
    if (reader_.joinable()) {reader_.join();}
    backend_->close();
  }

private:
  EstimatorConfig readEstimatorConfig()
  {
    EstimatorConfig c;
    c.wheel_diameter_m = declare_parameter<double>("wheel_diameter_m", c.wheel_diameter_m);
    c.motor_pole_pairs = static_cast<int>(declare_parameter<int>("motor_pole_pairs", c.motor_pole_pairs));
    c.motor_pinion_teeth = static_cast<int>(declare_parameter<int>("motor_pinion_teeth", c.motor_pinion_teeth));
    c.spur_gear_teeth = static_cast<int>(declare_parameter<int>("spur_gear_teeth", c.spur_gear_teeth));
    c.differential_pinion_teeth =
      static_cast<int>(declare_parameter<int>("differential_pinion_teeth", c.differential_pinion_teeth));
    c.differential_ring_teeth =
      static_cast<int>(declare_parameter<int>("differential_ring_teeth", c.differential_ring_teeth));
    c.erpm_direction_sign = declare_parameter<double>("erpm_direction_sign", c.erpm_direction_sign);
    c.speed_scale_correction = declare_parameter<double>("speed_scale_correction", c.speed_scale_correction);
    c.speed_deadband_mps = declare_parameter<double>("speed_deadband_mps", c.speed_deadband_mps);
    c.speed_filter_time_constant_sec =
      declare_parameter<double>("speed_filter_time_constant_sec", c.speed_filter_time_constant_sec);
    c.acceleration_filter_time_constant_sec =
      declare_parameter<double>("acceleration_filter_time_constant_sec", c.acceleration_filter_time_constant_sec);
    c.maximum_speed_mps = declare_parameter<double>("maximum_speed_mps", c.maximum_speed_mps);
    c.maximum_longitudinal_acceleration_mps2 = declare_parameter<double>(
      "maximum_longitudinal_acceleration_mps2", c.maximum_longitudinal_acceleration_mps2);
    c.maximum_lateral_acceleration_mps2 =
      declare_parameter<double>("maximum_lateral_acceleration_mps2", c.maximum_lateral_acceleration_mps2);
    c.maximum_yaw_rate_radps = declare_parameter<double>("maximum_yaw_rate_radps", c.maximum_yaw_rate_radps);
    c.maximum_sample_interval_sec =
      declare_parameter<double>("maximum_sample_interval_sec", c.maximum_sample_interval_sec);
    c.sample_timeout_sec = declare_parameter<double>("sample_timeout_sec", c.sample_timeout_sec);
    c.imu_timeout_sec = declare_parameter<double>("imu_timeout_sec", c.imu_timeout_sec);
    return c;
  }

  static double steadyNowSec()
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void onImu(const sensor_msgs::msg::Imu & m)
  {
    const auto & w = m.angular_velocity;
    const double axis = imu_yaw_axis_ == "x" ? w.x : imu_yaw_axis_ == "y" ? w.y : w.z;
    const double yaw = imu_yaw_sign_ * (axis - imu_yaw_bias_);
    if (!std::isfinite(yaw)) {return;}
    std::lock_guard<std::mutex> lock(mutex_);
    estimator_.updateImuYawRate(yaw, steadyNowSec());   // 원본 Python과 같이 수신 시각
  }

  void readLoop()
  {
    auto next_open = std::chrono::steady_clock::now();
    std::string last_error;
    while (!stop_.load()) {
      if (!backend_->isOpen()) {
        if (std::chrono::steady_clock::now() < next_open) {std::this_thread::sleep_for(50ms); continue;}
        try {
          backend_->open();
          ++opens_;
          RCLCPP_INFO(get_logger(), "VESC CAN opened: %s", backend_->describe().c_str());
          last_error.clear();
        } catch (const std::exception & e) {
          if (last_error != e.what()) {
            RCLCPP_WARN(get_logger(), "VESC CAN open failed (%s), retrying every 1 s: %s",
              backend_->describe().c_str(), e.what());
            last_error = e.what();
          }
          next_open = std::chrono::steady_clock::now() + 1s;
          continue;
        }
      }
      try {
        for (const auto & timed : backend_->read(100)) {onFrame(timed);}
      } catch (const std::exception & e) {
        ++io_errors_;
        RCLCPP_WARN(get_logger(), "VESC CAN read error, reopening: %s", e.what());
        backend_->close();
        next_open = std::chrono::steady_clock::now() + 1s;
      }
    }
  }

  void onFrame(const TimedFrame & timed)
  {
    const auto status = decodeAnyStatus1(timed.frame);
    if (!status) {return;}
    int selected = controller_id_.load();
    if (selected < 0) {   // 자동: 처음 본 VESC로 고정
      selected = status->controller_id;
      controller_id_.store(selected);
      RCLCPP_INFO(get_logger(), "VESC CAN controller auto-selected: %d (fix it with can_controller_id:=%d)", selected, selected);
    }
    if (status->controller_id != selected) {
      ++other_status_frames_;
      if (other_controllers_.insert(status->controller_id).second) {
        RCLCPP_WARN(get_logger(), "VESC CAN: another VESC %d also sends STATUS 1; using %d (choose with can_controller_id:=N)",
          status->controller_id, selected);
      }
      return;
    }
    ++status_frames_;
    const rclcpp::Time stamp(timed.realtime_ns, RCL_ROS_TIME);
    geometry_msgs::msg::Vector3Stamped erpm;
    erpm.header.stamp = stamp;
    erpm.header.frame_id = "vesc_can";
    erpm.vector.x = status->erpm;              // x = ERPM, y = 모터 전류 A, z = duty
    erpm.vector.y = status->motor_current_a;
    erpm.vector.z = status->duty;
    erpm_stamped_pub_->publish(erpm);
    std_msgs::msg::Int32 plain;
    plain.data = status->erpm;
    erpm_pub_->publish(plain);
    last_erpm_.store(status->erpm);
    last_status_steady_ns_.store(timed.steady_ns);
    if (!acceleration_pub_) {return;}
    SpeedSample sample;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double t = static_cast<double>(timed.steady_ns) * 1e-9;
      estimator_.updateErpm(status->erpm, t);
      sample = estimator_.sample(t);
      yaw_fresh_.store(sample.yaw_rate_fresh);
    }
    if (!sample.valid) {return;}
    geometry_msgs::msg::Vector3Stamped acceleration;
    acceleration.header.stamp = stamp;   // ERPM 수신 시각 (Python 원본은 80 Hz 발행 시각)
    acceleration.header.frame_id = frame_id_;
    acceleration.vector.x = sample.longitudinal_acceleration_mps2;
    acceleration.vector.y = sample.lateral_acceleration_mps2;
    acceleration.vector.z = 0.0;
    acceleration_pub_->publish(acceleration);
    std_msgs::msg::Float32 speed;
    speed.data = static_cast<float>(sample.speed_mps);
    speed_pub_->publish(speed);
  }

  void logStatus()
  {
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    const double elapsed = std::max(1e-3, (now_ns - last_log_ns_) * 1e-9);
    const std::uint64_t frames = backend_->counters().frames.load(), status = status_frames_.load();
    const auto last = last_status_steady_ns_.load();
    const std::string age = last > 0 ? std::to_string(static_cast<long>((now_ns - last) / 1000000)) + "ms" : "--";
    if (last_log_ns_ > 0) {
      RCLCPP_INFO(get_logger(),
        "[VESC CAN] %s open=%s frames=%.1fHz vesc=%s status1=%.1fHz other_vesc=%lu erpm=%d age=%s errors(parse/io)=%lu/%lu "
        "opens=%lu imu_yaw=%s",
        backend_->describe().c_str(), backend_->isOpen() ? "yes" : "no", (frames - last_frames_) / elapsed,
        controller_text().c_str(), (status - last_status_) / elapsed,
        static_cast<unsigned long>(other_status_frames_.load()), last_erpm_.load(), age.c_str(),
        static_cast<unsigned long>(backend_->counters().parse_errors.load()), static_cast<unsigned long>(io_errors_.load()),
        static_cast<unsigned long>(opens_.load()), !acceleration_pub_ ? "off" : yaw_fresh_.load() ? "fresh" : "stale");
    }
    last_log_ns_ = now_ns;
    last_frames_ = frames;
    last_status_ = status;
  }

  std::string controller_text() const
  {
    const int id = controller_id_.load();
    if (id < 0) {return "auto(waiting)";}
    return std::to_string(id) + (controller_auto_ ? "(auto)" : "");
  }

  SpeedEstimator estimator_;
  std::string backend_name_, frame_id_, imu_yaw_axis_;
  double imu_yaw_sign_{-1.0}, imu_yaw_bias_{0.0};
  bool controller_auto_{true};
  std::atomic<int> controller_id_{-1};   // 수신 스레드가 자동 선택하고 상태 로그가 읽는다
  std::set<int> other_controllers_;      // 수신 스레드 전용
  std::atomic<std::uint64_t> other_status_frames_{0};
  std::unique_ptr<CanBackend> backend_;
  std::mutex mutex_;
  std::thread reader_;
  std::atomic<bool> stop_{false}, yaw_fresh_{false};
  std::atomic<int> last_erpm_{0};
  std::atomic<std::int64_t> last_status_steady_ns_{0};
  std::atomic<std::uint64_t> status_frames_{0}, io_errors_{0}, opens_{0};
  std::int64_t last_log_ns_{0};
  std::uint64_t last_frames_{0}, last_status_{0};
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr erpm_stamped_pub_, acceleration_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr erpm_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr speed_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace vesc_can_odometry

RCLCPP_COMPONENTS_REGISTER_NODE(vesc_can_odometry::VescCanOdometryNode)
