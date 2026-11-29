#pragma once
// ERPM → 속도·종가속도, IMU 요레이트 → 횡가속도. ROS 의존 없음.
// vehicle_dynamics_monitor/dynamics_estimator.py(VehicleDynamicsEstimator)의 update_erpm·update_imu_yaw_rate·sample을
// 같은 식으로 옮긴 것 (yaw_rate_source = imu 경로만; 조향 대체 경로는 보정되지 않아 기본에서도 쓰지 않음).
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace vesc_can_odometry
{

struct EstimatorConfig
{
  double wheel_diameter_m{0.1095};
  int motor_pole_pairs{2};
  int motor_pinion_teeth{13};
  int spur_gear_teeth{54};
  int differential_pinion_teeth{13};
  int differential_ring_teeth{37};
  double erpm_direction_sign{1.0};
  double speed_scale_correction{1.0};
  double speed_deadband_mps{0.03};
  double speed_filter_time_constant_sec{0.05};
  double acceleration_filter_time_constant_sec{0.12};
  double maximum_speed_mps{6.0};
  double maximum_longitudinal_acceleration_mps2{15.0};
  double maximum_lateral_acceleration_mps2{15.0};
  double maximum_yaw_rate_radps{8.0};
  double maximum_sample_interval_sec{0.10};
  double sample_timeout_sec{0.15};
  double imu_timeout_sec{0.10};

  void validate() const
  {
    const auto positive = [](double v) {return std::isfinite(v) && v > 0.0;};
    if (!positive(wheel_diameter_m) || motor_pole_pairs <= 0 || motor_pinion_teeth <= 0 || spur_gear_teeth <= 0 ||
      differential_pinion_teeth <= 0 || differential_ring_teeth <= 0 || !std::isfinite(erpm_direction_sign) ||
      erpm_direction_sign == 0.0 || !positive(speed_scale_correction) || !std::isfinite(speed_deadband_mps) ||
      speed_deadband_mps < 0.0 || !positive(speed_filter_time_constant_sec) ||
      !positive(acceleration_filter_time_constant_sec) || !positive(maximum_speed_mps) ||
      !positive(maximum_longitudinal_acceleration_mps2) || !positive(maximum_lateral_acceleration_mps2) ||
      !positive(maximum_yaw_rate_radps) || !positive(maximum_sample_interval_sec) || !positive(sample_timeout_sec) ||
      !positive(imu_timeout_sec))
    {
      throw std::invalid_argument("invalid vehicle speed estimator configuration");
    }
  }
};

struct SpeedSample
{
  bool valid{false};            // ERPM이 sample_timeout 안에 들어옴
  int measured_erpm{0};
  double raw_speed_mps{0.0};
  double speed_mps{0.0};
  double longitudinal_acceleration_mps2{0.0};
  double yaw_rate_radps{0.0};   // IMU가 imu_timeout 안이고 움직임이 유효할 때만
  bool yaw_rate_fresh{false};
  double lateral_acceleration_mps2{0.0};
  double motor_rpm{0.0};
  double wheel_rpm{0.0};
};

class SpeedEstimator
{
public:
  explicit SpeedEstimator(EstimatorConfig config = {})
  : config_(config)
  {
    config_.validate();
    total_gear_ratio_ = static_cast<double>(config_.spur_gear_teeth) / config_.motor_pinion_teeth *
      static_cast<double>(config_.differential_ring_teeth) / config_.differential_pinion_teeth;
    meters_per_second_per_erpm_ = std::copysign(1.0, config_.erpm_direction_sign) * config_.speed_scale_correction *
      M_PI * config_.wheel_diameter_m / (60.0 * config_.motor_pole_pairs * total_gear_ratio_);
  }

  const EstimatorConfig & config() const {return config_;}
  double totalGearRatio() const {return total_gear_ratio_;}

  void updateErpm(int measured_erpm, double t)
  {
    requireFinite(t);
    const double raw = speedFromErpm(measured_erpm);
    const auto previous_t = last_motion_t_;
    measured_erpm_ = measured_erpm;
    raw_speed_ = raw;
    last_motion_t_ = t;
    if (!previous_t) {
      speed_ = raw;
      acceleration_ = 0.0;
      return;
    }
    const double dt = t - *previous_t;
    if (dt <= 0.0) {return;}
    if (dt > config_.maximum_sample_interval_sec) {
      speed_ = raw;
      acceleration_ = 0.0;
      return;
    }
    const double previous_speed = speed_;
    speed_ += filterGain(dt, config_.speed_filter_time_constant_sec) * (raw - speed_);
    const double raw_acceleration = clamp((speed_ - previous_speed) / dt,
        -config_.maximum_longitudinal_acceleration_mps2, config_.maximum_longitudinal_acceleration_mps2);
    acceleration_ += filterGain(dt, config_.acceleration_filter_time_constant_sec) * (raw_acceleration - acceleration_);
    // 원본과 같이: 원시 속도가 0이고 필터 속도도 데드밴드 안이면 정확히 정지로 맞춘다
    if (raw == 0.0 && std::abs(speed_) <= config_.speed_deadband_mps) {
      speed_ = 0.0;
      acceleration_ = 0.0;
    }
  }

  void updateImuYawRate(double yaw_rate_radps, double t)
  {
    requireFinite(t);
    if (!std::isfinite(yaw_rate_radps)) {throw std::invalid_argument("yaw rate must be finite");}
    imu_yaw_rate_ = clamp(yaw_rate_radps, -config_.maximum_yaw_rate_radps, config_.maximum_yaw_rate_radps);
    last_imu_t_ = t;
  }

  SpeedSample sample(double t) const
  {
    requireFinite(t);
    SpeedSample s;
    const bool motion_fresh = fresh(last_motion_t_, t, config_.sample_timeout_sec);
    const bool imu_fresh = fresh(last_imu_t_, t, config_.imu_timeout_sec);
    double yaw = imu_fresh ? imu_yaw_rate_ : 0.0;
    if (!motion_fresh) {yaw = 0.0;}
    s.valid = motion_fresh;
    s.measured_erpm = measured_erpm_;
    s.raw_speed_mps = raw_speed_;
    s.speed_mps = speed_;
    s.longitudinal_acceleration_mps2 = motion_fresh ? acceleration_ : 0.0;
    s.yaw_rate_radps = yaw;
    s.yaw_rate_fresh = imu_fresh;
    s.lateral_acceleration_mps2 = clamp(speed_ * yaw,
        -config_.maximum_lateral_acceleration_mps2, config_.maximum_lateral_acceleration_mps2);
    s.motor_rpm = static_cast<double>(measured_erpm_) / config_.motor_pole_pairs;
    s.wheel_rpm = s.motor_rpm / total_gear_ratio_;
    return s;
  }

private:
  static double clamp(double v, double lo, double hi) {return std::max(lo, std::min(hi, v));}
  static double filterGain(double dt, double tau) {return -std::expm1(-dt / tau);}
  static bool fresh(const std::optional<double> & last, double t, double timeout)
  {
    if (!last) {return false;}
    const double age = t - *last;
    return 0.0 <= age && age <= timeout;
  }
  static void requireFinite(double t)
  {
    if (!std::isfinite(t)) {throw std::invalid_argument("timestamp must be finite");}
  }
  double speedFromErpm(int erpm) const
  {
    double v = static_cast<double>(erpm) * meters_per_second_per_erpm_;
    if (std::abs(v) < config_.speed_deadband_mps) {v = 0.0;}
    return clamp(v, -config_.maximum_speed_mps, config_.maximum_speed_mps);
  }

  EstimatorConfig config_;
  double total_gear_ratio_{1.0};
  double meters_per_second_per_erpm_{0.0};
  int measured_erpm_{0};
  double raw_speed_{0.0}, speed_{0.0}, acceleration_{0.0}, imu_yaw_rate_{0.0};
  std::optional<double> last_motion_t_, last_imu_t_;
};

}  // namespace vesc_can_odometry
