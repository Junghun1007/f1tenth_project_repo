// Copied from src/cone_drive_test/src/core/odometry.cpp (1113ML) — auto_control로 옮김
#include "auto_control/drive/core/odometry.hpp"
#include <cmath>

namespace auto_control::drive {

void Odometry::reset(const Pose2 & p, double t) {
  psi_ = p.yaw;
  rx_ = p.x - L_ * std::cos(psi_);
  ry_ = p.y - L_ * std::sin(psi_);
  hist_.clear();
  hist_.push_back({t, pose(), dist_});
}

void Odometry::update(double t, double v, double w) {
  if (!hist_.empty() && t <= hist_.back().t) return;   // 시각이 뒤로 가면 이력에 넣지 않음
  const double dt = hist_.empty() ? 0.0 : t - hist_.back().t;
  if (dt > 0) {
    // 속도와 요레이트가 일정한 이 구간의 뒷차축 원호를 적분한다.
    const double half_turn = w * dt / 2.0;
    const double chord_scale = std::abs(half_turn) < 1e-6 ? 1.0 : std::sin(half_turn) / half_turn;
    const double chord = v * dt * chord_scale;
    rx_ += chord * std::cos(psi_ + half_turn);
    ry_ += chord * std::sin(psi_ + half_turn);
    psi_ += 2.0 * half_turn;
    dist_ += std::abs(v) * dt;
  }
  hist_.push_back({t, pose(), dist_});
  while (hist_.size() > 2 && hist_.front().t < t - history_) hist_.pop_front();
}

Pose2 Odometry::pose() const { return {rx_ + L_ * std::cos(psi_), ry_ + L_ * std::sin(psi_), psi_}; }

Pose2 Odometry::predict(double dt, double v, double w) const {
  if (!(dt > 0)) return pose();
  const double mid = psi_ + 0.5 * w * dt;   // 중점 방향으로 한 걸음 (dt ≤ 0.1 s라 충분)
  const double rx = rx_ + v * std::cos(mid) * dt, ry = ry_ + v * std::sin(mid) * dt, psi = psi_ + w * dt;
  return {rx + L_ * std::cos(psi), ry + L_ * std::sin(psi), psi};
}

std::optional<Pose2> Odometry::pose_at(double t) const {
  if (hist_.empty() || t < hist_.front().t - 1e-9 || t > hist_.back().t + 1e-9) return std::nullopt;
  for (std::size_t i = 1; i < hist_.size(); ++i) {
    const auto & a = hist_[i - 1];
    const auto & b = hist_[i];
    if (t <= b.t + 1e-12) {
      const double u = b.t > a.t ? (t - a.t) / (b.t - a.t) : 1.0;
      double dyaw = b.front.yaw - a.front.yaw;
      dyaw = std::atan2(std::sin(dyaw), std::cos(dyaw));
      return Pose2{a.front.x + (b.front.x - a.front.x) * u, a.front.y + (b.front.y - a.front.y) * u, a.front.yaw + dyaw * u};
    }
  }
  return hist_.back().front;
}

}  // namespace auto_control::drive

namespace auto_control::drive {
std::optional<double> Odometry::distance_at(double t) const {
  if (hist_.empty() || t < hist_.front().t - 1e-9 || t > hist_.back().t + 1e-9) return std::nullopt;
  for (std::size_t i = 1; i < hist_.size(); ++i) {
    const auto & a = hist_[i - 1];
    const auto & b = hist_[i];
    if (t <= b.t + 1e-12) return a.dist + (b.dist - a.dist) * (b.t > a.t ? (t - a.t) / (b.t - a.t) : 1.0);
  }
  return hist_.back().dist;
}
}  // namespace auto_control::drive
