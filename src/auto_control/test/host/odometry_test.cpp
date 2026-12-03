#include "check.hpp"
#include "auto_control/drive/core/odometry.hpp"
#include "auto_control/drive/core/visibility.hpp"

using namespace auto_control::drive;

TEST(odometry_straight_line) {
  Odometry od(0.33);
  od.reset({0, 0, 0});
  for (int k = 1; k <= 100; ++k) od.update(k * 0.01, 1.0, 0.0);
  CHECK_NEAR(od.pose().x, 1.0, 1e-9);
  CHECK_NEAR(od.pose().y, 0.0, 1e-12);
}

TEST(odometry_integrates_the_rear_axle_arc_during_a_turn) {
  constexpr double wheelbase = 0.33;
  Odometry od(wheelbase);
  od.reset({wheelbase, 0.0, 0.0});
  od.update(1.0, 1.0, 1.0);
  const auto front = od.pose();
  CHECK_NEAR(front.x, std::sin(1.0) + wheelbase * std::cos(1.0), 1e-9);
  CHECK_NEAR(front.y, 1.0 - std::cos(1.0) + wheelbase * std::sin(1.0), 1e-9);
  CHECK_NEAR(front.yaw, 1.0, 1e-9);
  CHECK_NEAR(od.distance(), 1.0, 1e-9);
}

TEST(odometry_pose_at_interpolates_and_rejects_out_of_range) {   // Review Focus 1
  Odometry od(0.33);
  od.reset({0, 0, 0});
  for (int k = 1; k <= 300; ++k) od.update(k * 0.01, 1.0, 0.2);    // 0~3 s, 이력은 최근 2 s
  const auto mid = od.pose_at(2.505);
  CHECK(mid.has_value());
  const auto a = od.pose_at(2.50), b = od.pose_at(2.51);
  CHECK(a && b);
  CHECK_NEAR(mid->x, 0.5 * (a->x + b->x), 1e-3);
  CHECK_NEAR(mid->yaw, 0.5 * (a->yaw + b->yaw), 1e-6);
  CHECK(!od.pose_at(3.05).has_value());     // 미래
  CHECK(!od.pose_at(0.5).has_value());      // 2 s보다 오래됨
  CHECK(!od.pose_at(-0.1).has_value());
  const auto now = od.pose_at(3.0);
  CHECK(now.has_value());
  CHECK_NEAR(now->x, od.pose().x, 1e-9);
}

TEST(hidden_cone_not_expected) {
  CameraGeometry g;
  const auto vis = expected_visible({{0.45, 0.0}, {0.85, 0.0}, {2.0, 0.3}}, g, 0.13);
  CHECK(vis.size() == 1 && vis[0] == 0);
}

TEST(predict_extrapolates_without_changing_state) {   // 제어용 지금 자세: 마지막 IMU 시각 뒤를 같은 속도·요레이트로 외삽
  Odometry o(0.33);
  o.reset({0, 0, 0}, 0.0);
  o.update(0.01, 1.5, 0.0);
  const Pose2 before = o.pose();
  const Pose2 p = o.predict(0.02, 1.5, 0.0);
  CHECK_NEAR(p.x - before.x, 0.03, 1e-9);
  CHECK_NEAR(p.y, before.y, 1e-9);
  const Pose2 turn = o.predict(0.02, 1.5, 1.0);
  CHECK_NEAR(turn.yaw, before.yaw + 0.02, 1e-9);
  CHECK(turn.y > before.y);   // 왼쪽(+요레이트)으로 돎
  CHECK_NEAR(o.pose().x, before.x, 1e-12);   // 상태는 그대로
  CHECK_NEAR(o.predict(0.0, 1.5, 1.0).x, before.x, 1e-12);
}
