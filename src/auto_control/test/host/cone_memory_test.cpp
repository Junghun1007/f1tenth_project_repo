#include "check.hpp"
#include "fixture.hpp"
#include "auto_control/drive/core/cone_memory.hpp"
#include "auto_control/drive/core/visibility.hpp"
#include <algorithm>

using namespace auto_control::drive;

static MemoryParams params_from(const nlohmann::json & P) {
  const auto & pp = P["proposed"];
  const auto & pc = P["perception"];
  MemoryParams m;
  m.gate = pp["gate"]; m.gate_radial_max = pp["gate_radial_max"]; m.gate_lateral = pp["gate_lateral"];
  m.merge_distance = pp["merge_distance"]; m.confirm_hits = pp["confirm_hits"]; m.miss_delete = pp["miss_delete"];
  m.delete_behind = pp["delete_behind"];
  m.range_noise_base = pc["range_noise_base"]; m.range_noise_per_m = pc["range_noise_per_m"];
  m.bev_x_max = pc["bev_x_max"]; m.bev_y_max = pc["bev_y_max"];
  m.camera_x = P["camera_x"];
  const auto & vp = P["vehicle"];
  m.front_axle_to_rear_bumper = vp["wheelbase"].get<double>() + vp["rear_overhang"].get<double>();
  return m;
}

static ConeObservation obs(Vec2 c) { ConeObservation o; o.center = c; return o; }

static std::vector<int> match_indices(const std::vector<Vec2> & centers, const std::vector<Vec2> & expected) {
  std::vector<int> out;
  for (const auto & e : expected)
    for (std::size_t i = 0; i < centers.size(); ++i)
      if (std::hypot(centers[i].x - e.x, centers[i].y - e.y) < 1e-6) { out.push_back(int(i)); break; }
  return out;
}

TEST(memory_matches_simulator) {
  const auto fx = load_fixture("memory.json");
  const auto P = params_from(fx["params"]);
  ConeMemory mem(P);
  std::string scenario;
  int compared = 0;
  for (const auto & st : fx["steps"]) {
    if (st["scenario"] != scenario) { mem.clear(); scenario = st["scenario"]; }
    std::vector<ConeObservation> dets;
    for (const auto & d : st["detections"]) dets.push_back(obs(v2(d)));
    const auto expected = v2list(st["expected_world"]);
    const Pose2 pose{st["pose"][0], st["pose"][1], st["pose"][2]};
    mem.update(pose, st["t"].get<double>(), dets,
               [&](const std::vector<Vec2> & centers, const Pose2 &) { return match_indices(centers, expected); });
    auto got = mem.confirmed_world();
    const auto want = v2list(st["confirmed"]);
    CHECK(got.size() == want.size());
    for (const auto & w : want) {
      double best = 1e9;
      for (const auto & g : got) best = std::min(best, std::hypot(g.x - w.x, g.y - w.y));
      CHECK(best < 1e-3);
    }
    ++compared;
  }
  CHECK(compared > 300);
}

TEST(keeps_cone_after_leaving_view_and_drops_behind) {
  MemoryParams P;
  ConeMemory mem(P);
  const auto none = [](const std::vector<Vec2> &, const Pose2 &) { return std::vector<int>{}; };
  for (int k = 0; k < 3; ++k) mem.update({0, 0, 0}, k * 0.03, {obs({0.5, 0.25})}, none);
  CHECK(mem.confirmed_world().size() == 1);
  mem.update({0.6, 0, 0}, 1.0, {}, none);              // 차량 기준 x=-0.1: 시야 밖이지만 유지
  auto pos = mem.confirmed_world();
  CHECK(pos.size() == 1);
  CHECK_NEAR(pos[0].x, 0.5, 1e-6);
  CHECK_NEAR(pos[0].y, 0.25, 1e-6);
  mem.update({1.1, 0, 0}, 2.0, {}, none);              // 뒷범퍼(0.45)+0.10 뒤 → 삭제
  CHECK(mem.confirmed_world().empty());
}

TEST(merges_noisy_duplicates) {
  MemoryParams P;
  ConeMemory mem(P);
  const auto none = [](const std::vector<Vec2> &, const Pose2 &) { return std::vector<int>{}; };
  int k = 0;
  for (double dx : {0.0, 0.06, -0.06, 0.05, -0.04, 0.06}) mem.update({0, 0, 0}, 0.03 * k++, {obs({2.0 + dx, 0.25})}, none);
  CHECK(mem.confirmed_world().size() == 1);
}

TEST(missed_when_expected_then_deleted) {
  MemoryParams P;
  ConeMemory mem(P);
  const auto none = [](const std::vector<Vec2> &, const Pose2 &) { return std::vector<int>{}; };
  const auto all = [](const std::vector<Vec2> & c, const Pose2 &) { std::vector<int> v(c.size()); for (std::size_t i = 0; i < c.size(); ++i) v[i] = int(i); return v; };
  for (int k = 0; k < 3; ++k) mem.update({0, 0, 0}, k * 0.03, {obs({1.0, 0.1})}, none);
  for (int k = 0; k < P.miss_delete; ++k) mem.update({0, 0, 0}, 0.1 + k * 0.03, {}, all);
  CHECK(mem.confirmed_world().empty());
}

TEST(update_reports_track_ids_per_observation) {
  ConeMemory mem;
  const auto none = [](const std::vector<Vec2> &, const Pose2 &) { return std::vector<int>{}; };
  std::vector<std::uint32_t> ids;
  mem.update({0, 0, 0}, 0.0, {obs({0.5, 0.25}), obs({0.9, -0.2})}, none, &ids);
  CHECK(ids.size() == 2 && ids[0] != ids[1]);
  std::vector<std::uint32_t> ids2;
  mem.update({0, 0, 0}, 0.03, {obs({0.9, -0.2})}, none, &ids2);
  CHECK(ids2.size() == 1 && ids2[0] == ids[1]);
  CHECK(mem.find(ids[1]) != nullptr);
}

TEST(ghost_memory_outside_view_expires_but_blind_zone_cone_stays) {   // 시야 밖 오래된 기억은 지우고, 차 옆을 지나는 콘은 유지
  ConeMemory mem;   // ghost_timeout 1.5 s, 사각지대 앞 끝 0.45 m
  const auto none = [](const std::vector<Vec2> &, const Pose2 &) { return std::vector<int>{}; };
  for (int k = 0; k < 3; ++k) mem.update({0, 0, 0}, k * 0.03, {obs({2.0, 0.9}), obs({0.3, 0.25})}, none);
  CHECK(mem.confirmed_world().size() == 2);
  mem.update({0, 0, 0}, 2.5, {}, none);   // 2.5 s 동안 다시 안 보임
  const auto left = mem.confirmed_world();
  CHECK(left.size() == 1);
  CHECK_NEAR(left[0].x, 0.3, 1e-6);   // 차 옆(사각지대) 콘만 남음
}

TEST(rear_memory_uses_only_latest_front_detections) {
  RearConeMemory memory;
  const MemoryParams params;
  memory.observe({0, 0, 0}, 1.0, {obs({1.5, 0.25})}, params);
  memory.observe({0.1, 0, 0}, 1.1, {obs({1.5, 0.12})}, params);
  const auto current = memory.visible_world(1.12);
  CHECK(current.size() == 1);
  if (!current.empty()) {
    CHECK_NEAR(current.front().x, 1.6, 1e-9);
    CHECK_NEAR(current.front().y, 0.12, 1e-9);
  }
  memory.observe({0.15, 0, 0}, 1.2, {}, params);
  CHECK(memory.visible_world(1.2).empty());
  CHECK(memory.retained_world({1.7, 0, 0}, 1.3, params, {}, 0.13).empty());
}

TEST(rear_memory_hands_off_close_cone_once_and_releases_after_bumper) {
  RearConeMemory memory;
  const MemoryParams params;
  const CameraGeometry camera;
  memory.observe({0, 0, 0}, 1.0, {obs({0.35, 0.24})}, params);
  CHECK(memory.retained_world({0.36, 0, 0}, 1.1, params, camera, 0.13).empty());
  CHECK(memory.visible_world(1.1).size() == 1);
  memory.observe({0.37, 0, 0}, 1.14, {}, params);
  CHECK(memory.visible_world(1.14).empty());
  CHECK(memory.retained_world({0.37, 0, 0}, 1.14, params, camera, 0.13).size() == 1);
  memory.observe({0.38, 0, 0}, 1.16, {obs({0.00, 0.24})}, params);
  CHECK(memory.visible_world(1.16).size() == 1);
  CHECK(memory.retained_world({0.38, 0, 0}, 1.16, params, camera, 0.13).empty());
  memory.observe({0.39, 0, 0}, 1.18, {}, params);
  CHECK(memory.retained_world({0.95, 0, 0}, 2.0, params, camera, 0.13).size() == 1);
  CHECK(memory.retained_world({1.01, 0, 0}, 2.01, params, camera, 0.13).empty());
}

TEST(rear_memory_requires_forward_progress_to_take_over_close_miss) {
  RearConeMemory memory;
  const MemoryParams params;
  memory.observe({0, 0, 0}, 1.0, {obs({0.25, 0.25})}, params);
  memory.observe({0, 0, 0}, 1.03, {}, params);
  CHECK(memory.retained_world({0, 0, 0}, 1.03, params, {}, 0.13).empty());
  CHECK(memory.retained_world({0.35, 0, 0}, 1.4, params, {}, 0.13).empty());
}
