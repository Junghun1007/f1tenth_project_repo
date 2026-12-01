#include "check.hpp"
#include "auto_control/drive/core/stage_stats.hpp"

using namespace auto_control::drive;

TEST(sink_receives_every_record_until_cleared) {   // 퍼포먼스 로그(perf.csv)는 이 싱크로 모든 단계 기록을 받는다
  StageStats s(1.0);
  std::vector<std::pair<std::string, double>> got;
  s.set_sink([&](const std::string & stage, double start, double end) { got.push_back({stage, (end - start) * 1000.0}); });
  s.record("plan", 10.0, 10.002);
  s.record("control", 10.0, 10.0005);
  s.set_sink({});
  s.record("plan", 11.0, 11.001);
  CHECK(got.size() == 2);
  CHECK(got[0].first == "plan");
  CHECK_NEAR(got[0].second, 2.0, 1e-6);
  CHECK(got[1].first == "control");
  const auto rows = s.snapshot(11.001);   // 웹 스테이지 표는 싱크와 무관하게 그대로
  CHECK(rows.size() == 1 && rows[0].stage == "plan");
}
