// Copied from src/cone_drive_test/include/cone_drive_test/core/stage_stats.hpp (1113ML) — auto_control로 옮김
// 단계별 연산 시간: 최근 window 초의 평균 ms와 FPS(=1000/평균 ms, 기존 BEV HUD와 같은 기준)
#pragma once
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace auto_control::drive {

class StageStats {
public:
  explicit StageStats(double window_sec = 1.0) : window_(window_sec) {}
  void record(const std::string & stage, double start_sec, double end_sec);
  struct Row { std::string stage; double avg_ms, fps; };
  std::vector<Row> snapshot(double now) const;   // 기록 순서대로
  // 퍼포먼스 로그: 설정하면 record()마다 (단계, 시작, 끝)을 그대로 넘긴다. 빈 함수 = 끔.
  // 싱크는 이 객체의 record()를 다시 부르면 안 된다 (sink_mutex_ 재진입)
  using Sink = std::function<void(const std::string & stage, double start_sec, double end_sec)>;
  void set_sink(Sink sink);

private:
  struct Sample { double end, ms; };
  mutable std::mutex mutex_;
  double window_;
  std::vector<std::string> order_;
  mutable std::map<std::string, std::deque<Sample>> samples_;
  std::mutex sink_mutex_;
  Sink sink_;
};

}  // namespace auto_control::drive
