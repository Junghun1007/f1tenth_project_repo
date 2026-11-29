#pragma once
// CAN 수신 장치: SocketCAN(can0, 커널 수신 시각) 또는 SLCAN(CANable 2 USB 시리얼 /dev/ttyACM0).
// 수신 전용이다 (VESC에 아무것도 보내지 않음; SLCAN은 어댑터 설정 명령만 보낸다). ROS 의존 없음.
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "vesc_can_odometry/vesc_can.hpp"

namespace vesc_can_odometry
{

struct TimedFrame
{
  CanFrame frame;
  std::int64_t realtime_ns{0};   // 수신 시각 (CLOCK_REALTIME = ROS 시계)
  std::int64_t steady_ns{0};     // 같은 순간의 CLOCK_MONOTONIC (필터 dt용)
};

struct BackendCounters   // 수신 스레드가 쓰고 상태 로그가 읽는다
{
  std::atomic<std::uint64_t> frames{0};
  std::atomic<std::uint64_t> parse_errors{0};   // SLCAN 줄 해석 실패, 어댑터 오류 응답(BEL)
};

class CanBackend
{
public:
  virtual ~CanBackend() = default;
  virtual void open() = 0;                 // 실패하면 std::runtime_error
  virtual void close() noexcept = 0;
  virtual bool isOpen() const = 0;
  // 최대 timeout_ms 기다린 뒤 그때까지 받은 프레임. 장치 오류면 std::runtime_error (호출 쪽이 닫고 다시 연다)
  virtual std::vector<TimedFrame> read(int timeout_ms) = 0;
  virtual std::string describe() const = 0;
  const BackendCounters & counters() const {return counters_;}

protected:
  BackendCounters counters_;
};

std::unique_ptr<CanBackend> makeSocketCanBackend(const std::string & interface);
std::unique_ptr<CanBackend> makeSlcanBackend(const std::string & device, int bitrate);

}  // namespace vesc_can_odometry
