// ROS 없이 돌리는 테스트: VESC 해석, SLCAN 줄 해석, SLCAN 장치(가상 시리얼), 속도 계산 재생.
//   vesc_can_odometry_host_test            → 전체 검사
//   vesc_can_odometry_host_test replay     → stdin 사건 재생 (test/compare_estimator.py가 Python 원본과 비교)
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

#include "vesc_can_odometry/can_backend.hpp"
#include "vesc_can_odometry/speed_estimator.hpp"
#include "vesc_can_odometry/vesc_can.hpp"

using namespace vesc_can_odometry;

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond); ++failures; } } while (0)

static CanFrame status1Frame(std::uint8_t controller, std::int32_t erpm, std::int16_t current10, std::int16_t duty1000)
{
  CanFrame f;
  f.extended = true;
  f.id = (static_cast<std::uint32_t>(kCanPacketStatus) << 8) | controller;
  f.dlc = 8;
  const auto u = static_cast<std::uint32_t>(erpm);
  f.data = {static_cast<std::uint8_t>(u >> 24), static_cast<std::uint8_t>(u >> 16), static_cast<std::uint8_t>(u >> 8),
    static_cast<std::uint8_t>(u), static_cast<std::uint8_t>(static_cast<std::uint16_t>(current10) >> 8),
    static_cast<std::uint8_t>(current10), static_cast<std::uint8_t>(static_cast<std::uint16_t>(duty1000) >> 8),
    static_cast<std::uint8_t>(duty1000)};
  return f;
}

static void testDecode()
{
  const auto s = decodeStatus1(status1Frame(7, -12345, -123, 75), 7);
  CHECK(s.has_value());
  if (s) {
    CHECK(s->erpm == -12345);
    CHECK(std::abs(s->motor_current_a + 12.3) < 1e-9);
    CHECK(std::abs(s->duty - 0.075) < 1e-9);
  }
  CHECK(!decodeStatus1(status1Frame(7, 100, 0, 0), 8));          // 다른 컨트롤러
  auto standard = status1Frame(7, 100, 0, 0);
  standard.extended = false;
  CHECK(!decodeStatus1(standard, 7));                            // 표준 식별자
  auto other = status1Frame(7, 100, 0, 0);
  other.id = (14U << 8) | 7U;                                    // STATUS 2
  CHECK(!decodeStatus1(other, 7));
  auto short_frame = status1Frame(7, 100, 0, 0);
  short_frame.dlc = 6;
  CHECK(!decodeStatus1(short_frame, 7));
  // 번호 자동 선택용: 어느 VESC든 STATUS 1이면 번호와 함께
  const auto any = decodeAnyStatus1(status1Frame(112, 3000, 0, 0));
  CHECK(any && any->controller_id == 112 && any->erpm == 3000);
  CHECK(!decodeAnyStatus1(other));                               // STATUS 2는 아님
  // 상위 비트(우선순위 등)는 원본처럼 무시
  auto high = status1Frame(0, 4000, 0, 0);
  high.id |= 0x1F0000U;
  CHECK(decodeStatus1(high, 0).has_value());
}

static void testSlcan()
{
  // ERPM 4000 (0x00000FA0), 전류 1.5 A (15 = 0x000F), duty 0.05 (50 = 0x0032), 컨트롤러 0
  const auto f = parseSlcan("T000009008" "00000FA0000F0032");
  CHECK(f.has_value());
  if (f) {
    CHECK(f->extended && f->id == 0x900U && f->dlc == 8);
    const auto s = decodeStatus1(*f, 0);
    CHECK(s && s->erpm == 4000 && std::abs(s->motor_current_a - 1.5) < 1e-9 && std::abs(s->duty - 0.05) < 1e-9);
  }
  CHECK(parseSlcan("T000009008" "00000FA0000F0032" "1A2B").has_value());   // 시각 포함
  CHECK(parseSlcan("t1232AABB").has_value());                              // 표준
  CHECK(!parseSlcan("T000009008" "00000FA0000F003"));                      // 데이터 한 글자 부족
  CHECK(!parseSlcan("T00000900900"));                                      // DLC 9
  CHECK(!parseSlcan("TZZZZZZZZ0"));
  CHECK(!parseSlcan("r1230"));                                             // 원격 요청
  CHECK(!parseSlcan(""));
  CHECK(slcanBitrateCommand(500000) == "S6");
  CHECK(slcanBitrateCommand(123456).empty());
}

static void testSlcanBackend()
{
  const int master = posix_openpt(O_RDWR | O_NOCTTY);
  if (master < 0 || grantpt(master) != 0 || unlockpt(master) != 0) {std::printf("skip SLCAN pty test\n"); return;}
  const std::string slave = ptsname(master);
  termios tio{};
  tcgetattr(master, &tio);
  cfmakeraw(&tio);
  tcsetattr(master, TCSANOW, &tio);
  auto backend = makeSlcanBackend(slave, 500000);
  backend->open();
  CHECK(backend->isOpen());
  // 어댑터 설정 명령: 닫기 → 500k → 시각 끔 → 열기
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  char sent[64] = {0};
  const ssize_t n = read(master, sent, sizeof(sent) - 1);
  CHECK(n > 0 && std::string(sent, n) == "C\rS6\rZ0\rO\r");
  // 프레임 두 개를 쪼개서 보냄 + 잘못된 줄 + 어댑터 오류(BEL)
  const std::string part1 = "T000009008" "00000FA0";
  const std::string part2 = "000F0032\rT0000090" "08FFFFF060FFF1FFCE\rTbad\r\a";
  CHECK(write(master, part1.data(), part1.size()) == static_cast<ssize_t>(part1.size()));
  auto first = backend->read(200);
  CHECK(first.empty());                                          // 줄이 아직 안 끝남
  CHECK(write(master, part2.data(), part2.size()) == static_cast<ssize_t>(part2.size()));
  std::vector<TimedFrame> frames;
  for (int i = 0; i < 5 && frames.size() < 2; ++i) {
    for (auto & f : backend->read(200)) {frames.push_back(f);}
  }
  CHECK(frames.size() == 2);
  if (frames.size() == 2) {
    const auto a = decodeStatus1(frames[0].frame, 0), b = decodeStatus1(frames[1].frame, 0);
    CHECK(a && a->erpm == 4000);
    CHECK(b && b->erpm == -4000 && std::abs(b->motor_current_a + 1.5) < 1e-9 && std::abs(b->duty + 0.05) < 1e-9);
    CHECK(frames[0].realtime_ns > 0 && frames[0].steady_ns > 0);
  }
  CHECK(backend->counters().frames.load() == 2);
  CHECK(backend->counters().parse_errors.load() == 2);           // "Tbad" + BEL
  backend->close();
  CHECK(!backend->isOpen());
  ::close(master);
}

static void testEstimator()
{
  SpeedEstimator e;
  // 4000 ERPM ≈ π·0.1095/(60·2·(54/13)·(37/13)) × 4000
  const double k = M_PI * 0.1095 / (60.0 * 2 * (54.0 / 13.0) * (37.0 / 13.0));
  e.updateErpm(4000, 10.0);
  auto s = e.sample(10.0);
  CHECK(s.valid && std::abs(s.speed_mps - 4000 * k) < 1e-12 && s.longitudinal_acceleration_mps2 == 0.0);
  CHECK(!e.sample(10.2).valid);                                  // 0.15 s 넘게 ERPM 없음
  e.updateImuYawRate(0.5, 10.0);
  s = e.sample(10.05);
  CHECK(std::abs(s.lateral_acceleration_mps2 - 4000 * k * 0.5) < 1e-12);
  e.updateErpm(0, 10.01);
  for (int i = 2; i < 200; ++i) {e.updateErpm(0, 10.0 + i * 0.01);}
  CHECK(e.sample(11.99).speed_mps == 0.0);                       // 정지 데드밴드
  bool threw = false;
  try {EstimatorConfig bad; bad.motor_pole_pairs = 0; SpeedEstimator x(bad);} catch (const std::invalid_argument &) {threw = true;}
  CHECK(threw);
}

// stdin: "erpm <value> <t>" | "imu <yaw> <t>" | "sample <t>" → sample마다 한 줄 출력
static int replay()
{
  SpeedEstimator e;
  std::string line;
  std::cout.precision(17);
  while (std::getline(std::cin, line)) {
    std::istringstream in(line);
    std::string kind;
    in >> kind;
    if (kind == "erpm") {int v; double t; in >> v >> t; e.updateErpm(v, t);}
    else if (kind == "imu") {double w, t; in >> w >> t; e.updateImuYawRate(w, t);}
    else if (kind == "sample") {
      double t; in >> t;
      const auto s = e.sample(t);
      std::cout << int(s.valid) << ' ' << s.measured_erpm << ' ' << s.raw_speed_mps << ' ' << s.speed_mps << ' '
                << s.longitudinal_acceleration_mps2 << ' ' << s.yaw_rate_radps << ' ' << s.lateral_acceleration_mps2
                << ' ' << s.motor_rpm << ' ' << s.wheel_rpm << '\n';
    }
  }
  return 0;
}

int main(int argc, char ** argv)
{
  if (argc > 1 && std::string(argv[1]) == "replay") {return replay();}
  testDecode();
  testSlcan();
  testSlcanBackend();
  testEstimator();
  std::printf(failures ? "%d FAILED\n" : "all passed\n", failures);
  return failures ? 1 : 0;
}
