#pragma once
// VESC CAN 상태 메시지 해석과 SLCAN(CANable 2 시리얼) 한 줄 해석. ROS 의존 없음.
// 해석 규칙은 vehicle_dynamics_monitor/vesc_can.py(decode_vesc_can_frame)와 같다.
#include <array>
#include <cctype>
#include <cstdint>
#include <optional>
#include <string>

namespace vesc_can_odometry
{

struct CanFrame
{
  std::uint32_t id{0};      // 확장(29비트)이면 29비트 식별자, 표준이면 11비트
  bool extended{false};
  std::uint8_t dlc{0};
  std::array<std::uint8_t, 8> data{};
};

// CAN_PACKET_STATUS (9): ERPM int32, 모터 전류 int16(×10), duty int16(×1000), 빅엔디언
struct VescStatus1
{
  std::uint8_t controller_id{0};
  std::int32_t erpm{0};
  double motor_current_a{0.0};
  double duty{0.0};
};

constexpr std::uint8_t kCanPacketStatus = 9;

// 어느 VESC든 STATUS 1이면 그 번호와 함께 돌려준다 (번호 자동 선택용)
inline std::optional<VescStatus1> decodeAnyStatus1(const CanFrame & frame)
{
  // VESC 상태 메시지는 확장 식별자만 쓴다 (아래 8비트가 같은 표준 프레임은 거른다)
  if (!frame.extended || frame.dlc < 8) {return std::nullopt;}
  const std::uint32_t arbitration = frame.id & 0x1FFFFFFFU;
  if (((arbitration >> 8) & 0xFFU) != kCanPacketStatus) {return std::nullopt;}
  const auto controller_id = static_cast<std::uint8_t>(arbitration & 0xFFU);
  const auto & d = frame.data;
  const auto erpm = static_cast<std::int32_t>(
    (static_cast<std::uint32_t>(d[0]) << 24) | (static_cast<std::uint32_t>(d[1]) << 16) |
    (static_cast<std::uint32_t>(d[2]) << 8) | static_cast<std::uint32_t>(d[3]));
  const auto current = static_cast<std::int16_t>((static_cast<std::uint16_t>(d[4]) << 8) | d[5]);
  const auto duty = static_cast<std::int16_t>((static_cast<std::uint16_t>(d[6]) << 8) | d[7]);
  return VescStatus1{controller_id, erpm, current / 10.0, duty / 1000.0};
}

inline std::optional<VescStatus1> decodeStatus1(const CanFrame & frame, std::uint8_t controller_id)
{
  auto status = decodeAnyStatus1(frame);
  if (!status || status->controller_id != controller_id) {return std::nullopt;}
  return status;
}

namespace detail
{
inline int hexValue(char c)
{
  if (c >= '0' && c <= '9') {return c - '0';}
  if (c >= 'a' && c <= 'f') {return c - 'a' + 10;}
  if (c >= 'A' && c <= 'F') {return c - 'A' + 10;}
  return -1;
}

inline bool parseHex(const std::string & text, std::size_t start, std::size_t count, std::uint32_t * out)
{
  if (start + count > text.size()) {return false;}
  std::uint32_t value = 0;
  for (std::size_t i = 0; i < count; ++i) {
    const int digit = hexValue(text[start + i]);
    if (digit < 0) {return false;}
    value = (value << 4) | static_cast<std::uint32_t>(digit);
  }
  *out = value;
  return true;
}
}  // namespace detail

// SLCAN 수신 한 줄 (끝의 '\r' 제외): "tIIIL<data>" 표준, "TIIIIIIIIL<data>" 확장.
// 뒤에 붙는 4자리 시각(Z1)은 무시한다. 원격 요청(r/R)과 응답·오류 줄은 nullopt.
inline std::optional<CanFrame> parseSlcan(const std::string & line)
{
  if (line.empty() || (line[0] != 't' && line[0] != 'T')) {return std::nullopt;}
  CanFrame frame;
  frame.extended = line[0] == 'T';
  const std::size_t id_digits = frame.extended ? 8U : 3U;
  std::uint32_t id = 0, dlc = 0;
  if (!detail::parseHex(line, 1, id_digits, &id) || !detail::parseHex(line, 1 + id_digits, 1, &dlc) || dlc > 8U) {
    return std::nullopt;
  }
  if ((frame.extended && id > 0x1FFFFFFFU) || (!frame.extended && id > 0x7FFU)) {return std::nullopt;}
  const std::size_t data_start = 2 + id_digits;
  const std::size_t data_end = data_start + 2 * dlc;
  // 길이는 데이터만 있거나, 데이터 + 4자리 시각이어야 한다
  if (line.size() != data_end && line.size() != data_end + 4) {return std::nullopt;}
  for (std::uint32_t i = 0; i < dlc; ++i) {
    std::uint32_t byte = 0;
    if (!detail::parseHex(line, data_start + 2 * i, 2, &byte)) {return std::nullopt;}
    frame.data[i] = static_cast<std::uint8_t>(byte);
  }
  if (line.size() == data_end + 4) {
    std::uint32_t ignored = 0;
    if (!detail::parseHex(line, data_end, 4, &ignored)) {return std::nullopt;}
  }
  frame.id = id;
  frame.dlc = static_cast<std::uint8_t>(dlc);
  return frame;
}

// SLCAN 속도 명령 ("S0"~"S8"). 지원하지 않는 속도면 빈 문자열
inline std::string slcanBitrateCommand(int bitrate)
{
  switch (bitrate) {
    case 10000: return "S0";
    case 20000: return "S1";
    case 50000: return "S2";
    case 100000: return "S3";
    case 125000: return "S4";
    case 250000: return "S5";
    case 500000: return "S6";
    case 750000: return "S7";
    case 1000000: return "S8";
    default: return "";
  }
}

}  // namespace vesc_can_odometry
