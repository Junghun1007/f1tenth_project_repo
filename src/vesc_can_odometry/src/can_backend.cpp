#include "vesc_can_odometry/can_backend.hpp"

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <ctime>
#include <stdexcept>
#include <thread>

namespace vesc_can_odometry
{
namespace
{

std::int64_t clockNs(clockid_t clock)
{
  timespec ts{};
  clock_gettime(clock, &ts);
  return static_cast<std::int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

std::string errnoText(const std::string & what)
{
  return what + ": " + std::strerror(errno);
}

// ---------------------------------------------------------------- SocketCAN
class SocketCanBackend : public CanBackend
{
public:
  explicit SocketCanBackend(std::string interface)
  : interface_(std::move(interface)) {}
  ~SocketCanBackend() override {close();}

  void open() override
  {
    if (fd_ >= 0) {return;}
    if (interface_.empty() || interface_.size() >= IFNAMSIZ) {throw std::runtime_error("invalid CAN interface name");}
    const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {throw std::runtime_error(errnoText("socket(PF_CAN)"));}
    ifreq ifr{};
    std::strncpy(ifr.ifr_name, interface_.c_str(), IFNAMSIZ - 1);
    if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
      const auto message = errnoText("CAN interface " + interface_);
      ::close(fd);
      throw std::runtime_error(message);
    }
    // 확장 식별자 프레임만 받는다 (VESC 상태 메시지)
    can_filter filter{};
    filter.can_id = CAN_EFF_FLAG;
    filter.can_mask = CAN_EFF_FLAG | CAN_RTR_FLAG;
    ::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter));
    const int on = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_TIMESTAMP, &on, sizeof(on));   // 커널 수신 시각
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = ifr.ifr_ifindex;
    if (::bind(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0) {
      const auto message = errnoText("bind " + interface_);
      ::close(fd);
      throw std::runtime_error(message);
    }
    fd_ = fd;
  }

  void close() noexcept override
  {
    if (fd_ >= 0) {::close(fd_); fd_ = -1;}
  }

  bool isOpen() const override {return fd_ >= 0;}

  std::vector<TimedFrame> read(int timeout_ms) override
  {
    std::vector<TimedFrame> out;
    if (fd_ < 0) {return out;}
    pollfd p{fd_, POLLIN, 0};
    const int ready = ::poll(&p, 1, timeout_ms);
    if (ready < 0) {
      if (errno == EINTR) {return out;}
      throw std::runtime_error(errnoText("poll " + interface_));
    }
    if (ready == 0) {return out;}
    if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {throw std::runtime_error("CAN interface " + interface_ + " closed");}
    while (true) {
      can_frame frame{};
      iovec iov{&frame, sizeof(frame)};
      alignas(cmsghdr) char control[CMSG_SPACE(sizeof(timeval))];
      msghdr message{};
      message.msg_iov = &iov;
      message.msg_iovlen = 1;
      message.msg_control = control;
      message.msg_controllen = sizeof(control);
      const ssize_t n = ::recvmsg(fd_, &message, MSG_DONTWAIT);
      if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {break;}
        throw std::runtime_error(errnoText("recvmsg " + interface_));
      }
      if (static_cast<std::size_t>(n) < sizeof(frame)) {continue;}
      const std::int64_t steady = clockNs(CLOCK_MONOTONIC);
      std::int64_t realtime = clockNs(CLOCK_REALTIME);
      const std::int64_t now_realtime = realtime;
      for (cmsghdr * c = CMSG_FIRSTHDR(&message); c; c = CMSG_NXTHDR(&message, c)) {
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMP) {
          timeval tv{};
          std::memcpy(&tv, CMSG_DATA(c), sizeof(tv));
          realtime = static_cast<std::int64_t>(tv.tv_sec) * 1000000000LL + static_cast<std::int64_t>(tv.tv_usec) * 1000LL;
        }
      }
      TimedFrame timed;
      timed.frame.extended = (frame.can_id & CAN_EFF_FLAG) != 0;
      timed.frame.id = frame.can_id & (timed.frame.extended ? CAN_EFF_MASK : CAN_SFF_MASK);
      timed.frame.dlc = frame.can_dlc > 8 ? 8 : frame.can_dlc;
      std::memcpy(timed.frame.data.data(), frame.data, timed.frame.dlc);
      timed.realtime_ns = realtime;
      // 커널 시각만큼 단조 시각도 앞당긴다 (같은 순간을 가리키게)
      timed.steady_ns = steady - std::max<std::int64_t>(0, now_realtime - realtime);
      ++counters_.frames;
      out.push_back(timed);
    }
    return out;
  }

  std::string describe() const override {return "socketcan " + interface_;}

private:
  std::string interface_;
  int fd_{-1};
};

// ---------------------------------------------------------------- SLCAN (CANable 2 기본 펌웨어)
class SlcanBackend : public CanBackend
{
public:
  SlcanBackend(std::string device, int bitrate)
  : device_(std::move(device)), bitrate_(bitrate) {}
  ~SlcanBackend() override {close();}

  void open() override
  {
    if (fd_ >= 0) {return;}
    const std::string speed = slcanBitrateCommand(bitrate_);
    if (speed.empty()) {throw std::runtime_error("unsupported SLCAN bitrate " + std::to_string(bitrate_));}
    const int fd = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {throw std::runtime_error(errnoText("open " + device_));}
    termios tio{};
    if (::tcgetattr(fd, &tio) == 0) {
      ::cfmakeraw(&tio);
      ::cfsetispeed(&tio, B115200);   // USB CDC라 실제 속도와 무관
      ::cfsetospeed(&tio, B115200);
      tio.c_cflag |= CLOCAL | CREAD;
      tio.c_cc[VMIN] = 0;
      tio.c_cc[VTIME] = 0;
      ::tcsetattr(fd, TCSANOW, &tio);
    }
    ::tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    buffer_.clear();
    // 닫기 → 속도 → 시각 끔 → 열기 (이전 실행이 열어 둔 채 끝났어도 다시 설정)
    for (const std::string & command : {std::string("C"), speed, std::string("Z0"), std::string("O")}) {
      writeCommand(command);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ::tcflush(fd_, TCIFLUSH);   // 명령 응답은 버린다
  }

  void close() noexcept override
  {
    if (fd_ < 0) {return;}
    const char close_command[] = "C\r";
    (void)!::write(fd_, close_command, sizeof(close_command) - 1);
    ::close(fd_);
    fd_ = -1;
  }

  bool isOpen() const override {return fd_ >= 0;}

  std::vector<TimedFrame> read(int timeout_ms) override
  {
    std::vector<TimedFrame> out;
    if (fd_ < 0) {return out;}
    pollfd p{fd_, POLLIN, 0};
    const int ready = ::poll(&p, 1, timeout_ms);
    if (ready < 0) {
      if (errno == EINTR) {return out;}
      throw std::runtime_error(errnoText("poll " + device_));
    }
    if (ready == 0) {return out;}
    if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {throw std::runtime_error(device_ + " disconnected");}
    char chunk[1024];
    const ssize_t n = ::read(fd_, chunk, sizeof(chunk));
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {return out;}
      throw std::runtime_error(errnoText("read " + device_));
    }
    if (n == 0) {throw std::runtime_error(device_ + " closed");}
    const std::int64_t realtime = clockNs(CLOCK_REALTIME), steady = clockNs(CLOCK_MONOTONIC);
    for (ssize_t i = 0; i < n; ++i) {
      const char c = chunk[i];
      if (c == '\r' || c == '\n') {
        if (!buffer_.empty()) {
          if (auto frame = parseSlcan(buffer_)) {
            ++counters_.frames;
            out.push_back(TimedFrame{*frame, realtime, steady});
          } else if (buffer_[0] == 't' || buffer_[0] == 'T') {
            ++counters_.parse_errors;
          }
          buffer_.clear();
        }
      } else if (c == '\a') {   // 어댑터 오류 응답
        ++counters_.parse_errors;
        buffer_.clear();
      } else if (buffer_.size() < 64) {
        buffer_.push_back(c);
      } else {
        ++counters_.parse_errors;   // 줄바꿈 없이 너무 김: 버리고 다시 맞춘다
        buffer_.clear();
      }
    }
    return out;
  }

  std::string describe() const override {return "slcan " + device_ + " @" + std::to_string(bitrate_);}

private:
  void writeCommand(const std::string & command)
  {
    const std::string line = command + "\r";
    if (::write(fd_, line.data(), line.size()) != static_cast<ssize_t>(line.size())) {
      const auto message = errnoText("write " + device_);
      close();
      throw std::runtime_error(message);
    }
  }

  std::string device_;
  int bitrate_;
  int fd_{-1};
  std::string buffer_;
};

}  // namespace

std::unique_ptr<CanBackend> makeSocketCanBackend(const std::string & interface)
{
  return std::make_unique<SocketCanBackend>(interface);
}

std::unique_ptr<CanBackend> makeSlcanBackend(const std::string & device, int bitrate)
{
  return std::make_unique<SlcanBackend>(device, bitrate);
}

}  // namespace vesc_can_odometry
