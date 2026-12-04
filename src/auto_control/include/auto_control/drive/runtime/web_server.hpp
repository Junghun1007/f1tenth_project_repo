// Copied from src/cone_drive_test/include/cone_drive_test/runtime/web_server.hpp (1113ML) — auto_control로 옮김
// 내장 웹 서버 (cpp-httplib): 정적 페이지, SSE 텔레메트리, MJPEG(BEV·카메라), 명령 POST, 클라이언트별 heartbeat·보기 설정
#pragma once
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include "auto_control/drive/core/params.hpp"

namespace httplib { class Server; }

namespace auto_control::drive {

using Reply = std::pair<bool, std::string>;
struct WebCallbacks {
  std::function<Reply()> start, refit, params_save;
  std::function<Reply()> camera_reset;
  std::function<void()> stop;
  std::function<Reply(bool)> force_ir;
  std::function<Reply(const std::string &)> mode;
  std::function<Reply(const std::map<std::string, double> &)> params;
  std::function<void(const std::string &)> heartbeat;
  std::function<Reply(const std::string & label, bool perf)> record_start;   // 주행 녹화 시작 (label: 상황 이름, perf: 단계별 연산 시간 로그도)
  std::function<Reply()> record_stop;
};

class WebServer {
public:
  WebServer(std::string web_root, std::string bind, int port, const ParamRegistry & params, WebCallbacks callbacks,
            double client_timeout_sec = 1.0);
  ~WebServer();
  void start();
  void stop();
  int port() const { return port_; }

  // lite=true: 라이트 보기 클라이언트(/api/events?lite=1)에만 가는 작은 텔레메트리
  void publish_telemetry(std::string json, bool lite = false);
  // 테슬라 프리뷰 클라이언트(/api/events?tesla=1)에만 가는 3D 장면용 텔레메트리
  void publish_tesla(std::string json);
  void publish_jpeg(const std::string & stream, std::vector<std::uint8_t> jpeg);   // "bev" | "camera"
  // 이벤트 사진 (테슬라 프리뷰): GET /api/snapshot/<name>.jpg (name = rgb | ir). 빈 jpeg면 지운다
  void set_snapshot(const std::string & name, std::vector<std::uint8_t> jpeg);
  // 이벤트 사진을 테슬라 SSE로 바로 보낸다 (event: shot, data: {"id","label","rgb","ir"} — 사진은 base64 JPEG, 없으면 "").
  // 텔레메트리와 따로 보관해 다음 프레임에 덮이지 않고, 새로 붙은 연결에는 지난 사진을 보내지 않는다
  void publish_shot(long long id, const std::string & label, const std::vector<std::uint8_t> & rgb, const std::vector<std::uint8_t> & ir);

  int client_count(double now) const;
  bool wants(double now, bool lite) const;                            // 살아 있는 일반(false)·라이트(true) 클라이언트가 있는지
  bool wants_tesla(double now) const;                                 // 살아 있는 테슬라 프리뷰 클라이언트가 있는지
  bool preview_wanted(double now) const;                              // 살아 있는 일반 클라이언트 중 하나라도 프리뷰 켬
  bool stream_wanted(const std::string & stream, double now) const;   // 프리뷰+해당 보기 켬, MJPEG 연결 열림
  void set_client_timeout(double s) { std::lock_guard<std::mutex> l(mutex_); timeout_ = s; }

private:
  // lite: 출발 점검·중앙 경로·회피 경로만 받는 라이트 보기 (프리뷰·영상·통계를 만들지도 보내지도 않음)
  // tesla: 테슬라 프리뷰 (차선·장애물·차량·정지선·신호만, 영상·통계 없음)
  struct Client { double last{0}; bool preview{true}, bev{false}, camera{false}, lite{false}, tesla{false}; };
  struct Stream { std::vector<std::uint8_t> jpeg; std::uint64_t seq{0}; int viewers{0}; };
  void routes();
  std::string root_, bind_;
  int port_;
  const ParamRegistry & params_;
  WebCallbacks cb_;
  std::unique_ptr<httplib::Server> http_;
  std::thread thread_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::atomic<bool> running_{false};
  double timeout_;
  std::map<std::string, Client> clients_;
  std::string telemetry_;
  std::uint64_t telemetry_seq_{0};
  std::string lite_telemetry_;
  std::uint64_t lite_seq_{0};
  std::string tesla_telemetry_;
  std::uint64_t tesla_seq_{0};
  std::string shot_;
  std::uint64_t shot_seq_{0};
  std::map<std::string, Stream> streams_;
  std::map<std::string, std::vector<std::uint8_t>> snapshots_;
};

}  // namespace auto_control::drive
