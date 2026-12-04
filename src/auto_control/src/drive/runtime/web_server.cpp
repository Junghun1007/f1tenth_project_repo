// Copied from src/cone_drive_test/src/runtime/web_server.cpp (1113ML) — auto_control로 옮김
#include "auto_control/drive/runtime/web_server.hpp"
#include "auto_control/drive/core/json_writer.hpp"
#include "auto_control/drive/core/mini_json.hpp"
#include "auto_control/drive/core/types.hpp"
#include <httplib.h>

namespace auto_control::drive {

namespace {
std::string reply_json(const Reply & r) {
  JsonWriter w;
  w.begin_object().key("ok").value(r.first).key("reason").value(r.second).end_object();
  return w.str();
}
void send(httplib::Response & res, const Reply & r) { res.set_content(reply_json(r), "application/json"); }
}  // namespace

WebServer::WebServer(std::string root, std::string bind, int port, const ParamRegistry & params, WebCallbacks cb, double timeout)
  : root_(std::move(root)), bind_(std::move(bind)), port_(port), params_(params), cb_(std::move(cb)),
    http_(std::make_unique<httplib::Server>()), timeout_(timeout) {
  streams_["bev"];
  streams_["camera"];
  routes();
}

WebServer::~WebServer() { stop(); }

void WebServer::start() {
  if (running_) return;
  http_->set_mount_point("/", root_);
  port_ = port_ > 0 ? (http_->bind_to_port(bind_, port_) ? port_ : -1) : http_->bind_to_any_port(bind_);
  if (port_ <= 0) throw std::runtime_error("web server: cannot bind " + bind_);
  running_ = true;
  thread_ = std::thread([this] { http_->listen_after_bind(); });
}

void WebServer::stop() {
  if (!running_.exchange(false)) return;
  cv_.notify_all();
  http_->stop();
  if (thread_.joinable()) thread_.join();
}

void WebServer::publish_telemetry(std::string json, bool lite) {
  {
    std::lock_guard<std::mutex> l(mutex_);
    if (lite) { lite_telemetry_ = std::move(json); ++lite_seq_; }
    else { telemetry_ = std::move(json); ++telemetry_seq_; }
  }
  cv_.notify_all();
}

void WebServer::publish_tesla(std::string json) {
  {
    std::lock_guard<std::mutex> l(mutex_);
    tesla_telemetry_ = std::move(json);
    ++tesla_seq_;
  }
  cv_.notify_all();
}

void WebServer::publish_jpeg(const std::string & stream, std::vector<std::uint8_t> jpeg) {
  {
    std::lock_guard<std::mutex> l(mutex_);
    auto & s = streams_[stream];
    s.jpeg = std::move(jpeg);
    ++s.seq;
  }
  cv_.notify_all();
}

void WebServer::set_snapshot(const std::string & name, std::vector<std::uint8_t> jpeg) {
  std::lock_guard<std::mutex> l(mutex_);
  if (jpeg.empty()) snapshots_.erase(name);
  else snapshots_[name] = std::move(jpeg);
}

namespace {
std::string base64(const std::vector<std::uint8_t> & in) {
  static const char * k = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve((in.size() + 2) / 3 * 4);
  for (std::size_t i = 0; i < in.size(); i += 3) {
    const std::uint32_t n = std::uint32_t(in[i]) << 16 | (i + 1 < in.size() ? std::uint32_t(in[i + 1]) << 8 : 0) |
                            (i + 2 < in.size() ? std::uint32_t(in[i + 2]) : 0);
    out += k[n >> 18 & 63];
    out += k[n >> 12 & 63];
    out += i + 1 < in.size() ? k[n >> 6 & 63] : '=';
    out += i + 2 < in.size() ? k[n & 63] : '=';
  }
  return out;
}
}  // namespace

void WebServer::publish_shot(long long id, const std::string & label, const std::vector<std::uint8_t> & rgb,
                             const std::vector<std::uint8_t> & ir) {
  std::string safe;
  for (const char c : label) if (c != '"' && c != '\\' && static_cast<unsigned char>(c) >= 0x20) safe += c;
  std::string j = "{\"id\":" + std::to_string(id) + ",\"label\":\"" + safe + "\",\"rgb\":\"" + base64(rgb) +
                  "\",\"ir\":\"" + base64(ir) + "\"}";
  {
    std::lock_guard<std::mutex> l(mutex_);
    shot_ = std::move(j);
    ++shot_seq_;
  }
  cv_.notify_all();
}

int WebServer::client_count(double now) const {
  std::lock_guard<std::mutex> l(mutex_);
  int n = 0;
  for (const auto & [id, c] : clients_) n += now - c.last <= timeout_;
  return n;
}

bool WebServer::wants(double now, bool lite) const {
  std::lock_guard<std::mutex> l(mutex_);
  for (const auto & [id, c] : clients_) if (now - c.last <= timeout_ && c.lite == lite && !c.tesla) return true;
  return false;
}

bool WebServer::wants_tesla(double now) const {
  std::lock_guard<std::mutex> l(mutex_);
  for (const auto & [id, c] : clients_) if (now - c.last <= timeout_ && c.tesla) return true;
  return false;
}

bool WebServer::preview_wanted(double now) const {
  std::lock_guard<std::mutex> l(mutex_);
  for (const auto & [id, c] : clients_) if (now - c.last <= timeout_ && c.preview && !c.lite && !c.tesla) return true;
  return false;
}

bool WebServer::stream_wanted(const std::string & stream, double now) const {
  std::lock_guard<std::mutex> l(mutex_);
  const auto it = streams_.find(stream);
  if (it == streams_.end() || it->second.viewers <= 0) return false;
  for (const auto & [id, c] : clients_)
    if (now - c.last <= timeout_ && c.preview && !c.lite && !c.tesla && (stream == "bev" ? c.bev : c.camera)) return true;
  return false;
}

void WebServer::routes() {
  auto & s = *http_;
  auto body = [](const httplib::Request & req) { return parse_json(req.body.empty() ? std::string("{}") : req.body); };
  auto client_of = [](const JsonValue & j) { const auto * c = j.get("client"); return c && c->kind == JsonValue::String ? c->str : std::string("anonymous"); };

  s.Get("/api/params", [this](const httplib::Request &, httplib::Response & res) { res.set_content(params_.to_json(), "application/json"); });
  s.Post("/api/start", [this](const httplib::Request &, httplib::Response & res) { send(res, cb_.start ? cb_.start() : Reply{false, "unavailable"}); });
  s.Post("/api/stop", [this](const httplib::Request &, httplib::Response & res) { if (cb_.stop) cb_.stop(); send(res, {true, ""}); });
  s.Post("/api/tunnel/force-ir", [this, body](const httplib::Request & req, httplib::Response & res) {
    const auto j = body(req);
    const auto * enabled = j ? j->get("enabled") : nullptr;
    if (!enabled || enabled->kind != JsonValue::Bool) return send(res, {false, "enabled must be a boolean"});
    send(res, cb_.force_ir ? cb_.force_ir(enabled->b) : Reply{false, "unavailable"});
  });
  s.Post("/api/refit", [this](const httplib::Request &, httplib::Response & res) { send(res, cb_.refit ? cb_.refit() : Reply{false, "unavailable"}); });
  s.Post("/api/camera/reset", [this](const httplib::Request &, httplib::Response & res) {
    send(res, cb_.camera_reset ? cb_.camera_reset() : Reply{false, "unavailable"});
  });
  s.Post("/api/record/start", [this, body](const httplib::Request & req, httplib::Response & res) {
    const auto j = body(req);
    const auto * l = j ? j->get("label") : nullptr;
    const auto * perf = j ? j->get("perf") : nullptr;
    send(res, cb_.record_start ? cb_.record_start(l && l->kind == JsonValue::String ? l->str : std::string("run"),
                                                  perf && perf->kind == JsonValue::Bool && perf->b)
                               : Reply{false, "unavailable"});
  });
  s.Post("/api/record/stop", [this](const httplib::Request &, httplib::Response & res) {
    send(res, cb_.record_stop ? cb_.record_stop() : Reply{false, "unavailable"});
  });
  s.Post("/api/params/save", [this](const httplib::Request &, httplib::Response & res) {
    send(res, cb_.params_save ? cb_.params_save() : Reply{false, "unavailable"});
  });
  s.Post("/api/mode", [this, body](const httplib::Request & req, httplib::Response & res) {
    const auto j = body(req);
    const auto * m = j ? j->get("mode") : nullptr;
    if (!m || m->kind != JsonValue::String) return send(res, {false, "body must be {\"mode\": \"drive\"|\"detect\"}"});
    send(res, cb_.mode ? cb_.mode(m->str) : Reply{false, "unavailable"});
  });
  s.Post("/api/params", [this, body](const httplib::Request & req, httplib::Response & res) {
    const auto j = body(req);
    const auto * ch = j ? j->get("changes") : nullptr;
    if (!ch || ch->kind != JsonValue::Object) return send(res, {false, "body must be {\"changes\": {name: number}}"});
    std::map<std::string, double> changes;
    for (const auto & [k, v] : ch->obj) {
      if (v->kind != JsonValue::Number) return send(res, {false, k + ": not a number"});
      changes[k] = v->num;
    }
    send(res, cb_.params ? cb_.params(changes) : Reply{false, "unavailable"});
  });
  s.Post("/api/heartbeat", [this, body, client_of](const httplib::Request & req, httplib::Response & res) {
    const auto j = body(req);
    const std::string id = j ? client_of(*j) : "anonymous";
    { std::lock_guard<std::mutex> l(mutex_); clients_[id].last = now_sec(); }
    if (cb_.heartbeat) cb_.heartbeat(id);
    send(res, {true, ""});
  });
  s.Post("/api/view", [this, body, client_of](const httplib::Request & req, httplib::Response & res) {
    const auto j = body(req);
    if (!j) return send(res, {false, "bad json"});
    std::lock_guard<std::mutex> l(mutex_);
    auto & c = clients_[client_of(*j)];
    c.last = now_sec();
    if (const auto * v = j->get("preview"); v && v->kind == JsonValue::Bool) c.preview = v->b;
    if (const auto * v = j->get("bev"); v && v->kind == JsonValue::Bool) c.bev = v->b;
    if (const auto * v = j->get("camera"); v && v->kind == JsonValue::Bool) c.camera = v->b;
    if (const auto * v = j->get("lite"); v && v->kind == JsonValue::Bool) c.lite = v->b;
    if (const auto * v = j->get("tesla"); v && v->kind == JsonValue::Bool) c.tesla = v->b;
    res.set_content(reply_json({true, ""}), "application/json");
  });
  s.Get(R"(/api/snapshot/(rgb|ir)\.jpg)", [this](const httplib::Request & req, httplib::Response & res) {
    std::lock_guard<std::mutex> l(mutex_);
    const auto it = snapshots_.find(req.matches[1].str());
    if (it == snapshots_.end()) { res.status = 404; return; }
    res.set_header("Cache-Control", "no-store");
    res.set_content(reinterpret_cast<const char *>(it->second.data()), it->second.size(), "image/jpeg");
  });
  s.Get("/api/events", [this](const httplib::Request & req, httplib::Response & res) {
    res.set_header("Cache-Control", "no-cache");
    auto seen = std::make_shared<std::uint64_t>(0);
    std::shared_ptr<std::uint64_t> shot_seen;
    { std::lock_guard<std::mutex> l(mutex_); shot_seen = std::make_shared<std::uint64_t>(shot_seq_); }   // 지난 사진은 보내지 않음
    // ?lite=1: 라이트 보기 전용 텔레메트리만 보낸다 (일반 텔레메트리는 이 연결로 나가지 않음)
    // ?tesla=1: 테슬라 프리뷰 전용 텔레메트리만 보낸다
    const bool lite = req.has_param("lite") && req.get_param_value("lite") == "1";
    const bool tesla = req.has_param("tesla") && req.get_param_value("tesla") == "1";
    res.set_chunked_content_provider("text/event-stream", [this, seen, shot_seen, lite, tesla](size_t, httplib::DataSink & sink) {
      std::string msg;
      {
        std::unique_lock<std::mutex> l(mutex_);
        const auto & seq = tesla ? tesla_seq_ : lite ? lite_seq_ : telemetry_seq_;
        const auto & body = tesla ? tesla_telemetry_ : lite ? lite_telemetry_ : telemetry_;
        const auto shot_new = [&] { return tesla && shot_seq_ != *shot_seen; };
        cv_.wait_for(l, std::chrono::seconds(1), [&] { return !running_ || seq != *seen || shot_new(); });
        if (!running_) return false;
        if (shot_new()) {   // 이벤트 사진이 먼저 (텔레메트리는 다음 차례에)
          *shot_seen = shot_seq_;
          msg = "event: shot\ndata: " + shot_ + "\n\n";
        } else if (seq != *seen && !body.empty()) { *seen = seq; msg = "data: " + body + "\n\n"; }
        else msg = ": keepalive\n\n";
      }
      return sink.write(msg.data(), msg.size());
    });
  });
  for (const std::string name : {"bev", "camera"}) {
    s.Get("/api/stream/" + name, [this, name](const httplib::Request &, httplib::Response & res) {
      { std::lock_guard<std::mutex> l(mutex_); ++streams_[name].viewers; }
      auto seen = std::make_shared<std::uint64_t>(0);
      res.set_chunked_content_provider("multipart/x-mixed-replace; boundary=frame",
        [this, name, seen](size_t, httplib::DataSink & sink) {
          std::vector<std::uint8_t> jpeg;
          {
            std::unique_lock<std::mutex> l(mutex_);
            auto & st = streams_[name];
            cv_.wait_for(l, std::chrono::seconds(1), [&] { return !running_ || st.seq != *seen; });
            if (!running_) return false;
            if (st.seq == *seen || st.jpeg.empty()) return true;
            *seen = st.seq;
            jpeg = st.jpeg;
          }
          const std::string head = "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + std::to_string(jpeg.size()) + "\r\n\r\n";
          return sink.write(head.data(), head.size()) && sink.write(reinterpret_cast<const char *>(jpeg.data()), jpeg.size()) &&
                 sink.write("\r\n", 2);
        },
        [this, name](bool) { std::lock_guard<std::mutex> l(mutex_); --streams_[name].viewers; });
    });
  }
}

}  // namespace auto_control::drive
