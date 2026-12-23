// SPDX-License-Identifier: AGPL-3.0-only
/** platform/websocket.h in the browser: the browser's own WebSocket (library_websocket.js). */
#include <emscripten.h>

#include <unordered_map>

#include "platform/websocket.h"

extern "C" {
void fsp_ws_open(int id, const char* url);
int fsp_ws_send(int id, const char* text);
int fsp_ws_send_binary(int id, const uint8_t* data, int len);
void fsp_ws_close(int id, int code, const char* reason);
int fsp_ws_state(int id);
}

namespace fs::plat {

namespace {

class WebSocketWeb;
/** the sockets not closed yet: they keep themselves alive, as a browser's do */
std::unordered_map<int, std::shared_ptr<WebSocketWeb>>& sockets() {
  static std::unordered_map<int, std::shared_ptr<WebSocketWeb>> m;
  return m;
}
int nextSocket = 1;

class WebSocketWeb : public WebSocket {
 public:
  const int id;
  bool closed = false;
  explicit WebSocketWeb(int id_) : id(id_) {}
  int readyState() const override { return closed ? 3 : fsp_ws_state(id); }
  void send(const std::string& text) override {
    if (!closed) fsp_ws_send(id, text.c_str());
  }
  void sendBinary(const std::uint8_t* data, std::size_t size) override {
    if (!closed) fsp_ws_send_binary(id, data, static_cast<int>(size));
  }
  void close(int code, const std::string& reason) override {
    if (!closed) fsp_ws_close(id, code, reason.c_str());
  }
};

}  // namespace

std::shared_ptr<WebSocket> openWebSocket(const std::string& url) {
  const int id = nextSocket++;
  auto s = std::make_shared<WebSocketWeb>(id);
  sockets()[id] = s;
  fsp_ws_open(id, url.c_str());
  return s;
}

bool secureWebSocketsAvailable() { return true; }

}  // namespace fs::plat

/** an event of socket `id`: 0 open, 1 message, 2 close (code, reason), 3 error */
extern "C" EMSCRIPTEN_KEEPALIVE void fsx_ws_event(int id, int kind, int code, const char* text) {
  auto& all = fs::plat::sockets();
  auto it = all.find(id);
  if (it == all.end()) return;
  std::shared_ptr<fs::plat::WebSocketWeb> s = it->second;
  if (kind == 0) {
    if (s->onopen) s->onopen();
  } else if (kind == 1) {
    if (s->onmessage) s->onmessage(text ? std::string(text) : std::string());
  } else if (kind == 2) {
    s->closed = true;
    all.erase(id);
    if (s->onclose) s->onclose(code, text ? std::string(text) : std::string());
  } else if (kind == 3) {
    if (s->onerror) s->onerror();
  }
}

/** a binary message of socket `id` */
extern "C" EMSCRIPTEN_KEEPALIVE void fsx_ws_binary(int id, const uint8_t* data, int len) {
  auto& all = fs::plat::sockets();
  auto it = all.find(id);
  if (it == all.end()) return;
  std::shared_ptr<fs::plat::WebSocketWeb> s = it->second;
  if (s->onbinary) {
    std::vector<std::uint8_t> bytes;
    if (len > 0 && data) bytes.assign(data, data + len);
    s->onbinary(bytes);
  }
}
