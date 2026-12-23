// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 2.4 (lane w): the network on Windows – through WinHTTP, the system's own HTTP client
 * (platform/native/netstream.h):
 *  - winhttpFetch: the host's HTTP requests (plat_native.cpp asks it on its network threads; until
 *    2.4 the `curl` program was started for each request – from a program with a window that is a
 *    console flashing up each time, and no answer where curl.exe is missing);
 *  - openWebSocket (platform/websocket.h): `ws://` and `wss://` with WinHTTP's own WebSocket (Windows 8
 *    and newer): the handshake, the frames, ping and pong are the system's; a thread of its own sends
 *    what the game asks for, a second one receives.
 * TLS is the system's (Schannel): the certificate is checked against Windows' store and the host
 * name, as for every program on the machine – nothing here loosens it.  Proxies: the system's.
 */
#if defined(_WIN32)

#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <winhttp.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "platform/native/native.h"
#include "core/config.h"
#include "platform/native/netstream.h"
#include "platform/websocket.h"

#ifndef WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY
#define WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY 4
#endif

namespace fs::plat {

namespace {

std::wstring widen(const std::string& s) {
  if (s.empty()) return std::wstring();
  const int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
  std::wstring w(static_cast<size_t>(n), L'\0');
  MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), w.data(), n);
  return w;
}

std::string narrow(const std::wstring& w) {
  if (w.empty()) return std::string();
  const int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
  std::string s(static_cast<size_t>(n), '\0');
  WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), s.data(), n, nullptr, nullptr);
  return s;
}

/** a WinHTTP handle, closed with its owner */
struct Handle {
  HINTERNET h = nullptr;
  explicit Handle(HINTERNET x = nullptr) : h(x) {}
  Handle(const Handle&) = delete;
  Handle& operator=(const Handle&) = delete;
  ~Handle() { reset(); }
  void reset(HINTERNET x = nullptr) {
    if (h) WinHttpCloseHandle(h);
    h = x;
  }
  operator HINTERNET() const { return h; }
};

/** the program's one WinHTTP session (thread-safe; the system's proxy settings) */
HINTERNET session() {
  static HINTERNET s = [] {
    const std::wstring agent = widen(PE_GAME_NAME);
    HINTERNET h = WinHttpOpen(agent.c_str(), WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY, WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    // (before Windows 8.1: the proxy of the registry's settings)
    if (!h) h = WinHttpOpen(agent.c_str(), WINHTTP_ACCESS_TYPE_DEFAULT_PROXY, WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    if (h) WinHttpSetTimeouts(h, 20000, 20000, 30000, 120000);
    return h;
  }();
  return s;
}

/** an address taken apart (http:// or https://) */
struct Target {
  std::wstring host;
  std::wstring path;
  INTERNET_PORT port = 0;
  bool secure = false;
};

bool crack(const std::string& url, Target& t) {
  const std::wstring w = widen(url);
  URL_COMPONENTS uc{};
  uc.dwStructSize = sizeof uc;
  uc.dwSchemeLength = static_cast<DWORD>(-1);
  uc.dwHostNameLength = static_cast<DWORD>(-1);
  uc.dwUrlPathLength = static_cast<DWORD>(-1);
  uc.dwExtraInfoLength = static_cast<DWORD>(-1);
  if (!WinHttpCrackUrl(w.c_str(), static_cast<DWORD>(w.size()), 0, &uc)) return false;
  if (uc.nScheme != INTERNET_SCHEME_HTTP && uc.nScheme != INTERNET_SCHEME_HTTPS) return false;
  t.secure = uc.nScheme == INTERNET_SCHEME_HTTPS;
  t.host.assign(uc.lpszHostName, uc.dwHostNameLength);
  t.path.assign(uc.lpszUrlPath ? uc.lpszUrlPath : L"", uc.dwUrlPathLength);
  if (uc.lpszExtraInfo) t.path.append(uc.lpszExtraInfo, uc.dwExtraInfoLength);
  if (t.path.empty()) t.path = L"/";
  t.port = uc.nPort;
  return !t.host.empty();
}

/** a request made and sent: its handles (the connection, the request); false: it went nowhere */
bool sendRequest(const Target& t, const std::string& method, const std::vector<std::pair<std::string, std::string>>& headers, const Bytes* body,
                 bool upgrade, Handle& connection, Handle& request) {
  if (!session()) return false;
  connection.reset(WinHttpConnect(session(), t.host.c_str(), t.port, 0));
  if (!connection) return false;
  const std::wstring verb = widen(method);
  request.reset(WinHttpOpenRequest(connection, verb.c_str(), t.path.c_str(), nullptr, WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES,
                                   t.secure ? WINHTTP_FLAG_SECURE : 0));
  if (!request) return false;
  if (upgrade && !WinHttpSetOption(request, WINHTTP_OPTION_UPGRADE_TO_WEB_SOCKET, nullptr, 0)) return false;
  std::wstring head;
  for (const auto& [name, value] : headers) {
    bool plain = true;
    for (char c : name + value)
      if (c == '\r' || c == '\n') plain = false;
    if (plain) head += widen(name + ": " + value) + L"\r\n";
  }
  if (!head.empty() && !WinHttpAddRequestHeaders(request, head.c_str(), static_cast<DWORD>(-1), WINHTTP_ADDREQ_FLAG_ADD | WINHTTP_ADDREQ_FLAG_REPLACE))
    return false;
  const DWORD n = body ? static_cast<DWORD>(body->size()) : 0;
  void* data = n ? const_cast<uint8_t*>(body->data()) : WINHTTP_NO_REQUEST_DATA;
  return WinHttpSendRequest(request, WINHTTP_NO_ADDITIONAL_HEADERS, 0, data, n, n, 0) && WinHttpReceiveResponse(request, nullptr);
}

DWORD statusOf(HINTERNET request) {
  DWORD status = 0, len = sizeof status;
  WinHttpQueryHeaders(request, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER, WINHTTP_HEADER_NAME_BY_INDEX, &status, &len,
                      WINHTTP_NO_HEADER_INDEX);
  return status;
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// HTTP

namespace native {

Response winhttpFetch(const Request& request) {
  Response res;
  Target t;
  if (!crack(request.url, t)) return res;
  Handle connection, req;
  if (!sendRequest(t, request.method, request.headers, request.body.empty() ? nullptr : &request.body, false, connection, req)) return res;
  const DWORD status = statusOf(req);
  {
    DWORD len = 0;
    WinHttpQueryHeaders(req, WINHTTP_QUERY_CONTENT_TYPE, WINHTTP_HEADER_NAME_BY_INDEX, WINHTTP_NO_OUTPUT_BUFFER, &len, WINHTTP_NO_HEADER_INDEX);
    if (len > 0) {
      std::wstring type(len / sizeof(wchar_t) + 1, L'\0');
      if (WinHttpQueryHeaders(req, WINHTTP_QUERY_CONTENT_TYPE, WINHTTP_HEADER_NAME_BY_INDEX, type.data(), &len, WINHTTP_NO_HEADER_INDEX)) {
        type.resize(len / sizeof(wchar_t));
        res.contentType = narrow(type);
      }
    }
  }
  Bytes body;
  for (;;) {
    DWORD avail = 0;
    if (!WinHttpQueryDataAvailable(req, &avail)) return Response{};   // (cut off: no answer, as a browser's failed fetch)
    if (avail == 0) break;
    const size_t at = body.size();
    body.resize(at + avail);
    DWORD got = 0;
    if (!WinHttpReadData(req, body.data() + at, avail, &got)) return Response{};
    body.resize(at + got);
  }
  res.body = std::move(body);
  res.status = static_cast<int>(status);
  return res;
}

}  // namespace native

// ---------------------------------------------------------------------------------------------
// WebSocket

namespace {

struct OutFrame {
  bool binary = false;
  std::string data;
};

struct Shared {
  std::mutex m;
  std::condition_variable cv;
  /** frames to send (text or binary) */
  std::deque<OutFrame> out;
  std::atomic<int> state{0};
  bool closeAsked = false;
  int closeCode = 1000;
  std::string closeReason;
  /** the receiving thread has ended: with the server's close (code, reason) or the connection gone */
  bool received = false;
  int gotCode = 1006;
  std::string gotReason;
};

class WebSocketWin : public WebSocket {
 public:
  std::shared_ptr<Shared> sh = std::make_shared<Shared>();
  /** itself, while not closed (as the browser's: a socket in use is not dropped with the game's last pointer) */
  std::shared_ptr<WebSocketWin> keep;

  int readyState() const override { return sh->state.load(); }
  void send(const std::string& text) override {
    if (sh->state.load() != 1) return;
    {
      std::lock_guard<std::mutex> lock(sh->m);
      sh->out.push_back(OutFrame{false, text});
    }
    sh->cv.notify_all();
  }
  void sendBinary(const std::uint8_t* data, std::size_t size) override {
    if (sh->state.load() != 1) return;
    {
      std::lock_guard<std::mutex> lock(sh->m);
      sh->out.push_back(OutFrame{true, size ? std::string(reinterpret_cast<const char*>(data), size) : std::string()});
    }
    sh->cv.notify_all();
  }
  void close(int code, const std::string& reason) override {
    {
      std::lock_guard<std::mutex> lock(sh->m);
      if (sh->state.load() >= 2) return;
      sh->closeAsked = true;
      sh->closeCode = code;
      sh->closeReason = reason.substr(0, 120);
      sh->state = 2;
    }
    sh->cv.notify_all();
  }
};

void tell(const std::shared_ptr<WebSocketWin>& ws, std::function<void(WebSocketWin&)> fn) {
  native::post([ws, fn = std::move(fn)] { fn(*ws); });
}

void closed(const std::shared_ptr<WebSocketWin>& ws, int code, std::string reason, bool error) {
  tell(ws, [code, reason = std::move(reason), error](WebSocketWin& s) {
    s.sh->state = 3;
    std::shared_ptr<WebSocketWin> self = std::move(s.keep);
    if (error && s.onerror) s.onerror();
    if (s.onclose) s.onclose(code, reason);
  });
}

/** the receiving side: messages to the game until the server closes or the connection is gone */
void receive(std::shared_ptr<WebSocketWin> ws, HINTERNET socket) {
  std::shared_ptr<Shared> sh = ws->sh;
  std::vector<char> buf(65536);
  std::string message;
  bool binary = false;
  int code = 1006;
  std::string reason;
  for (;;) {
    DWORD got = 0;
    WINHTTP_WEB_SOCKET_BUFFER_TYPE type{};
    if (WinHttpWebSocketReceive(socket, buf.data(), static_cast<DWORD>(buf.size()), &got, &type) != NO_ERROR) break;
    if (type == WINHTTP_WEB_SOCKET_CLOSE_BUFFER_TYPE) {
      USHORT status = 0;
      BYTE why[128];
      DWORD whyLen = 0;
      if (WinHttpWebSocketQueryCloseStatus(socket, &status, why, sizeof why, &whyLen) == NO_ERROR) {
        code = status;
        reason.assign(reinterpret_cast<const char*>(why), whyLen);
      } else code = 1005;
      break;
    }
    if (type == WINHTTP_WEB_SOCKET_UTF8_FRAGMENT_BUFFER_TYPE || type == WINHTTP_WEB_SOCKET_BINARY_FRAGMENT_BUFFER_TYPE) {
      message.append(buf.data(), got);
      if (type == WINHTTP_WEB_SOCKET_BINARY_FRAGMENT_BUFFER_TYPE) binary = true;
      if (message.size() > (1u << 24)) {
        code = 1009;
        break;
      }
      continue;
    }
    message.append(buf.data(), got);
    binary = binary || type == WINHTTP_WEB_SOCKET_BINARY_MESSAGE_BUFFER_TYPE;
    if (binary) {
      std::string raw = std::move(message);
      message.clear();
      if (type == WINHTTP_WEB_SOCKET_BINARY_MESSAGE_BUFFER_TYPE || type == WINHTTP_WEB_SOCKET_BINARY_FRAGMENT_BUFFER_TYPE) {
        std::vector<std::uint8_t> bytes(raw.begin(), raw.end());
        tell(ws, [b = std::move(bytes)](WebSocketWin& s) {
          if (s.sh->state.load() == 1 && s.onbinary) s.onbinary(b);
        });
      }
    } else if (type == WINHTTP_WEB_SOCKET_UTF8_MESSAGE_BUFFER_TYPE) {
      tell(ws, [m = std::move(message)](WebSocketWin& s) {
        if (s.sh->state.load() == 1 && s.onmessage) s.onmessage(m);
      });
      message.clear();
    } else {
      message.clear();
    }
    binary = false;
  }
  {
    std::lock_guard<std::mutex> lock(sh->m);
    sh->received = true;
    sh->gotCode = code;
    sh->gotReason = reason;
  }
  sh->cv.notify_all();
}

/** The connection's whole life: the handshake, then sending on this thread, receiving on another. */
void run(std::shared_ptr<WebSocketWin> ws, std::string url) {
  std::shared_ptr<Shared> sh = ws->sh;
  // (WinHTTP asks for the address as http:// or https:// – the upgrade is its own)
  if (url.compare(0, 5, "ws://") == 0) url = "http://" + url.substr(5);
  else if (url.compare(0, 6, "wss://") == 0) url = "https://" + url.substr(6);
  else {
    closed(ws, 1006, "", true);
    return;
  }
  Target t;
  Handle connection, req;
  if (!crack(url, t) || !sendRequest(t, "GET", {}, nullptr, true, connection, req) || statusOf(req) != 101) {
    closed(ws, 1006, "", true);
    return;
  }
  // (an open socket waits for the server as long as it takes: no time limit on receiving)
  DWORD forever = 0;
  WinHttpSetOption(req, WINHTTP_OPTION_RECEIVE_TIMEOUT, &forever, sizeof forever);
  Handle socket(WinHttpWebSocketCompleteUpgrade(req, 0));
  req.reset();
  if (!socket) {
    closed(ws, 1006, "", true);
    return;
  }
  WinHttpSetOption(socket, WINHTTP_OPTION_RECEIVE_TIMEOUT, &forever, sizeof forever);
  {
    std::lock_guard<std::mutex> lock(sh->m);
    if (!sh->closeAsked) sh->state = 1;
  }
  tell(ws, [](WebSocketWin& s) {
    if (s.sh->state.load() == 1 && s.onopen) s.onopen();
  });
  std::thread receiver(receive, ws, socket.h);
  bool sentClose = false, broken = false;
  std::chrono::steady_clock::time_point closeAt;
  for (;;) {
    std::deque<OutFrame> out;
    bool closeNow = false;
    int closeCode = 1000;
    std::string closeReason;
    {
      std::unique_lock<std::mutex> lock(sh->m);
      sh->cv.wait_for(lock, std::chrono::milliseconds(100),
                      [&] { return !sh->out.empty() || (sh->closeAsked && !sentClose) || sh->received; });
      if (sh->received) break;
      out.swap(sh->out);
      if (sh->closeAsked && !sentClose) {
        closeNow = true;
        closeCode = sh->closeCode;
        closeReason = sh->closeReason;
      }
    }
    for (OutFrame& f : out)
      if (!sentClose && WinHttpWebSocketSend(socket, f.binary ? WINHTTP_WEB_SOCKET_BINARY_MESSAGE_BUFFER_TYPE : WINHTTP_WEB_SOCKET_UTF8_MESSAGE_BUFFER_TYPE,
                                             f.data.data(), static_cast<DWORD>(f.data.size())) != NO_ERROR)
        broken = true;
    if (broken) break;
    if (closeNow) {
      // (the closing handshake: our close goes out, the server's answer ends the receiving thread)
      WinHttpWebSocketShutdown(socket, static_cast<USHORT>(closeCode), closeReason.empty() ? nullptr : closeReason.data(),
                               static_cast<DWORD>(closeReason.size()));
      sentClose = true;
      closeAt = std::chrono::steady_clock::now();
    }
    if (sentClose && std::chrono::steady_clock::now() - closeAt > std::chrono::seconds(3)) break;   // (no answer: done anyway)
  }
  int code = 1006;
  std::string reason;
  {
    std::lock_guard<std::mutex> lock(sh->m);
    if (sh->received) {
      code = sh->gotCode;
      reason = sh->gotReason;
    } else if (sentClose && !broken) {
      code = sh->closeCode;
      reason = sh->closeReason;
    }
  }
  // (the server closed first: its close answered)
  if (sh->received && code != 1006 && !sentClose) WinHttpWebSocketShutdown(socket, static_cast<USHORT>(code == 1005 ? 1000 : code), nullptr, 0);
  // (closing the handle ends a receive still waiting)
  socket.reset();
  receiver.join();
  closed(ws, code, reason, code == 1006);
}

}  // namespace

std::shared_ptr<WebSocket> openWebSocket(const std::string& url) {
  auto ws = std::make_shared<WebSocketWin>();
  ws->keep = ws;
  std::thread(run, ws, url).detach();
  return ws;
}

bool secureWebSocketsAvailable() { return true; }

}  // namespace fs::plat

#endif  // _WIN32
