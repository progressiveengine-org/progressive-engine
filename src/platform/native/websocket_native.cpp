// SPDX-License-Identifier: AGPL-3.0-only
/**
 * platform/websocket.h on this machine and in the apps: the WebSocket protocol (RFC 6455) – the
 * opening handshake, masked frames out, frames in (fragments joined), ping answered with pong,
 * the closing handshake – over a TCP socket of its own, on a thread of its own.  Its events reach
 * the game's thread through native::post (as the network's answers do).
 *
 * `wss://` needs TLS, which each system lends in its own way (platform/native/netstream.h): Linux's
 * OpenSSL 3 borrowed at run time (dlopen of libssl.so.3 – nothing is linked, so a system without it
 * only lacks `wss://`), macOS's Network.framework (tls_apple.cpp), Android's Java (set by the SDL
 * program: platform/sdl/android_tls.cpp).  The peer's certificate is checked against the system's
 * roots and the host name.  Windows speaks through WinHTTP instead (net_windows.cpp: openWebSocket
 * is defined there).
 */
#include <atomic>
#include <cstring>
#include <deque>
#include <mutex>
#include <random>
#include <thread>

#include "core/config.h"
#include "platform/native/native.h"
#include "platform/native/netstream.h"
#include "platform/websocket.h"

#if !defined(_WIN32)
#if !defined(__ANDROID__)
#include <dlfcn.h>
#endif
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>
#define FS_WS_SOCKETS 1
#endif

namespace fs::plat {

namespace {

// ---------------------------------------------------------------------------------------------
// SHA-1 and base64 (only for the handshake's Sec-WebSocket-Accept)

std::array<uint8_t, 20> sha1(const std::string& text) {
  uint32_t h[5] = {0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u, 0xC3D2E1F0u};
  std::string m = text;
  const uint64_t bits = static_cast<uint64_t>(text.size()) * 8;
  m += static_cast<char>(0x80);
  while (m.size() % 64 != 56) m += '\0';
  for (int i = 7; i >= 0; i--) m += static_cast<char>((bits >> (i * 8)) & 0xff);
  auto rol = [](uint32_t v, int n) { return (v << n) | (v >> (32 - n)); };
  for (size_t at = 0; at < m.size(); at += 64) {
    uint32_t w[80];
    for (int i = 0; i < 16; i++)
      w[i] = (static_cast<uint32_t>(static_cast<uint8_t>(m[at + i * 4])) << 24) | (static_cast<uint32_t>(static_cast<uint8_t>(m[at + i * 4 + 1])) << 16) |
             (static_cast<uint32_t>(static_cast<uint8_t>(m[at + i * 4 + 2])) << 8) | static_cast<uint32_t>(static_cast<uint8_t>(m[at + i * 4 + 3]));
    for (int i = 16; i < 80; i++) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (int i = 0; i < 80; i++) {
      uint32_t f, k;
      if (i < 20) f = (b & c) | (~b & d), k = 0x5A827999u;
      else if (i < 40) f = b ^ c ^ d, k = 0x6ED9EBA1u;
      else if (i < 60) f = (b & c) | (b & d) | (c & d), k = 0x8F1BBCDCu;
      else f = b ^ c ^ d, k = 0xCA62C1D6u;
      const uint32_t t = rol(a, 5) + f + e + k + w[i];
      e = d;
      d = c;
      c = rol(b, 30);
      b = a;
      a = t;
    }
    h[0] += a, h[1] += b, h[2] += c, h[3] += d, h[4] += e;
  }
  std::array<uint8_t, 20> out{};
  for (int i = 0; i < 20; i++) out[i] = static_cast<uint8_t>(h[i / 4] >> (24 - (i % 4) * 8));
  return out;
}

std::string base64(const uint8_t* p, size_t n) {
  static const char* A = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  for (size_t i = 0; i < n; i += 3) {
    const uint32_t v = (static_cast<uint32_t>(p[i]) << 16) | (i + 1 < n ? static_cast<uint32_t>(p[i + 1]) << 8 : 0) | (i + 2 < n ? p[i + 2] : 0);
    out += A[(v >> 18) & 63];
    out += A[(v >> 12) & 63];
    out += i + 1 < n ? A[(v >> 6) & 63] : '=';
    out += i + 2 < n ? A[v & 63] : '=';
  }
  return out;
}

}  // namespace

/** (for the tests: the handshake's answer to a key, RFC 6455 4.2.2) */
std::string webSocketAccept(const std::string& key) {
  const std::array<uint8_t, 20> h = sha1(key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11");
  return base64(h.data(), h.size());
}

namespace {

#if FS_WS_SOCKETS

// ---------------------------------------------------------------------------------------------
// OpenSSL, borrowed from the system

struct Ssl {
  bool ok = false;
  void* (*TLS_client_method)() = nullptr;
  void* (*SSL_CTX_new)(void*) = nullptr;
  void (*SSL_CTX_free)(void*) = nullptr;
  int (*SSL_CTX_set_default_verify_paths)(void*) = nullptr;
  void (*SSL_CTX_set_verify)(void*, int, void*) = nullptr;
  void* (*SSL_new)(void*) = nullptr;
  void (*SSL_free)(void*) = nullptr;
  int (*SSL_set_fd)(void*, int) = nullptr;
  long (*SSL_ctrl)(void*, int, long, void*) = nullptr;
  int (*SSL_set1_host)(void*, const char*) = nullptr;
  int (*SSL_connect)(void*) = nullptr;
  int (*SSL_read)(void*, void*, int) = nullptr;
  int (*SSL_write)(void*, const void*, int) = nullptr;
  int (*SSL_pending)(const void*) = nullptr;
  int (*SSL_shutdown)(void*) = nullptr;
  int (*SSL_get_error)(const void*, int) = nullptr;
};

const Ssl& ssl() {
  static const Ssl s = [] {
    Ssl s;
#if defined(__ANDROID__) || defined(__APPLE__)
    // (Android keeps its BoringSSL to itself – Java's TLS is asked instead; macOS: Network.framework)
    return s;
#else
    const char* names[] = {"libssl.so.3", "libssl.so"};
    void* lib = nullptr;
    for (const char* n : names)
      if ((lib = dlopen(n, RTLD_NOW | RTLD_LOCAL))) break;
    if (!lib) return s;
    bool all = true;
    auto get = [&](auto& fn, const char* name) {
      fn = reinterpret_cast<std::remove_reference_t<decltype(fn)>>(dlsym(lib, name));
      if (!fn) all = false;
    };
    get(s.TLS_client_method, "TLS_client_method");
    get(s.SSL_CTX_new, "SSL_CTX_new");
    get(s.SSL_CTX_free, "SSL_CTX_free");
    get(s.SSL_CTX_set_default_verify_paths, "SSL_CTX_set_default_verify_paths");
    get(s.SSL_CTX_set_verify, "SSL_CTX_set_verify");
    get(s.SSL_new, "SSL_new");
    get(s.SSL_free, "SSL_free");
    get(s.SSL_set_fd, "SSL_set_fd");
    get(s.SSL_ctrl, "SSL_ctrl");
    get(s.SSL_set1_host, "SSL_set1_host");
    get(s.SSL_connect, "SSL_connect");
    get(s.SSL_read, "SSL_read");
    get(s.SSL_write, "SSL_write");
    get(s.SSL_pending, "SSL_pending");
    get(s.SSL_shutdown, "SSL_shutdown");
    get(s.SSL_get_error, "SSL_get_error");
    s.ok = all;
    return s;
#endif
  }();
  return s;
}

// (OpenSSL's numbers: SSL_VERIFY_PEER, SSL_CTRL_SET_TLSEXT_HOSTNAME, TLSEXT_NAMETYPE_host_name, SSL_ERROR_WANT_*)
constexpr int VERIFY_PEER = 1;
constexpr int CTRL_SET_TLSEXT_HOSTNAME = 55;
constexpr int ERROR_WANT_READ = 2;
constexpr int ERROR_WANT_WRITE = 3;

#endif

// ---------------------------------------------------------------------------------------------

#if !defined(_WIN32)
/** What the thread and the game share of one connection. */
struct Shared {
  std::mutex m;
  /** frames to send (already masked and framed) */
  std::deque<std::string> out;
  std::atomic<int> state{0};
  /** close() asked for: the code and reason to send */
  bool closeAsked = false;
  int closeCode = 1000;
  std::string closeReason;
};

class WebSocketNative : public WebSocket, public std::enable_shared_from_this<WebSocketNative> {
 public:
  std::shared_ptr<Shared> sh = std::make_shared<Shared>();
  /** itself, while not closed (a socket in use is not dropped with the last pointer of the game) */
  std::shared_ptr<WebSocketNative> keep;

  int readyState() const override { return sh->state.load(); }
  void send(const std::string& text) override;
  void sendBinary(const std::uint8_t* data, std::size_t size) override;
  void close(int code, const std::string& reason) override {
    std::lock_guard<std::mutex> lock(sh->m);
    if (sh->state.load() >= 2) return;
    sh->closeAsked = true;
    sh->closeCode = code;
    sh->closeReason = reason.substr(0, 120);
    sh->state = 2;
  }
};

/** a frame from us: FIN, the opcode, masked (a client must mask) */
std::string frameBytes(int opcode, const uint8_t* data, size_t n) {
  static thread_local std::mt19937 rnd{std::random_device{}()};
  std::string f;
  f.reserve(n + 14);
  f += static_cast<char>(0x80 | opcode);
  if (n < 126) f += static_cast<char>(0x80 | n);
  else if (n < 65536) {
    f += static_cast<char>(0x80 | 126);
    f += static_cast<char>((n >> 8) & 0xff);
    f += static_cast<char>(n & 0xff);
  } else {
    f += static_cast<char>(0x80 | 127);
    for (int i = 7; i >= 0; i--) f += static_cast<char>((static_cast<uint64_t>(n) >> (i * 8)) & 0xff);
  }
  uint8_t mask[4];
  const uint32_t r = rnd();
  for (int i = 0; i < 4; i++) mask[i] = static_cast<uint8_t>(r >> (i * 8));
  f.append(reinterpret_cast<const char*>(mask), 4);
  for (size_t i = 0; i < n; i++) f += static_cast<char>(data[i] ^ mask[i % 4]);
  return f;
}

std::string frame(int opcode, const std::string& payload) {
  return frameBytes(opcode, reinterpret_cast<const uint8_t*>(payload.data()), payload.size());
}

void WebSocketNative::send(const std::string& text) {
  if (sh->state.load() != 1) return;
  std::string f = frame(1, text);
  std::lock_guard<std::mutex> lock(sh->m);
  sh->out.push_back(std::move(f));
}

void WebSocketNative::sendBinary(const std::uint8_t* data, std::size_t size) {
  if (sh->state.load() != 1) return;
  std::string f = frameBytes(2, data, size);
  std::lock_guard<std::mutex> lock(sh->m);
  sh->out.push_back(std::move(f));
}

/** an event for the game's thread (the socket kept alive until it has run) */
void tell(const std::shared_ptr<WebSocketNative>& ws, std::function<void(WebSocketNative&)> fn) {
  native::post([ws, fn = std::move(fn)] { fn(*ws); });
}

void closed(const std::shared_ptr<WebSocketNative>& ws, int code, std::string reason, bool error) {
  tell(ws, [code, reason = std::move(reason), error](WebSocketNative& s) {
    s.sh->state = 3;
    std::shared_ptr<WebSocketNative> self = std::move(s.keep);
    if (error && s.onerror) s.onerror();
    if (s.onclose) s.onclose(code, reason);
  });
}

#endif

#if FS_WS_SOCKETS

/** The connection on its thread: a plain socket, or OpenSSL's TLS over it (Linux). */
class Conn : public native::NetStream {
 public:
  int fd = -1;
  void* ctx = nullptr;
  void* tls = nullptr;
  ~Conn() override {
    if (tls) {
      ssl().SSL_shutdown(tls);
      ssl().SSL_free(tls);
    }
    if (ctx) ssl().SSL_CTX_free(ctx);
    if (fd >= 0) ::close(fd);
  }
  /** wait until the socket can be read (or written: `write`) – false after `ms` */
  bool wait(bool write, int ms) override {
    pollfd p{fd, static_cast<short>(write ? POLLOUT : POLLIN), 0};
    return ::poll(&p, 1, ms) > 0;
  }
  /** everything of `data` written; false: the connection is gone */
  bool writeAll(const char* data, size_t n) override {
    while (n > 0) {
      long k;
      if (tls) {
        k = ssl().SSL_write(tls, data, static_cast<int>(n));
        if (k <= 0) {
          const int e = ssl().SSL_get_error(tls, static_cast<int>(k));
          if (e == ERROR_WANT_WRITE || e == ERROR_WANT_READ) {
            wait(e == ERROR_WANT_WRITE, 1000);
            continue;
          }
          return false;
        }
      } else {
#if defined(MSG_NOSIGNAL)
        k = ::send(fd, data, n, MSG_NOSIGNAL);
#else
        k = ::send(fd, data, n, 0);
#endif
        if (k < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
          wait(true, 1000);
          continue;
        }
        if (k <= 0) return false;
      }
      data += k;
      n -= static_cast<size_t>(k);
    }
    return true;
  }
  /** what has come (at most `n` bytes): > 0 bytes, 0 nothing now, < 0 the connection is gone */
  long readSome(char* into, size_t n) override {
    if (tls) {
      const int k = ssl().SSL_read(tls, into, static_cast<int>(n));
      if (k > 0) return k;
      const int e = ssl().SSL_get_error(tls, k);
      return e == ERROR_WANT_READ || e == ERROR_WANT_WRITE ? 0 : -1;
    }
    const long k = ::recv(fd, into, n, 0);
    if (k > 0) return k;
    if (k < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) return 0;
    return -1;
  }
  bool pending() const override { return tls && ssl().SSL_pending(tls) > 0; }
};

struct Url {
  bool secure = false;
  std::string host;
  std::string port;
  std::string path;
};

bool parseUrl(const std::string& url, Url& u) {
  std::string rest;
  if (url.compare(0, 5, "ws://") == 0) rest = url.substr(5);
  else if (url.compare(0, 6, "wss://") == 0) {
    u.secure = true;
    rest = url.substr(6);
  } else return false;
  const size_t slash = rest.find('/');
  std::string hostPort = rest.substr(0, slash);
  u.path = slash == std::string::npos ? "/" : rest.substr(slash);
  if (!hostPort.empty() && hostPort[0] == '[') {
    const size_t close = hostPort.find(']');
    if (close == std::string::npos) return false;
    u.host = hostPort.substr(1, close - 1);
    u.port = close + 2 <= hostPort.size() && hostPort[close + 1] == ':' ? hostPort.substr(close + 2) : "";
  } else {
    const size_t colon = hostPort.rfind(':');
    u.host = hostPort.substr(0, colon);
    u.port = colon == std::string::npos ? "" : hostPort.substr(colon + 1);
  }
  if (u.port.empty()) u.port = u.secure ? "443" : "80";
  return !u.host.empty();
}

/** connect within `ms` (non-blocking connect, then blocking again) */
int connectTo(const Url& u, int ms) {
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  addrinfo* list = nullptr;
  if (getaddrinfo(u.host.c_str(), u.port.c_str(), &hints, &list) != 0 || !list) return -1;
  int fd = -1;
  for (addrinfo* a = list; a; a = a->ai_next) {
    fd = ::socket(a->ai_family, a->ai_socktype, a->ai_protocol);
    if (fd < 0) continue;
#if defined(SO_NOSIGPIPE)
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
#endif
    const int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    int r = ::connect(fd, a->ai_addr, a->ai_addrlen);
    if (r != 0 && errno == EINPROGRESS) {
      pollfd p{fd, POLLOUT, 0};
      if (::poll(&p, 1, ms) > 0) {
        int err = 0;
        socklen_t len = sizeof err;
        getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len);
        r = err == 0 ? 0 : -1;
      }
    }
    if (r == 0) {
      fcntl(fd, F_SETFL, flags & ~O_NONBLOCK);
      int nodelay = 1;
      setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof nodelay);
      break;
    }
    ::close(fd);
    fd = -1;
  }
  freeaddrinfo(list);
  return fd;
}

/** how wss:// streams are made (setSecureStreams; unset: the system's default) */
std::mutex secureLock;
native::SecureOpener& secureOpener() {
  static native::SecureOpener o;
  return o;
}

#if !defined(__APPLE__)
/** Linux: OpenSSL over a socket of our own */
std::unique_ptr<native::NetStream> openSslStream(const Url& u, int ms) {
  const Ssl& s = ssl();
  if (!s.ok) return nullptr;
  auto c = std::make_unique<Conn>();
  c->fd = connectTo(u, ms);
  if (c->fd < 0) return nullptr;
  c->ctx = s.SSL_CTX_new(s.TLS_client_method());
  if (c->ctx) {
    s.SSL_CTX_set_default_verify_paths(c->ctx);
    s.SSL_CTX_set_verify(c->ctx, VERIFY_PEER, nullptr);
    c->tls = s.SSL_new(c->ctx);
  }
  if (!c->tls || s.SSL_set_fd(c->tls, c->fd) != 1 || s.SSL_ctrl(c->tls, CTRL_SET_TLSEXT_HOSTNAME, 0, const_cast<char*>(u.host.c_str())) != 1 ||
      s.SSL_set1_host(c->tls, u.host.c_str()) != 1 || s.SSL_connect(c->tls) != 1)
    return nullptr;
  return c;
}
#endif

/** a stream to the server of `u` (TLS for wss://) – null: none could be made */
std::unique_ptr<native::NetStream> openStream(const Url& u, int ms) {
  if (!u.secure) {
    auto c = std::make_unique<Conn>();
    c->fd = connectTo(u, ms);
    if (c->fd < 0) return nullptr;
    return c;
  }
  native::SecureOpener opener;
  {
    std::lock_guard<std::mutex> lock(secureLock);
    opener = secureOpener();
  }
  if (opener) return opener(u.host, u.port, ms);
#if defined(__APPLE__)
  return native::appleSecureStream(u.host, u.port, ms);
#else
  return openSslStream(u, ms);
#endif
}

/** The connection's whole life, on its own thread. */
void run(std::shared_ptr<WebSocketNative> ws, std::string url) {
  std::shared_ptr<Shared> sh = ws->sh;
  Url u;
  if (!parseUrl(url, u)) {
    closed(ws, 1006, "", true);
    return;
  }
  const std::unique_ptr<native::NetStream> stream = openStream(u, 15000);
  if (!stream) {
    closed(ws, 1006, "", true);
    return;
  }
  native::NetStream& c = *stream;
  // the opening handshake
  uint8_t keyBytes[16];
  {
    std::random_device rd;
    for (uint8_t& b : keyBytes) b = static_cast<uint8_t>(rd());
  }
  const std::string key = base64(keyBytes, 16);
  const bool defaultPort = u.port == (u.secure ? "443" : "80");
  const std::string hostHeader = (u.host.find(':') != std::string::npos ? "[" + u.host + "]" : u.host) + (defaultPort ? "" : ":" + u.port);
  const std::string req = "GET " + u.path + " HTTP/1.1\r\nHost: " + hostHeader +
                          "\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: " + key +
                          "\r\nSec-WebSocket-Version: 13\r\nUser-Agent: " + std::string(PE_GAME_NAME) + "\r\n\r\n";
  if (!c.writeAll(req.data(), req.size())) {
    closed(ws, 1006, "", true);
    return;
  }
  std::string in;
  char buf[16384];
  size_t headEnd = std::string::npos;
  for (int waited = 0; headEnd == std::string::npos;) {
    if (!c.pending() && !c.wait(false, 250)) {
      if ((waited += 250) > 15000 || sh->closeAsked) {
        closed(ws, 1006, "", true);
        return;
      }
      continue;
    }
    const long k = c.readSome(buf, sizeof buf);
    if (k < 0 || in.size() > 65536) {
      closed(ws, 1006, "", true);
      return;
    }
    in.append(buf, static_cast<size_t>(k));
    headEnd = in.find("\r\n\r\n");
  }
  {
    const std::string head = in.substr(0, headEnd);
    std::string low;
    for (char ch : head) low += static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    const std::string want = webSocketAccept(key);
    const size_t at = low.find("sec-websocket-accept:");
    std::string got;
    if (at != std::string::npos) {
      size_t i = at + 21;
      while (i < head.size() && head[i] == ' ') i++;
      size_t e = head.find("\r\n", i);
      got = head.substr(i, e == std::string::npos ? std::string::npos : e - i);
      while (!got.empty() && got.back() == ' ') got.pop_back();
    }
    if (low.compare(0, 12, "http/1.1 101") != 0 || got != want) {
      closed(ws, 1006, "", true);
      return;
    }
  }
  in.erase(0, headEnd + 4);
  // open: messages both ways until either side closes
  if (!sh->closeAsked) sh->state = 1;
  tell(ws, [](WebSocketNative& s) {
    if (s.sh->state.load() == 1 && s.onopen) s.onopen();
  });
  std::string message;
  std::vector<uint8_t> binMessage;
  int fragOpcode = 0;
  bool sentClose = false;
  double sinceClose = 0;
  int code = 1006;
  std::string reason;
  for (;;) {
    // what the game asked for
    std::deque<std::string> out;
    {
      std::lock_guard<std::mutex> lock(sh->m);
      out.swap(sh->out);
      if (sh->closeAsked && !sentClose) {
        std::string p;
        p += static_cast<char>((sh->closeCode >> 8) & 0xff);
        p += static_cast<char>(sh->closeCode & 0xff);
        p += sh->closeReason;
        out.push_back(frame(8, p));
        sentClose = true;
      }
    }
    // (the connection gone: the frames that came before it are still read below – the server's last
    // message and its close often come in the same read as the end, or with the handshake's answer:
    // macOS's TLS hands them over all at once with the end of the stream, 2.4.0's net-check saw 1006)
    bool gone = false;
    for (const std::string& f : out)
      if (!c.writeAll(f.data(), f.size())) gone = true;
    // what came
    if (gone) {
    } else if (c.pending() || c.wait(false, 10)) {
      const long k = c.readSome(buf, sizeof buf);
      if (k < 0) gone = true;
      else in.append(buf, static_cast<size_t>(k));
    } else if (sentClose && (sinceClose += 10) > 3000) {
      // (the server never answered our close: done anyway)
      code = sh->closeCode;
      reason = sh->closeReason;
      break;
    }
    // whole frames
    bool done = false;
    for (;;) {
      if (in.size() < 2) break;
      const uint8_t b0 = static_cast<uint8_t>(in[0]);
      const uint8_t b1 = static_cast<uint8_t>(in[1]);
      size_t at = 2;
      uint64_t n = b1 & 0x7f;
      if (n == 126) {
        if (in.size() < 4) break;
        n = (static_cast<uint64_t>(static_cast<uint8_t>(in[2])) << 8) | static_cast<uint8_t>(in[3]);
        at = 4;
      } else if (n == 127) {
        if (in.size() < 10) break;
        n = 0;
        for (int i = 0; i < 8; i++) n = (n << 8) | static_cast<uint8_t>(in[2 + i]);
        at = 10;
      }
      const bool masked = (b1 & 0x80) != 0;
      uint8_t mask[4] = {0, 0, 0, 0};
      if (masked) {
        if (in.size() < at + 4) break;
        std::memcpy(mask, in.data() + at, 4);
        at += 4;
      }
      if (n > (1u << 24)) {
        done = true;
        code = 1009;
        break;
      }
      if (in.size() < at + n) break;
      std::string payload = in.substr(at, static_cast<size_t>(n));
      if (masked)
        for (size_t i = 0; i < payload.size(); i++) payload[i] = static_cast<char>(payload[i] ^ mask[i % 4]);
      in.erase(0, at + static_cast<size_t>(n));
      const int op = b0 & 0x0f;
      const bool fin = (b0 & 0x80) != 0;
      if (op == 1 || op == 2 || op == 0) {
        if (op != 0) {
          fragOpcode = op;
          message.clear();
          binMessage.clear();
        }
        if (fragOpcode == 2) {
          binMessage.insert(binMessage.end(), payload.begin(), payload.end());
          if (binMessage.size() > (1u << 24)) {
            done = true;
            code = 1009;
            break;
          }
          if (fin) {
            std::vector<uint8_t> b = std::move(binMessage);
            binMessage.clear();
            fragOpcode = 0;
            tell(ws, [b = std::move(b)](WebSocketNative& s) {
              if (s.sh->state.load() == 1 && s.onbinary) s.onbinary(b);
            });
          }
        } else {
          message += payload;
          if (fin) {
            std::string m = std::move(message);
            message.clear();
            fragOpcode = 0;
            tell(ws, [m = std::move(m)](WebSocketNative& s) {
              if (s.sh->state.load() == 1 && s.onmessage) s.onmessage(m);
            });
          }
        }
      } else if (op == 9) {
        const std::string pong = frame(10, payload);
        if (!c.writeAll(pong.data(), pong.size())) done = true;
      } else if (op == 8) {
        code = payload.size() >= 2 ? (static_cast<uint8_t>(payload[0]) << 8) | static_cast<uint8_t>(payload[1]) : 1005;
        reason = payload.size() > 2 ? payload.substr(2) : "";
        if (!sentClose) {
          std::string p = payload.substr(0, std::min<size_t>(2, payload.size()));
          const std::string f = frame(8, p);
          c.writeAll(f.data(), f.size());
        }
        done = true;
        break;
      }
    }
    if (done || gone) break;
  }
  closed(ws, code, reason, code == 1006);
}

#endif

}  // namespace

namespace native {

void setSecureStreams(SecureOpener opener) {
#if FS_WS_SOCKETS
  std::lock_guard<std::mutex> lock(secureLock);
  secureOpener() = std::move(opener);
#else
  (void)opener;
#endif
}

}  // namespace native

#if !defined(_WIN32)
std::shared_ptr<WebSocket> openWebSocket(const std::string& url) {
  auto ws = std::make_shared<WebSocketNative>();
  ws->keep = ws;
#if FS_WS_SOCKETS
  std::thread(run, ws, url).detach();
#else
  closed(ws, 1006, "", true);
#endif
  return ws;
}

bool secureWebSocketsAvailable() {
#if FS_WS_SOCKETS
  {
    std::lock_guard<std::mutex> lock(secureLock);
    if (secureOpener()) return true;
  }
#if defined(__APPLE__)
  return true;
#else
  return ssl().ok;
#endif
#else
  return false;
#endif
}
#endif

}  // namespace fs::plat
