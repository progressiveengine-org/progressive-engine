// LINK: platform core
// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 2.4: the native WebSocket (platform/native/websocket_native.cpp) over a stream that hands over
 * what the server sent in the pieces a TLS of some system might: the handshake's answer, the
 * server's one message and its close – and then the end of the stream.  macOS's TLS
 * (Network.framework, tls_apple.cpp) gathers all of it and gives it in one read with the end
 * right behind: the socket must still hand on the message and the close's code (2.4.0's
 * net-check on macOS saw "messages: 0, closed: 1006" because the end was taken before the frames
 * already read were).  The stream is set with setSecureStreams for a wss:// address; no network.
 */
#include <algorithm>
#include <arpa/inet.h>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <deque>
#include <mutex>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "platform/native/native.h"
#include "platform/native/netstream.h"
#include "platform/websocket.h"

namespace fs::plat {
std::string webSocketAccept(const std::string& key);
}

using namespace fs;

namespace {

#if !defined(_WIN32)

/** a frame from the server (unmasked) */
std::string serverFrame(int opcode, const std::string& payload, bool fin = true) {
  std::string f;
  f += static_cast<char>((fin ? 0x80 : 0x00) | opcode);
  if (payload.size() < 126) f += static_cast<char>(payload.size());
  else {
    f += static_cast<char>(126);
    f += static_cast<char>((payload.size() >> 8) & 0xff);
    f += static_cast<char>(payload.size() & 0xff);
  }
  return f + payload;
}

std::string closeFrame(int code, const std::string& reason) {
  std::string p;
  p += static_cast<char>((code >> 8) & 0xff);
  p += static_cast<char>(code & 0xff);
  return serverFrame(8, p + reason);
}

/**
 * How the server's bytes come.  The end of the stream is there as soon as the last piece is (readSome
 * hands the pieces, the next call says gone – as tls_apple does when the server has closed).
 */
struct Script {
  std::string tail;              // what follows the handshake's answer
  std::vector<int> cuts;         // where answer + tail is cut into reads (-1: at the answer's end)
  bool answerWithTail = false;   // the answer and all of the tail in one piece
};

class FakeStream : public plat::native::NetStream {
 public:
  explicit FakeStream(Script s) : script(std::move(s)) {}
  Script script;
  std::mutex m;
  std::string request;
  std::deque<std::string> pieces;
  bool answered = false;
  bool end = false;

  bool wait(bool write, int ms) override {
    if (write) return true;
    {
      std::lock_guard<std::mutex> lock(m);
      if (!pieces.empty() || end) return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(std::min(ms, 5)));
    return false;
  }
  bool writeAll(const char* data, size_t n) override {
    std::lock_guard<std::mutex> lock(m);
    if (end && pieces.empty()) return false;
    if (answered) return true;   // (the client's close answer – not looked at)
    request.append(data, n);
    const size_t headEnd = request.find("\r\n\r\n");
    if (headEnd == std::string::npos) return true;
    const size_t at = request.find("Sec-WebSocket-Key: ");
    assert(at != std::string::npos);
    const std::string key = request.substr(at + 19, request.find("\r\n", at) - at - 19);
    const std::string answer = "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: " +
                               plat::webSocketAccept(key) + "\r\n\r\n";
    answered = true;
    if (script.answerWithTail) {
      pieces.push_back(answer + script.tail);
    } else {
      const std::string all = answer + script.tail;
      size_t from = 0;
      for (int c : script.cuts) {
        const size_t to = c < 0 ? answer.size() : static_cast<size_t>(c);
        if (to > from && to <= all.size()) {
          pieces.push_back(all.substr(from, to - from));
          from = to;
        }
      }
      if (from < all.size()) pieces.push_back(all.substr(from));
    }
    end = true;   // (the server is done: the end of the stream is there as soon as the bytes are)
    return true;
  }
  long readSome(char* into, size_t n) override {
    std::lock_guard<std::mutex> lock(m);
    if (pieces.empty()) return end ? -1 : 0;
    std::string& p = pieces.front();
    const size_t k = std::min(n, p.size());
    p.copy(into, k);
    p.erase(0, k);
    if (p.empty()) pieces.pop_front();
    return static_cast<long>(k);
  }
  bool pending() const override { return false; }
};

struct Seen {
  bool opened = false;
  std::vector<std::string> messages;
  std::vector<std::vector<std::uint8_t>> binaries;
  int closeCode = 0;
  std::string closeReason;
  bool error = false;
};

Seen runScript(const Script& script) {
  plat::native::setSecureStreams([script](const std::string&, const std::string&, int) -> std::unique_ptr<plat::native::NetStream> {
    return std::make_unique<FakeStream>(script);
  });
  Seen seen;
  auto ws = plat::openWebSocket("wss://example.test/api/v1/ws?session=BQINGI&name=net-check");
  ws->onopen = [&] { seen.opened = true; };
  ws->onmessage = [&](const std::string& m) { seen.messages.push_back(m); };
  ws->onbinary = [&](const std::vector<std::uint8_t>& b) { seen.binaries.push_back(b); };
  ws->onerror = [&] { seen.error = true; };
  ws->onclose = [&](int code, const std::string& reason) {
    seen.closeCode = code;
    seen.closeReason = reason;
  };
  const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (seen.closeCode == 0 && std::chrono::steady_clock::now() < until)
    if (plat::native::pump() == 0) std::this_thread::sleep_for(std::chrono::milliseconds(2));
  plat::native::setSecureStreams(nullptr);
  return seen;
}

void expectBye(const Seen& s, const char* what) {
  std::printf("  %s: opened %d, messages %zu, closed %d%s\n", what, s.opened, s.messages.size(), s.closeCode, s.error ? ", error" : "");
  assert(s.opened);
  assert(s.messages.size() == 1);
  assert(s.messages[0] == R"({"t":"bye","reason":"not_found"})");
  assert(s.closeCode == 4404);
  assert(s.closeReason == "not_found");
  assert(!s.error);
}

#endif

}  // namespace

int main() {
#if defined(_WIN32)
  std::puts("websocket_test: Windows speaks through WinHTTP (net_windows.cpp) – nothing to check here");
  return 0;
#else
  const std::string bye = serverFrame(1, R"({"t":"bye","reason":"not_found"})") + closeFrame(4404, "not_found");

  // macOS: the answer, the message, the close and the end of the stream – all in one read
  {
    Script s;
    s.tail = bye;
    s.answerWithTail = true;
    expectBye(runScript(s), "all in one read, then the end");
  }
  // the answer alone, then the frames with the end right behind
  {
    Script s;
    s.tail = bye;
    s.cuts = {-1};
    expectBye(runScript(s), "the answer, then the frames and the end");
  }
  // byte by byte
  {
    Script s;
    s.tail = bye;
    for (int i = 1; i < 400; i++) s.cuts.push_back(i);
    expectBye(runScript(s), "byte by byte");
  }
  // a cut inside the answer, the rest (answer's end + frames) in one
  {
    Script s;
    s.tail = bye;
    s.cuts = {20};
    expectBye(runScript(s), "cut in the answer");
  }
  // the message, then the end without a close: the message still reaches the game, then 1006
  {
    Script s;
    s.tail = serverFrame(1, "hello");
    s.answerWithTail = true;
    const Seen seen = runScript(s);
    std::printf("  no close frame: messages %zu, closed %d\n", seen.messages.size(), seen.closeCode);
    assert(seen.opened && seen.messages.size() == 1 && seen.messages[0] == "hello");
    assert(seen.closeCode == 1006 && seen.error);
  }
  // binary echo + fragmented binary over a real local loopback RFC 6455 server
  {
    const int lfd = ::socket(AF_INET, SOCK_STREAM, 0);
    assert(lfd >= 0);
    int one = 1;
    ::setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    assert(::bind(lfd, reinterpret_cast<sockaddr*>(&addr), sizeof addr) == 0);
    assert(::listen(lfd, 1) == 0);
    socklen_t alen = sizeof addr;
    assert(::getsockname(lfd, reinterpret_cast<sockaddr*>(&addr), &alen) == 0);
    const int port = ntohs(addr.sin_port);

    auto readExact = [](int fd, void* dst, size_t n) -> bool {
      uint8_t* p = static_cast<uint8_t*>(dst);
      while (n > 0) {
        const ssize_t k = ::recv(fd, p, n, 0);
        if (k <= 0) return false;
        p += k;
        n -= static_cast<size_t>(k);
      }
      return true;
    };
    auto sendAll = [](int fd, const void* src, size_t n) -> bool {
      const uint8_t* p = static_cast<const uint8_t*>(src);
      while (n > 0) {
        const ssize_t k = ::send(fd, p, n, 0);
        if (k <= 0) return false;
        p += k;
        n -= static_cast<size_t>(k);
      }
      return true;
    };

    const std::vector<std::uint8_t> payload = {0x00, 0x01, 0x7f, 0x80, 0xfe, 0xff, 0xc3, 0x28, 0xde, 0xad, 0xbe, 0xef, 0xff, 0x00};
    const std::vector<std::uint8_t> fragPart1 = {0xff, 0x00, 0x80, 0xfe, 0x7f};
    const std::vector<std::uint8_t> fragPart2 = {0x00, 0xc3, 0x28, 0xff, 0xfe, 0x80, 0x01};
    std::vector<std::uint8_t> fragExpected = fragPart1;
    fragExpected.insert(fragExpected.end(), fragPart2.begin(), fragPart2.end());

    std::atomic<bool> serverDone{false};
    std::atomic<bool> serverOk{false};
    std::thread server([&] {
      const int cfd = ::accept(lfd, nullptr, nullptr);
      if (cfd < 0) return;
      std::string req;
      char ch = 0;
      while (req.find("\r\n\r\n") == std::string::npos) {
        const ssize_t k = ::recv(cfd, &ch, 1, 0);
        if (k <= 0) {
          ::close(cfd);
          return;
        }
        req += ch;
        if (req.size() > 16384) {
          ::close(cfd);
          return;
        }
      }
      const size_t at = req.find("Sec-WebSocket-Key: ");
      if (at == std::string::npos) {
        ::close(cfd);
        return;
      }
      const std::string key = req.substr(at + 19, req.find("\r\n", at) - at - 19);
      const std::string resp = "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: " +
                              plat::webSocketAccept(key) + "\r\n\r\n";
      if (!sendAll(cfd, resp.data(), resp.size())) {
        ::close(cfd);
        return;
      }
      bool ok = true;
      std::vector<std::uint8_t> got;
      for (;;) {
        uint8_t hdr[2]{};
        if (!readExact(cfd, hdr, 2)) { ok = false; break; }
        const int op = hdr[0] & 0x0f;
        const bool masked = (hdr[1] & 0x80) != 0;
        uint64_t len = hdr[1] & 0x7f;
        if (len == 126) {
          uint8_t ext[2]{};
          if (!readExact(cfd, ext, 2)) { ok = false; break; }
          len = (static_cast<uint64_t>(ext[0]) << 8) | ext[1];
        } else if (len == 127) {
          uint8_t ext[8]{};
          if (!readExact(cfd, ext, 8)) { ok = false; break; }
          len = 0;
          for (int i = 0; i < 8; i++) len = (len << 8) | ext[i];
        }
        uint8_t mask[4]{};
        if (masked && !readExact(cfd, mask, 4)) { ok = false; break; }
        std::string pl(static_cast<size_t>(len), '\0');
        if (len > 0 && !readExact(cfd, pl.data(), static_cast<size_t>(len))) { ok = false; break; }
        if (masked)
          for (size_t i = 0; i < pl.size(); i++) pl[i] = static_cast<char>(pl[i] ^ mask[i % 4]);
        if (op == 2) {
          ok = masked;
          got.assign(pl.begin(), pl.end());
          // echo as a single unfragmented binary frame
          const std::string echo = serverFrame(2, pl);
          if (!sendAll(cfd, echo.data(), echo.size())) { ok = false; break; }
          break;
        }
        if (op == 8) break;
      }
      if (ok) {
        const std::string f1 = serverFrame(2, std::string(fragPart1.begin(), fragPart1.end()), false);
        const std::string f2 = serverFrame(0, std::string(fragPart2.begin(), fragPart2.end()), true);
        if (!sendAll(cfd, f1.data(), f1.size()) || !sendAll(cfd, f2.data(), f2.size())) ok = false;
      }
      if (ok) {
        const std::string cf = serverFrame(8, "");
        if (!sendAll(cfd, cf.data(), cf.size())) ok = false;
      }
      serverOk = ok;
      serverDone = true;
      ::close(cfd);
    });

    Seen seen;
    auto ws = plat::openWebSocket("ws://127.0.0.1:" + std::to_string(port) + "/bin");
    ws->onopen = [&] {
      seen.opened = true;
      ws->sendBinary(payload.data(), payload.size());
    };
    ws->onmessage = [&](const std::string& m) { seen.messages.push_back(m); };
    ws->onbinary = [&](const std::vector<std::uint8_t>& b) { seen.binaries.push_back(b); };
    ws->onerror = [&] { seen.error = true; };
    ws->onclose = [&](int code, const std::string& reason) {
      seen.closeCode = code;
      seen.closeReason = reason;
    };
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (seen.closeCode == 0 && std::chrono::steady_clock::now() < until) {
      if (plat::native::pump() == 0) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (seen.closeCode == 0) ws->close(1000, "done");
    const auto joinUntil = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!serverDone.load() && std::chrono::steady_clock::now() < joinUntil) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    ::close(lfd);
    if (server.joinable()) server.join();

    std::printf("  binary round-trip: opened %d, messages %zu, binaries %zu, closed %d, serverOk %d\n", seen.opened, seen.messages.size(),
                seen.binaries.size(), seen.closeCode, serverOk.load() ? 1 : 0);
    assert(seen.opened);
    assert(serverOk.load());
    assert(seen.messages.empty());
    assert(seen.binaries.size() == 2);
    assert(seen.binaries[0] == payload);
    assert(seen.binaries[1] == fragExpected);
    assert(!seen.error);
  }
  std::puts("websocket_test: ok");
  return 0;
#endif
}
