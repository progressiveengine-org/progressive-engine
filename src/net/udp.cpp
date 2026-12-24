// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file udp.cpp
 * @brief Clean-room non-blocking IPv4 UDP socket primitive (`pe_net`) for Progressive Engine.
 */

#include "net/udp.h"

#include <cerrno>
#include <cstdint>
#include <limits>
#include <mutex>
#include <string>
#include <string_view>

#ifdef __EMSCRIPTEN__
// WebAssembly builds expose endpoint parsing/formatting cleanly while stubbing socket I/O.
#elif defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace fs::net {

namespace {

bool equalsIgnoreCaseAscii(std::string_view a, std::string_view b) noexcept {
  if (a.size() != b.size()) {
    return false;
  }
  for (std::size_t i = 0; i < a.size(); ++i) {
    char ca = a[i];
    char cb = b[i];
    if (ca >= 'A' && ca <= 'Z') {
      ca = static_cast<char>(ca - 'A' + 'a');
    }
    if (cb >= 'A' && cb <= 'Z') {
      cb = static_cast<char>(cb - 'A' + 'a');
    }
    if (ca != cb) {
      return false;
    }
  }
  return true;
}

#ifndef __EMSCRIPTEN__
#ifdef _WIN32
using SocketHandle = SOCKET;
using SockLen = int;
constexpr SocketHandle kInvalidSocket = INVALID_SOCKET;

bool ensureWinsock() noexcept {
  static std::once_flag once;
  static bool ok = false;
  std::call_once(once, []() {
    WSADATA wsa{};
    ok = (WSAStartup(MAKEWORD(2, 2), &wsa) == 0);
  });
  return ok;
}

int lastSocketError() noexcept { return WSAGetLastError(); }

void closeNativeSocket(SocketHandle sock) noexcept {
  ::closesocket(sock);
}
#else
using SocketHandle = int;
using SockLen = socklen_t;
constexpr SocketHandle kInvalidSocket = -1;

bool ensureWinsock() noexcept { return true; }
int lastSocketError() noexcept { return errno; }

void closeNativeSocket(SocketHandle sock) noexcept {
  ::close(sock);
}
#endif

void setSocketError(std::string* why, const char* prefix) {
  if (why == nullptr) {
    return;
  }
  *why = prefix;
  const int err = lastSocketError();
  if (err != 0) {
    *why += " (errno ";
    *why += std::to_string(err);
    *why += ")";
  }
}
#endif  // !__EMSCRIPTEN__

}  // namespace

bool parseUdpEndpoint(std::string_view text, UdpEndpoint& out) noexcept {
  while (!text.empty() &&
         (text.front() == ' ' || text.front() == '\t' ||
          text.front() == '\r' || text.front() == '\n')) {
    text.remove_prefix(1u);
  }
  while (!text.empty() &&
         (text.back() == ' ' || text.back() == '\t' ||
          text.back() == '\r' || text.back() == '\n')) {
    text.remove_suffix(1u);
  }
  if (text.empty()) {
    return false;
  }

  const std::size_t colon = text.find(':');
  if (colon == std::string_view::npos || colon == 0u ||
      text.find(':', colon + 1u) != std::string_view::npos) {
    return false;
  }

  const std::string_view host = text.substr(0u, colon);
  const std::string_view portStr = text.substr(colon + 1u);
  if (host.empty() || portStr.empty() || portStr.size() > 5u) {
    return false;
  }

  std::uint32_t port = 0u;
  for (char ch : portStr) {
    if (ch < '0' || ch > '9') {
      return false;
    }
    port = port * 10u + static_cast<std::uint32_t>(ch - '0');
  }
  if (port < 1u || port > 65535u) {
    return false;
  }

  std::uint32_t ipHostOrder = 0u;
  if (equalsIgnoreCaseAscii(host, "localhost")) {
    ipHostOrder = 0x7F000001u;
  } else {
    std::uint32_t octets[4] = {0u, 0u, 0u, 0u};
    std::size_t pos = 0u;
    for (int i = 0; i < 4; ++i) {
      if (pos >= host.size()) {
        return false;
      }
      const std::size_t start = pos;
      std::uint32_t value = 0u;
      while (pos < host.size() && host[pos] != '.') {
        const char ch = host[pos];
        if (ch < '0' || ch > '9') {
          return false;
        }
        value = value * 10u + static_cast<std::uint32_t>(ch - '0');
        if (value > 255u) {
          return false;
        }
        ++pos;
      }
      if (pos == start) {
        return false;
      }
      octets[i] = value;
      if (i < 3) {
        if (pos >= host.size() || host[pos] != '.') {
          return false;
        }
        ++pos;
        if (pos >= host.size()) {
          return false;
        }
      } else if (pos != host.size()) {
        return false;
      }
    }
    ipHostOrder = (octets[0] << 24) | (octets[1] << 16) |
                  (octets[2] << 8) | octets[3];
  }

  out.ipv4HostOrder = ipHostOrder;
  out.port = static_cast<std::uint16_t>(port);
  return true;
}

std::string formatUdpEndpoint(const UdpEndpoint& ep) {
  std::string result;
  result.reserve(21u);
  result += std::to_string((ep.ipv4HostOrder >> 24) & 0xFFu);
  result.push_back('.');
  result += std::to_string((ep.ipv4HostOrder >> 16) & 0xFFu);
  result.push_back('.');
  result += std::to_string((ep.ipv4HostOrder >> 8) & 0xFFu);
  result.push_back('.');
  result += std::to_string(ep.ipv4HostOrder & 0xFFu);
  result.push_back(':');
  result += std::to_string(static_cast<unsigned int>(ep.port));
  return result;
}

UdpSocket::~UdpSocket() {
  close();
}

UdpSocket::UdpSocket(UdpSocket&& other) noexcept
    : fd_(other.fd_), localPort_(other.localPort_) {
  other.fd_ = -1;
  other.localPort_ = 0u;
}

UdpSocket& UdpSocket::operator=(UdpSocket&& other) noexcept {
  if (this != &other) {
    close();
    fd_ = other.fd_;
    localPort_ = other.localPort_;
    other.fd_ = -1;
    other.localPort_ = 0u;
  }
  return *this;
}

bool UdpSocket::openAndBind(std::uint16_t port, bool loopbackOnly, std::string* why) {
  close();
#ifdef __EMSCRIPTEN__
  if (why != nullptr) {
    *why = "UDP sockets are not available in WebAssembly";
  }
  return false;
#else
  if (!ensureWinsock()) {
    setSocketError(why, "WSAStartup failed");
    return false;
  }

  const SocketHandle sock = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (sock == kInvalidSocket) {
    setSocketError(why, "socket failed");
    return false;
  }

#ifdef _WIN32
  u_long nonblocking = 1;
  if (::ioctlsocket(sock, FIONBIO, &nonblocking) != 0) {
    setSocketError(why, "ioctlsocket FIONBIO failed");
    closeNativeSocket(sock);
    return false;
  }
#else
  const int flags = ::fcntl(sock, F_GETFL, 0);
  if (flags < 0 || ::fcntl(sock, F_SETFL, flags | O_NONBLOCK) < 0) {
    setSocketError(why, "fcntl O_NONBLOCK failed");
    closeNativeSocket(sock);
    return false;
  }
  const int fdFlags = ::fcntl(sock, F_GETFD, 0);
  if (fdFlags >= 0) {
    (void)::fcntl(sock, F_SETFD, fdFlags | FD_CLOEXEC);
  }
#endif

  const int reuse = 1;
  if (::setsockopt(sock, SOL_SOCKET, SO_REUSEADDR,
                   reinterpret_cast<const char*>(&reuse),
                   static_cast<SockLen>(sizeof(reuse))) != 0) {
    setSocketError(why, "setsockopt SO_REUSEADDR failed");
    closeNativeSocket(sock);
    return false;
  }

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(loopbackOnly ? INADDR_LOOPBACK : INADDR_ANY);

  if (::bind(sock, reinterpret_cast<const sockaddr*>(&addr),
             static_cast<SockLen>(sizeof(addr))) != 0) {
    setSocketError(why, "bind failed");
    closeNativeSocket(sock);
    return false;
  }

  sockaddr_in bound{};
  SockLen boundLen = static_cast<SockLen>(sizeof(bound));
  if (::getsockname(sock, reinterpret_cast<sockaddr*>(&bound), &boundLen) != 0) {
    setSocketError(why, "getsockname failed");
    closeNativeSocket(sock);
    return false;
  }

  fd_ = static_cast<int>(sock);
  localPort_ = ntohs(bound.sin_port);
  return true;
#endif
}

void UdpSocket::close() noexcept {
#ifndef __EMSCRIPTEN__
  if (fd_ < 0) {
    return;
  }
  closeNativeSocket(static_cast<SocketHandle>(fd_));
#endif
  fd_ = -1;
  localPort_ = 0u;
}

bool UdpSocket::isOpen() const noexcept {
  return fd_ >= 0;
}

bool UdpSocket::sendTo(const UdpEndpoint& dst,
                       const std::uint8_t* data,
                       std::size_t size) noexcept {
#ifdef __EMSCRIPTEN__
  (void)dst;
  (void)data;
  (void)size;
  return false;
#else
  if (fd_ < 0 || (data == nullptr && size > 0u)) {
    return false;
  }
  if (size > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    return false;
  }

  sockaddr_in sa{};
  sa.sin_family = AF_INET;
  sa.sin_port = htons(dst.port);
  sa.sin_addr.s_addr = htonl(dst.ipv4HostOrder);

#ifdef _WIN32
  const int sent = ::sendto(static_cast<SocketHandle>(fd_),
                            reinterpret_cast<const char*>(data),
                            static_cast<int>(size),
                            0,
                            reinterpret_cast<const sockaddr*>(&sa),
                            static_cast<SockLen>(sizeof(sa)));
  return sent >= 0 && static_cast<std::size_t>(sent) == size;
#else
  const ssize_t sent = ::sendto(fd_,
                                data,
                                size,
                                0,
                                reinterpret_cast<const sockaddr*>(&sa),
                                static_cast<SockLen>(sizeof(sa)));
  return sent >= 0 && static_cast<std::size_t>(sent) == size;
#endif
#endif
}

int UdpSocket::recvFrom(UdpEndpoint& outSrc,
                        std::uint8_t* buf,
                        std::size_t maxBytes) noexcept {
#ifdef __EMSCRIPTEN__
  (void)outSrc;
  (void)buf;
  (void)maxBytes;
  return -1;
#else
  if (fd_ < 0 || buf == nullptr) {
    return -1;
  }
  if (maxBytes > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    return -1;
  }

  sockaddr_in from{};
  SockLen fromLen = static_cast<SockLen>(sizeof(from));

#ifdef _WIN32
  const int n = ::recvfrom(static_cast<SocketHandle>(fd_),
                           reinterpret_cast<char*>(buf),
                           static_cast<int>(maxBytes),
                           0,
                           reinterpret_cast<sockaddr*>(&from),
                           &fromLen);
  if (n < 0) {
    const int err = ::WSAGetLastError();
    if (err == WSAEWOULDBLOCK || err == WSAEINTR) {
      return 0;
    }
    return -1;
  }
#else
  const ssize_t n = ::recvfrom(fd_,
                               buf,
                               maxBytes,
                               0,
                               reinterpret_cast<sockaddr*>(&from),
                               &fromLen);
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      return 0;
    }
    return -1;
  }
#endif

  outSrc.ipv4HostOrder = ntohl(from.sin_addr.s_addr);
  outSrc.port = ntohs(from.sin_port);
  return static_cast<int>(n);
#endif
}

}  // namespace fs::net
