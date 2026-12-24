// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Clean-room non-blocking IPv4 UDP socket primitive (`pe_net`) for Progressive Engine.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace fs::net {

struct UdpEndpoint {
  std::uint32_t ipv4HostOrder = 0x7F000001u;
  std::uint16_t port = 0;

  [[nodiscard]] bool operator==(const UdpEndpoint& o) const noexcept {
    return ipv4HostOrder == o.ipv4HostOrder && port == o.port;
  }
  [[nodiscard]] bool operator!=(const UdpEndpoint& o) const noexcept { return !(*this == o); }
};

struct UdpEndpointHash {
  [[nodiscard]] std::size_t operator()(const UdpEndpoint& e) const noexcept {
    return (static_cast<std::size_t>(e.ipv4HostOrder) << 16) ^ static_cast<std::size_t>(e.port);
  }
};

[[nodiscard]] bool parseUdpEndpoint(std::string_view text, UdpEndpoint& out) noexcept;
[[nodiscard]] std::string formatUdpEndpoint(const UdpEndpoint& ep);

class UdpSocket {
 public:
  UdpSocket() = default;
  ~UdpSocket();

  UdpSocket(const UdpSocket&) = delete;
  UdpSocket& operator=(const UdpSocket&) = delete;
  UdpSocket(UdpSocket&& other) noexcept;
  UdpSocket& operator=(UdpSocket&& other) noexcept;

  bool openAndBind(std::uint16_t port, bool loopbackOnly = false, std::string* why = nullptr);
  void close() noexcept;

  [[nodiscard]] bool isOpen() const noexcept;
  [[nodiscard]] std::uint16_t localPort() const noexcept { return localPort_; }

  bool sendTo(const UdpEndpoint& dst, const std::uint8_t* data, std::size_t size) noexcept;
  int recvFrom(UdpEndpoint& outSrc, std::uint8_t* buf, std::size_t maxBytes) noexcept;

 private:
  int fd_ = -1;
  std::uint16_t localPort_ = 0;
};

}  // namespace fs::net
