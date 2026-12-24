// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file net_primitives_test.cpp
 * @brief Unit tests for fs::net::BitWriter/BitReader and UdpSocket/endpoint helpers.
 */

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "net/bitstream.h"
#include "net/udp.h"

namespace {

using namespace fs::net;

int failures = 0;

#define CHECK(cond, ...)                                       \
  do {                                                         \
    if (!(cond)) {                                             \
      std::printf("FAIL (%s:%d): ", __FILE__, __LINE__);       \
      std::printf(__VA_ARGS__);                                \
      std::printf("\n");                                       \
      ++failures;                                              \
    }                                                          \
  } while (0)

[[nodiscard]] inline bool approxEqual(double a, double b, double eps) noexcept {
  return std::abs(a - b) <= eps;
}

void testBitstreamArbitraryWidths() {
  BitWriter w;
  w.clear();

  // Pack arbitrary widths across byte boundaries.
  w.writeBool(true);
  w.writeBits(0x5u, 3);
  w.writeBits(0xABCu, 12);
  w.writeBits(0x123456789ABCDEFULL, 60);  // 60-bit value
  w.writeBits(0x1u, 1);
  w.writeBits(0xDEADBEEFu, 32);
  w.writeU8(0xA5u);
  w.writeU16(0xBEEFu);
  w.writeU32(0xCAFEBABEu);
  w.writeU64(0x0123456789ABCDEFULL);
  w.writeBool(false);

  const std::size_t expectedBits = 1u + 3u + 12u + 60u + 1u + 32u + 8u + 16u + 32u + 64u + 1u;
  CHECK(w.bitLength() == expectedBits, "bitLength matches (%zu vs %zu)", w.bitLength(), expectedBits);
  CHECK(w.byteLength() == (expectedBits + 7u) / 8u, "byteLength matches");

  BitReader r(w.bytes());
  CHECK(r.readBool() == true, "readBool true");
  CHECK(r.readBits(3) == 0x5u, "read 3 bits");
  CHECK(r.readBits(12) == 0xABCu, "read 12 bits");
  CHECK(r.readBits(60) == 0x123456789ABCDEFULL, "read 60 bits");
  CHECK(r.readBits(1) == 0x1u, "read 1 bit");
  CHECK(r.readBits(32) == 0xDEADBEEFu, "read 32 bits");
  CHECK(r.readU8() == 0xA5u, "readU8");
  CHECK(r.readU16() == 0xBEEFu, "readU16");
  CHECK(r.readU32() == 0xCAFEBABEu, "readU32");
  CHECK(r.readU64() == 0x0123456789ABCDEFULL, "readU64");
  CHECK(r.readBool() == false, "readBool false");
  CHECK(!r.overflow(), "no overflow on exact stream");
  const std::size_t padBits = w.byteLength() * 8u - expectedBits;
  CHECK(r.bitsRemaining() == padBits, "bitsRemaining equals trailing byte padding (%zu vs %zu)",
        r.bitsRemaining(), padBits);
  if (padBits > 0u) {
    CHECK(r.readBits(static_cast<int>(padBits)) == 0u && !r.overflow(),
          "trailing zero padding bits read cleanly");
  }
  CHECK(r.bitsRemaining() == 0u, "bitsRemaining zero after padding");

  // Ensure clear() resets the writer completely.
  w.clear();
  CHECK(w.bitLength() == 0u && w.byteLength() == 0u, "clear resets writer");
  w.writeBits(0x7u, 3);
  {
    BitReader r2(w.bytes());
    CHECK(r2.readBits(3) == 0x7u, "fresh write after clear reads back");
  }
}

void testQuantizedFloat() {
  struct Case {
    double value;
    double minVal;
    double maxVal;
    int bits;
    double maxErr;
  };
  const Case cases[] = {
      {0.0, -10.0, 10.0, 8, 10.0 / 255.0 + 1e-6},
      {3.14159, -5.0, 5.0, 16, 10.0 / 65535.0 + 1e-6},
      {123.456, 0.0, 500.0, 24, 500.0 / 16777215.0 + 1e-5},
      {-1.25, -2.0, 2.0, 32, 1e-6},
      {100.0, 0.0, 10.0, 10, 1e-6},   // upper clamp
      {-50.0, 0.0, 10.0, 10, 1e-6},   // lower clamp
  };

  BitWriter w;
  for (const Case& c : cases) {
    w.writeQuantizedFloat(c.value, c.minVal, c.maxVal, c.bits);
  }

  BitReader r(w.bytes());
  for (const Case& c : cases) {
    const double decoded = r.readQuantizedFloat(c.minVal, c.maxVal, c.bits);
    const double expected = std::fmax(c.minVal, std::fmin(c.maxVal, c.value));
    CHECK(approxEqual(decoded, expected, c.maxErr),
          "quantized float mismatch for %.4f (got %.6f expected %.6f err %.6f > %.6f)",
          c.value, decoded, expected, std::abs(decoded - expected), c.maxErr);
  }
  CHECK(!r.overflow(), "quantized float stream read without overflow");
}

void testOverflowSafety() {
  // Reading past the end sets overflow() and returns 0 without UB.
  const std::uint8_t tiny[1] = {0xABu};
  BitReader r(tiny, sizeof(tiny));
  CHECK(r.readBits(8) == 0xABu, "read full single byte");
  CHECK(!r.overflow(), "no overflow after exact byte");
  CHECK(r.bitsRemaining() == 0u, "bitsRemaining zero");
  CHECK(r.readBits(1) == 0u, "over-read returns 0");
  CHECK(r.overflow(), "overflow set after over-read");

  // Invalid bit counts.
  BitReader rBad(nullptr, 0u);
  CHECK(rBad.readBits(0) == 0u && !rBad.overflow(), "zero-bit read is safe");
  CHECK(rBad.readBits(65) == 0u && rBad.overflow(), "65-bit read flags overflow");

  // Write over-width values are masked cleanly to requested bit count.
  BitWriter w;
  w.writeBits(0xFFFFFFFFFFFFFFFFULL, 5);
  BitReader r5(w.bytes());
  CHECK(r5.readBits(5) == 0x1Fu, "writeBits masks to 5 bits");
  CHECK(!r5.overflow(), "exact 5-bit read does not overflow");
  CHECK(r5.bitsRemaining() == 3u, "three trailing zero padding bits remain in byte");
  CHECK(r5.readBits(3) == 0u && !r5.overflow(), "trailing zero padding bits read cleanly");
  CHECK(r5.readBits(1) == 0u && r5.overflow(), "read past final byte triggers overflow");

  // readQuantizedFloat on overflow returns minVal.
  BitReader rEmpty(nullptr, 0u);
  CHECK(rEmpty.readQuantizedFloat(-3.0, 7.0, 12) == -3.0 && rEmpty.overflow(),
        "overflowed readQuantizedFloat returns minVal");
}

void testEndpointParseAndFormat() {
  UdpEndpoint ep{};
  CHECK(parseUdpEndpoint("127.0.0.1:27015", ep), "parse IPv4 loopback");
  CHECK(ep.ipv4HostOrder == 0x7F000001u && ep.port == 27015u, "loopback endpoint fields");
  CHECK(formatUdpEndpoint(ep) == "127.0.0.1:27015", "format loopback");

  CHECK(parseUdpEndpoint("  localhost:8080 \n", ep), "parse localhost with whitespace");
  CHECK(ep.ipv4HostOrder == 0x7F000001u && ep.port == 8080u, "localhost resolves to 127.0.0.1");
  CHECK(formatUdpEndpoint(ep) == "127.0.0.1:8080", "format localhost as dotted quad");

  CHECK(parseUdpEndpoint("192.168.10.255:65535", ep), "parse max IPv4 port");
  CHECK(ep.ipv4HostOrder == 0xC0A80AFFu && ep.port == 65535u, "max IPv4 fields");
  CHECK(formatUdpEndpoint(ep) == "192.168.10.255:65535", "format max IPv4");

  CHECK(!parseUdpEndpoint("", ep), "reject empty");
  CHECK(!parseUdpEndpoint("127.0.0.1", ep), "reject missing port");
  CHECK(!parseUdpEndpoint("127.0.0.1:0", ep), "reject port 0");
  CHECK(!parseUdpEndpoint("127.0.0.1:65536", ep), "reject port > 65535");
  CHECK(!parseUdpEndpoint("256.0.0.1:80", ep), "reject octet > 255");
  CHECK(!parseUdpEndpoint("1.2.3:80", ep), "reject too few octets");
  CHECK(!parseUdpEndpoint("1.2.3.4.5:80", ep), "reject too many octets");
  CHECK(!parseUdpEndpoint("1.2.3.4:80:90", ep), "reject extra colon");
  CHECK(!parseUdpEndpoint("example.com:80", ep), "reject hostname");
}

void testLoopbackUdpAndNonBlocking() {
#ifdef __EMSCRIPTEN__
  UdpSocket s;
  std::string why;
  CHECK(!s.openAndBind(0u, true, &why), "WASM openAndBind returns false");
  CHECK(why == "UDP sockets are not available in WebAssembly", "WASM error message matches");
#else
  UdpSocket sockA;
  UdpSocket sockB;
  std::string whyA;
  std::string whyB;

  CHECK(sockA.openAndBind(0u, true, &whyA), "bind sockA loopback ephemeral port: %s", whyA.c_str());
  CHECK(sockB.openAndBind(0u, true, &whyB), "bind sockB loopback ephemeral port: %s", whyB.c_str());
  CHECK(sockA.isOpen() && sockB.isOpen(), "both sockets open");
  CHECK(sockA.localPort() != 0u && sockB.localPort() != 0u, "ephemeral ports discovered");
  CHECK(sockA.localPort() != sockB.localPort(), "distinct ephemeral ports");

  // Verify EWOULDBLOCK non-blocking empty read returns 0 (not -1).
  UdpEndpoint src{};
  std::uint8_t buf[256] = {};
  const int emptyRead = sockB.recvFrom(src, buf, sizeof(buf));
  CHECK(emptyRead == 0, "non-blocking empty recvFrom returns 0 (EWOULDBLOCK), got %d", emptyRead);

  // Send a packet from A to B over 127.0.0.1.
  UdpEndpoint dstB{};
  dstB.ipv4HostOrder = 0x7F000001u;
  dstB.port = sockB.localPort();

  const std::uint8_t payload[] = {0x10u, 0x20u, 0x30u, 0x40u, 0x55u, 0xAAu};
  CHECK(sockA.sendTo(dstB, payload, sizeof(payload)), "sockA sendTo sockB");

  int received = 0;
  for (int attempt = 0; attempt < 1000 && received <= 0; ++attempt) {
    received = sockB.recvFrom(src, buf, sizeof(buf));
  }
  CHECK(received == static_cast<int>(sizeof(payload)), "sockB received full payload (%d bytes)", received);
  CHECK(src.ipv4HostOrder == 0x7F000001u && src.port == sockA.localPort(),
        "recvFrom source endpoint matches sockA (%s vs port %u)",
        formatUdpEndpoint(src).c_str(), static_cast<unsigned>(sockA.localPort()));
  if (received == static_cast<int>(sizeof(payload))) {
    for (std::size_t i = 0; i < sizeof(payload); ++i) {
      CHECK(buf[i] == payload[i], "payload byte %zu mismatch (got 0x%02x)", i, buf[i]);
    }
  }

  // Move semantics transfer ownership cleanly.
  UdpSocket moved(std::move(sockA));
  CHECK(!sockA.isOpen(), "moved-from socket is closed");
  CHECK(moved.isOpen() && moved.localPort() != 0u, "moved-to socket stays open");
  moved.close();
  CHECK(!moved.isOpen() && moved.localPort() == 0u, "close resets state");
#endif
}

}  // namespace

int main() {
  testBitstreamArbitraryWidths();
  testQuantizedFloat();
  testOverflowSafety();
  testEndpointParseAndFormat();
  testLoopbackUdpAndNonBlocking();

  if (failures > 0) {
    std::printf("net_primitives_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("net_primitives_test: OK\n");
  return 0;
}
