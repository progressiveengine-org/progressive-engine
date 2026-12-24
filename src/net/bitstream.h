// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Compact deterministic bitstream (`pe_net`) for Progressive Engine.
 * Works identically on native platforms and WebAssembly.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace fs::net {

class BitWriter {
 public:
  void clear() noexcept;
  void writeBits(std::uint64_t value, int bitCount);
  void writeBool(bool v) { writeBits(v ? 1u : 0u, 1); }
  void writeU8(std::uint8_t v) { writeBits(v, 8); }
  void writeU16(std::uint16_t v) { writeBits(v, 16); }
  void writeU32(std::uint32_t v) { writeBits(v, 32); }
  void writeU64(std::uint64_t v) { writeBits(v, 64); }
  void writeQuantizedFloat(double value, double minVal, double maxVal, int bitCount);

  [[nodiscard]] const std::vector<std::uint8_t>& bytes() const noexcept { return buffer_; }
  [[nodiscard]] std::size_t bitLength() const noexcept { return bitPos_; }
  [[nodiscard]] std::size_t byteLength() const noexcept { return (bitPos_ + 7u) / 8u; }

 private:
  std::vector<std::uint8_t> buffer_;
  std::size_t bitPos_ = 0;
};

class BitReader {
 public:
  BitReader(const std::uint8_t* data, std::size_t byteLen) noexcept;
  explicit BitReader(const std::vector<std::uint8_t>& bytes) noexcept
      : BitReader(bytes.data(), bytes.size()) {}

  [[nodiscard]] bool overflow() const noexcept { return overflow_; }
  [[nodiscard]] std::size_t bitsRemaining() const noexcept {
    return bitPos_ <= totalBits_ ? (totalBits_ - bitPos_) : 0u;
  }

  [[nodiscard]] std::uint64_t readBits(int bitCount) noexcept;
  [[nodiscard]] bool readBool() noexcept { return readBits(1) != 0u; }
  [[nodiscard]] std::uint8_t readU8() noexcept { return static_cast<std::uint8_t>(readBits(8)); }
  [[nodiscard]] std::uint16_t readU16() noexcept { return static_cast<std::uint16_t>(readBits(16)); }
  [[nodiscard]] std::uint32_t readU32() noexcept { return static_cast<std::uint32_t>(readBits(32)); }
  [[nodiscard]] std::uint64_t readU64() noexcept { return readBits(64); }
  [[nodiscard]] double readQuantizedFloat(double minVal, double maxVal, int bitCount) noexcept;

 private:
  const std::uint8_t* data_ = nullptr;
  std::size_t totalBits_ = 0;
  std::size_t bitPos_ = 0;
  bool overflow_ = false;
};

}  // namespace fs::net
