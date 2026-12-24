// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file bitstream.cpp
 * @brief Compact deterministic LSB-first bitstream (`pe_net`) for Progressive Engine.
 * Works identically on native platforms and Emscripten WebAssembly.
 */

#include "net/bitstream.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace fs::net {

void BitWriter::clear() noexcept {
  buffer_.clear();
  bitPos_ = 0u;
}

void BitWriter::writeBits(std::uint64_t value, int bitCount) {
  if (bitCount <= 0) {
    return;
  }
  if (bitCount > 64) {
    bitCount = 64;
  }
  if (bitCount < 64) {
    value &= ((std::uint64_t{1} << bitCount) - 1u);
  }

  // Reserve capacity up front if growing.
  const std::size_t neededBytes =
      (bitPos_ + static_cast<std::size_t>(bitCount) + 7u) / 8u;
  if (buffer_.size() < neededBytes) {
    buffer_.resize(neededBytes, 0u);
  }

  int remaining = bitCount;
  while (remaining > 0) {
    const std::size_t byteIndex = bitPos_ >> 3u;
    const std::size_t bitOffset = bitPos_ & 7u;
    const int avail = 8 - static_cast<int>(bitOffset);
    const int take = std::min(remaining, avail);
    const std::uint64_t mask =
        (take == 8) ? 0xFFu : ((std::uint64_t{1} << take) - 1u);
    buffer_[byteIndex] |= static_cast<std::uint8_t>(
        (value & mask) << static_cast<std::size_t>(bitOffset));
    value >>= take;
    bitPos_ += static_cast<std::size_t>(take);
    remaining -= take;
  }
}

void BitWriter::writeQuantizedFloat(double value,
                                    double minVal,
                                    double maxVal,
                                    int bitCount) {
  if (bitCount <= 0) {
    return;
  }
  if (bitCount > 32) {
    bitCount = 32;
  }
  const std::uint64_t maxQuant =
      (bitCount >= 32) ? 0xFFFFFFFFULL : ((std::uint64_t{1} << bitCount) - 1u);
  if (!(minVal < maxVal) || !std::isfinite(minVal) || !std::isfinite(maxVal)) {
    writeBits(0u, bitCount);
    return;
  }

  double clamped = value;
  if (!std::isfinite(clamped)) {
    clamped = minVal;
  } else {
    clamped = std::clamp(clamped, minVal, maxVal);
  }

  const double norm = (clamped - minVal) / (maxVal - minVal);
  double scaled = norm * static_cast<double>(maxQuant);
  if (scaled < 0.0) {
    scaled = 0.0;
  } else if (scaled > static_cast<double>(maxQuant)) {
    scaled = static_cast<double>(maxQuant);
  }
  const std::uint64_t q = static_cast<std::uint64_t>(std::llround(scaled));
  writeBits(std::min(q, maxQuant), bitCount);
}

BitReader::BitReader(const std::uint8_t* data, std::size_t byteLen) noexcept
    : data_(data),
      totalBits_(data != nullptr ? byteLen * 8u : 0u),
      bitPos_(0u),
      overflow_(false) {}

std::uint64_t BitReader::readBits(int bitCount) noexcept {
  if (bitCount <= 0) {
    return 0u;
  }
  if (bitCount > 64) {
    overflow_ = true;
    return 0u;
  }
  const std::size_t count = static_cast<std::size_t>(bitCount);
  if (data_ == nullptr || bitPos_ > totalBits_ || count > totalBits_ - bitPos_) {
    overflow_ = true;
    return 0u;
  }

  std::uint64_t result = 0u;
  int shift = 0;
  int remaining = bitCount;
  while (remaining > 0) {
    const std::size_t byteIndex = bitPos_ >> 3u;
    const std::size_t bitOffset = bitPos_ & 7u;
    const int avail = 8 - static_cast<int>(bitOffset);
    const int take = std::min(remaining, avail);
    const unsigned mask = (take == 8) ? 0xFFu : ((1u << take) - 1u);
    const std::uint64_t chunk =
        (static_cast<std::uint64_t>(data_[byteIndex]) >> bitOffset) & mask;
    result |= chunk << shift;
    bitPos_ += static_cast<std::size_t>(take);
    shift += take;
    remaining -= take;
  }
  return result;
}

double BitReader::readQuantizedFloat(double minVal,
                                     double maxVal,
                                     int bitCount) noexcept {
  if (bitCount <= 0) {
    return minVal;
  }
  if (bitCount > 32) {
    bitCount = 32;
  }
  const std::uint64_t maxQuant =
      (bitCount >= 32) ? 0xFFFFFFFFULL : ((std::uint64_t{1} << bitCount) - 1u);
  const std::uint64_t q = readBits(bitCount) & maxQuant;
  if (overflow_ || maxQuant == 0u || !(minVal < maxVal) ||
      !std::isfinite(minVal) || !std::isfinite(maxVal)) {
    return minVal;
  }
  const double t = static_cast<double>(q) / static_cast<double>(maxQuant);
  return minVal + t * (maxVal - minVal);
}

}  // namespace fs::net
