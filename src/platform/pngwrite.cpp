// SPDX-License-Identifier: AGPL-3.0-only
// 2.6.0 (lane c): PNG files written in the game itself – see pngwrite.h
#include "platform/pngwrite.h"

#include <zlib.h>

#include <cstdlib>
#include <cstring>

namespace fs {

namespace {

void put32(std::vector<uint8_t>& out, uint32_t v) {
  out.push_back(static_cast<uint8_t>(v >> 24));
  out.push_back(static_cast<uint8_t>(v >> 16));
  out.push_back(static_cast<uint8_t>(v >> 8));
  out.push_back(static_cast<uint8_t>(v));
}

uint32_t get32(const std::vector<uint8_t>& in, size_t at) {
  return (static_cast<uint32_t>(in[at]) << 24) | (static_cast<uint32_t>(in[at + 1]) << 16) | (static_cast<uint32_t>(in[at + 2]) << 8) | static_cast<uint32_t>(in[at + 3]);
}

void chunk(std::vector<uint8_t>& out, const char* type, const uint8_t* data, size_t n) {
  put32(out, static_cast<uint32_t>(n));
  const size_t from = out.size();
  out.insert(out.end(), type, type + 4);
  if (n) out.insert(out.end(), data, data + n);
  put32(out, static_cast<uint32_t>(crc32(0L, out.data() + from, static_cast<uInt>(out.size() - from))));
}

const uint8_t SIGNATURE[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};

}  // namespace

std::vector<uint8_t> encodePng(const uint8_t* rgba, int width, int height, bool bottomUp, int level) {
  std::vector<uint8_t> out;
  if (!rgba || width <= 0 || height <= 0) return out;
  const size_t w = static_cast<size_t>(width), h = static_cast<size_t>(height);
  const size_t stride = w * 3;
  // the rows, each with its filter's number in front
  std::vector<uint8_t> raw((stride + 1) * h);
  std::vector<uint8_t> row(stride), above(stride, 0), tries[3];
  for (auto& t : tries) t.resize(stride);
  for (size_t y = 0; y < h; y++) {
    const uint8_t* src = rgba + (bottomUp ? h - 1 - y : y) * w * 4;
    for (size_t x = 0; x < w; x++) {
      row[x * 3] = src[x * 4];
      row[x * 3 + 1] = src[x * 4 + 1];
      row[x * 3 + 2] = src[x * 4 + 2];
    }
    // none, left ("Sub"), above ("Up"): the one whose bytes are smallest taken as signed numbers
    unsigned long sum[3] = {0, 0, 0};
    for (size_t i = 0; i < stride; i++) {
      const uint8_t left = i >= 3 ? row[i - 3] : 0;
      tries[0][i] = row[i];
      tries[1][i] = static_cast<uint8_t>(row[i] - left);
      tries[2][i] = static_cast<uint8_t>(row[i] - above[i]);
      for (int f = 0; f < 3; f++) sum[f] += static_cast<unsigned long>(std::abs(static_cast<int>(static_cast<int8_t>(tries[f][i]))));
    }
    const int best = sum[1] <= sum[0] && sum[1] <= sum[2] ? 1 : sum[2] < sum[0] ? 2 : 0;
    uint8_t* dst = raw.data() + y * (stride + 1);
    dst[0] = static_cast<uint8_t>(best);
    std::memcpy(dst + 1, tries[best].data(), stride);
    above = row;
  }
  uLongf packedSize = compressBound(static_cast<uLong>(raw.size()));
  std::vector<uint8_t> packed(packedSize);
  if (compress2(packed.data(), &packedSize, raw.data(), static_cast<uLong>(raw.size()), level < 1 ? 1 : level > 9 ? 9 : level) != Z_OK) return out;
  out.insert(out.end(), SIGNATURE, SIGNATURE + 8);
  std::vector<uint8_t> head;
  put32(head, static_cast<uint32_t>(width));
  put32(head, static_cast<uint32_t>(height));
  // 8 bits, colour type 2 (RGB), deflate, the standard filters, not interlaced
  const uint8_t tail[5] = {8, 2, 0, 0, 0};
  head.insert(head.end(), tail, tail + 5);
  chunk(out, "IHDR", head.data(), head.size());
  chunk(out, "IDAT", packed.data(), static_cast<size_t>(packedSize));
  chunk(out, "IEND", nullptr, 0);
  return out;
}

bool pngSize(const std::vector<uint8_t>& file, int& width, int& height) {
  if (file.size() < 33 || std::memcmp(file.data(), SIGNATURE, 8) != 0 || std::memcmp(file.data() + 12, "IHDR", 4) != 0) return false;
  width = static_cast<int>(get32(file, 16));
  height = static_cast<int>(get32(file, 20));
  return width > 0 && height > 0;
}

bool decodeOwnPng(const std::vector<uint8_t>& file, int& width, int& height, std::vector<uint8_t>& rgb) {
  if (!pngSize(file, width, height) || file[24] != 8 || file[25] != 2) return false;
  // the one IDAT after the head
  const size_t at = 33;
  if (file.size() < at + 12 || std::memcmp(file.data() + at + 4, "IDAT", 4) != 0) return false;
  const size_t n = get32(file, at);
  if (file.size() < at + 12 + n) return false;
  const size_t stride = static_cast<size_t>(width) * 3, h = static_cast<size_t>(height);
  std::vector<uint8_t> raw((stride + 1) * h);
  uLongf got = static_cast<uLongf>(raw.size());
  if (uncompress(raw.data(), &got, file.data() + at + 8, static_cast<uLong>(n)) != Z_OK || got != raw.size()) return false;
  rgb.assign(stride * h, 0);
  for (size_t y = 0; y < h; y++) {
    const uint8_t* src = raw.data() + y * (stride + 1);
    uint8_t* dst = rgb.data() + y * stride;
    const int filter = src[0];
    if (filter > 2) return false;
    for (size_t i = 0; i < stride; i++) {
      const uint8_t left = filter == 1 && i >= 3 ? dst[i - 3] : 0;
      const uint8_t up = filter == 2 && y > 0 ? rgb[(y - 1) * stride + i] : 0;
      dst[i] = static_cast<uint8_t>(src[1 + i] + left + up);
    }
  }
  return true;
}

}  // namespace fs
