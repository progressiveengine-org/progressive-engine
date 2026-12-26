// SPDX-License-Identifier: AGPL-3.0-only
#include "engine/hdri.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace fs {

HdriSky decodeRadianceHdr(const Bytes& hdr, const std::string& errorKey) {
  HdriSky sky;
  sky.why = errorKey;
  // Header: text lines up to an empty line, followed by "-Y <height> +X <width>".
  size_t at = 0;
  const auto line = [&]() {
    std::string l;
    while (at < hdr.size() && hdr[at] != '\n') l += static_cast<char>(hdr[at++]);
    at++;
    return l;
  };
  const std::string magic = line();
  if (magic.rfind("#?", 0) != 0) return sky;
  bool rgbe = false;
  for (int n = 0; n < 64 && at < hdr.size(); n++) {
    const std::string l = line();
    if (l.empty()) break;
    if (l.find("FORMAT=32-bit_rle_rgbe") != std::string::npos) rgbe = true;
  }
  int w = 0, h = 0;
  if (!rgbe || std::sscanf(line().c_str(), "-Y %d +X %d", &h, &w) != 2 || w < 8 || h < 4 || w > 8192 || h > 4096) return sky;
  std::vector<uint8_t> px(static_cast<size_t>(w) * static_cast<size_t>(h) * 4);
  for (int y = 0; y < h; y++) {
    uint8_t* row = px.data() + static_cast<size_t>(y) * static_cast<size_t>(w) * 4;
    if (at + 4 > hdr.size()) return sky;
    if (hdr[at] == 2 && hdr[at + 1] == 2 && (hdr[at + 2] & 0x80) == 0 && ((hdr[at + 2] << 8) | hdr[at + 3]) == w) {
      // Adaptive RLE: four separate channels per scanline.
      at += 4;
      for (int c = 0; c < 4; c++) {
        int x = 0;
        while (x < w) {
          if (at >= hdr.size()) return sky;
          int count = hdr[at++];
          if (count > 128) {
            count -= 128;
            if (at >= hdr.size() || x + count > w) return sky;
            const uint8_t v = hdr[at++];
            for (int k = 0; k < count; k++) row[static_cast<size_t>(x++) * 4 + static_cast<size_t>(c)] = v;
          } else {
            if (count == 0 || at + static_cast<size_t>(count) > hdr.size() || x + count > w) return sky;
            for (int k = 0; k < count; k++) row[static_cast<size_t>(x++) * 4 + static_cast<size_t>(c)] = hdr[at++];
          }
        }
      }
    } else {
      if (at + static_cast<size_t>(w) * 4 > hdr.size()) return sky;
      std::copy(hdr.begin() + static_cast<long>(at), hdr.begin() + static_cast<long>(at + static_cast<size_t>(w) * 4), row);
      at += static_cast<size_t>(w) * 4;
    }
  }
  // Reinhard luminance tone-map + gamma 2.2; track brightest pixel as sun direction.
  auto out = std::make_shared<std::vector<uint8_t>>(px.size());
  double best = -1;
  int bx = 0, by = 0;
  for (int y = 0; y < h; y++) {
    for (int x = 0; x < w; x++) {
      const size_t i = (static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)) * 4;
      const double f = px[i + 3] ? std::ldexp(1.0, static_cast<int>(px[i + 3]) - 136) : 0;
      const double r = px[i] * f, g = px[i + 1] * f, b = px[i + 2] * f;
      const double lum = 0.2126 * r + 0.7152 * g + 0.0722 * b;
      if (lum > best) {
        best = lum;
        bx = x;
        by = y;
      }
      const double k = 1 / (1 + lum * 0.6);
      const auto to8 = [&](double v) {
        return static_cast<uint8_t>(std::clamp(std::pow(std::clamp(v * k * 1.1, 0.0, 1.0), 1 / 2.2) * 255 + 0.5, 0.0, 255.0));
      };
      (*out)[i] = to8(r);
      (*out)[i + 1] = to8(g);
      (*out)[i + 2] = to8(b);
      (*out)[i + 3] = 255;
    }
  }
  sky.w = w;
  sky.h = h;
  sky.rgba = std::move(out);
  sky.sunTurn = (bx + 0.5) / w * 2 * 3.14159265358979323846;
  sky.sunUp = (0.5 - (by + 0.5) / h) * 3.14159265358979323846;
  sky.why.clear();
  return sky;
}

}  // namespace fs
