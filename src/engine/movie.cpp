// SPDX-License-Identifier: AGPL-3.0-only
#include "engine/movie.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace fs {

std::string movieEta(int done, int total, double elapsedMs) {
  if (done < 5 || total <= done || !(elapsedMs >= 1000)) return "";
  const double left = std::ceil(elapsedMs / done * (total - done) / 1000);
  if (!std::isfinite(left) || left > 359999) return "";
  const int s = static_cast<int>(left);
  char text[24];
  if (s >= 3600) std::snprintf(text, sizeof text, "%d:%02d:%02d", s / 3600, s / 60 % 60, s % 60);
  else std::snprintf(text, sizeof text, "%d:%02d", s / 60, s % 60);
  return text;
}

MovieParts movieParts(int width, int height, int most) {
  MovieParts p;
  most = std::max(16, most);
  p.nx = std::max(1, (width + most - 1) / most);
  p.ny = std::max(1, (height + most - 1) / most);
  p.tw = (width + p.nx - 1) / p.nx;
  p.th = (height + p.ny - 1) / p.ny;
  return p;
}

double movieMemoryMb(int width, int height) {
  // Canvas drawing buffer with samples, encoder queue frames, and tiled textures.
  return static_cast<double>(width) * height * 4 * 12 / 1e6;
}

}  // namespace fs
