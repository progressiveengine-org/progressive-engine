// SPDX-License-Identifier: AGPL-3.0-only
#include "audio/doppler.h"

#include <algorithm>

namespace fs {

namespace {
constexpr double SOUND_SPEED = 343.0;
}  // namespace

double doppler(double source, double listener) {
  const double s = std::max(-80.0, std::min(80.0, source));
  const double l = std::max(-80.0, std::min(80.0, listener));
  return (SOUND_SPEED + l) / (SOUND_SPEED - s);
}

}  // namespace fs
