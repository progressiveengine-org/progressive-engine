// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Radiance `.hdr` (32-bit RLE and uncompressed RGBE) equirectangular sky decoder,
 * Reinhard tone-mapper, and dominant sun-direction extractor (`pe_engine`).
 */
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "platform/plat.h"

namespace fs {

/** Equirectangular HDRI sky tone-mapped to 8-bit RGBA with estimated sun azimuth/elevation. */
struct HdriSky {
  int w = 0;
  int h = 0;
  /** RGBA8 pixels, top row first. */
  std::shared_ptr<std::vector<uint8_t>> rgba;
  std::string name;
  /** Brightest sky direction (sun): azimuth turn around +Y in radians from +X toward +Z, and elevation above horizon. */
  double sunTurn = 0;
  double sunUp = 0.6;
  /** Empty on success; caller-supplied error code on decode failure. */
  std::string why;
  bool ok() const { return why.empty() && rgba && w > 0; }
};

/** Decode a Radiance `.hdr` (RGBE, RLE or flat) buffer into a tone-mapped 8-bit `HdriSky`. */
HdriSky decodeRadianceHdr(const Bytes& hdr, const std::string& errorKey = "hdri.unreadable");

}  // namespace fs
