// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/reality/imagemeta.ts @ v1.7.7
/**
 * What an image file says about itself, read from its first bytes without
 * decoding the picture: size, GPS position, viewing direction, date and
 * whether it is a 360° panorama.
 *
 * Understands JPEG, PNG and WebP with
 *  - EXIF (GPS IFD, DateTimeOriginal) and
 *  - XMP, in particular Google's Photo Sphere tags (GPano:ProjectionType,
 *    GPano:PoseHeadingDegrees, …) which street-view download tools, phone
 *    cameras and 360° cameras write.
 */
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "core/js.h"

namespace fs {

struct ImageMeta {
  /** 'jpeg' | 'png' | 'webp' | '' */
  std::string kind;
  /** pixels, 0 if not found in the bytes given */
  double width = 0;
  double height = 0;
  /** degrees, NaN if the file carries no position */
  double lat = JS_NAN;
  double lon = JS_NAN;
  /** compass direction of the middle of the picture, degrees; NaN if unknown */
  double heading = JS_NAN;
  /** milliseconds since 1970 (local time of the camera read as UTC); NaN if unknown */
  double time = JS_NAN;
  /** true/false if the metadata says so, none if it is silent */
  std::optional<bool> pano;
};

/** Read what the (first bytes of the) file tell.  Never throws. */
ImageMeta readImageMeta(const std::vector<uint8_t>& bytes);

/**
 * Is this a full 360° panorama?  The metadata decides if it speaks;
 * otherwise the shape does: equirectangular pictures are exactly twice as
 * wide as high (and nothing else of that size is).
 */
bool looksLikePanorama(const ImageMeta& meta);

}  // namespace fs
