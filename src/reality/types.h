// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/reality/types.ts @ v1.7.7
/**
 * "Reality view": real street-level photographs of the place the car is at.
 *
 * Nothing of this is part of the map or shipped with the simulator.  Pictures
 * come either from the player's own files (panoramas saved with any street-view
 * download tool, dashcam stills, phone photos) or, if the player switches a
 * service on, live from freely licensed street-level imagery projects.
 */
#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "core/js.h"

namespace fs {

/** 'panoramax' | 'kartaview' | 'mapillary' | 'local' */
using ImageSource = std::string;

struct StreetImage {
  ImageSource source = "local";
  std::string id;
  double lat = JS_NAN;
  double lon = JS_NAN;
  /** compass direction of the middle of the picture, degrees clockwise from north; NaN if unknown */
  double heading = JS_NAN;
  /** full 360° equirectangular panorama (looked around in), not a flat photograph */
  bool pano = false;
  /** when it was taken, milliseconds since 1970; NaN if unknown */
  double time = JS_NAN;
  /** who took it ('' if the service does not say) */
  std::string author;
  std::string licence;
  /** small preview */
  std::string thumb;
  /** picture in a size that suits a screen */
  std::string url;
  /** largest version on offer (used for panoramas, where every pixel counts) */
  std::string full;
  /** page of the picture at its source, '' for own files */
  std::string page;
  /** file name of an own picture */
  std::string title;
  /** false: an own picture without any position – it can be pinned to where the car is */
  bool located = false;
};

struct SearchArea {
  double lat = 0;
  double lon = 0;
  /** metres */
  double radius = 0;
};

/** SOURCE_NAME[source] ('' for 'local') */
std::string sourceName(const ImageSource& s);

/** Distance in metres between two points that are close together. */
double metresBetween(double lat1, double lon1, double lat2, double lon2);

/** [west, south, east, north] of the square around the area. */
std::array<double, 4> areaBox(const SearchArea& a);

/** Smallest angle between two compass directions, 0 … 180 degrees. */
double headingDiff(double a, double b);

/** a picture with identity: the panel and its lists share the same object, as the original's do */
using StreetImagePtr = std::shared_ptr<StreetImage>;

struct RankedImage {
  StreetImagePtr image;
  double dist = 0;
};

/**
 * Nearest first – but a photograph looking the way the driver looks is worth
 * a few metres more, and so is a panorama, in which one can turn round.
 */
std::vector<RankedImage> rankImages(const std::vector<StreetImagePtr>& images, double lat, double lon, double heading);

/**
 * (the port's) `Date.parse(text)` for what the services and the files write: ISO 8601 dates
 * ("2023-09-14", UTC) and moments ("2023-09-14T10:20:30.5Z", "+02:00"; without a zone: the
 * device's local time, as JavaScript reads them).  NaN when it is none of these.
 */
double parseDateMs(const std::string& text);

}  // namespace fs
