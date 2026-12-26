// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/reality/local.ts @ v1.7.7
/**
 * The player's own pictures: panoramas saved with a street-view download
 * tool, stills from a dashcam, phone photos.  They stay on the player's
 * machine – the simulator only reads them.
 *
 * Where a picture belongs is taken from, in this order,
 *   1. its own metadata (EXIF GPS, XMP),
 *   2. a list lying next to it (JSON, GeoJSON or CSV with a name or panorama
 *      id and a position per picture – what download tools write),
 *   3. its file name ("51.25529,9.41110.jpg", "…_h090.jpg", "<id>_090.jpg").
 * A picture without any position can be pinned to where the car is.
 */
#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "platform/json.h"
#include "reality/imagemeta.h"
#include "reality/types.h"

namespace fs {

struct NameInfo {
  /** name without folder, extension and heading suffix – what lists refer to */
  std::string id;
  double lat = JS_NAN;
  double lon = JS_NAN;
  double heading = JS_NAN;
};

using Plausible = std::function<bool(double lat, double lon)>;

/**
 * `plausible` tells whether a position can be meant (inside the map): it
 * settles whether "9.4111_51.2553" is longitude first.
 */
NameInfo parseFileName(const std::string& name, const Plausible& plausible = nullptr);

struct ListEntry {
  /** file name or panorama id, lower case, without extension */
  std::string key;
  double lat = JS_NAN;
  double lon = JS_NAN;
  double heading = JS_NAN;
  double time = JS_NAN;
};

/** A list of pictures with positions: JSON (array, object of records), GeoJSON or CSV/TSV with a header line. */
std::vector<ListEntry> parseList(const std::string& text);

/** The list entry that speaks about the picture `name`, if any. */
std::optional<ListEntry> findInList(const std::vector<ListEntry>& list, const std::string& name, const NameInfo& info);

struct LocalSource {
  /** file name with folder, as the player sees it */
  std::string name;
  ImageMeta meta;
  std::string url;
  /** (none: the picture itself; '' a small preview is made later – ui/reality ownThumb) */
  std::optional<std::string> thumb;
};

/** Put together what metadata, list and file name know about one picture. */
StreetImage describeLocal(const LocalSource& src, const std::vector<ListEntry>& list, const Plausible& plausible = nullptr);

/** IMAGE_FILE.test(name): /\.(jpe?g|png|webp|avif)$/i */
bool isImageFile(const std::string& name);
/** LIST_FILE.test(name): /\.(json|geojson|csv|tsv)$/i */
bool isListFile(const std::string& name);
/** (for the file picker: what IMAGE_FILE and LIST_FILE take, as a regular expression's text) */
extern const char* const IMAGE_FILE;
extern const char* const LIST_FILE;

/** Pictures a self-hosted copy offers in its `panos/` folder (`public/panos/index.json`, written by the indexing tool). */
std::vector<StreetImage> imagesFromIndex(const Json& index, const std::string& baseUrl);

}  // namespace fs
