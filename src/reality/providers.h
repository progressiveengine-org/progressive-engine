// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/reality/providers.ts @ v1.7.7
/**
 * Freely licensed street-level imagery services.
 *
 *  - Panoramax (panoramax.xyz): federated, community-run, no account needed.
 *  - KartaView (kartaview.org): no account needed.
 *  - Mapillary (mapillary.com, Meta): needs a free client access token.
 *
 * All three publish their pictures under CC BY-SA 4.0 (Panoramax instances may
 * also use the French Licence Ouverte) and allow requests from web pages.
 * The simulator only ever asks them when the player has switched them on.
 */
#pragma once

#include <functional>
#include <string>
#include <vector>

#include "core/task.h"
#include "platform/json.h"
#include "platform/plat.h"
#include "reality/types.h"

namespace fs {

std::string panoramaxUrl(const SearchArea& a, int limit = 60);
std::vector<StreetImage> parsePanoramax(const Json& json);

/** The service accepts a radius of 1 … 500 m and at most 150 pictures per request. */
std::string kartaviewUrl(const SearchArea& a, int limit = 60);
std::vector<StreetImage> parseKartaView(const Json& json);

/** The box of an image search must stay below 0.01 square degrees – a few hundred metres are far inside that. */
std::string mapillaryUrl(const SearchArea& a, const std::string& token, int limit = 60);
std::vector<StreetImage> parseMapillary(const Json& json);

/** What a service said when it refused (shown to the player). */
std::string serviceError(const Json& json, int status);

struct SearchOptions {
  /** Mapillary client token */
  std::string token;
  /** for tests (none: plat::fetch) */
  std::function<Task<plat::Response>(plat::Request)> fetch;
};

/** What a search came to: the pictures, or (the original rejects) a readable message – 'token': no token. */
struct SearchResult {
  std::vector<StreetImage> images;
  std::string error;
  bool ok() const { return error.empty(); }
};

/** Ask one service for pictures around a place. */
Task<SearchResult> searchImages(ImageSource source, SearchArea area, SearchOptions opts = {});

struct PlaceLink {
  std::string id;
  std::string label;
  std::string url;
};

/**
 * The same place on the web sites of the imagery services – opened in a new
 * tab on request, so nothing is embedded and nothing has to be licensed.
 */
std::vector<PlaceLink> placeLinks(double lat, double lon, double heading);

}  // namespace fs
