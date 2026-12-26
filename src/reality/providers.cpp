// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/reality/providers.ts @ v1.7.7
#include "reality/providers.h"

#include <algorithm>
#include <cmath>
#include <regex>

#include "core/js.h"

namespace fs {

namespace {

const Json& nullJson() {
  static const Json n;
  return n;
}

const Json& field(const Json& o, std::string_view key) { return o.isObject() ? o.at(key) : nullJson(); }

std::string str(const Json& v) {
  if (v.isString()) return v.str;
  if (v.isNumber()) return jsStr(v.number);
  return "";
}

double num(const Json& v) {
  if (v.isNumber()) return v.number;
  if (v.isString() && trim(v.str) != "") return jsNumber(v.str);
  return JS_NAN;
}

/** Only ever hand https addresses on to the page. */
std::string https(const Json& v) {
  const std::string s = str(v);
  return startsWith(s, "https://") ? s : "";
}

bool okPos(double lat, double lon) { return std::isfinite(lat) && std::isfinite(lon) && std::fabs(lat) <= 90 && std::fabs(lon) <= 180; }

std::string licenceName(const std::string& id) {
  const std::string k = toLowerAscii(id);
  if (startsWith(k, "cc-by-sa-4")) return "CC BY-SA 4.0";
  if (startsWith(k, "cc-by-4")) return "CC BY 4.0";
  if (startsWith(k, "cc0")) return "CC0";
  if (startsWith(k, "etalab")) return "Licence Ouverte 2.0";
  return id.empty() ? "CC BY-SA 4.0" : id;
}

std::string boxText(const std::array<double, 4>& b) {
  std::vector<std::string> parts;
  for (double v : b) parts.push_back(toFixed(v, 6));
  return join(parts, ",");
}

}  // namespace

// ------------------------------------------------------------------ Panoramax
std::string panoramaxUrl(const SearchArea& a, int limit) {
  return "https://api.panoramax.xyz/api/search?bbox=" + boxText(areaBox(a)) + "&limit=" + std::to_string(limit);
}

std::vector<StreetImage> parsePanoramax(const Json& json) {
  std::vector<StreetImage> out;
  const Json& features = field(json, "features");
  if (!features.isArray()) return out;
  for (const Json& f : features.array) {
    const Json& geometry = field(f, "geometry");
    if (!f.isObject() || !geometry.isObject() || !geometry.at("coordinates").isArray()) continue;
    const auto& coords = geometry.at("coordinates").array;
    const double lon = coords.size() > 0 ? num(coords[0]) : JS_NAN;
    const double lat = coords.size() > 1 ? num(coords[1]) : JS_NAN;
    const std::string id = str(f.at("id"));
    const Json& assets = field(f, "assets");
    const auto href = [&assets](std::string_view k) {
      const Json& a = field(assets, k);
      return a.isObject() ? https(a.at("href")) : std::string();
    };
    std::string thumb = href("thumb");
    if (thumb.empty()) thumb = href("sd");
    std::string url = href("sd");
    if (url.empty()) url = href("hd");
    if (id.empty() || !okPos(lat, lon) || url.empty()) continue;
    const Json& p = field(f, "properties");
    const Json& io = field(p, "pers:interior_orientation");
    std::string author = str(field(p, "geovisio:producer"));
    if (f.at("providers").isArray()) {
      for (const Json& pr : f.at("providers").array) {
        if (!pr.isObject() || !pr.at("roles").isArray() || str(pr.at("name")).empty()) continue;
        const auto& roles = pr.at("roles").array;
        if (std::any_of(roles.begin(), roles.end(), [](const Json& r) { return r.isString() && r.str == "producer"; })) author = str(pr.at("name"));
      }
    }
    StreetImage img;
    img.source = "panoramax";
    img.id = id;
    img.lat = lat;
    img.lon = lon;
    img.heading = num(field(p, "view:azimuth"));
    img.pano = num(field(io, "field_of_view")) == 360;
    img.time = parseDateMs(str(field(p, "datetime")));
    img.author = author;
    img.licence = licenceName(str(field(p, "license")));
    img.thumb = thumb;
    img.url = url;
    const std::string hd = href("hd");
    img.full = hd.empty() ? url : hd;
    img.page = "https://api.panoramax.xyz/#focus=pic&pic=" + encodeURIComponent(id);
    img.located = true;
    out.push_back(std::move(img));
  }
  return out;
}

// ------------------------------------------------------------------ KartaView
std::string kartaviewUrl(const SearchArea& a, int limit) {
  const int r = static_cast<int>(std::max(1.0, std::min(500.0, jsRound(a.radius))));
  return "https://api.kartaview.org/2.0/photo/?lat=" + toFixed(a.lat, 6) + "&lng=" + toFixed(a.lon, 6) + "&radius=" + std::to_string(r) +
         "&itemsPerPage=" + std::to_string(std::min(150, limit));
}

std::vector<StreetImage> parseKartaView(const Json& json) {
  std::vector<StreetImage> out;
  const Json& data = field(field(json, "result"), "data");
  if (!data.isArray()) return out;
  static const std::regex zoned(R"([zZ]|[+-]\d\d:?\d\d$)");
  for (const Json& r : data.array) {
    if (!r.isObject()) continue;
    const double lat = num(r.at("lat"));
    const double lon = num(r.at("lng"));
    const std::string id = str(r.at("id"));
    std::string thumb = https(r.at("imageThUrl"));
    if (thumb.empty()) thumb = https(r.at("fileurlTh"));
    std::string url = https(r.at("imageLthUrl"));
    if (url.empty()) url = https(r.at("fileurlLTh"));
    if (id.empty() || !okPos(lat, lon) || url.empty()) continue;
    const std::string seq = str(r.at("sequenceId"));
    // "2025-08-04 17:05:50.000", UTC
    std::string shot = trim(str(r.at("shotDate")));
    if (const size_t sp = shot.find(' '); sp != std::string::npos) shot[sp] = 'T';
    StreetImage img;
    img.source = "kartaview";
    img.id = id;
    img.lat = lat;
    img.lon = lon;
    img.heading = num(r.at("heading"));
    img.pano = toUpperAscii(str(r.at("projection"))) == "SPHERE";
    img.time = shot.empty() ? JS_NAN : parseDateMs(std::regex_search(shot, zoned) ? shot : shot + "Z");
    img.licence = "CC BY-SA 4.0";
    img.thumb = thumb.empty() ? url : thumb;
    img.url = url;
    std::string full = https(r.at("imageProcUrl"));
    if (full.empty()) full = https(r.at("fileurlProc"));
    img.full = full.empty() ? url : full;
    const std::string index = str(r.at("sequenceIndex"));
    img.page = seq.empty() ? "https://kartaview.org/" : "https://kartaview.org/details/" + encodeURIComponent(seq) + "/" + encodeURIComponent(index.empty() ? "0" : index) + "/track-info";
    img.located = true;
    out.push_back(std::move(img));
  }
  return out;
}

// ------------------------------------------------------------------ Mapillary
namespace {
const char* const MLY_FIELDS = "id,geometry,computed_geometry,compass_angle,computed_compass_angle,captured_at,is_pano,thumb_256_url,thumb_1024_url,thumb_2048_url,creator";
}

std::string mapillaryUrl(const SearchArea& a, const std::string& token, int limit) {
  SearchArea b = a;
  b.radius = std::min(a.radius, 2000.0);
  return "https://graph.mapillary.com/images?access_token=" + encodeURIComponent(token) + "&fields=" + MLY_FIELDS + "&bbox=" + boxText(areaBox(b)) +
         "&limit=" + std::to_string(limit);
}

std::vector<StreetImage> parseMapillary(const Json& json) {
  std::vector<StreetImage> out;
  const Json& data = field(json, "data");
  if (!data.isArray()) return out;
  for (const Json& r : data.array) {
    if (!r.isObject()) continue;
    const Json& g = r.at("computed_geometry").isObject() ? r.at("computed_geometry") : r.at("geometry");
    if (!g.isObject() || !g.at("coordinates").isArray()) continue;
    const auto& coords = g.at("coordinates").array;
    const double lon = coords.size() > 0 ? num(coords[0]) : JS_NAN;
    const double lat = coords.size() > 1 ? num(coords[1]) : JS_NAN;
    const std::string id = str(r.at("id"));
    std::string url = https(r.at("thumb_1024_url"));
    if (url.empty()) url = https(r.at("thumb_2048_url"));
    if (id.empty() || !okPos(lat, lon) || url.empty()) continue;
    const double angle = num(r.at("computed_compass_angle"));
    StreetImage img;
    img.source = "mapillary";
    img.id = id;
    img.lat = lat;
    img.lon = lon;
    img.heading = std::isfinite(angle) ? angle : num(r.at("compass_angle"));
    img.pano = r.at("is_pano").isBool() && r.at("is_pano").boolean;
    img.time = num(r.at("captured_at"));
    img.author = r.at("creator").isObject() ? str(r.at("creator").at("username")) : "";
    img.licence = "CC BY-SA 4.0";
    const std::string small = https(r.at("thumb_256_url"));
    img.thumb = small.empty() ? url : small;
    img.url = url;
    const std::string big = https(r.at("thumb_2048_url"));
    img.full = big.empty() ? url : big;
    img.page = "https://www.mapillary.com/app/?pKey=" + encodeURIComponent(id) + "&focus=photo";
    img.located = true;
    out.push_back(std::move(img));
  }
  return out;
}

std::string serviceError(const Json& json, int status) {
  if (json.isObject()) {
    if (json.at("error").isObject() && !str(json.at("error").at("message")).empty()) return str(json.at("error").at("message"));
    if (!str(json.at("message")).empty()) return str(json.at("message"));
    if (json.at("status").isObject() && !str(json.at("status").at("apiMessage")).empty()) return str(json.at("status").at("apiMessage"));
  }
  return "HTTP " + std::to_string(status);
}

Task<SearchResult> searchImages(ImageSource source, SearchArea area, SearchOptions opts) {
  SearchResult res;
  std::string url;
  if (source == "panoramax") url = panoramaxUrl(area);
  else if (source == "kartaview") url = kartaviewUrl(area);
  else {
    if (opts.token.empty()) {
      res.error = "token";
      co_return res;
    }
    url = mapillaryUrl(area, opts.token);
  }
  // no cookies, no referrer: the service learns the place asked for and the IP address, nothing else
  plat::Request q;
  q.url = url;
  q.anonymous = true;
  q.headers = {{"Accept", "application/json"}};
  Task<plat::Response> asked = opts.fetch ? opts.fetch(std::move(q)) : plat::fetch(std::move(q));
  const plat::Response r = co_await std::move(asked);
  Json json;
  if (!Json::parse(r.text(), json)) json = Json();  // not JSON: reported by the status below
  if (!r.ok()) {
    // (no answer at all: the browser's "Failed to fetch")
    res.error = r.status == 0 ? std::string("Failed to fetch") : serviceError(json, r.status);
    co_return res;
  }
  res.images = source == "panoramax" ? parsePanoramax(json) : source == "kartaview" ? parseKartaView(json) : parseMapillary(json);
  co_return res;
}

std::vector<PlaceLink> placeLinks(double lat, double lon, double heading) {
  const std::string la = toFixed(lat, 6);
  const std::string lo = toFixed(lon, 6);
  const std::string h = jsStr(std::isfinite(heading) ? jsRound(std::fmod(std::fmod(heading, 360.0) + 360, 360.0)) : 0);
  return {
      // street-level photographs
      {"kartaview", "KartaView", "https://kartaview.org/map/@" + la + "," + lo + ",18z"},
      {"mapillary", "Mapillary", "https://www.mapillary.com/app/?lat=" + la + "&lng=" + lo + "&z=18"},
      {"panoramax", "Panoramax", "https://api.panoramax.xyz/#focus=map&map=18/" + la + "/" + lo},
      {"google", "Google Street View", "https://www.google.com/maps/@?api=1&map_action=pano&viewpoint=" + la + "," + lo + "&heading=" + h},
      // from above
      {"googlemaps", "Google Maps", "https://www.google.com/maps/@?api=1&map_action=map&center=" + la + "," + lo + "&zoom=19&basemap=satellite"},
      {"googleearth", "Google Earth", "https://earth.google.com/web/@" + la + "," + lo + ",0a,450d,35y," + h + "h,45t,0r"},
      {"osm", "OpenStreetMap", "https://www.openstreetmap.org/?mlat=" + la + "&mlon=" + lo + "#map=19/" + la + "/" + lo},
  };
}

}  // namespace fs
