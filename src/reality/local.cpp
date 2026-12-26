// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/reality/local.ts @ v1.7.7
#include "reality/local.h"

#include <algorithm>
#include <cmath>
#include <regex>

#include "core/date.h"
#include "core/js.h"

namespace fs {

namespace {

std::string baseName(const std::string& name) {
  static const std::regex folder(R"(^.*[\\/])");
  static const std::regex ext(R"(\.[A-Za-z0-9]{2,5}$)");
  return std::regex_replace(std::regex_replace(name, folder, "", std::regex_constants::format_first_only), ext, "", std::regex_constants::format_first_only);
}

bool always(double, double) { return true; }

}  // namespace

NameInfo parseFileName(const std::string& name, const Plausible& plausibleFn) {
  const auto plausible = [&plausibleFn](double la, double lo) { return plausibleFn ? plausibleFn(la, lo) : always(la, lo); };
  const std::string base = baseName(name);
  NameInfo out;
  out.id = base;
  static const std::regex pair(R"((-?\d{1,3}\.\d{3,})[\s_,;x@+]+(-?\d{1,3}\.\d{3,}))");
  std::smatch c;
  const bool hasPair = std::regex_search(base, c, pair);
  if (hasPair) {
    const double a = jsNumber(c[1].str());
    const double b = jsNumber(c[2].str());
    const bool latFirst = std::fabs(a) <= 90 && std::fabs(b) <= 180;
    const bool lonFirst = std::fabs(b) <= 90 && std::fabs(a) <= 180;
    if (latFirst && (plausible(a, b) || !lonFirst || !plausible(b, a))) {
      out.lat = a;
      out.lon = b;
    } else if (lonFirst) {
      out.lat = b;
      out.lon = a;
    }
  }
  std::string rest = base;
  if (hasPair) rest.replace(static_cast<size_t>(c.position(0)), static_cast<size_t>(c.length(0)), " ");
  static const std::regex named(R"((?:^|[\s_\-.])(?:h|hdg|head|heading|yaw|dir|az|azimuth|bearing)[_=\-]?(\d{1,3}(?:\.\d+)?)(?![\d.]))", std::regex::icase);
  std::smatch n;
  if (std::regex_search(rest, n, named) && jsNumber(n[1].str()) <= 360) out.heading = std::fmod(jsNumber(n[1].str()), 360.0);
  else {
    // "<panorama id>_090": one picture per direction
    static const std::regex tail(R"(^(.{6,})_(\d{3})$)");
    std::smatch t;
    if (std::regex_match(base, t, tail) && jsNumber(t[2].str()) <= 360) {
      out.heading = std::fmod(jsNumber(t[2].str()), 360.0);
      out.id = t[1].str();
    }
  }
  return out;
}

namespace {

/** String(v) */
std::string jsString(const Json& v) {
  if (v.isString()) return v.str;
  if (v.isNumber()) return jsStr(v.number);
  if (v.isBool()) return v.boolean ? "true" : "false";
  if (v.isNull()) return "null";
  if (v.isArray()) {
    std::vector<std::string> parts;
    for (const Json& x : v.array) parts.push_back(x.isNull() ? "" : jsString(x));
    return join(parts, ",");
  }
  return "[object Object]";
}

std::string squeezeKey(const std::string& k) {
  std::string out;
  for (char ch : toLowerAscii(k))
    if (ch != ' ' && ch != '\t' && ch != '\n' && ch != '\r' && ch != '\f' && ch != '\v' && ch != '_' && ch != '-') out += ch;
  return out;
}

/** the first member whose name (lower case, without spaces, '_' and '-') is one of `names` and that has a value; null: none */
const Json* pick(const Json& r, const std::vector<std::string>& names) {
  if (!r.isObject()) return nullptr;
  for (const auto& [k, v] : r.object) {
    if (std::find(names.begin(), names.end(), squeezeKey(std::string(k))) == names.end()) continue;
    if (!v.isNull() && !(v.isString() && v.str.empty())) return &v;
  }
  return nullptr;
}

double toNum(const Json* v) {
  if (!v) return JS_NAN;
  if (v->isNumber()) return v->number;
  if (v->isString() && trim(v->str) != "") {
    std::string s = v->str;
    if (const size_t c = s.find(','); c != std::string::npos) s[c] = '.';
    return jsNumber(s);
  }
  return JS_NAN;
}

double toTime(const Json* v) {
  if (!v) return JS_NAN;
  if (v->isNumber()) return v->number > 1e11 ? v->number : v->number > 1e8 ? v->number * 1000 : JS_NAN;
  if (!v->isString() || trim(v->str).empty()) return JS_NAN;
  const std::string s = trim(v->str);
  // "2023-09" (as street-view metadata gives it) or anything Date understands
  static const std::regex ym(R"(^(\d{4})-(\d{1,2})$)");
  std::smatch m;
  return std::regex_match(s, m, ym) ? utcMs(std::stoi(m[1]), std::stoi(m[2]) - 1, 1) : parseDateMs(s);
}

const std::vector<std::string> KEY = {"file", "filename", "path", "image", "name", "panoid", "pano", "panoramaid", "id"};
const std::vector<std::string> LAT = {"lat", "latitude", "y"};
const std::vector<std::string> LON = {"lon", "lng", "long", "longitude", "x"};
const std::vector<std::string> HEAD = {"heading", "yaw", "bearing", "azimuth", "compassangle", "north", "rotation", "direction"};
const std::vector<std::string> TIME = {"date", "time", "datetime", "capturedat", "timestamp", "shotdate"};

/** entryOf(r, lat?, lon?, key?) – `key` given as text, or (none) taken from the record */
std::optional<ListEntry> entryOf(const Json& r, std::optional<double> lat = std::nullopt, std::optional<double> lon = std::nullopt,
                                 std::optional<std::string> key = std::nullopt) {
  double la = lat ? *lat : toNum(pick(r, LAT));
  double lo = lon ? *lon : toNum(pick(r, LON));
  if (!std::isfinite(la) || !std::isfinite(lo)) {
    const Json* loc = pick(r, {"location", "position", "coordinates", "latlng"});
    if (loc && loc->isObject()) {
      la = toNum(pick(*loc, LAT));
      lo = toNum(pick(*loc, LON));
    } else if (loc && loc->isArray() && loc->array.size() >= 2) {
      la = toNum(&loc->array[0]);
      lo = toNum(&loc->array[1]);
    }
  }
  std::optional<std::string> k = key;
  if (!k) {
    const Json* kv = pick(r, KEY);
    if (kv && kv->isString()) k = kv->str;
    else if (kv && kv->isNumber()) k = jsStr(kv->number);
  }
  if (!std::isfinite(la) || !std::isfinite(lo) || std::fabs(la) > 90 || std::fabs(lo) > 180 || !k) return std::nullopt;
  ListEntry e;
  e.key = toLowerAscii(baseName(*k));
  e.lat = la;
  e.lon = lo;
  e.heading = toNum(pick(r, HEAD));
  e.time = toTime(pick(r, TIME));
  return e;
}

std::vector<std::string> splitCsvLine(const std::string& line, char sep) {
  std::vector<std::string> out;
  std::string cur;
  bool quoted = false;
  for (size_t i = 0; i < line.size(); i++) {
    const char ch = line[i];
    if (quoted) {
      if (ch == '"' && i + 1 < line.size() && line[i + 1] == '"') {
        cur += '"';
        i++;
      } else if (ch == '"') quoted = false;
      else cur += ch;
    } else if (ch == '"') quoted = true;
    else if (ch == sep) {
      out.push_back(cur);
      cur.clear();
    } else cur += ch;
  }
  out.push_back(cur);
  for (std::string& v : out) v = trim(v);
  return out;
}

}  // namespace

std::vector<ListEntry> parseList(const std::string& text) {
  std::vector<ListEntry> out;
  const auto add = [&out](const std::optional<ListEntry>& e) {
    if (e && !e->key.empty()) out.push_back(*e);
  };
  std::string t = text;
  if (startsWith(t, "\xEF\xBB\xBF")) t = t.substr(3);
  t = trim(t);
  if (startsWith(t, "{") || startsWith(t, "[")) {
    Json json;
    if (!Json::parse(t, json)) return out;
    std::function<void(const Json&, const std::optional<std::string>&)> visit = [&](const Json& v, const std::optional<std::string>& key) {
      if (v.isArray()) {
        for (const Json& x : v.array) visit(x, std::nullopt);
      } else if (v.isObject()) {
        if (v.at("features").isArray()) {
          for (const Json& f : v.at("features").array) {
            if (!f.isObject() || !f.at("geometry").isObject() || !(f.at("geometry").at("type").isString() && f.at("geometry").at("type").str == "Point") ||
                !f.at("geometry").at("coordinates").isArray())
              continue;
            const auto& coords = f.at("geometry").at("coordinates").array;
            const Json props = f.at("properties").isObject() ? f.at("properties") : Json::makeObject();
            const Json* id = pick(props, KEY);
            std::optional<std::string> idText;
            if (id) idText = jsString(*id);
            else if (f.has("id")) idText = jsString(f.at("id"));
            add(entryOf(props, toNum(coords.size() > 1 ? &coords[1] : nullptr), toNum(coords.size() > 0 ? &coords[0] : nullptr), idText));
          }
          return;
        }
        const std::optional<ListEntry> e = entryOf(v, std::nullopt, std::nullopt, pick(v, KEY) == nullptr ? key : std::nullopt);
        if (e) add(e);
        else {
          // { "<id>": { lat, lng, … }, … } or a wrapper such as { panoramas: [ … ] }
          for (const auto& [k, x] : v.object)
            if (x.isObject() || x.isArray()) visit(x, std::string(k));
        }
      }
    };
    visit(json, std::nullopt);
    return out;
  }
  std::vector<std::string> lines;
  {
    size_t start = 0;
    while (start <= t.size()) {
      size_t nl = t.find('\n', start);
      std::string line = t.substr(start, nl == std::string::npos ? std::string::npos : nl - start);
      if (!line.empty() && line.back() == '\r') line.pop_back();
      if (!trim(line).empty()) lines.push_back(line);
      if (nl == std::string::npos) break;
      start = nl + 1;
    }
  }
  if (lines.size() < 2) return out;
  const std::string& first = lines[0];
  const auto parts = [&first](char c) { return std::count(first.begin(), first.end(), c) + 1; };
  const char sep = first.find('\t') != std::string::npos ? '\t' : parts(';') > parts(',') ? ';' : ',';
  const std::vector<std::string> header = splitCsvLine(first, sep);
  for (size_t i = 1; i < lines.size(); i++) {
    const std::vector<std::string> cells = splitCsvLine(lines[i], sep);
    Json r = Json::makeObject();
    for (size_t j = 0; j < header.size(); j++) r.set(header[j], Json(j < cells.size() ? cells[j] : std::string()));
    add(entryOf(r));
  }
  return out;
}

std::optional<ListEntry> findInList(const std::vector<ListEntry>& list, const std::string& name, const NameInfo& info) {
  const std::string base = toLowerAscii(baseName(name));
  const std::string id = toLowerAscii(info.id);
  const ListEntry* prefix = nullptr;
  for (const ListEntry& e : list) {
    if (e.key == base || e.key == id) return e;
    if (!prefix && e.key.size() >= 8 && (startsWith(base, e.key) || base.find(e.key) != std::string::npos)) prefix = &e;
  }
  if (prefix) return *prefix;
  return std::nullopt;
}

StreetImage describeLocal(const LocalSource& src, const std::vector<ListEntry>& list, const Plausible& plausible) {
  const NameInfo info = parseFileName(src.name, plausible);
  const std::optional<ListEntry> entry = findInList(list, src.name, info);
  const ImageMeta& m = src.meta;
  const auto first = [](std::initializer_list<double> v) {
    for (double x : v)
      if (std::isfinite(x)) return x;
    return JS_NAN;
  };
  double lat = m.lat;
  double lon = m.lon;
  if (!std::isfinite(lat) || !std::isfinite(lon)) {
    lat = entry ? entry->lat : info.lat;
    lon = entry ? entry->lon : info.lon;
  }
  const bool located = std::isfinite(lat) && std::isfinite(lon);
  StreetImage img;
  img.source = "local";
  img.id = src.name;
  img.lat = located ? lat : JS_NAN;
  img.lon = located ? lon : JS_NAN;
  img.heading = first({m.heading, entry ? entry->heading : JS_NAN, info.heading});
  img.pano = looksLikePanorama(m);
  img.time = first({m.time, entry ? entry->time : JS_NAN});
  img.thumb = src.thumb ? *src.thumb : src.url;
  img.url = src.url;
  img.full = src.url;
  const size_t slash = src.name.find_last_of("\\/");
  img.title = slash == std::string::npos ? src.name : src.name.substr(slash + 1);
  img.located = located;
  return img;
}

const char* const IMAGE_FILE = "\\.(jpe?g|png|webp|avif)$";
const char* const LIST_FILE = "\\.(json|geojson|csv|tsv)$";

bool isImageFile(const std::string& name) {
  static const std::regex re(IMAGE_FILE, std::regex::icase);
  return std::regex_search(name, re);
}

bool isListFile(const std::string& name) {
  static const std::regex re(LIST_FILE, std::regex::icase);
  return std::regex_search(name, re);
}

std::vector<StreetImage> imagesFromIndex(const Json& index, const std::string& baseUrl) {
  std::vector<StreetImage> out;
  const Json& list = index.isObject() ? index.at("images") : index;
  if (!index.isObject() || !list.isArray()) return out;
  for (const Json& r : list.array) {
    if (!r.isObject() || !r.at("file").isString()) continue;
    const std::string file = r.at("file").str;
    if (!isImageFile(file) || file.find("..") != std::string::npos) continue;
    const double lat = toNum(&r.at("lat"));
    const double lon = toNum(&r.at("lon"));
    const bool located = std::isfinite(lat) && std::isfinite(lon);
    std::vector<std::string> parts;
    for (const std::string& p : split(file, "/")) parts.push_back(encodeURIComponent(p));
    const std::string url = baseUrl + join(parts, "/");
    StreetImage img;
    img.source = "local";
    img.id = "panos/" + file;
    img.lat = located ? lat : JS_NAN;
    img.lon = located ? lon : JS_NAN;
    img.heading = toNum(&r.at("heading"));
    img.pano = r.at("pano").isBool() && r.at("pano").boolean;
    img.time = toNum(&r.at("time"));
    img.thumb = url;
    img.url = url;
    img.full = url;
    const size_t slash = file.rfind('/');
    img.title = slash == std::string::npos ? file : file.substr(slash + 1);
    img.located = located;
    out.push_back(std::move(img));
  }
  return out;
}

}  // namespace fs
