// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/reality/imagemeta.ts @ v1.7.7
#include "reality/imagemeta.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <regex>
#include <tuple>

#include "core/date.h"
#include "reality/types.h"

namespace fs {

namespace {

using B = std::vector<uint8_t>;
using I = int64_t;

I len(const B& b) { return static_cast<I>(b.size()); }

std::string ascii(const B& b, I from, I to) {
  std::string s;
  const I end = std::min(to, len(b));
  for (I i = std::max<I>(from, 0); i < end; i++) s += static_cast<char>(b[i]);
  return s;
}

/** (TextDecoder('utf-8'): the bytes as they are – the port's strings are UTF-8) */
std::string utf8(const B& b, I from, I to) { return ascii(b, from, to); }

bool startsWith(const B& b, I at, std::string_view text) {
  if (at < 0 || at + static_cast<I>(text.size()) > len(b)) return false;
  for (size_t i = 0; i < text.size(); i++)
    if (b[at + i] != static_cast<uint8_t>(text[i])) return false;
  return true;
}

/** Number(text): '' is 0 */
double numberOf(const std::string& s) { return trim(s).empty() ? 0 : jsNumber(s); }

// ----------------------------------------------------------------------- EXIF
/** [type, count, offset of the value] */
using Entry = std::tuple<int, double, I>;
using Dir = std::map<int, Entry>;

void readExif(const B& b, I start, I end, ImageMeta& m) {
  if (end - start < 8) return;
  const bool le = b[start] == 0x49 && b[start + 1] == 0x49;
  if (!le && !(b[start] == 0x4d && b[start + 1] == 0x4d)) return;
  const auto u16 = [&](I o) -> I { return o + 2 > end || o < 0 ? 0 : le ? (b[o] | (b[o + 1] << 8)) : ((b[o] << 8) | b[o + 1]); };
  const auto u32 = [&](I o) -> I {
    if (o + 4 > end || o < 0) return 0;
    const uint32_t v = le ? (uint32_t(b[o]) | (uint32_t(b[o + 1]) << 8) | (uint32_t(b[o + 2]) << 16) | (uint32_t(b[o + 3]) << 24))
                          : ((uint32_t(b[o]) << 24) | (uint32_t(b[o + 1]) << 16) | (uint32_t(b[o + 2]) << 8) | uint32_t(b[o + 3]));
    return static_cast<I>(v);
  };
  if (u16(start + 2) != 42) return;

  /** Entries of one directory: tag → [type, count, offset of the value] */
  const auto dir = [&](I off) {
    Dir out;
    const I at = start + off;
    if (off <= 0 || at + 2 > end) return out;
    const I n = u16(at);
    for (I i = 0; i < n && at + 2 + (i + 1) * 12 <= end; i++) {
      const I e = at + 2 + i * 12;
      const int type = static_cast<int>(u16(e + 2));
      const I count = u32(e + 4);
      const I size = (type == 3 ? 2 : type == 4 || type == 9 ? 4 : type == 5 || type == 10 ? 8 : 1) * count;
      out[static_cast<int>(u16(e))] = {type, static_cast<double>(count), size <= 4 ? e + 8 : start + u32(e + 8)};
    }
    return out;
  };
  const auto get = [](const Dir& d, int tag) -> const Entry* {
    auto it = d.find(tag);
    return it == d.end() ? nullptr : &it->second;
  };
  const auto rational = [&](I o) -> double {
    const I den = u32(o + 4);
    return den == 0 ? JS_NAN : static_cast<double>(u32(o)) / static_cast<double>(den);
  };
  const auto rationals = [&](const Entry* e, int n, std::vector<double>& out) {
    if (!e || (std::get<0>(*e) != 5 && std::get<0>(*e) != 10) || std::get<1>(*e) < n || std::get<2>(*e) + n * 8 > end) return false;
    for (int i = 0; i < n; i++) out.push_back(rational(std::get<2>(*e) + i * 8));
    return true;
  };
  const auto text = [&](const Entry* e) -> std::string {
    if (!e || std::get<0>(*e) != 2) return "";
    std::string s = ascii(b, std::get<2>(*e), std::min<I>(std::get<2>(*e) + static_cast<I>(std::get<1>(*e)), end));
    if (const size_t z = s.find('\0'); z != std::string::npos) s.erase(z);
    return s;
  };

  const Dir ifd0 = dir(u32(start + 4));
  const Entry* exifPtr = get(ifd0, 0x8769);
  const Dir exif = exifPtr ? dir(u32(std::get<2>(*exifPtr))) : Dir();
  std::string stamp = text(get(exif, 0x9003));
  if (stamp.empty()) stamp = text(get(exif, 0x9004));
  if (stamp.empty()) stamp = text(get(ifd0, 0x0132));
  static const std::regex stampRe(R"(^(\d{4}):(\d\d):(\d\d) (\d\d):(\d\d):(\d\d))");
  std::smatch t;
  if (std::regex_search(stamp, t, stampRe))
    m.time = utcMs(std::stoi(t[1]), std::stoi(t[2]) - 1, std::stoi(t[3]), std::stoi(t[4]), std::stoi(t[5]), std::stoi(t[6]));

  const Entry* gpsPtr = get(ifd0, 0x8825);
  if (!gpsPtr) return;
  const Dir gps = dir(u32(std::get<2>(*gpsPtr)));
  const auto dms = [&](const Entry* e) -> double {
    std::vector<double> r;
    return rationals(e, 3, r) ? r[0] + r[1] / 60 + r[2] / 3600 : JS_NAN;
  };
  const double lat = dms(get(gps, 2));
  const double lon = dms(get(gps, 4));
  if (std::isfinite(lat) && std::isfinite(lon) && !(lat == 0 && lon == 0)) {
    m.lat = fs::startsWith(toUpperAscii(text(get(gps, 1))), "S") ? -lat : lat;
    m.lon = fs::startsWith(toUpperAscii(text(get(gps, 3))), "W") ? -lon : lon;
  }
  // the pose of a panorama (XMP) describes the middle of the picture and wins wherever it stands in the file
  std::vector<double> dirn;
  if (rationals(get(gps, 17), 1, dirn) && std::isfinite(dirn[0]) && std::isnan(m.heading)) m.heading = std::fmod(std::fmod(dirn[0], 360.0) + 360, 360.0);
}

// ------------------------------------------------------------------------ XMP
std::string escapeRe(const std::string& s) {
  std::string out;
  for (char c : s) {
    if (std::string_view(".*+?^${}()|[]\\").find(c) != std::string_view::npos) out += '\\';
    out += c;
  }
  return out;
}

std::string xmpValue(const std::string& xmp, const std::string& name) {
  // attribute form  GPano:Foo="…"  or element form  <GPano:Foo>…</GPano:Foo>
  const std::string esc = escapeRe(name);
  std::smatch a;
  if (std::regex_search(xmp, a, std::regex(esc + R"(\s*=\s*(["'])(.*?)\1)"))) return trim(a[2].str());
  std::smatch e;
  if (std::regex_search(xmp, e, std::regex("<" + esc + R"([^>]*>\s*([^<]*?)\s*</)" + esc + ">"))) return trim(e[1].str());
  return "";
}

/** XMP writes positions as "51,15.3174N" or "51,15,19.04N". */
double xmpCoordinate(const std::string& v) {
  static const std::regex re(R"(^(\d+(?:\.\d+)?)(?:,(\d+(?:\.\d+)?))?(?:,(\d+(?:\.\d+)?))?\s*([NSEW])?$)", std::regex::icase);
  std::smatch m;
  const std::string s = trim(v);
  if (!std::regex_match(s, m, re)) return JS_NAN;
  const double deg = jsNumber(m[1].str()) + (m[2].matched ? jsNumber(m[2].str()) : 0) / 60 + (m[3].matched ? jsNumber(m[3].str()) : 0) / 3600;
  const std::string hemi = toUpperAscii(m[4].str());
  return hemi == "S" || hemi == "W" ? -deg : deg;
}

void readXmp(const std::string& xmp, ImageMeta& m) {
  const std::string projection = toLowerAscii(xmpValue(xmp, "GPano:ProjectionType"));
  if (!projection.empty()) m.pano = projection == "equirectangular";
  if (m.pano.value_or(false)) {
    // a cropped photo sphere (a strip of the horizon) is no full panorama
    const double full = numberOf(xmpValue(xmp, "GPano:FullPanoWidthPixels"));
    const double crop = numberOf(xmpValue(xmp, "GPano:CroppedAreaImageWidthPixels"));
    if (full > 0 && crop > 0 && crop < full * 0.95) m.pano = false;
  }
  const std::string pose = xmpValue(xmp, "GPano:PoseHeadingDegrees");
  if (!pose.empty() && std::isfinite(numberOf(pose))) m.heading = std::fmod(std::fmod(numberOf(pose), 360.0) + 360, 360.0);
  if (std::isnan(m.lat)) {
    const double lat = xmpCoordinate(xmpValue(xmp, "exif:GPSLatitude"));
    const double lon = xmpCoordinate(xmpValue(xmp, "exif:GPSLongitude"));
    if (std::isfinite(lat) && std::isfinite(lon)) {
      m.lat = lat;
      m.lon = lon;
    }
  }
  if (std::isnan(m.time)) {
    std::string d = xmpValue(xmp, "GPano:FirstPhotoDate");
    if (d.empty()) d = xmpValue(xmp, "xmp:CreateDate");
    if (d.empty()) d = xmpValue(xmp, "exif:DateTimeOriginal");
    const double t = parseDateMs(d);
    if (std::isfinite(t)) m.time = t;
  }
}

// ---------------------------------------------------------------------- files
const std::string_view XMP_JPEG{"http://ns.adobe.com/xap/1.0/\0", 29};

void readJpeg(const B& b, ImageMeta& m) {
  m.kind = "jpeg";
  I p = 2;
  while (p + 4 <= len(b)) {
    if (b[p] != 0xff) {
      p++;
      continue;
    }
    const int marker = b[p + 1];
    if (marker == 0xff) {
      p++;
      continue;
    }
    if (marker == 0xd8 || (marker >= 0xd0 && marker <= 0xd7) || marker == 0x01) {
      p += 2;
      continue;
    }
    if (marker == 0xda || marker == 0xd9) break;  // image data follows
    const I l = (b[p + 2] << 8) | b[p + 3];
    const I body = p + 4;
    const I end = std::min(p + 2 + l, len(b));
    if (marker == 0xe1) {
      if (startsWith(b, body, std::string_view("Exif\0\0", 6))) readExif(b, body + 6, end, m);
      else if (startsWith(b, body, XMP_JPEG)) readXmp(utf8(b, body + static_cast<I>(XMP_JPEG.size()), end), m);
    } else if (marker >= 0xc0 && marker <= 0xcf && marker != 0xc4 && marker != 0xc8 && marker != 0xcc && body + 5 <= len(b)) {
      m.height = (b[body + 1] << 8) | b[body + 2];
      m.width = (b[body + 3] << 8) | b[body + 4];
    }
    if (l < 2) break;
    p += 2 + l;
  }
}

void readPng(const B& b, ImageMeta& m) {
  m.kind = "png";
  const auto u32 = [&b](I o) -> I { return static_cast<I>((uint32_t(b[o]) << 24) | (uint32_t(b[o + 1]) << 16) | (uint32_t(b[o + 2]) << 8) | uint32_t(b[o + 3])); };
  I p = 8;
  while (p + 12 <= len(b)) {
    const I l = u32(p);
    const std::string type = ascii(b, p + 4, p + 8);
    const I body = p + 8;
    const I end = std::min(body + l, len(b));
    if (type == "IHDR" && body + 8 <= len(b)) {
      m.width = static_cast<double>(u32(body));
      m.height = static_cast<double>(u32(body + 4));
    } else if (type == "eXIf") readExif(b, body, end, m);
    else if (type == "iTXt" && startsWith(b, body, std::string_view("XML:com.adobe.xmp\0", 18))) {
      // keyword\0 compression flag, method, language\0, translated keyword\0, text
      I q = body + 18;
      const bool compressed = q < len(b) && b[q] == 1;
      q += 2;
      while (q < end && b[q] != 0) q++;
      q++;
      while (q < end && b[q] != 0) q++;
      q++;
      if (!compressed && q < end) readXmp(utf8(b, q, end), m);
    } else if (type == "IDAT" || type == "IEND") break;
    p = body + l + 4;
  }
}

void readWebp(const B& b, ImageMeta& m) {
  m.kind = "webp";
  const auto u32 = [&b](I o) -> I { return static_cast<I>(uint32_t(b[o]) | (uint32_t(b[o + 1]) << 8) | (uint32_t(b[o + 2]) << 16) | (uint32_t(b[o + 3]) << 24)); };
  I p = 12;
  while (p + 8 <= len(b)) {
    const std::string type = ascii(b, p, p + 4);
    const I l = u32(p + 4);
    const I body = p + 8;
    const I end = std::min(body + l, len(b));
    if (type == "VP8X" && body + 10 <= len(b)) {
      m.width = 1 + (b[body + 4] | (b[body + 5] << 8) | (b[body + 6] << 16));
      m.height = 1 + (b[body + 7] | (b[body + 8] << 8) | (b[body + 9] << 16));
    } else if (type == "VP8 " && m.width == 0 && body + 10 <= len(b) && b[body + 3] == 0x9d && b[body + 4] == 0x01 && b[body + 5] == 0x2a) {
      m.width = (b[body + 6] | (b[body + 7] << 8)) & 0x3fff;
      m.height = (b[body + 8] | (b[body + 9] << 8)) & 0x3fff;
    } else if (type == "VP8L" && m.width == 0 && body + 5 <= len(b) && b[body] == 0x2f) {
      const I bits = u32(body + 1);
      m.width = 1 + (bits & 0x3fff);
      m.height = 1 + ((bits >> 14) & 0x3fff);
    } else if (type == "EXIF") readExif(b, startsWith(b, body, std::string_view("Exif\0\0", 6)) ? body + 6 : body, end, m);
    else if (type == "XMP ") readXmp(utf8(b, body, end), m);
    p = body + l + (l & 1);
  }
}

}  // namespace

ImageMeta readImageMeta(const std::vector<uint8_t>& bytes) {
  ImageMeta m;
  try {
    if (bytes.size() > 3 && bytes[0] == 0xff && bytes[1] == 0xd8) readJpeg(bytes, m);
    else if (startsWith(bytes, 0, "\x89PNG\r\n\x1a\n")) readPng(bytes, m);
    else if (startsWith(bytes, 0, "RIFF") && startsWith(bytes, 8, "WEBP")) readWebp(bytes, m);
  } catch (...) {
    /* a damaged file simply tells less */
  }
  return m;
}

bool looksLikePanorama(const ImageMeta& meta) {
  if (meta.pano.has_value()) return *meta.pano;
  return meta.width >= 2000 && meta.height > 0 && std::fabs(meta.width / meta.height - 2) < 0.02;
}

}  // namespace fs
