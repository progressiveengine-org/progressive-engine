// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/reality/types.ts @ v1.7.7
#include "reality/types.h"

#include <algorithm>
#include <cmath>
#include <regex>

#include "core/date.h"
#include "platform/plat.h"

namespace fs {

std::string sourceName(const ImageSource& s) {
  if (s == "panoramax") return "Panoramax";
  if (s == "kartaview") return "KartaView";
  if (s == "mapillary") return "Mapillary";
  return "";
}

namespace {
constexpr double M_PER_DEG = 111320;
}

double metresBetween(double lat1, double lon1, double lat2, double lon2) {
  const double dy = (lat2 - lat1) * M_PER_DEG;
  const double dx = (lon2 - lon1) * M_PER_DEG * std::cos(((lat1 + lat2) / 2) * (M_PI / 180));
  return std::hypot(dx, dy);
}

std::array<double, 4> areaBox(const SearchArea& a) {
  const double dLat = a.radius / M_PER_DEG;
  const double dLon = a.radius / (M_PER_DEG * std::cos(a.lat * (M_PI / 180)));
  return {a.lon - dLon, a.lat - dLat, a.lon + dLon, a.lat + dLat};
}

double headingDiff(double a, double b) {
  const double d = std::fmod(std::fabs(a - b), 360.0);
  return d > 180 ? 360 - d : d;
}

std::vector<RankedImage> rankImages(const std::vector<StreetImagePtr>& images, double lat, double lon, double heading) {
  struct Scored {
    StreetImagePtr image;
    double dist, score;
  };
  std::vector<Scored> out;
  for (const StreetImagePtr& image : images) {
    if (!image || !image->located) continue;
    const double dist = metresBetween(lat, lon, image->lat, image->lon);
    double score = dist;
    if (image->pano) score -= 6;
    else if (std::isnan(image->heading) || std::isnan(heading)) score += 9;
    else score += std::min(headingDiff(image->heading, heading), 120.0) * 0.22;
    out.push_back({image, dist, score});
  }
  // (Array.prototype.sort is stable)
  std::stable_sort(out.begin(), out.end(), [](const Scored& p, const Scored& q) { return p.score < q.score; });
  std::vector<RankedImage> ranked;
  ranked.reserve(out.size());
  for (Scored& s : out) ranked.push_back({std::move(s.image), s.dist});
  return ranked;
}

double parseDateMs(const std::string& text) {
  static const std::regex re(R"(^\s*([+-]\d{6}|\d{4})(?:-(\d\d)(?:-(\d\d))?)?(?:[T ](\d\d):(\d\d)(?::(\d\d)(?:[.,](\d+))?)?\s*(Z|z|[+-]\d\d:?\d\d)?)?\s*$)");
  std::smatch m;
  if (!std::regex_match(text, m, re)) return JS_NAN;
  const int year = std::stoi(m[1].str());
  const int month = m[2].matched ? std::stoi(m[2].str()) : 1;
  const int day = m[3].matched ? std::stoi(m[3].str()) : 1;
  if (month < 1 || month > 12 || day < 1 || day > 31) return JS_NAN;
  const bool hasTime = m[4].matched;
  const int h = hasTime ? std::stoi(m[4].str()) : 0;
  const int mi = hasTime ? std::stoi(m[5].str()) : 0;
  const int s = m[6].matched ? std::stoi(m[6].str()) : 0;
  if (h > 24 || mi > 59 || s > 59) return JS_NAN;
  int ms = 0;
  if (m[7].matched) {
    std::string f = m[7].str().substr(0, 3);
    while (f.size() < 3) f += '0';
    ms = std::stoi(f);
  }
  double t = utcMs(year, month - 1, day, h, mi, s, ms);
  if (m[8].matched) {
    const std::string z = m[8].str();
    if (z != "Z" && z != "z") {
      const int sign = z[0] == '-' ? -1 : 1;
      const std::string digits = z.size() == 6 ? z.substr(1, 2) + z.substr(4, 2) : z.substr(1, 4);
      const int off = std::stoi(digits.substr(0, 2)) * 60 + std::stoi(digits.substr(2, 2));
      t -= sign * off * 60000.0;
    }
  } else if (hasTime) {
    // a moment without a zone is the device's local time (a date alone is UTC)
    t += plat::timezoneOffsetMin(t) * 60000.0;
  }
  return t;
}

}  // namespace fs
