// SPDX-License-Identifier: AGPL-3.0-only
#include "core/config.h"
#include "geo/gpx.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

#include "core/date.h"
#include "platform/plat.h"

namespace fs {

namespace {

std::string xmlEscape(const std::string& s) {
  std::string out;
  out.reserve(s.size() + 8);
  for (char c : s) {
    switch (c) {
      case '&': out += "&amp;"; break;
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '"': out += "&quot;"; break;
      case '\'': out += "&apos;"; break;
      default:
        if (static_cast<unsigned char>(c) >= 0x20 || c == '\n' || c == '\r' || c == '\t') out.push_back(c);
        break;
    }
  }
  return out;
}

std::string xmlUnescape(const std::string& s) {
  std::string out;
  out.reserve(s.size());
  for (size_t i = 0; i < s.size(); i++) {
    if (s[i] == '&') {
      if (s.compare(i, 5, "&amp;") == 0) { out.push_back('&'); i += 4; continue; }
      if (s.compare(i, 4, "&lt;") == 0) { out.push_back('<'); i += 3; continue; }
      if (s.compare(i, 4, "&gt;") == 0) { out.push_back('>'); i += 3; continue; }
      if (s.compare(i, 6, "&quot;") == 0) { out.push_back('"'); i += 5; continue; }
      if (s.compare(i, 6, "&apos;") == 0) { out.push_back('\''); i += 5; continue; }
    }
    out.push_back(s[i]);
  }
  return out;
}

std::string isoUtc(double ms) {
  const DateFields f = utcFields(ms);
  char buf[40];
  std::snprintf(buf, sizeof buf, "%04d-%02d-%02dT%02d:%02d:%02d.%03dZ",
                f.year, f.month + 1, f.date, f.hours, f.minutes, f.seconds, f.milliseconds);
  return buf;
}

std::string fmtNum(double v, int prec) {
  if (!std::isfinite(v)) return "0";
  char buf[48];
  std::snprintf(buf, sizeof buf, "%.*f", prec, v);
  return buf;
}

std::string extractAttr(const std::string& tag, const std::string& name) {
  const std::string needle = name + "=";
  size_t pos = 0;
  while ((pos = tag.find(needle, pos)) != std::string::npos) {
    if (pos > 0 && !std::isspace(static_cast<unsigned char>(tag[pos - 1]))) {
      pos += needle.size();
      continue;
    }
    size_t i = pos + needle.size();
    if (i >= tag.size()) return "";
    const char q = tag[i];
    if (q != '"' && q != '\'') {
      pos = i;
      continue;
    }
    const size_t end = tag.find(q, i + 1);
    if (end == std::string::npos) return "";
    return xmlUnescape(tag.substr(i + 1, end - i - 1));
  }
  return "";
}

std::string extractChildText(const std::string& block, const std::string& tagName) {
  const std::string open = "<" + tagName;
  const std::string close = "</" + tagName + ">";
  const size_t a = block.find(open);
  if (a == std::string::npos) return "";
  const size_t gt = block.find('>', a + open.size());
  if (gt == std::string::npos || block[gt - 1] == '/') return "";
  const size_t b = block.find(close, gt + 1);
  if (b == std::string::npos) return "";
  return xmlUnescape(block.substr(gt + 1, b - gt - 1));
}

double parseIsoUtcMs(const std::string& iso) {
  int Y = 0, M = 0, D = 0, h = 0, m = 0, s = 0, ms = 0;
  if (std::sscanf(iso.c_str(), "%d-%d-%dT%d:%d:%d.%d", &Y, &M, &D, &h, &m, &s, &ms) >= 6) {
    return utcMs(Y, M - 1, D, h, m, s, ms);
  }
  if (std::sscanf(iso.c_str(), "%d-%d-%dT%d:%d:%d", &Y, &M, &D, &h, &m, &s) == 6) {
    return utcMs(Y, M - 1, D, h, m, s, 0);
  }
  return 0.0;
}

void parsePointTag(const std::string& openTag, const std::string& body, GpxTrackPoint& pt) {
  const std::string latS = extractAttr(openTag, "lat");
  const std::string lonS = extractAttr(openTag, "lon");
  pt.lat = std::atof(latS.c_str());
  pt.lon = std::atof(lonS.c_str());
  const std::string eleS = extractChildText(body, "ele");
  if (!eleS.empty()) {
    pt.ele = std::atof(eleS.c_str());
    pt.hasEle = std::isfinite(pt.ele);
  }
  const std::string timeS = extractChildText(body, "time");
  if (!timeS.empty()) pt.timeMs = parseIsoUtcMs(timeS);
  const std::string spdS = extractChildText(body, "drivesim:speed");
  if (!spdS.empty()) {
    pt.speedMs = std::atof(spdS.c_str());
    pt.hasSpeed = std::isfinite(pt.speedMs);
  }
  const std::string hdgS = extractChildText(body, "drivesim:heading");
  if (!hdgS.empty()) {
    pt.headingDeg = std::atof(hdgS.c_str());
    pt.hasHeading = std::isfinite(pt.headingDeg);
  }
  const std::string accS = extractChildText(body, "drivesim:accuracy");
  if (!accS.empty()) pt.accuracy = std::atof(accS.c_str());
}

}  // namespace

std::vector<GpxTrackPoint> gpxPointsFromWorldLine(
    const std::vector<float>& line,
    const std::function<std::pair<double, double>(double x, double z)>& latLon) {
  std::vector<GpxTrackPoint> out;
  if (!latLon) return out;
  out.reserve(line.size() / 2);
  for (size_t i = 0; i + 1 < line.size(); i += 2) {
    const auto [lat, lon] = latLon(static_cast<double>(line[i]), static_cast<double>(line[i + 1]));
    if (!std::isfinite(lat) || !std::isfinite(lon)) continue;
    GpxTrackPoint pt;
    pt.lat = lat;
    pt.lon = lon;
    out.push_back(pt);
  }
  return out;
}

std::vector<GpxTrackPoint> gpxPointsFromWorldLine(
    const std::vector<double>& line,
    const std::function<std::pair<double, double>(double x, double z)>& latLon) {
  std::vector<GpxTrackPoint> out;
  if (!latLon) return out;
  out.reserve(line.size() / 2);
  for (size_t i = 0; i + 1 < line.size(); i += 2) {
    const auto [lat, lon] = latLon(line[i], line[i + 1]);
    if (!std::isfinite(lat) || !std::isfinite(lon)) continue;
    GpxTrackPoint pt;
    pt.lat = lat;
    pt.lon = lon;
    out.push_back(pt);
  }
  return out;
}

std::string serializeGpx(const GpxDocument& doc) {
  std::ostringstream o;
  o << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
    << "<gpx version=\"1.1\" creator=\"" << PE_APP_TITLE << "\" "
    << "xmlns=\"http://www.topografix.com/GPX/1/1\" "
    << "xmlns:drivesim=\"https://drivesim.org/ns/gpx/1\">\n";

  o << "  <metadata>\n";
  if (!doc.name.empty()) o << "    <name>" << xmlEscape(doc.name) << "</name>\n";
  if (!doc.desc.empty()) o << "    <desc>" << xmlEscape(doc.desc) << "</desc>\n";
  if (doc.timeMs > 0) o << "    <time>" << isoUtc(doc.timeMs) << "</time>\n";
  o << "  </metadata>\n";

  for (const GpxWaypoint& w : doc.waypoints) {
    o << "  <wpt lat=\"" << fmtNum(w.lat, 7) << "\" lon=\"" << fmtNum(w.lon, 7) << "\">\n";
    if (w.hasEle) o << "    <ele>" << fmtNum(w.ele, 2) << "</ele>\n";
    if (!w.name.empty()) o << "    <name>" << xmlEscape(w.name) << "</name>\n";
    if (!w.desc.empty()) o << "    <desc>" << xmlEscape(w.desc) << "</desc>\n";
    o << "  </wpt>\n";
  }

  for (const GpxTrack& trk : doc.tracks) {
    o << "  <trk>\n";
    if (!trk.name.empty()) o << "    <name>" << xmlEscape(trk.name) << "</name>\n";
    if (!trk.desc.empty()) o << "    <desc>" << xmlEscape(trk.desc) << "</desc>\n";
    if (!trk.type.empty()) o << "    <type>" << xmlEscape(trk.type) << "</type>\n";
    o << "    <trkseg>\n";
    for (const GpxTrackPoint& p : trk.points) {
      o << "      <trkpt lat=\"" << fmtNum(p.lat, 7) << "\" lon=\"" << fmtNum(p.lon, 7) << "\">";
      const bool hasExt = p.hasSpeed || p.hasHeading || p.accuracy > 0 || p.hasImu;
      if (!p.hasEle && p.timeMs <= 0 && !hasExt) {
        o << "</trkpt>\n";
        continue;
      }
      o << "\n";
      if (p.hasEle) o << "        <ele>" << fmtNum(p.ele, 2) << "</ele>\n";
      if (p.timeMs > 0) o << "        <time>" << isoUtc(p.timeMs) << "</time>\n";
      if (p.accuracy > 0) o << "        <hdop>" << fmtNum(p.accuracy / 5.0, 2) << "</hdop>\n";
      if (hasExt) {
        o << "        <extensions>\n";
        if (p.accuracy > 0) o << "          <drivesim:accuracy>" << fmtNum(p.accuracy, 2) << "</drivesim:accuracy>\n";
        if (p.hasSpeed) o << "          <drivesim:speed>" << fmtNum(p.speedMs, 3) << "</drivesim:speed>\n";
        if (p.hasHeading) o << "          <drivesim:heading>" << fmtNum(p.headingDeg, 2) << "</drivesim:heading>\n";
        if (p.hasImu) {
          o << "          <drivesim:attitude pitch=\"" << fmtNum(p.pitchDeg, 2)
            << "\" roll=\"" << fmtNum(p.rollDeg, 2)
            << "\" yaw=\"" << fmtNum(p.yawDeg, 2)
            << "\" qx=\"" << fmtNum(p.qx, 4) << "\" qy=\"" << fmtNum(p.qy, 4)
            << "\" qz=\"" << fmtNum(p.qz, 4) << "\" qw=\"" << fmtNum(p.qw, 4) << "\"/>\n";
          o << "          <drivesim:accel ax=\"" << fmtNum(p.ax, 3) << "\" ay=\"" << fmtNum(p.ay, 3)
            << "\" az=\"" << fmtNum(p.az, 3) << "\" lax=\"" << fmtNum(p.lax, 3)
            << "\" lay=\"" << fmtNum(p.lay, 3) << "\" laz=\"" << fmtNum(p.laz, 3) << "\"/>\n";
          o << "          <drivesim:gyro gx=\"" << fmtNum(p.gx, 4) << "\" gy=\"" << fmtNum(p.gy, 4)
            << "\" gz=\"" << fmtNum(p.gz, 4) << "\"/>\n";
        }
        o << "        </extensions>\n";
      }
      o << "      </trkpt>\n";
    }
    o << "    </trkseg>\n";
    if (!trk.imuLog.empty()) {
      o << "    <extensions>\n";
      o << "      <drivesim:imuLog count=\"" << trk.imuLog.size() << "\">\n";
      for (const plat::ImuSample& s : trk.imuLog) {
        o << "        <drivesim:imu t=\"" << fmtNum(s.tMs, 0)
          << "\" ax=\"" << fmtNum(s.ax, 3) << "\" ay=\"" << fmtNum(s.ay, 3) << "\" az=\"" << fmtNum(s.az, 3)
          << "\" lax=\"" << fmtNum(s.lax, 3) << "\" lay=\"" << fmtNum(s.lay, 3) << "\" laz=\"" << fmtNum(s.laz, 3)
          << "\" gx=\"" << fmtNum(s.gx, 4) << "\" gy=\"" << fmtNum(s.gy, 4) << "\" gz=\"" << fmtNum(s.gz, 4)
          << "\" pitch=\"" << fmtNum(s.pitchDeg, 2) << "\" roll=\"" << fmtNum(s.rollDeg, 2) << "\" yaw=\"" << fmtNum(s.yawDeg, 2)
          << "\"/>\n";
      }
      o << "      </drivesim:imuLog>\n";
      o << "    </extensions>\n";
    }
    o << "  </trk>\n";
  }

  o << "</gpx>\n";
  return o.str();
}

GpxDocument parseGpx(const std::string& xml) {
  GpxDocument doc;
  // Metadata
  if (const size_t ma = xml.find("<metadata"); ma != std::string::npos) {
    const size_t mb = xml.find("</metadata>", ma);
    if (mb != std::string::npos) {
      const std::string meta = xml.substr(ma, mb - ma);
      doc.name = extractChildText(meta, "name");
      doc.desc = extractChildText(meta, "desc");
      const std::string ts = extractChildText(meta, "time");
      if (!ts.empty()) doc.timeMs = parseIsoUtcMs(ts);
    }
  }

  // Waypoints (<wpt ...>...</wpt>)
  size_t pos = 0;
  while ((pos = xml.find("<wpt", pos)) != std::string::npos) {
    const size_t gt = xml.find('>', pos);
    if (gt == std::string::npos) break;
    const std::string openTag = xml.substr(pos, gt - pos + 1);
    const bool selfClose = gt > pos && xml[gt - 1] == '/';
    size_t end = gt + 1;
    std::string body;
    if (!selfClose) {
      const size_t cl = xml.find("</wpt>", gt + 1);
      if (cl == std::string::npos) break;
      body = xml.substr(gt + 1, cl - gt - 1);
      end = cl + 6;
    }
    GpxWaypoint w;
    w.lat = std::atof(extractAttr(openTag, "lat").c_str());
    w.lon = std::atof(extractAttr(openTag, "lon").c_str());
    w.name = extractChildText(body, "name");
    w.desc = extractChildText(body, "desc");
    const std::string eleS = extractChildText(body, "ele");
    if (!eleS.empty()) {
      w.ele = std::atof(eleS.c_str());
      w.hasEle = std::isfinite(w.ele);
    }
    if (std::isfinite(w.lat) && std::isfinite(w.lon)) doc.waypoints.push_back(std::move(w));
    pos = end;
  }

  // Tracks (<trk>...</trk>)
  pos = 0;
  while ((pos = xml.find("<trk>", pos)) != std::string::npos || (pos = xml.find("<trk ", pos)) != std::string::npos) {
    const size_t cl = xml.find("</trk>", pos);
    if (cl == std::string::npos) break;
    const std::string block = xml.substr(pos, cl - pos);
    GpxTrack trk;
    trk.name = extractChildText(block, "name");
    trk.desc = extractChildText(block, "desc");
    trk.type = extractChildText(block, "type");
    size_t p = 0;
    while ((p = block.find("<trkpt", p)) != std::string::npos) {
      const size_t gt = block.find('>', p);
      if (gt == std::string::npos) break;
      const std::string openTag = block.substr(p, gt - p + 1);
      const bool selfClose = gt > p && block[gt - 1] == '/';
      size_t pEnd = gt + 1;
      std::string ptBody;
      if (!selfClose) {
        const size_t pcl = block.find("</trkpt>", gt + 1);
        if (pcl == std::string::npos) break;
        ptBody = block.substr(gt + 1, pcl - gt - 1);
        pEnd = pcl + 8;
      }
      GpxTrackPoint pt;
      parsePointTag(openTag, ptBody, pt);
      if (std::isfinite(pt.lat) && std::isfinite(pt.lon)) trk.points.push_back(pt);
      p = pEnd;
    }
    if (!trk.points.empty()) doc.tracks.push_back(std::move(trk));
    pos = cl + 6;
  }

  // Routes (<rte>...</rte>) converted into tracks if present
  pos = 0;
  while ((pos = xml.find("<rte>", pos)) != std::string::npos || (pos = xml.find("<rte ", pos)) != std::string::npos) {
    const size_t cl = xml.find("</rte>", pos);
    if (cl == std::string::npos) break;
    const std::string block = xml.substr(pos, cl - pos);
    GpxTrack trk;
    trk.name = extractChildText(block, "name");
    trk.desc = extractChildText(block, "desc");
    size_t p = 0;
    while ((p = block.find("<rtept", p)) != std::string::npos) {
      const size_t gt = block.find('>', p);
      if (gt == std::string::npos) break;
      const std::string openTag = block.substr(p, gt - p + 1);
      const bool selfClose = gt > p && block[gt - 1] == '/';
      size_t pEnd = gt + 1;
      std::string ptBody;
      if (!selfClose) {
        const size_t pcl = block.find("</rtept>", gt + 1);
        if (pcl == std::string::npos) break;
        ptBody = block.substr(gt + 1, pcl - gt - 1);
        pEnd = pcl + 8;
      }
      GpxTrackPoint pt;
      parsePointTag(openTag, ptBody, pt);
      if (std::isfinite(pt.lat) && std::isfinite(pt.lon)) trk.points.push_back(pt);
      p = pEnd;
    }
    if (!trk.points.empty()) doc.tracks.push_back(std::move(trk));
    pos = cl + 6;
  }

  return doc;
}

std::string gpxFileName(const std::string& baseTitle) {
  std::string out;
  out.reserve(baseTitle.size() + 8);
  bool lastDash = true;
  for (unsigned char c : baseTitle) {
    if (std::isalnum(c)) {
      out.push_back(static_cast<char>(std::tolower(c)));
      lastDash = false;
    } else if (!lastDash && (c == ' ' || c == '-' || c == '_' || c == '.' || c == '/')) {
      out.push_back('-');
      lastDash = true;
    }
  }
  while (!out.empty() && out.back() == '-') out.pop_back();
  if (out.empty()) out = std::string(PE_LOG_TAG) + "-route";
  if (out.size() < 4 || out.compare(out.size() - 4, 4, ".gpx") != 0) out += ".gpx";
  return out;
}

bool exportGpxFile(const std::string& baseTitle, const GpxDocument& doc, bool share) {
  const std::string xml = serializeGpx(doc);
  const Bytes bytes(xml.begin(), xml.end());
  const std::string name = gpxFileName(baseTitle);
  if (share && plat::canShareFiles()) return plat::shareFile(name, "application/gpx+xml", bytes);
  return plat::saveFile(name, "application/gpx+xml", bytes);
}

}  // namespace fs
