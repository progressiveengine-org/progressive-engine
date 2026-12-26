// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Standards-compliant GPX 1.1 exporter and parser for DriveSim 3.0.3.
 *
 * Exports any planned route, multi-day zone campaign, simulated driven tour, or
 * real-world recorded GPS + 3D IMU/accelerometer telemetry track to GPX 1.1 XML
 * (compatible with OsmAnd, Komoot, Garmin, Strava, Organic Maps, QGIS), and saves
 * or shares it via plat::saveFile / plat::shareFile.
 */
#pragma once

#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "platform/sensors.h"

namespace fs {

/** One waypoint exported as <wpt>. */
struct GpxWaypoint {
  double lat = 0;
  double lon = 0;
  std::string name;
  std::string desc;
  double ele = 0;
  bool hasEle = false;
};

/** One track point exported as <trkpt>, with optional real-world GPS + 3D IMU telemetry. */
struct GpxTrackPoint {
  double lat = 0;
  double lon = 0;
  double ele = 0;
  bool hasEle = false;
  double timeMs = 0;  // UTC epoch ms (0 = omit <time>)
  double accuracy = 0;
  double speedMs = 0;
  bool hasSpeed = false;
  double headingDeg = 0;
  bool hasHeading = false;
  // Optional 3D attitude + accelerometer + gyro snapshot at this fix
  bool hasImu = false;
  double ax = 0, ay = 0, az = 0;
  double lax = 0, lay = 0, laz = 0;
  double gx = 0, gy = 0, gz = 0;
  double pitchDeg = 0, rollDeg = 0, yawDeg = 0;
  double qx = 0, qy = 0, qz = 0, qw = 1;
  /** Whether this fix counts toward unique-street coverage (false when user paused counting). */
  bool counted = true;
  /** 3.0.8: True when this fix followed a rejected GPS teleport/jump (breaks polylines & excluded from distance). */
  bool teleport = false;
};

/** One track exported as <trk> (e.g. one day of a multi-day campaign or a recorded GPS session). */
struct GpxTrack {
  std::string name;
  std::string desc;
  std::string type;  // car | bicycle | foot | tram | motorcycle | bus
  std::vector<GpxTrackPoint> points;
  /** Optional high-rate IMU telemetry log attached inside <trk><extensions><drivesim:imuLog>. */
  std::vector<plat::ImuSample> imuLog;
};

/** Complete GPX 1.1 document model. */
struct GpxDocument {
  std::string name;
  std::string desc;
  double timeMs = 0;
  std::vector<GpxWaypoint> waypoints;
  std::vector<GpxTrack> tracks;
};

/** Convert a flat world-coordinate polyline [x0, z0, x1, z1, ...] into GPX track points using `latLon`. */
std::vector<GpxTrackPoint> gpxPointsFromWorldLine(
    const std::vector<float>& line,
    const std::function<std::pair<double, double>(double x, double z)>& latLon);

std::vector<GpxTrackPoint> gpxPointsFromWorldLine(
    const std::vector<double>& line,
    const std::function<std::pair<double, double>(double x, double z)>& latLon);

/** Serialize a GpxDocument to valid UTF-8 GPX 1.1 XML. */
std::string serializeGpx(const GpxDocument& doc);

/** Parse a GPX 1.1 XML file (reads <wpt>, <trk>/<trkseg>/<trkpt>, and <rte>/<rtept>). */
GpxDocument parseGpx(const std::string& xml);

/** Sanitize a title into a clean `.gpx` filename (ASCII-safe, ends with `.gpx`). */
std::string gpxFileName(const std::string& baseTitle);

/** Save (or share on Android when `share` is true) a GPX 1.1 document to the device filesystem. */
bool exportGpxFile(const std::string& baseTitle, const GpxDocument& doc, bool share = false);

}  // namespace fs
