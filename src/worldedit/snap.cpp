// SPDX-License-Identifier: AGPL-3.0-only
#include "worldedit/snap.h"

#include <algorithm>
#include <cmath>

#include "platform/json.h"

namespace fs::worldedit {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

std::string SnapSettings::toText() const {
  fs::Json j = fs::Json::makeObject();
  j.set("grid", fs::Json(grid));
  j.set("lines", fs::Json(lines));
  j.set("edges", fs::Json(edges));
  j.set("nodes", fs::Json(nodes));
  j.set("corners", fs::Json(corners));
  j.set("angle", fs::Json(angle));
  return j.stringify();
}

SnapSettings SnapSettings::fromText(const std::string& text) {
  SnapSettings s;
  fs::Json j;
  if (!fs::Json::parse(text, j) || !j.isObject()) return s;
  const double g = j.at("grid").asNum();
  if (std::isfinite(g) && g >= 0.0 && g <= 100.0) s.grid = g;
  const double a = j.at("angle").asNum();
  if (std::isfinite(a) && a >= 0.0 && a <= 90.0) s.angle = a;
  const auto flag = [&](const char* name, bool def) {
    if (!j.has(name)) return def;
    const auto& v = j.at(name);
    return v.isBool() ? v.boolean : def;
  };
  s.lines = flag("lines", s.lines);
  s.edges = flag("edges", s.edges);
  s.nodes = flag("nodes", s.nodes);
  s.corners = flag("corners", s.corners);
  return s;
}

Snapped snapPlace(
    const SnapSettings& s,
    double x,
    double z,
    double reach,
    const std::vector<double>& corners,
    const std::vector<double>& before,
    const SnapHooks* hooks) {
  Snapped out;
  out.x = x;
  out.z = z;
  if (!s.any() || !std::isfinite(x) || !std::isfinite(z)) return out;

  const double r = (reach > 0.0) ? reach : 1.0;

  // 1. Host-supplied discrete node (junction / structural joint)
  if (s.nodes && hooks && hooks->nearestNode) {
    if (const auto pt = hooks->nearestNode(x, z, r)) {
      if (std::hypot(pt->x - x, pt->z - z) <= r) {
        out.x = pt->x;
        out.z = pt->z;
        out.to = "node";
        return out;
      }
    }
  }

  // 2. Existing outline corner
  if (s.corners) {
    double best = r;
    for (std::size_t i = 0; i + 1 < corners.size(); i += 2) {
      const double d = std::hypot(corners[i] - x, corners[i + 1] - z);
      if (d <= best && d > 1e-6) {
        best = d;
        out.x = corners[i];
        out.z = corners[i + 1];
        out.to = "corner";
      }
    }
    if (*out.to) return out;
  }

  // 3. Host-supplied centerline / offset edge
  if ((s.lines || s.edges) && hooks && hooks->nearbySegments) {
    const auto segs = hooks->nearbySegments(x, z, r);
    double bestLine = r;
    double bestEdge = r;
    double lx = 0.0, lz = 0.0;
    double ex = 0.0, ez = 0.0;
    bool hitLine = false;
    bool hitEdge = false;

    for (const auto& seg : segs) {
      const double dx = seg.bx - seg.ax;
      const double dz = seg.bz - seg.az;
      const double len = std::hypot(dx, dz);
      if (!(len > 1e-9)) continue;
      const double ux = dx / len;
      const double uz = dz / len;
      const double t = std::clamp(((x - seg.ax) * ux + (z - seg.az) * uz) / len, 0.0, 1.0);
      const double px = seg.ax + dx * t;
      const double pz = seg.az + dz * t;
      const double dLine = std::hypot(px - x, pz - z);
      if (s.lines && dLine <= bestLine) {
        bestLine = dLine;
        lx = px;
        lz = pz;
        hitLine = true;
      }
      if (s.edges && seg.halfWidth > 0.0) {
        const double nx = -uz;
        const double nz = ux;
        for (const double side : {-1.0, 1.0}) {
          const double epx = px + nx * seg.halfWidth * side;
          const double epz = pz + nz * seg.halfWidth * side;
          const double dEdge = std::hypot(epx - x, epz - z);
          if (dEdge <= bestEdge) {
            bestEdge = dEdge;
            ex = epx;
            ez = epz;
            hitEdge = true;
          }
        }
      }
    }

    if (hitLine) {
      out.x = lx;
      out.z = lz;
      out.to = "line";
      return out;
    }
    if (hitEdge) {
      out.x = ex;
      out.z = ez;
      out.to = "edge";
      return out;
    }
  }

  // 4. Angular step from previous polyline vertex
  if (s.angle > 0.0 && before.size() >= 2) {
    const double ox = before[before.size() - 2];
    const double oz = before[before.size() - 1];
    const double vx = x - ox;
    const double vz = z - oz;
    const double dist = std::hypot(vx, vz);
    if (dist > 1e-6) {
      double refAngle = -0.5 * kPi;  // North (-Z)
      if (before.size() >= 4) {
        const double px = before[before.size() - 4];
        const double pz = before[before.size() - 3];
        if (std::hypot(ox - px, oz - pz) > 1e-6) {
          refAngle = std::atan2(oz - pz, ox - px);
        }
      }
      const double stepRad = s.angle * (kPi / 180.0);
      const double rel = std::atan2(vz, vx) - refAngle;
      const double snappedRel = std::round(rel / stepRad) * stepRad;
      const double finalAngle = refAngle + snappedRel;
      out.x = ox + std::cos(finalAngle) * dist;
      out.z = oz + std::sin(finalAngle) * dist;
      out.to = "angle";
      return out;
    }
  }

  // 5. Horizontal Cartesian grid
  if (s.grid > 0.0) {
    out.x = std::round(x / s.grid) * s.grid;
    out.z = std::round(z / s.grid) * s.grid;
    out.to = "grid";
  }

  return out;
}

double snapElevation(double y, double step) noexcept {
  if (!std::isfinite(y) || !(step > 0.0)) return y;
  return std::round(y / step) * step;
}

}  // namespace fs::worldedit
