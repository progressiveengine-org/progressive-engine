// SPDX-License-Identifier: AGPL-3.0-only
#include "engine/menucam.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace fs {

namespace {

constexpr double TWO_PI = 2.0 * std::numbers::pi;

double wrapTwoPi(double a) {
  a = std::fmod(a, TWO_PI);
  if (a < 0.0) a += TWO_PI;
  return a;
}

double angleDiff(double a, double b) {
  double d = std::fmod(a - b + std::numbers::pi, TWO_PI);
  if (d < 0.0) d += TWO_PI;
  return d - std::numbers::pi;
}

bool pointInPoly2D(double x, double z, const std::vector<double>& ring) {
  const size_t n = ring.size() / 2;
  if (n < 3) return false;
  bool inside = false;
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const double xi = ring[i * 2], zi = ring[i * 2 + 1];
    const double xj = ring[j * 2], zj = ring[j * 2 + 1];
    if ((zi > z) != (zj > z) && x < ((xj - xi) * (z - zi)) / (zj - zi) + xi) inside = !inside;
  }
  return inside;
}

double distSqPointSeg2D(double px, double pz, double ax, double az, double bx, double bz) {
  const double dx = bx - ax, dz = bz - az;
  const double l2 = dx * dx + dz * dz;
  const double t = l2 > 1e-9 ? std::clamp(((px - ax) * dx + (pz - az) * dz) / l2, 0.0, 1.0) : 0.0;
  const double qx = ax + dx * t - px;
  const double qz = az + dz * t - pz;
  return qx * qx + qz * qz;
}

/** 2D segment intersection parameter `tHit` along P0->P1 in [0..1] with segment A->B; returns false if none. */
bool segIntersect2D(double x0, double z0, double x1, double z1,
                    double ax, double az, double bx, double bz, double& tHit) {
  const double rX = x1 - x0, rZ = z1 - z0;
  const double sX = bx - ax, sZ = bz - az;
  const double denom = rX * sZ - rZ * sX;
  if (std::fabs(denom) < 1e-10) return false;
  const double qpx = ax - x0, qpz = az - z0;
  const double t = (qpx * sZ - qpz * sX) / denom;
  const double u = (qpx * rZ - qpz * rX) / denom;
  if (t >= 0.02 && t <= 0.96 && u >= 0.0 && u <= 1.0) {
    tHit = t;
    return true;
  }
  return false;
}

/** Test if 3D segment P0->P1 intersects an extruded building polygon prism [baseY..topY]. */
bool segHitsBuilding(const Vector3& p0, const Vector3& p1, const MenuCamObstacles::BuildingPrism& b) {
  const double sMinX = std::min(p0.x, p1.x), sMaxX = std::max(p0.x, p1.x);
  const double sMinZ = std::min(p0.z, p1.z), sMaxZ = std::max(p0.z, p1.z);
  const double sMinY = std::min(p0.y, p1.y), sMaxY = std::max(p0.y, p1.y);
  if (sMaxX < b.minX || sMinX > b.maxX || sMaxZ < b.minZ || sMinZ > b.maxZ) return false;
  if (sMaxY < b.baseY || sMinY > b.topY) return false;

  const size_t n = b.ring.size() / 2;
  if (n < 3) return false;
  // Check vertical walls of the extruded footprint
  for (size_t i = 0; i < n; ++i) {
    const size_t j = (i + 1) % n;
    double tHit = 0.0;
    if (segIntersect2D(p0.x, p0.z, p1.x, p1.z,
                       b.ring[i * 2], b.ring[i * 2 + 1], b.ring[j * 2], b.ring[j * 2 + 1], tHit)) {
      const double yAt = p0.y + (p1.y - p0.y) * tHit;
      if (yAt >= b.baseY - 0.5 && yAt <= b.topY) return true;
    }
  }
  // Check roof plane crossing (e.g. descending ray clipping through a building roof)
  const double dy = p1.y - p0.y;
  if (std::fabs(dy) > 1e-6) {
    const double tRoof = (b.topY - p0.y) / dy;
    if (tRoof >= 0.02 && tRoof <= 0.96) {
      const double rx = p0.x + (p1.x - p0.x) * tRoof;
      const double rz = p0.z + (p1.z - p0.z) * tRoof;
      if (rx >= b.minX && rx <= b.maxX && rz >= b.minZ && rz <= b.maxZ && pointInPoly2D(rx, rz, b.ring)) {
        return true;
      }
    }
  }
  // Midpoint inside footprint at wall height (covers camera starting right next to / over a roof)
  const double mx = 0.5 * (p0.x + p1.x), my = 0.5 * (p0.y + p1.y), mz = 0.5 * (p0.z + p1.z);
  if (my >= b.baseY && my <= b.topY && mx >= b.minX && mx <= b.maxX && mz >= b.minZ && mz <= b.maxZ &&
      pointInPoly2D(mx, mz, b.ring)) {
    return true;
  }
  return false;
}

/** Check how heavily a 3D segment P0->P1 passes through a tree crown/trunk [0 = clear, 1 = deep occlusion]. */
double segTreeOcclusion(const Vector3& p0, const Vector3& p1, const MenuCamObstacles::TreeVol& tr) {
  const double dx = p1.x - p0.x, dy = p1.y - p0.y, dz = p1.z - p0.z;
  const double len2 = dx * dx + dy * dy + dz * dz;
  if (len2 < 1e-6) return 0.0;
  const double h = std::max(1.5, tr.topY - tr.baseY);
  const double cy = tr.baseY + h * 0.58;
  const double t = std::clamp(((tr.x - p0.x) * dx + (cy - p0.y) * dy + (tr.z - p0.z) * dz) / len2, 0.04, 0.94);
  const double qx = p0.x + dx * t;
  const double qy = p0.y + dy * t;
  const double qz = p0.z + dz * t;
  if (qy < tr.baseY - 0.4 || qy > tr.topY + 0.8) return 0.0;
  const double fracY = std::clamp((qy - tr.baseY) / h, 0.0, 1.0);
  // Narrow trunk near ground, full lush crown above 24% height
  const double effR = (fracY < 0.24) ? std::max(0.65, tr.crownR * 0.30)
                                     : tr.crownR * (0.72 + 0.35 * std::sin(std::clamp((fracY - 0.24) / 0.76, 0.0, 1.0) * std::numbers::pi));
  const double horiz = std::hypot(qx - tr.x, qz - tr.z);
  if (horiz >= effR + 0.5) return 0.0;
  const double depth = std::clamp((effR + 0.5 - horiz) / std::max(0.8, effR * 0.75), 0.0, 1.0);
  return depth * (fracY < 0.24 ? 0.65 : 0.92);
}

/** Hero angle bonus relative to vehicle heading yaw: favours front 3/4 views over dead rear/head-on. */
double heroAngleBonus(double camAzimuth, double vehicleYaw) {
  // Vehicle forward vector in DriveSim: (-sin(yaw), -cos(yaw)); azimuth of front = atan2(-cos(yaw), -sin(yaw))
  const double frontAz = std::atan2(-std::cos(vehicleYaw), -std::sin(vehicleYaw));
  const double rel = std::fabs(angleDiff(camAzimuth, frontAz));  // 0 = directly in front, pi = directly behind
  // Peak around 35°–65° (classic 3/4 front hero showcase angle), mild dip straight ahead/behind
  const double frontHalf = std::cos(rel);  // +1 front, -1 rear
  const double threeQuarter = 1.0 - std::fabs(rel - 0.90) / std::numbers::pi;
  return 0.05 * frontHalf + 0.07 * std::clamp(threeQuarter, 0.0, 1.0);
}

}  // namespace

void SmartMenuCam::reset() {
  analyzed_ = false;
  boundedArc_ = false;
  arcStart_ = 0.0;
  arcEnd_ = TWO_PI;
  clearSpanRad_ = TWO_PI;
  hasSmoothed_ = false;
}

bool SmartMenuCam::pointBlocked(double x, double y, double z, const MenuCamObstacles& obs, double margin) {
  if (obs.terrainY) {
    const double gy = obs.terrainY(x, z);
    if (!std::isnan(gy) && y < gy + 1.4) return true;
  }
  const double m2 = margin * margin;
  for (const auto& b : obs.buildings) {
    if (x < b.minX - margin || x > b.maxX + margin || z < b.minZ - margin || z > b.maxZ + margin) continue;
    if (y < b.baseY - 1.0 || y > b.topY + margin) continue;
    if (pointInPoly2D(x, z, b.ring)) return true;
    const size_t n = b.ring.size() / 2;
    for (size_t i = 0; i < n; ++i) {
      const size_t j = (i + 1) % n;
      if (distSqPointSeg2D(x, z, b.ring[i * 2], b.ring[i * 2 + 1], b.ring[j * 2], b.ring[j * 2 + 1]) <= m2) return true;
    }
  }
  for (const auto& w : obs.walls) {
    if (y < w.y0 - 0.6 || y > w.y1 + margin) continue;
    if (distSqPointSeg2D(x, z, w.x1, w.z1, w.x2, w.z2) <= m2) return true;
  }
  for (const auto& tr : obs.trees) {
    if (y < tr.baseY - 0.4 || y > tr.topY + 1.0) continue;
    const double h = std::max(1.5, tr.topY - tr.baseY);
    const double fracY = std::clamp((y - tr.baseY) / h, 0.0, 1.0);
    const double effR = (fracY < 0.22 ? std::max(0.7, tr.crownR * 0.35) : tr.crownR) + margin * 0.65;
    if (std::hypot(x - tr.x, z - tr.z) <= effR) return true;
  }
  return false;
}

double SmartMenuCam::sightlineScore(const Vector3& camPos, const Vector3& anchor, const MenuCamObstacles& obs) {
  // Hard occlusion: building footprint prism or landmark wall completely hides the vehicle.
  for (const auto& b : obs.buildings) {
    if (segHitsBuilding(camPos, anchor, b)) return 0.0;
  }
  for (const auto& w : obs.walls) {
    double tHit = 0.0;
    if (segIntersect2D(camPos.x, camPos.z, anchor.x, anchor.z, w.x1, w.z1, w.x2, w.z2, tHit)) {
      const double yAt = camPos.y + (anchor.y - camPos.y) * tHit;
      if (yAt >= w.y0 - 0.4 && yAt <= w.y1 + 0.4) return 0.0;
    }
  }
  // Terrain crest occlusion check along 3 interior points
  if (obs.terrainY) {
    for (double f : {0.25, 0.50, 0.75}) {
      const double rx = camPos.x + (anchor.x - camPos.x) * f;
      const double ry = camPos.y + (anchor.y - camPos.y) * f;
      const double rz = camPos.z + (anchor.z - camPos.z) * f;
      const double gy = obs.terrainY(rx, rz);
      if (!std::isnan(gy) && ry < gy + 0.35) return 0.0;
    }
  }
  // Soft-to-hard foliage occlusion from trees
  double vis = 1.0;
  for (const auto& tr : obs.trees) {
    const double occ = segTreeOcclusion(camPos, anchor, tr);
    if (occ > 0.0) {
      vis *= (1.0 - occ);
      if (vis <= 0.05) return 0.0;
    }
  }
  return std::clamp(vis, 0.0, 1.0);
}

void SmartMenuCam::analyze(const MenuCamTarget& target, const MenuCamObstacles& obs, double nowTime) {
  const double baseDist = std::max(3.5, target.dist);
  const double baseRise = std::max(1.2, target.rise);

  // Build weighted anchor list (center + optional front/rear consist endpoints for long trams/trucks)
  struct WeightedAnchor {
    Vector3 pt;
    double w;
  };
  std::vector<WeightedAnchor> anchors;
  if (target.anchors.empty()) {
    anchors.push_back({target.center, 1.0});
  } else {
    const double eachW = 1.0 / static_cast<double>(target.anchors.size());
    for (const Vector3& a : target.anchors) anchors.push_back({a, eachW});
  }

  // Candidate framing offsets tried per azimuth (preferring ideal distance/rise first, then clean pull-in or elevation).
  struct Variant {
    double distMul;
    double riseMul;
    double riseAdd;
    double penalty;
  };
  constexpr std::array<Variant, 5> kVariants = {{
      {1.00, 1.00, 0.0, 0.00},
      {0.82, 1.06, 0.7, 0.04},
      {0.66, 1.18, 1.4, 0.10},
      {1.04, 1.55, 3.4, 0.12},
      {0.54, 1.30, 2.0, 0.18},
  }};

  int goodCount = 0;
  int longestBlocked = 0;
  int curBlocked = 0;

  for (int i = 0; i < NUM_SAMPLES; ++i) {
    const double ang = (TWO_PI * i) / static_cast<double>(NUM_SAMPLES);
    const double ca = std::cos(ang), sa = std::sin(ang);
    Sample best;
    best.score = -1.0;
    best.vis = 0.0;
    best.dist = baseDist;
    best.rise = baseRise;
    best.clear = false;

    for (const Variant& v : kVariants) {
      const double d = std::max(3.2, baseDist * v.distMul);
      double py = target.center.y + baseRise * v.riseMul + v.riseAdd;
      const double px = target.center.x + ca * d;
      const double pz = target.center.z + sa * d;
      if (obs.terrainY) {
        const double gy = obs.terrainY(px, pz);
        if (!std::isnan(gy)) py = std::max(py, gy + 1.8);
      }
      const bool blocked = pointBlocked(px, py, pz, obs, 1.6);
      const Vector3 camPos(px, py, pz);

      const double centerVis = sightlineScore(camPos, target.center, obs);
      double visSum = 0.0;
      double minVis = 1.0;
      for (const WeightedAnchor& wa : anchors) {
        const double sv = sightlineScore(camPos, wa.pt, obs);
        visSum += sv * wa.w;
        minVis = std::min(minVis, sv);
      }
      // Weight the vehicle center strongly while still preferring full-consist views (so a long tram
      // whose rear sits under a ZOB station canopy still gets a clean open-plaza sweep instead of stalling).
      const double vis = 0.45 * centerVis + 0.40 * visSum + 0.15 * minVis;
      const double score = (blocked ? (vis * 0.15 - 0.5) : vis) - v.penalty;
      if (score > best.score) {
        best.score = score;
        best.vis = vis;
        best.dist = d;
        best.rise = py - target.center.y;
        best.clear = !blocked && centerVis >= 0.72 && vis >= 0.68;
      }
      if (!blocked && centerVis >= 0.96 && vis >= 0.96 && v.penalty <= 0.01) break;  // primary ideal ring is completely clear
    }
    ring_[static_cast<size_t>(i)] = best;
    if (best.clear) {
      ++goodCount;
      curBlocked = 0;
    } else {
      ++curBlocked;
      longestBlocked = std::max(longestBlocked, curBlocked);
    }
  }
  // Check wrap-around blocked run length
  if (!ring_[0].clear && !ring_[NUM_SAMPLES - 1].clear) {
    int wrapRun = 0;
    for (int i = 0; i < NUM_SAMPLES && !ring_[static_cast<size_t>(i)].clear; ++i) ++wrapRun;
    for (int i = NUM_SAMPLES - 1; i >= 0 && !ring_[static_cast<size_t>(i)].clear; --i) ++wrapRun;
    longestBlocked = std::max(longestBlocked, std::min(wrapRun, NUM_SAMPLES));
  }

  const double stepRad = TWO_PI / static_cast<double>(NUM_SAMPLES);

  // Case A: Open surroundings (nearly full 360° clear, no blocked sector > 15°) -> continuous 360° orbit!
  if (goodCount >= NUM_SAMPLES - 2 && longestBlocked <= 2) {
    boundedArc_ = false;
    arcStart_ = 0.0;
    arcEnd_ = TWO_PI;
    clearSpanRad_ = TWO_PI;
    analyzed_ = true;
    return;
  }

  // Case B: Partially obstructed (e.g. Baunatal ZOB station buildings / canopies / trees) -> find best open arc!
  // Smooth tiny 1-sample isolated glitches only when flanked by clear samples on both sides AND vis >= 0.55.
  std::array<bool, NUM_SAMPLES> open{};
  for (int i = 0; i < NUM_SAMPLES; ++i) open[static_cast<size_t>(i)] = ring_[static_cast<size_t>(i)].clear;

  int bestStart = -1, bestLen = 0;
  double bestArcVal = -1e9;
  for (int i = 0; i < NUM_SAMPLES; ++i) {
    if (!open[static_cast<size_t>(i)]) continue;
    const int prev = (i + NUM_SAMPLES - 1) % NUM_SAMPLES;
    if (open[static_cast<size_t>(prev)]) continue;  // start only at beginning of a contiguous run
    int len = 0;
    double scoreSum = 0.0;
    double heroMax = -1.0;
    while (len < NUM_SAMPLES && open[static_cast<size_t>((i + len) % NUM_SAMPLES)]) {
      const int idx = (i + len) % NUM_SAMPLES;
      const double ang = idx * stepRad;
      scoreSum += std::max(0.0, ring_[static_cast<size_t>(idx)].score);
      heroMax = std::max(heroMax, heroAngleBonus(ang, target.yaw));
      ++len;
    }
    const double arcSpan = len * stepRad;
    const double val = arcSpan * 1.4 + (scoreSum / std::max(1, len)) * 1.2 + heroMax * 2.5;
    if (val > bestArcVal) {
      bestArcVal = val;
      bestStart = i;
      bestLen = len;
    }
  }

  if (bestStart >= 0 && bestLen >= 3) {
    // Trim 1 sample (~5°) safety cushion at each boundary of wide arcs so we stay comfortably clear of building/tree edges.
    const int trim = (bestLen >= 7) ? 1 : 0;
    const double sAng = (bestStart + trim) * stepRad;
    const double span = std::max(stepRad, (bestLen - 2 * trim) * stepRad);
    boundedArc_ = true;
    arcStart_ = sAng;
    arcEnd_ = sAng + span;
    clearSpanRad_ = span;
    // Start smoothly near the best hero-scored vantage inside this clear arc!
    int bestHeroIdx = bestStart + bestLen / 2;
    double bestHeroScore = -1e9;
    for (int k = trim; k <= bestLen - 1 - trim; ++k) {
      const int idx = (bestStart + k) % NUM_SAMPLES;
      const double ang = idx * stepRad;
      const double sc = ring_[static_cast<size_t>(idx)].score + heroAngleBonus(ang, target.yaw) * 2.0;
      if (sc > bestHeroScore) {
        bestHeroScore = sc;
        bestHeroIdx = bestStart + k;
      }
    }
    const double frac = std::clamp((bestHeroIdx * stepRad - arcStart_) / std::max(0.01, clearSpanRad_), 0.0, 1.0);
    // Solve 0.5 - 0.5*cos(phase) = frac -> phase = acos(1 - 2*frac)
    sweepInitPhase_ = std::acos(std::clamp(1.0 - 2.0 * frac, -1.0, 1.0));
    sweepOriginTime_ = nowTime;
    analyzed_ = true;
    return;
  }

  // Case C: Tightly enclosed spot (no wide clear sector) -> pick highest-scoring vantage and breathe softly around it.
  int bestIdx = 0;
  double bestSc = -1e9;
  for (int i = 0; i < NUM_SAMPLES; ++i) {
    const double ang = i * stepRad;
    const double sc = ring_[static_cast<size_t>(i)].score + heroAngleBonus(ang, target.yaw);
    if (sc > bestSc) {
      bestSc = sc;
      bestIdx = i;
    }
  }
  const double centerAng = bestIdx * stepRad;
  const double halfBreath = std::min(0.24, stepRad * 2.5);
  boundedArc_ = true;
  arcStart_ = centerAng - halfBreath;
  arcEnd_ = centerAng + halfBreath;
  clearSpanRad_ = 2.0 * halfBreath;
  sweepInitPhase_ = std::numbers::pi * 0.5;
  sweepOriginTime_ = nowTime;
  analyzed_ = true;
}

SmartMenuCam::Sample SmartMenuCam::sampleRing(double angle) const {
  const double a = wrapTwoPi(angle);
  const double f = (a / TWO_PI) * static_cast<double>(NUM_SAMPLES);
  const int i0 = static_cast<int>(std::floor(f)) % NUM_SAMPLES;
  const int i1 = (i0 + 1) % NUM_SAMPLES;
  const double t = f - std::floor(f);
  const Sample& s0 = ring_[static_cast<size_t>(i0)];
  const Sample& s1 = ring_[static_cast<size_t>(i1)];
  Sample out;
  out.score = s0.score + (s1.score - s0.score) * t;
  out.vis = s0.vis + (s1.vis - s0.vis) * t;
  out.dist = s0.dist + (s1.dist - s0.dist) * t;
  out.rise = s0.rise + (s1.rise - s0.rise) * t;
  out.clear = s0.clear && s1.clear;
  return out;
}

MenuCamPose SmartMenuCam::update(double time, double dt, const MenuCamTarget& target, const MenuCamObstacles& obs, double orbitSpeed) {
  if (!analyzed_) analyze(target, obs, time);

  double camAng = 0.0;
  if (!boundedArc_) {
    camAng = time * orbitSpeed + startAngle_;
  } else {
    // Graceful pendulum sweep across [arcStart_, arcEnd_] with constant peak angular speed `orbitSpeed`.
    const double span = std::max(0.12, clearSpanRad_);
    const double omega = (2.0 * std::max(0.03, orbitSpeed)) / span;
    const double phase = sweepInitPhase_ + (time - sweepOriginTime_) * omega;
    const double u = 0.5 - 0.5 * std::cos(phase);
    camAng = arcStart_ + u * span;
  }

  const Sample sp = sampleRing(camAng);
  const double dist = std::max(3.2, sp.dist);
  const double rise = sp.rise;
  Vector3 desiredPos(target.center.x + std::cos(camAng) * dist,
                     target.center.y + rise,
                     target.center.z + std::sin(camAng) * dist);
  if (obs.terrainY) {
    const double gy = obs.terrainY(desiredPos.x, desiredPos.z);
    if (!std::isnan(gy)) desiredPos.y = std::max(desiredPos.y, gy + 1.6);
  }
  // Safety guard: if an interpolated point between two samples grazes an obstacle, lift slightly or pull in softly.
  if (pointBlocked(desiredPos.x, desiredPos.y, desiredPos.z, obs, 1.1)) {
    const double dPull = std::max(3.2, dist * 0.80);
    const Vector3 pulled(target.center.x + std::cos(camAng) * dPull, desiredPos.y + 1.2,
                         target.center.z + std::sin(camAng) * dPull);
    if (!pointBlocked(pulled.x, pulled.y, pulled.z, obs, 1.0)) {
      desiredPos = pulled;
    } else {
      desiredPos.y += 3.5;
    }
  }

  const Vector3 desiredLook(target.center.x, target.center.y + target.aimOffsetY, target.center.z);
  if (!hasSmoothed_ || dt <= 0.0 || dt > 1.0) {
    smoothPos_ = desiredPos;
    smoothLook_ = desiredLook;
    smoothFov_ = target.fov;
    hasSmoothed_ = true;
  } else {
    const double alpha = 1.0 - std::exp(-dt * 4.2);
    smoothPos_.lerp(desiredPos, alpha);
    smoothLook_.lerp(desiredLook, alpha);
    smoothFov_ += (target.fov - smoothFov_) * alpha;
    // Keep smoothed position out of obstacles even while transitioning across newly streamed tiles.
    if (pointBlocked(smoothPos_.x, smoothPos_.y, smoothPos_.z, obs, 0.9)) {
      smoothPos_.lerp(desiredPos, 0.55);
    }
  }
  if (obs.terrainY) {
    const double gy = obs.terrainY(smoothPos_.x, smoothPos_.z);
    if (!std::isnan(gy)) smoothPos_.y = std::max(smoothPos_.y, gy + 1.4);
  }

  MenuCamPose out;
  out.position = smoothPos_;
  out.lookAt = smoothLook_;
  out.fov = smoothFov_;
  out.boundedArc = boundedArc_;
  out.clearSpanRad = clearSpanRad_;
  out.visibility = sp.vis;
  return out;
}

}  // namespace fs
