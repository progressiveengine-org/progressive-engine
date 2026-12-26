// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/offroad.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "physics/vehicle/spec.h"

namespace fs {

namespace {

constexpr double PI_V = 3.14159265358979323846;

double hash2(int x, int z, uint32_t seed) {
  uint32_t h = static_cast<uint32_t>(x * 374761393 + z * 668265263) ^ seed;
  h = (h ^ (h >> 13)) * 1274126177u;
  return static_cast<double>((h ^ (h >> 16)) & 0xffffffu) / static_cast<double>(0x1000000u);
}

double smoothNoise(double x, double z, uint32_t seed) {
  const int ix = static_cast<int>(std::floor(x));
  const int iz = static_cast<int>(std::floor(z));
  const double fx = x - ix, fz = z - iz;
  const double ux = fx * fx * (3.0 - 2.0 * fx);
  const double uz = fz * fz * (3.0 - 2.0 * fz);
  const double a = hash2(ix, iz, seed);
  const double b = hash2(ix + 1, iz, seed);
  const double c = hash2(ix, iz + 1, seed);
  const double d = hash2(ix + 1, iz + 1, seed);
  return (a * (1.0 - ux) + b * ux) * (1.0 - uz) + (c * (1.0 - ux) + d * ux) * uz;
}

inline int floorDiv(int a, int b) {
  const int q = a / b;
  const int r = a % b;
  return (r != 0 && ((r < 0) != (b < 0))) ? (q - 1) : q;
}

inline int64_t packChunkKey(int cx, int cz) {
  return static_cast<int64_t>((static_cast<uint64_t>(static_cast<uint32_t>(cx)) << 32) |
                              static_cast<uint64_t>(static_cast<uint32_t>(cz)));
}

inline bool isSoftSurface(OffroadSurface s) {
  return s == OffroadSurface::Mud || s == OffroadSurface::DeepSwamp ||
         s == OffroadSurface::DeepSnow || s == OffroadSurface::Dirt ||
         s == OffroadSurface::RiverBed;
}

inline float baselineThicknessFor(OffroadSurface s) {
  switch (s) {
    case OffroadSurface::DeepSwamp: return 0.68f;
    case OffroadSurface::Mud: return 0.50f;
    case OffroadSurface::DeepSnow: return 0.44f;
    case OffroadSurface::RiverBed: return 0.18f;
    case OffroadSurface::Dirt: return 0.15f;
    case OffroadSurface::ThinIce:
    case OffroadSurface::ThickIce:
    case OffroadSurface::LogBridge:
      return 0.0f;
  }
  return 0.0f;
}

inline double surfaceViscosity(OffroadSurface s) {
  switch (s) {
    case OffroadSurface::DeepSwamp: return 1.55;
    case OffroadSurface::Mud: return 1.05;
    case OffroadSurface::DeepSnow: return 0.88;
    case OffroadSurface::RiverBed: return 0.45;
    case OffroadSurface::Dirt: return 0.34;
    default: return 0.0;
  }
}

void rotateByQuat(const std::array<double, 4>& q, double x, double y, double z,
                  double& ox, double& oy, double& oz) {
  const double qx = q[0], qy = q[1], qz = q[2], qw = q[3];
  const double ix = qw * x + qy * z - qz * y;
  const double iy = qw * y + qz * x - qx * z;
  const double iz = qw * z + qx * y - qy * x;
  const double iw = -qx * x - qy * y - qz * z;
  ox = ix * qw + iw * -qx + iy * -qz - iz * -qy;
  oy = iy * qw + iw * -qy + iz * -qx - ix * -qz;
  oz = iz * qw + iw * -qz + ix * -qy - iy * -qx;
}

VehicleSpec makeOffroadSpec(const std::string& name, double mass, double wb, double track, double wr, double travel, double cgH, double torqueScale, double lowRatio, double length, double width) {
  VehicleSpec s = COMPACT_CAR;
  s.name = name;
  s.mass = mass;
  s.inertia = {mass * 1.45, mass * 1.95, mass * 0.65};
  s.wheelbase = wb;
  s.track = track;
  s.cgHeight = cgH;
  s.cgToFront = wb * 0.47;
  s.wheelRadius = wr;
  s.wheelInertia = 2.4 * (wr / 0.36);
  s.springRate = {mass * 18.0, mass * 20.0};
  s.damperBump = {mass * 2.1, mass * 2.3};
  s.damperRebound = {mass * 2.8, mass * 3.0};
  s.antiRoll = {mass * 4.5, mass * 4.0};
  s.travel = travel;
  s.muPeak = 1.08;  // deep aggressive mud-terrain lugs
  s.slipRatioPeak = 0.18;
  s.slipAnglePeak = 0.22;
  s.rollingResistance = 0.022;
  s.torqueCurve = {
      {650, 260 * torqueScale}, {1200, 390 * torqueScale}, {1800, 480 * torqueScale}, {2400, 470 * torqueScale},
      {3200, 430 * torqueScale}, {4000, 370 * torqueScale}, {4600, 280 * torqueScale},
  };
  s.idleRpm = 680;
  s.limiterRpm = 4600;
  s.autoClutch = true;  // Heavy-duty off-road torque-converter / auto-clutch launch in mud & crawls
  s.stallRpm = 420;
  s.gearRatios = {4.35, 2.55, 1.62, 1.12, 0.82};
  s.reverseRatio = 4.10;
  s.finalDrive = 4.10;
  s.clutchTorque = 680 * torqueScale;
  s.brakeTorque = mass * 3.6;
  s.handbrakeTorque = mass * 2.4;
  s.maxWheelAngle = 0.64;
  s.dragArea = 1.35;
  s.rearDrive = true;
  s.awd = true;
  s.lowRangeRatio = lowRatio;
  s.length = length;
  s.width = width;
  return s;
}

const char* surfaceName(OffroadSurface s) {
  switch (s) {
    case OffroadSurface::Dirt: return "Dirt";
    case OffroadSurface::Mud: return "Deep Mud";
    case OffroadSurface::DeepSwamp: return "Swamp Bog";
    case OffroadSurface::DeepSnow: return "Deep Snow";
    case OffroadSurface::RiverBed: return "River Water";
    case OffroadSurface::ThinIce: return "Thin Ice!";
    case OffroadSurface::ThickIce: return "Thick Ice";
    case OffroadSurface::LogBridge: return "Log Bridge";
  }
  return "Off-Road";
}

// 2D convex polygon clipping against half-plane dot(P - origin, normal) >= margin
struct Pt2 {
  double x = 0.0, z = 0.0;
};

void clipConvexPoly(std::vector<Pt2>& poly, double ox, double oz, double nx, double nz, double margin) {
  if (poly.size() < 3) return;
  std::vector<Pt2> out;
  out.reserve(poly.size() + 2);
  auto dist = [&](const Pt2& p) { return (p.x - ox) * nx + (p.z - oz) * nz - margin; };
  for (size_t i = 0; i < poly.size(); i++) {
    const Pt2& a = poly[i];
    const Pt2& b = poly[(i + 1) % poly.size()];
    const double da = dist(a);
    const double db = dist(b);
    const bool inA = da >= 0.0;
    const bool inB = db >= 0.0;
    if (inA && inB) {
      out.push_back(b);
    } else if (inA && !inB) {
      const double denom = da - db;
      const double t = (std::abs(denom) > 1e-12) ? std::clamp(da / denom, 0.0, 1.0) : 0.5;
      out.push_back({a.x + (b.x - a.x) * t, a.z + (b.z - a.z) * t});
    } else if (!inA && inB) {
      const double denom = da - db;
      const double t = (std::abs(denom) > 1e-12) ? std::clamp(da / denom, 0.0, 1.0) : 0.5;
      out.push_back({a.x + (b.x - a.x) * t, a.z + (b.z - a.z) * t});
      out.push_back(b);
    }
  }
  poly.swap(out);
}

}  // namespace

const std::vector<OffroadRigDef>& offroadRigs() {
  static const auto* list = new std::vector<OffroadRigDef>{
      OffroadRigDef{
          .id = "offroad_4x4",
          .name = "Euro 4x4 Scout",
          .layout = OffroadDriveLayout::Wheeled4x4,
          .axles = 2,
          .winchForceN = 28000.0,
          .snorkelHeight = 1.68,
          .fuelCapacityL = 110.0,
          .paintHex = 0x5d7448,
          .spec = makeOffroadSpec("Euro 4x4 Scout", 2250, 2.85, 1.74, 0.44, 0.30, 0.72, 1.0, 2.45, 4.65, 1.94),
      },
      OffroadRigDef{
          .id = "offroad_6x6",
          .name = "Taiga 6x6 Timber Truck",
          .layout = OffroadDriveLayout::Wheeled6x6,
          .axles = 3,
          .winchForceN = 52000.0,
          .snorkelHeight = 2.35,
          .fuelCapacityL = 240.0,
          .paintHex = 0xb85e24,
          .spec = makeOffroadSpec("Taiga 6x6 Timber", 6800, 4.10, 2.12, 0.56, 0.34, 1.08, 2.55, 2.65, 7.20, 2.42),
      },
      OffroadRigDef{
          .id = "offroad_8x8",
          .name = "Arctic 8x8 Recovery",
          .layout = OffroadDriveLayout::Wheeled8x8,
          .axles = 4,
          .winchForceN = 82000.0,
          .snorkelHeight = 2.70,
          .fuelCapacityL = 360.0,
          .paintHex = 0x3b6796,
          .spec = makeOffroadSpec("Arctic 8x8 Recovery", 10400, 4.85, 2.30, 0.64, 0.38, 1.22, 3.85, 2.85, 8.60, 2.56),
      },
  };
  return *list;
}

const OffroadRigDef* findOffroadRig(const std::string& id) {
  for (const OffroadRigDef& r : offroadRigs())
    if (r.id == id) return &r;
  return &offroadRigs()[0];
}

const std::vector<std::string>& offroadMaps() {
  static const auto* v = new std::vector<std::string>{"mud_taiga", "swamp_crossing", "frozen_river"};
  return *v;
}

// ----------------------------------------------------------------------------- OffroadTerrain

OffroadTerrain::OffroadTerrain()
    : cells(static_cast<size_t>(GRID_N) * GRID_N),
      voxelCols(static_cast<size_t>(VOXEL_N) * VOXEL_N),
      voxelScratch_(static_cast<size_t>(VOXEL_N) * VOXEL_N) {}

double OffroadTerrain::trailCenterX(double zl) const {
  if (mapId == "swamp_crossing") return std::sin(zl * 0.045) * 18.0 + std::cos(zl * 0.022) * 8.0;
  if (mapId == "frozen_river") return std::sin(zl * 0.032) * 22.0;
  return std::sin(zl * 0.052) * 15.0 + std::sin(zl * 0.018) * 10.0;
}

float OffroadTerrain::trailMudWeight(double wx, double wz) const {
  if (mapId == "frozen_river") return 0.0f;
  const double xl = wx - originX;
  const double zl = wz - originZ;
  const double dTrail = std::abs(xl - trailCenterX(zl));
  const uint32_t seed = (mapId == "swamp_crossing") ? 2026u : 1011u;
  // Multi-octave organic trail shoulder variation (eliminates straight geometric corridor seams!)
  const double nA = smoothNoise(wx * 0.12 + 13.7, wz * 0.12 - 9.3, seed ^ 0x51f15e3u) - 0.5;
  const double nB = smoothNoise(wx * 0.36 - 4.1, wz * 0.36 + 19.2, seed ^ 0xa24b31u) - 0.5;
  const double edgeWarp = nA * 2.4 + nB * 0.95;

  if (mapId == "swamp_crossing") {
    const double bogSpan = (zl > -50.0 && zl < 46.0) ? 1.0 : 0.0;
    const double coreW = (bogSpan > 0.5) ? 6.2 : 3.2;
    const double outerW = (bogSpan > 0.5) ? 13.5 : 7.8;
    const double dEff = dTrail + edgeWarp;
    const double t = std::clamp((dEff - coreW) / std::max(0.5, outerW - coreW), 0.0, 1.0);
    return static_cast<float>(1.0 - t * t * (3.0 - 2.0 * t));
  }

  // "mud_taiga": rich 5.6 m wide core muddy logging track tapering organically over 4.2 m into forest floor & grass
  const double coreW = 2.8;
  const double outerW = 7.4;
  const double dEff = dTrail + edgeWarp;
  const double t = std::clamp((dEff - coreW) / (outerW - coreW), 0.0, 1.0);
  return static_cast<float>(1.0 - t * t * (3.0 - 2.0 * t));
}

void OffroadTerrain::markDirty(int gx, int gz) {
  const int x0 = std::max(0, gx - 2), x1 = std::min(GRID_N - 1, gx + 2);
  const int z0 = std::max(0, gz - 2), z1 = std::min(GRID_N - 1, gz + 2);
  if (!meshDirty) {
    dirtyX0 = x0; dirtyZ0 = z0; dirtyX1 = x1; dirtyZ1 = z1;
    meshDirty = true;
  } else {
    dirtyX0 = std::min(dirtyX0, x0); dirtyZ0 = std::min(dirtyZ0, z0);
    dirtyX1 = std::max(dirtyX1, x1); dirtyZ1 = std::max(dirtyZ1, z1);
  }
}

void OffroadTerrain::markVoxelDirty(int lx, int lz) {
  const int x0 = std::max(0, lx - 2), x1 = std::min(VOXEL_N - 1, lx + 2);
  const int z0 = std::max(0, lz - 2), z1 = std::min(VOXEL_N - 1, lz + 2);
  if (!voxelDirty) {
    voxelDirtyX0 = x0; voxelDirtyZ0 = z0; voxelDirtyX1 = x1; voxelDirtyZ1 = z1;
    voxelDirty = true;
  } else {
    voxelDirtyX0 = std::min(voxelDirtyX0, x0); voxelDirtyZ0 = std::min(voxelDirtyZ0, z0);
    voxelDirtyX1 = std::max(voxelDirtyX1, x1); voxelDirtyZ1 = std::max(voxelDirtyZ1, z1);
  }
}

void OffroadTerrain::generate(const std::string& map, double ox, double oy, double oz) {
  mapId = map;
  originX = ox;
  originY = oy;
  originZ = oz;
  anchors.clear();
  checkpoints.clear();
  stages.clear();
  voxelChunks.clear();
  lowTirePressureActive = false;
  iceSlabs.clear();
  iceSlabsDirty = true;
  chunkClock_ = 1;
  nextSlabId_ = 1;
  lastBellyPenetration = 0.0;
  lastBellyDragN = 0.0;
  lastHighCentered = false;
  lastWheelSinkage = {0.0f, 0.0f, 0.0f, 0.0f};
  lastWheelMudCoat = {0.0f, 0.0f, 0.0f, 0.0f};
  lastBodyMudCoat = 0.0f;

  const uint32_t seed = (map == "swamp_crossing") ? 2026u : (map == "frozen_river" ? 3033u : 1011u);

  for (int gz = 0; gz < GRID_N; gz++) {
    const double zl = (static_cast<double>(gz) - GRID_N * 0.5) * CELL_M;
    const double tx = trailCenterX(zl);
    for (int gx = 0; gx < GRID_N; gx++) {
      const double xl = (static_cast<double>(gx) - GRID_N * 0.5) * CELL_M;
      const double dTrail = std::abs(xl - tx);
      const double n1 = smoothNoise(xl * 0.045 + 10.0, zl * 0.045 + 10.0, seed);
      const double n2 = smoothNoise(xl * 0.14 + 33.0, zl * 0.14 + 33.0, seed ^ 0x9e3779b9u);

      Cell& c = cellAt(gx, gz);
      c.rutDepth = 0.0f;
      c.bermH = 0.0f;
      c.iceIntegrity = 1.0f;
      c.flowX = 0.0f;
      c.flowZ = 0.0f;
      c.waterY = static_cast<float>(oy - 10.0);

      // Gentle hills outside the trail
      const double bankLift = std::clamp((dTrail - 5.5) * 0.24, 0.0, 5.5) * (0.65 + 0.7 * n1);
      double h = oy + bankLift + (n1 - 0.5) * 1.4 + (n2 - 0.5) * 0.35;
      auto smooth01 = [](double a, double b, double x) {
        const double t = std::clamp((x - a) / std::max(1e-6, b - a), 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
      };

      if (map == "frozen_river") {
        // Deep snow valley crossing a wide rushing frozen river between zl = -22 and zl = +18 (smooth valley banks!)
        const double riverBlend = smooth01(-28.0, -21.5, zl) * (1.0 - smooth01(17.5, 24.0, zl));
        const bool inRiver = (zl > -22.0 && zl < 18.0);
        if (inRiver) {
          const double edge = std::min(zl + 22.0, 18.0 - zl);
          // Smoothly sloped Arctic riverbed (max ~0.92 m depth so 8x8 wheels break through realistically without submerging the cab!)
          const double depth = std::clamp(edge * 0.11, 0.0, 0.92);
          h = oy - depth;
          c.waterY = static_cast<float>(oy - 0.18);
          c.flowX = 2.6f;  // brisk lateral river current
          c.flowZ = 0.22f;
          if (edge < 2.2) {
            // Snowy bank lip smoothly descending to river ice
            c.surface = OffroadSurface::DeepSnow;
            h = oy + (2.2 - edge) * 0.16 - 0.12;
          } else if (dTrail < 5.5) {
            c.surface = OffroadSurface::ThickIce;
          } else if (dTrail < 17.0) {
            c.surface = OffroadSurface::ThinIce;
          } else {
            c.surface = OffroadSurface::RiverBed;
            c.iceIntegrity = 0.0f;  // open rushing water
          }
        } else {
          c.surface = OffroadSurface::DeepSnow;
          if (dTrail < 5.0) h = oy + 0.30 + (n2 - 0.5) * 0.22;
          // Smoothly slope tall snow hills down into the river gorge (zero cliff walls)
          h = h * (1.0 - riverBlend * 0.85) + (oy + 0.22) * (riverBlend * 0.85);
        }
      } else if (map == "swamp_crossing") {
        // Low waterlogged peat bog with deep suction pits & short corduroy log bridge around zl = -5..+5
        const bool onBridge = (zl > -6.0 && zl < 6.0 && dTrail < 3.0);
        if (onBridge) {
          h = oy + 0.18;
          c.surface = OffroadSurface::LogBridge;
        } else if (zl > -48.0 && zl < 44.0 && dTrail < 14.0) {
          const double bogDip = 0.28 + 0.36 * n1;
          const double bogEdge = smooth01(6.5, 14.0, dTrail);
          const double bogH = oy - bogDip + (n2 - 0.5) * 0.20;
          h = bogH * (1.0 - bogEdge * 0.72) + h * (bogEdge * 0.72);
          c.waterY = static_cast<float>(oy - 0.42);
          c.surface = (dTrail < 7.5 || n1 > 0.48) ? OffroadSurface::DeepSwamp : OffroadSurface::Mud;
          c.rutDepth = static_cast<float>((dTrail < 4.0) ? 0.08 * n2 : 0.0);
        } else {
          c.surface = (dTrail < 6.5) ? OffroadSurface::Mud : OffroadSurface::Dirt;
        }
      } else {
        // "mud_taiga": MudRunner classic! Deep mud pits, shallow creek crossing at zl = -14..-2, rolling valley hills
        const double creekGorge = smooth01(-22.0, -14.5, zl) * (1.0 - smooth01(-1.5, 6.0, zl));
        const bool inCreek = (zl > -15.0 && zl < -1.0);
        if (inCreek) {
          const double edge = std::min(zl + 15.0, -1.0 - zl);
          h = oy - std::clamp(edge * 0.14, 0.0, 0.92);
          c.waterY = static_cast<float>(oy - 0.22);
          c.flowX = 1.9f;
          c.surface = OffroadSurface::RiverBed;
        } else {
          // Smoothly slope valley hillsides down toward the creek gorge (zero vertical shear walls in background!)
          const double pitS = smooth01(12.0, 18.0, zl) * (1.0 - smooth01(38.0, 44.0, zl));
          const double pitN = smooth01(-54.0, -48.0, zl) * (1.0 - smooth01(-28.0, -22.0, zl));
          const double pitBlend = std::max(pitS, pitN);
          const double trailSoft = 1.0 - smooth01(4.2, 8.2, dTrail);
          const bool corduroy = (zl > -20.0 && zl <= -15.0 && dTrail < 2.9);
          if (corduroy) {
            h = oy + 0.14;
            c.surface = OffroadSurface::LogBridge;
          } else {
            const double hillY = oy + 0.30 + std::sin(zl * 0.06) * 0.85 + (n2 - 0.5) * 0.20;
            const double pitY = oy + 0.10 + (n2 - 0.5) * 0.14;
            const double trailY = hillY * (1.0 - pitBlend) + pitY * pitBlend;
            h = h * (1.0 - trailSoft) + trailY * trailSoft;
            // Taper outer bank elevation smoothly down to creek bank level near zl = -15..-1
            h = h * (1.0 - creekGorge * 0.88) + (oy + 0.16) * (creekGorge * 0.88);
            c.waterY = static_cast<float>(oy - 10.0);
            const double edgeNoise = (n1 - 0.5) * 2.0 + (n2 - 0.5) * 0.7;
            if (dTrail + edgeNoise < 6.4) {
              c.surface = (pitBlend > 0.65 && n1 > 0.72) ? OffroadSurface::DeepSwamp : OffroadSurface::Mud;
            } else {
              c.surface = OffroadSurface::Dirt;
            }
          }
        }
      }
      c.baseH = static_cast<float>(h);
    }
  }

  // Place roadside trees, root-snapping young saplings & heavy boulders as real winch anchor points every ~9.5 m
  for (double zl = 68.0; zl >= -68.0; zl -= 9.5) {
    const double tx = trailCenterX(zl);
    for (const double side : {-1.0, 1.0}) {
      const double hVal = hash2(static_cast<int>(zl), side > 0 ? 1 : 2, seed);
      const double ax = ox + tx + side * (7.2 + hVal * 5.0);
      const double az = oz + zl;
      int gx = 0, gz = 0;
      if (inGrid(ax, az, gx, gz)) {
        const Cell& c = cellAt(gx, gz);
        if (c.surface == OffroadSurface::RiverBed || c.surface == OffroadSurface::ThinIce) continue;
        const int idx = std::abs(static_cast<int>(zl));
        WinchAnchor a;
        a.x = ax;
        a.y = cellSurfaceY(gx, gz);
        a.z = az;
        if (idx % 3 == 0) {
          a.kind = "boulder";
          a.maxStrengthN = 65000.0;
          a.isSapling = false;
        } else if (hVal < 0.34) {
          // Young roadside sapling: bends under heavy pull and uproots if overloaded (>16 kN)!
          a.kind = "sapling";
          a.maxStrengthN = 16000.0;
          a.isSapling = true;
        } else {
          a.kind = "tree";
          a.maxStrengthN = 45000.0;
          a.isSapling = false;
        }
        anchors.push_back(std::move(a));
      }
    }
  }

  // Spawn at southern trailhead facing north (-Z); 3 authentic MudRunner timber/supply delivery stages
  const double startZ = 66.0;
  spawnX = ox + trailCenterX(startZ);
  spawnZ = oz + startZ;
  int sgx = GRID_N / 2, sgz = GRID_N - 10;
  inGrid(spawnX, spawnZ, sgx, sgz);
  spawnY = cellSurfaceY(sgx, sgz);
  spawnYaw = 0.0;

  struct StageDef {
    const char* id;
    const char* label;
    double cz;
    bool refuel;
  };
  std::array<StageDef, 3> sDefs{};
  if (map == "swamp_crossing") {
    sDefs = {{
        {"loading", "Swamp Staging Depot", 54.0, true},
        {"crossing", "Corduroy Log Bridge", 2.0, false},
        {"delivery", "Bog Outpost Delivery", -56.0, true},
    }};
  } else if (map == "frozen_river") {
    sDefs = {{
        {"loading", "Arctic Camp Depot", 54.0, true},
        {"crossing", "Frozen River Crossing", 4.0, false},
        {"delivery", "North Logging Outpost", -56.0, true},
    }};
  } else {
    sDefs = {{
        {"loading", "Timber Loading Bay", 56.0, true},
        {"crossing", "Mud Creek Ford", 18.0, false},
        {"delivery", "Taiga Sawmill Delivery", -58.0, true},
    }};
  }

  for (const StageDef& sd : sDefs) {
    const double cx = ox + trailCenterX(sd.cz);
    const double wz = oz + sd.cz;
    int cgx = 0, cgz = 0;
    const double cy = inGrid(cx, wz, cgx, cgz) ? cellSurfaceY(cgx, cgz) : oy;
    checkpoints.push_back({cx, cy, wz});
    stages.push_back(OffroadStage{sd.id, sd.label, {cx, cy, wz}, sd.refuel});

    // Gently level a mud-splashed turnaround apron at Loading Bay & Sawmill / Outpost zones
    if (sd.refuel) {
      for (int gz = 0; gz < GRID_N; gz++) {
        const double gwz = worldZ(gz);
        const double dz = gwz - wz;
        if (std::abs(dz) > 10.5) continue;
        for (int gx = 0; gx < GRID_N; gx++) {
          const double gwx = worldX(gx);
          const double d = std::hypot(gwx - cx, dz);
          if (d > 10.5) continue;
          const double t = std::clamp((d - 5.0) / 5.5, 0.0, 1.0);
          const double w = 1.0 - t * t * (3.0 - 2.0 * t);
          Cell& ac = cellAt(gx, gz);
          if (ac.surface != OffroadSurface::RiverBed && ac.surface != OffroadSurface::ThinIce &&
              ac.surface != OffroadSurface::ThickIce && ac.surface != OffroadSurface::LogBridge) {
            ac.baseH = static_cast<float>(ac.baseH * (1.0 - w * 0.72) + cy * (w * 0.72));
          }
        }
      }
    }
  }

  // Initialize high-resolution 15 cm sliding voxel grid centered on spawn
  voxelReady = false;
  recenterVoxelWindow(spawnX, spawnZ, true);

  meshDirty = true;
  dirtyX0 = 0; dirtyZ0 = 0; dirtyX1 = GRID_N - 1; dirtyZ1 = GRID_N - 1;
}

bool OffroadTerrain::inGrid(double x, double z, int& gx, int& gz) const {
  gx = static_cast<int>(std::floor((x - originX) / CELL_M + GRID_N * 0.5));
  gz = static_cast<int>(std::floor((z - originZ) / CELL_M + GRID_N * 0.5));
  return gx >= 0 && gx < GRID_N && gz >= 0 && gz < GRID_N;
}

double OffroadTerrain::cellSurfaceY(int gx, int gz) const {
  const Cell& c = cellAt(std::clamp(gx, 0, GRID_N - 1), std::clamp(gz, 0, GRID_N - 1));
  if ((c.surface == OffroadSurface::ThinIce || c.surface == OffroadSurface::ThickIce) && c.iceIntegrity > 0.25f) {
    return static_cast<double>(c.waterY) + 0.05;
  }
  return static_cast<double>(c.baseH) + static_cast<double>(c.bermH) - static_cast<double>(c.rutDepth);
}

double OffroadTerrain::coarseSurfaceY(double x, double z) const {
  const double fx = (x - originX) / CELL_M + GRID_N * 0.5;
  const double fz = (z - originZ) / CELL_M + GRID_N * 0.5;
  const int gx = std::clamp(static_cast<int>(std::floor(fx)), 0, GRID_N - 2);
  const int gz = std::clamp(static_cast<int>(std::floor(fz)), 0, GRID_N - 2);
  const double tx = std::clamp(fx - gx, 0.0, 1.0);
  const double tz = std::clamp(fz - gz, 0.0, 1.0);
  const double h00 = cellSurfaceY(gx, gz);
  const double h10 = cellSurfaceY(gx + 1, gz);
  const double h01 = cellSurfaceY(gx, gz + 1);
  const double h11 = cellSurfaceY(gx + 1, gz + 1);
  return (h00 * (1.0 - tx) + h10 * tx) * (1.0 - tz) + (h01 * (1.0 - tx) + h11 * tx) * tz;
}

// ----------------------------------------------------------------------------- Layered Voxel Columns & Persistent 16x16 m Chunks

bool OffroadTerrain::inVoxelGlobal(int ix, int iz, int& lx, int& lz) const {
  if (!voxelReady) return false;
  lx = ix - voxelOriginIx;
  lz = iz - voxelOriginIz;
  return lx >= 0 && lx < VOXEL_N && lz >= 0 && lz < VOXEL_N;
}

bool OffroadTerrain::inVoxelGrid(double wx, double wz, int& lx, int& lz) const {
  if (!voxelReady) return false;
  const int ix = static_cast<int>(std::floor(wx / VOXEL_CELL_M + 0.5));
  const int iz = static_cast<int>(std::floor(wz / VOXEL_CELL_M + 0.5));
  return inVoxelGlobal(ix, iz, lx, lz);
}

void OffroadTerrain::generateBaselineColumn(int ix, int iz, VoxelColumn& out) const {
  const double wx = static_cast<double>(ix) * VOXEL_CELL_M;
  const double wz = static_cast<double>(iz) * VOXEL_CELL_M;

  int gx = 0, gz = 0;
  inGrid(wx, wz, gx, gz);
  gx = std::clamp(gx, 0, GRID_N - 1);
  gz = std::clamp(gz, 0, GRID_N - 1);
  const Cell& cc = cellAt(gx, gz);

  // Bilinearly interpolated coarse elevation (without coarse runtime rut/berm so voxel layer owns all detail)
  const double fx = (wx - originX) / CELL_M + GRID_N * 0.5;
  const double fz = (wz - originZ) / CELL_M + GRID_N * 0.5;
  const int g0x = std::clamp(static_cast<int>(std::floor(fx)), 0, GRID_N - 2);
  const int g0z = std::clamp(static_cast<int>(std::floor(fz)), 0, GRID_N - 2);
  const double tx = std::clamp(fx - g0x, 0.0, 1.0);
  const double tz = std::clamp(fz - g0z, 0.0, 1.0);

  auto baseYAt = [&](int cx, int cz) -> double {
    const Cell& c = cellAt(cx, cz);
    if ((c.surface == OffroadSurface::ThinIce || c.surface == OffroadSurface::ThickIce) && c.iceIntegrity > 0.25f) {
      return static_cast<double>(c.waterY) + 0.05;
    }
    return static_cast<double>(c.baseH);
  };
  const double h00 = baseYAt(g0x, g0z);
  const double h10 = baseYAt(g0x + 1, g0z);
  const double h01 = baseYAt(g0x, g0z + 1);
  const double h11 = baseYAt(g0x + 1, g0z + 1);
  double surfY = (h00 * (1.0 - tx) + h10 * tx) * (1.0 - tz) + (h01 * (1.0 - tx) + h11 * tx) * tz;

  // Fine organic 15 cm micro-undulation on natural ground (flat on ice & log bridges)
  const bool rigidDeck = (cc.surface == OffroadSurface::ThinIce || cc.surface == OffroadSurface::ThickIce || cc.surface == OffroadSurface::LogBridge);
  if (!rigidDeck) {
    const double micro = (smoothNoise(wx * 0.72 + 17.0, wz * 0.72 - 11.0, 7717u) - 0.5) * 0.048 +
                         (smoothNoise(wx * 1.95 - 5.0, wz * 1.95 + 23.0, 9913u) - 0.5) * 0.018;
    surfY += micro;
  }

  const float thick = baselineThicknessFor(cc.surface);
  out.surface = cc.surface;
  out.baseThickness = thick;
  out.mudThickness = thick;
  out.hardpanH = static_cast<float>(surfY) - thick;
  out.compaction = (cc.surface == OffroadSurface::Dirt) ? 0.35f : 0.08f;
  out.treadStamp = 0.0f;
  out.treadAngle = 0.0f;
  out.dirty = 0;

  // Initial groundwater puddle fill where natural bog depression lies below water table
  const double waterDiff = static_cast<double>(cc.waterY) - surfY;
  out.waterFill = (!rigidDeck && cc.surface != OffroadSurface::DeepSnow && waterDiff > 0.005)
                      ? static_cast<float>(std::min(waterDiff, 0.65))
                      : 0.0f;
}

void OffroadTerrain::saveColumnToChunk(int ix, int iz, const VoxelColumn& col) {
  if (!col.dirty) return;
  const int cx = floorDiv(ix, CHUNK_CELLS);
  const int cz = floorDiv(iz, CHUNK_CELLS);
  const int rx = ix - cx * CHUNK_CELLS;
  const int rz = iz - cz * CHUNK_CELLS;
  const int64_t key = packChunkKey(cx, cz);

  auto it = voxelChunks.find(key);
  if (it == voxelChunks.end()) {
    VoxelChunk ch;
    ch.cx = cx;
    ch.cz = cz;
    ch.lastUsedTick = ++chunkClock_;
    ch.cells.resize(static_cast<size_t>(CHUNK_CELLS) * CHUNK_CELLS);
    it = voxelChunks.emplace(key, std::move(ch)).first;
    evictOldChunks();
  } else {
    it->second.lastUsedTick = ++chunkClock_;
  }
  VoxelChunkCell& dst = it->second.cells[static_cast<size_t>(rz) * CHUNK_CELLS + static_cast<size_t>(rx)];
  dst.mudThickness = col.mudThickness;
  dst.waterFill = col.waterFill;
  dst.compaction = col.compaction;
  dst.treadStamp = col.treadStamp;
  dst.treadAngle = col.treadAngle;
  dst.modified = 1;
}

void OffroadTerrain::applyChunkOverlay(int ix, int iz, VoxelColumn& col) {
  const int cx = floorDiv(ix, CHUNK_CELLS);
  const int cz = floorDiv(iz, CHUNK_CELLS);
  const int64_t key = packChunkKey(cx, cz);
  auto it = voxelChunks.find(key);
  if (it == voxelChunks.end()) return;
  it->second.lastUsedTick = ++chunkClock_;
  const int rx = ix - cx * CHUNK_CELLS;
  const int rz = iz - cz * CHUNK_CELLS;
  const VoxelChunkCell& src = it->second.cells[static_cast<size_t>(rz) * CHUNK_CELLS + static_cast<size_t>(rx)];
  if (!src.modified) return;
  col.mudThickness = src.mudThickness;
  col.waterFill = src.waterFill;
  col.compaction = src.compaction;
  col.treadStamp = src.treadStamp;
  col.treadAngle = src.treadAngle;
  col.dirty = 1;
}

void OffroadTerrain::evictOldChunks() {
  while (voxelChunks.size() > MAX_CACHED_CHUNKS) {
    auto oldest = voxelChunks.end();
    for (auto it = voxelChunks.begin(); it != voxelChunks.end(); ++it) {
      if (oldest == voxelChunks.end() || it->second.lastUsedTick < oldest->second.lastUsedTick) {
        oldest = it;
      }
    }
    if (oldest == voxelChunks.end()) break;
    voxelChunks.erase(oldest);
  }
}

void OffroadTerrain::flushActiveVoxelsToChunks() {
  if (!voxelReady) return;
  for (int lz = 0; lz < VOXEL_N; lz++) {
    const int iz = voxelOriginIz + lz;
    for (int lx = 0; lx < VOXEL_N; lx++) {
      const VoxelColumn& col = voxelAt(lx, lz);
      if (col.dirty) saveColumnToChunk(voxelOriginIx + lx, iz, col);
    }
  }
}

void OffroadTerrain::recenterVoxelWindow(double wx, double wz, bool force) {
  const int centerIx = static_cast<int>(std::floor(wx / VOXEL_CELL_M + 0.5));
  const int centerIz = static_cast<int>(std::floor(wz / VOXEL_CELL_M + 0.5));
  const int newOx = centerIx - VOXEL_N / 2;
  const int newOz = centerIz - VOXEL_N / 2;

  if (voxelReady && !force) {
    // Recenter only once the vehicle moves >= 3.0 m (20 cells) from active window center
    if (std::abs(newOx - voxelOriginIx) < 20 && std::abs(newOz - voxelOriginIz) < 20) return;
  }

  if (voxelReady) {
    // Persist every modified column leaving (or inside) the active window into 16x16 m world chunks
    for (int lz = 0; lz < VOXEL_N; lz++) {
      const int iz = voxelOriginIz + lz;
      for (int lx = 0; lx < VOXEL_N; lx++) {
        const VoxelColumn& col = voxelAt(lx, lz);
        if (col.dirty) saveColumnToChunk(voxelOriginIx + lx, iz, col);
      }
    }
  }

  for (int lz = 0; lz < VOXEL_N; lz++) {
    const int iz = newOz + lz;
    for (int lx = 0; lx < VOXEL_N; lx++) {
      const int ix = newOx + lx;
      VoxelColumn& dst = voxelScratch_[static_cast<size_t>(lz) * VOXEL_N + static_cast<size_t>(lx)];
      if (voxelReady && !force) {
        const int olx = ix - voxelOriginIx;
        const int olz = iz - voxelOriginIz;
        if (olx >= 0 && olx < VOXEL_N && olz >= 0 && olz < VOXEL_N) {
          dst = voxelAt(olx, olz);
          continue;
        }
      }
      generateBaselineColumn(ix, iz, dst);
      applyChunkOverlay(ix, iz, dst);
    }
  }

  voxelCols.swap(voxelScratch_);
  voxelOriginIx = newOx;
  voxelOriginIz = newOz;
  voxelReady = true;
  voxelWindowVersion++;
  voxelDirty = true;
  voxelFullDirty = true;
  voxelDirtyX0 = 0;
  voxelDirtyZ0 = 0;
  voxelDirtyX1 = VOXEL_N - 1;
  voxelDirtyZ1 = VOXEL_N - 1;
}

bool OffroadTerrain::sampleVoxelAt(double wx, double wz, VoxelColumn& out) const {
  int lx = 0, lz = 0;
  if (!inVoxelGrid(wx, wz, lx, lz)) return false;
  out = voxelAt(lx, lz);
  return true;
}

double OffroadTerrain::voxelSurfaceY(double wx, double wz) const {
  if (!voxelReady) return coarseSurfaceY(wx, wz);
  const double fx = wx / VOXEL_CELL_M - static_cast<double>(voxelOriginIx);
  const double fz = wz / VOXEL_CELL_M - static_cast<double>(voxelOriginIz);
  const int lx = static_cast<int>(std::floor(fx));
  const int lz = static_cast<int>(std::floor(fz));
  if (lx < 0 || lx >= VOXEL_N - 1 || lz < 0 || lz >= VOXEL_N - 1) {
    return coarseSurfaceY(wx, wz);
  }
  const double tx = fx - lx;
  const double tz = fz - lz;
  const double h00 = static_cast<double>(voxelAt(lx, lz).surfaceY());
  const double h10 = static_cast<double>(voxelAt(lx + 1, lz).surfaceY());
  const double h01 = static_cast<double>(voxelAt(lx, lz + 1).surfaceY());
  const double h11 = static_cast<double>(voxelAt(lx + 1, lz + 1).surfaceY());
  return (h00 * (1.0 - tx) + h10 * tx) * (1.0 - tz) + (h01 * (1.0 - tx) + h11 * tx) * tz;
}

double OffroadTerrain::mudVolumeInBox(double x0, double z0, double x1, double z1) const {
  if (!voxelReady) return 0.0;
  const double minX = std::min(x0, x1), maxX = std::max(x0, x1);
  const double minZ = std::min(z0, z1), maxZ = std::max(z0, z1);
  const int lx0 = std::clamp(static_cast<int>(std::floor(minX / VOXEL_CELL_M)) - voxelOriginIx, 0, VOXEL_N - 1);
  const int lx1 = std::clamp(static_cast<int>(std::ceil(maxX / VOXEL_CELL_M)) - voxelOriginIx, 0, VOXEL_N - 1);
  const int lz0 = std::clamp(static_cast<int>(std::floor(minZ / VOXEL_CELL_M)) - voxelOriginIz, 0, VOXEL_N - 1);
  const int lz1 = std::clamp(static_cast<int>(std::ceil(maxZ / VOXEL_CELL_M)) - voxelOriginIz, 0, VOXEL_N - 1);
  double sumH = 0.0;
  for (int lz = lz0; lz <= lz1; lz++) {
    const double wz = voxelWorldZ(lz);
    if (wz < minZ || wz > maxZ) continue;
    for (int lx = lx0; lx <= lx1; lx++) {
      const double wx = voxelWorldX(lx);
      if (wx < minX || wx > maxX) continue;
      sumH += static_cast<double>(voxelAt(lx, lz).mudThickness);
    }
  }
  return sumH * VOXEL_CELL_M * VOXEL_CELL_M;
}

double OffroadTerrain::seepageTableY(double wx, double wz, const VoxelColumn& col, double coarseWaterY) const {
  if (col.surface == OffroadSurface::DeepSnow || col.surface == OffroadSurface::LogBridge ||
      col.surface == OffroadSurface::ThinIce || col.surface == OffroadSurface::ThickIce) {
    return -1e6;
  }
  const double initialY = static_cast<double>(col.hardpanH + col.baseThickness);
  if (col.surface == OffroadSurface::DeepSwamp) {
    return std::max(coarseWaterY, initialY - 0.025);
  }
  if (col.surface == OffroadSurface::Mud) {
    // Mud ruts deeper than ~4.5 cm pool glistening sky-reflecting groundwater in the rut trough
    return std::max(coarseWaterY, initialY - 0.045);
  }
  if (col.surface == OffroadSurface::RiverBed) {
    return coarseWaterY;
  }
  (void)wx;
  (void)wz;
  return coarseWaterY;
}

double OffroadTerrain::sculptWheelPatch(double wx, double wz, double fwdX, double fwdZ, double sideOutX, double sideOutZ,
                                        double tireHalfW, double tireHalfL, double digAmount, double slip, double dt,
                                        bool allowWaterSeepage, double* outMaxRut) {
  if (!voxelReady || digAmount <= 0.0) return 0.0;

  const double maxReach = std::max(tireHalfW + 0.56, tireHalfL + 0.48);
  const int radCells = static_cast<int>(std::ceil(maxReach / VOXEL_CELL_M)) + 1;
  int clx = 0, clz = 0;
  if (!inVoxelGrid(wx, wz, clx, clz)) return 0.0;

  const float treadHeading = static_cast<float>(std::atan2(fwdX, fwdZ));
  float totalDisplaced = 0.0f;
  double localMaxRut = 0.0;

  struct BermCand {
    int lx = 0;
    int lz = 0;
    float w = 0.0f;
  };
  std::array<BermCand, 192> cands{};
  int candCount = 0;

  const int lxMin = std::max(1, clx - radCells);
  const int lxMax = std::min(VOXEL_N - 2, clx + radCells);
  const int lzMin = std::max(1, clz - radCells);
  const int lzMax = std::min(VOXEL_N - 2, clz + radCells);

  // Pass 1: Smooth Gaussian/cosine excavation inside tire footprint (eliminates 15 cm diagonal stair-stepping)
  const double cutHalfW = tireHalfW * 1.18;
  const double cutHalfL = tireHalfL * 1.12;
  for (int lz = lzMin; lz <= lzMax; lz++) {
    const double cz = voxelWorldZ(lz);
    const double dz = cz - wz;
    for (int lx = lxMin; lx <= lxMax; lx++) {
      const double cx = voxelWorldX(lx);
      const double dx = cx - wx;
      const double u = dx * sideOutX + dz * sideOutZ;  // +u outward berm, -u inner central crown ridge
      const double v = dx * fwdX + dz * fwdZ;          // +v forward bow wave

      VoxelColumn& col = voxelAt(lx, lz);
      if (!isSoftSurface(col.surface) || col.baseThickness <= 0.005f) continue;

      if (std::abs(u) <= cutHalfW && std::abs(v) <= cutHalfL) {
        const double nu = std::abs(u) / std::max(0.05, cutHalfW);
        const double nv = std::abs(v) / std::max(0.05, cutHalfL);
        // Raised-cosine cross-section for soft rounded organic rut shoulders
        const double wu = 0.5 * (1.0 + std::cos(PI_V * nu));
        const double wv = 0.5 * (1.0 + std::cos(PI_V * nv));
        const double w = wu * wv;
        if (w > 0.01 && col.mudThickness > 0.004f) {
          const double compFactor = 1.0 - 0.56 * static_cast<double>(col.compaction);
          // Limit single-pass bottom depth organically so ruts look deep (18-36 cm) without trenching to zero instantly
          const float floorMin = std::max(0.0f, col.baseThickness - 0.36f);
          const float avail = std::max(0.0f, col.mudThickness - floorMin);
          const float wantDig = static_cast<float>(digAmount * w * compFactor);
          const float dMud = std::min(avail, wantDig);
          if (dMud > 1e-6f) {
            col.mudThickness -= dMud;
            totalDisplaced += dMud;
            col.dirty = 1;
            markVoxelDirty(lx, lz);
          }
          if (slip > 1.1) {
            col.compaction = std::max(0.0f, col.compaction - static_cast<float>(0.24 * dt * w));
          } else {
            col.compaction = std::min(1.0f, col.compaction + static_cast<float>(0.32 * dt * w));
          }
          col.treadStamp = std::min(1.0f, col.treadStamp + static_cast<float>(1.05 * wu * wv));
          col.treadAngle = treadHeading;
          localMaxRut = std::max(localMaxRut, static_cast<double>(col.rutDepth()));
        }
      } else if (candCount < static_cast<int>(cands.size())) {
        // Stamp subtle lug shear impressions onto the wet lower inner/outer rut shoulder walls above the puddle waterline!
        if (std::abs(u) <= cutHalfW + 0.24 && std::abs(v) <= cutHalfL) {
          const double shW = 1.0 - std::clamp((std::abs(u) - cutHalfW) / 0.24, 0.0, 1.0);
          col.treadStamp = std::min(1.0f, col.treadStamp + static_cast<float>(0.68 * shW));
          col.treadAngle = treadHeading;
          col.dirty = 1;
          markVoxelDirty(lx, lz);
        }
        // Multi-octave organic clumpy clay variation on extruded berms (0.74 .. 1.28)
        const double clump = 0.76 + 0.34 * smoothNoise(cx * 2.1 + 7.0, cz * 2.1 - 3.0, 5113u) +
                             0.16 * smoothNoise(cx * 4.9 - 2.0, cz * 4.9 + 11.0, 8231u);
        double weight = 0.0;
        // Zone A: Outer sidewall extruded berm (broad soft shoulder)
        if (u > cutHalfW && u <= cutHalfW + 0.54 && std::abs(v) <= cutHalfL + 0.20) {
          const double tLat = std::sin(PI_V * std::clamp((u - cutHalfW) / 0.54, 0.0, 1.0));
          const double tLon = 1.0 - std::max(0.0, std::abs(v) - cutHalfL) / 0.20;
          weight = 0.43 * (0.20 + 0.80 * tLat) * tLon * clump;
        }
        // Zone B: Inner sidewall / raised central crown ridge between left & right tracks
        else if (u < -cutHalfW && u >= -(cutHalfW + 0.62) && std::abs(v) <= cutHalfL + 0.20) {
          const double tLat = std::sin(PI_V * std::clamp((-u - cutHalfW) / 0.62, 0.0, 1.0));
          const double tLon = 1.0 - std::max(0.0, std::abs(v) - cutHalfL) / 0.20;
          weight = 0.41 * (0.20 + 0.80 * tLat) * tLon * clump;
        }
        // Zone C: Forward bow wave pushed ahead of the rolling tire
        else if (v > cutHalfL && v <= cutHalfL + 0.45 && std::abs(u) <= cutHalfW + 0.20) {
          const double tLon = std::sin(PI_V * std::clamp((v - cutHalfL) / 0.45, 0.0, 1.0));
          const double tLat = 1.0 - std::max(0.0, std::abs(u) - cutHalfW) / 0.20;
          weight = 0.16 * (0.25 + 0.75 * tLon) * tLat * clump;
        }
        if (weight > 1e-4) {
          cands[static_cast<size_t>(candCount++)] = BermCand{lx, lz, static_cast<float>(weight)};
        }
      }
    }
  }

  // Pass 2: Strictly volume-conserving redistribution into berms, central crown ridge, and bow wave
  if (totalDisplaced > 1e-6f && candCount > 0) {
    float remaining = totalDisplaced;
    for (int pass = 0; pass < 3 && remaining > 1e-6f; pass++) {
      float wSum = 0.0f;
      for (int k = 0; k < candCount; k++) {
        const VoxelColumn& dst = voxelAt(cands[static_cast<size_t>(k)].lx, cands[static_cast<size_t>(k)].lz);
        const float cap = dst.baseThickness + 0.25f;
        if (dst.mudThickness < cap - 1e-5f) wSum += cands[static_cast<size_t>(k)].w;
      }
      if (wSum <= 1e-6f) break;
      float added = 0.0f;
      for (int k = 0; k < candCount; k++) {
        const BermCand& c = cands[static_cast<size_t>(k)];
        VoxelColumn& dst = voxelAt(c.lx, c.lz);
        const float cap = dst.baseThickness + 0.25f;
        const float room = cap - dst.mudThickness;
        if (room <= 1e-5f) continue;
        const float dAdd = std::min(room, remaining * (c.w / wSum));
        dst.mudThickness += dAdd;
        dst.dirty = 1;
        if (dst.bermLift() > 0.015f) dst.waterFill = 0.0f;
        markVoxelDirty(c.lx, c.lz);
        added += dAdd;
      }
      remaining -= added;
    }

    // Pass 2b: Strictly volume-conserving 1-pass viscous mud slump smoothing (removes diagonal voxel jaggies!)
    const float kSlump = 0.075f;
    for (int lz = lxMin <= lxMax ? lzMin : lzMax; lz < lzMax; lz++) {
      for (int lx = lxMin; lx < lxMax; lx++) {
        VoxelColumn& a = voxelAt(lx, lz);
        if (!a.dirty || !isSoftSurface(a.surface)) continue;
        // Pairwise symmetric transfer with +X neighbor (exact zero net volume change!)
        VoxelColumn& b = voxelAt(lx + 1, lz);
        if (isSoftSurface(b.surface) && b.baseThickness > 0.005f) {
          const float diff = (a.mudThickness - a.baseThickness) - (b.mudThickness - b.baseThickness);
          float flux = diff * kSlump;
          flux = std::clamp(flux, -b.mudThickness * 0.25f, a.mudThickness * 0.25f);
          a.mudThickness -= flux;
          b.mudThickness += flux;
          b.dirty = 1;
          markVoxelDirty(lx + 1, lz);
        }
        // Pairwise symmetric transfer with +Z neighbor (exact zero net volume change!)
        VoxelColumn& d = voxelAt(lx, lz + 1);
        if (isSoftSurface(d.surface) && d.baseThickness > 0.005f) {
          const float diff = (a.mudThickness - a.baseThickness) - (d.mudThickness - d.baseThickness);
          float flux = diff * kSlump;
          flux = std::clamp(flux, -d.mudThickness * 0.25f, a.mudThickness * 0.25f);
          a.mudThickness -= flux;
          d.mudThickness += flux;
          d.dirty = 1;
          markVoxelDirty(lx, lz + 1);
        }
      }
    }
  }

  // Pass 3: Dynamic water seepage into deep ruts below local groundwater table
  if (allowWaterSeepage) {
    int gx = 0, gz = 0;
    inGrid(wx, wz, gx, gz);
    gx = std::clamp(gx, 0, GRID_N - 1);
    gz = std::clamp(gz, 0, GRID_N - 1);
    const double coarseWaterY = static_cast<double>(cellAt(gx, gz).waterY);
    const double seepAlpha = std::min(1.0, dt * 4.5);

    for (int lz = lzMin; lz <= lzMax; lz++) {
      const double cz = voxelWorldZ(lz);
      for (int lx = lxMin; lx <= lxMax; lx++) {
        VoxelColumn& col = voxelAt(lx, lz);
        if (!col.dirty) continue;
        const double cx = voxelWorldX(lx);
        const double seepY = seepageTableY(cx, cz, col, coarseWaterY);
        const double targetW = std::max(0.0, seepY - static_cast<double>(col.surfaceY()));
        const float nextW = static_cast<float>(col.waterFill + (targetW - col.waterFill) * seepAlpha);
        if (std::abs(nextW - col.waterFill) > 1e-4f) {
          col.waterFill = std::clamp(nextW, 0.0f, 0.55f);
          markVoxelDirty(lx, lz);
        }
      }
    }
  }

  if (outMaxRut) *outMaxRut = std::max(*outMaxRut, localMaxRut);
  return static_cast<double>(totalDisplaced) * VOXEL_CELL_M * VOXEL_CELL_M;
}

// ----------------------------------------------------------------------------- Dynamic Voronoi Fracturing Buoyant River Ice

int OffroadTerrain::fractureIceZone(double wx, double wz, double radius) {
  int cgx = 0, cgz = 0;
  if (!inGrid(wx, wz, cgx, cgz)) return 0;
  const Cell& centerCell = cellAt(cgx, cgz);
  const double waterY = (centerCell.waterY > originY - 5.0f) ? static_cast<double>(centerCell.waterY) : (originY - 0.18);
  const float flowX = centerCell.flowX;
  const float flowZ = centerCell.flowZ;

  // Shatter coarse cells inside fracture zone so open icy water is exposed below the 3D slabs
  const int coarseRad = static_cast<int>(std::ceil(radius / CELL_M));
  for (int dz = -coarseRad; dz <= coarseRad; dz++) {
    for (int dx = -coarseRad; dx <= coarseRad; dx++) {
      const int nx = std::clamp(cgx + dx, 0, GRID_N - 1);
      const int nz = std::clamp(cgz + dz, 0, GRID_N - 1);
      const double d = std::hypot(worldX(nx) - wx, worldZ(nz) - wz);
      if (d <= radius * 1.05) {
        Cell& nc = cellAt(nx, nz);
        if (nc.surface == OffroadSurface::ThinIce || nc.surface == OffroadSurface::ThickIce) {
          nc.iceIntegrity = 0.0f;
          markDirty(nx, nz);
        }
      }
    }
  }

  // Drop voxel columns inside the fractured hole down to riverbed elevation so clipmap reveals dark icy water
  if (voxelReady) {
    int clx = 0, clz = 0;
    if (inVoxelGrid(wx, wz, clx, clz)) {
      const int vRad = static_cast<int>(std::ceil((radius * 0.96) / VOXEL_CELL_M));
      const int lx0 = std::max(0, clx - vRad), lx1 = std::min(VOXEL_N - 1, clx + vRad);
      const int lz0 = std::max(0, clz - vRad), lz1 = std::min(VOXEL_N - 1, clz + vRad);
      for (int lz = lz0; lz <= lz1; lz++) {
        const double vz = voxelWorldZ(lz);
        for (int lx = lx0; lx <= lx1; lx++) {
          const double vx = voxelWorldX(lx);
          const double d = std::hypot(vx - wx, vz - wz);
          // Irregular jagged ice-sheet perimeter
          const double ang = std::atan2(vz - wz, vx - wx);
          const double jaggedR = radius * (0.86 + 0.14 * std::sin(ang * 5.0 + wx * 0.7) * std::cos(ang * 3.0 - wz * 0.5));
          if (d <= jaggedR) {
            VoxelColumn& vc = voxelAt(lx, lz);
            if (vc.surface == OffroadSurface::ThinIce || vc.surface == OffroadSurface::ThickIce) {
              int gx = 0, gz = 0;
              inGrid(vx, vz, gx, gz);
              gx = std::clamp(gx, 0, GRID_N - 1);
              gz = std::clamp(gz, 0, GRID_N - 1);
              vc.surface = OffroadSurface::RiverBed;
              vc.hardpanH = cellAt(gx, gz).baseH;
              vc.mudThickness = 0.0f;
              vc.baseThickness = 0.0f;
              vc.waterFill = static_cast<float>(std::max(0.0, waterY - static_cast<double>(vc.hardpanH)));
              vc.dirty = 1;
              markVoxelDirty(lx, lz);
            }
          }
        }
      }
    }
  }

  // Generate 12 deterministic radial Voronoi seed points around (wx, wz)
  const uint32_t seed = static_cast<uint32_t>(std::lround(wx * 13.0) * 73856093 ^ std::lround(wz * 13.0) * 19349663 ^ nextSlabId_ * 83492791);
  constexpr int NUM_SEEDS = 12;
  std::array<Pt2, NUM_SEEDS> seeds{};
  for (int i = 0; i < 4; i++) {
    const double baseAng = (2.0 * PI_V * i / 4.0) + (hash2(i, 1, seed) - 0.5) * 0.55;
    const double r = radius * (0.22 + 0.16 * hash2(i, 2, seed));
    seeds[static_cast<size_t>(i)] = {std::cos(baseAng) * r, std::sin(baseAng) * r};
  }
  for (int i = 0; i < 8; i++) {
    const double baseAng = (2.0 * PI_V * i / 8.0) + 0.22 + (hash2(i + 10, 3, seed) - 0.5) * 0.32;
    const double r = radius * (0.58 + 0.22 * hash2(i + 10, 4, seed));
    seeds[static_cast<size_t>(4 + i)] = {std::cos(baseAng) * r, std::sin(baseAng) * r};
  }

  int spawned = 0;
  for (int i = 0; i < NUM_SEEDS; i++) {
    // Bounding octagon of fracture hole
    std::vector<Pt2> poly;
    poly.reserve(16);
    for (int k = 0; k < 8; k++) {
      const double a = 2.0 * PI_V * k / 8.0;
      poly.push_back({std::cos(a) * radius * 0.94, std::sin(a) * radius * 0.94});
    }

    const Pt2& si = seeds[static_cast<size_t>(i)];
    // Cap each Voronoi cell to a chunky natural plate diameter (~2.4 m max) so no sliver planks form at rim
    for (int k = 0; k < 6; k++) {
      const double a = 2.0 * PI_V * k / 6.0 + 0.31 * i;
      const double nx = -std::cos(a), nz = -std::sin(a);
      clipConvexPoly(poly, si.x - nx * 1.28, si.z - nz * 1.28, nx, nz, 0.0);
      if (poly.size() < 3) break;
    }
    for (int j = 0; j < NUM_SEEDS; j++) {
      if (i == j) continue;
      const Pt2& sj = seeds[static_cast<size_t>(j)];
      const double mx = 0.5 * (si.x + sj.x);
      const double mz = 0.5 * (si.z + sj.z);
      double nx = si.x - sj.x;
      double nz = si.z - sj.z;
      const double len = std::hypot(nx, nz);
      if (len < 1e-6) continue;
      nx /= len;
      nz /= len;
      // 2.2 cm half-gap leaves a 4.4 cm crystalline fracture crack between interlocking slabs
      clipConvexPoly(poly, mx, mz, nx, nz, 0.022);
      if (poly.size() < 3) break;
    }
    if (poly.size() < 3) continue;

    // Ensure CCW winding in XZ (+Y normal up) & compute centroid + area
    double signedArea2 = 0.0;
    for (size_t k = 0; k < poly.size(); k++) {
      const Pt2& a = poly[k];
      const Pt2& b = poly[(k + 1) % poly.size()];
      signedArea2 += a.x * b.z - b.x * a.z;
    }
    if (signedArea2 > 0.0) std::reverse(poly.begin(), poly.end());
    const double area = std::abs(signedArea2) * 0.5;
    if (area < 0.14) continue;

    double cx = 0.0, cz = 0.0;
    for (const Pt2& p : poly) { cx += p.x; cz += p.z; }
    cx /= static_cast<double>(poly.size());
    cz /= static_cast<double>(poly.size());

    // Avoid duplicating slabs when two breakthrough zones overlap
    bool overlapsExisting = false;
    for (const FracturedIceSlab& ex : iceSlabs) {
      if (std::hypot(ex.cx - (wx + cx), ex.cz - (wz + cz)) < 1.15) {
        overlapsExisting = true;
        break;
      }
    }
    if (overlapsExisting) continue;

    // Cap vertex count to 8
    while (poly.size() > 8) poly.pop_back();

    FracturedIceSlab slab;
    slab.id = nextSlabId_++;
    slab.cx = wx + cx;
    slab.cz = wz + cz;
    slab.anchorX = slab.cx;
    slab.anchorZ = slab.cz;
    slab.waterY = waterY;
    slab.flowX = flowX;
    slab.flowZ = flowZ;
    slab.thickness = 0.12 + 0.10 * hash2(i, 7, seed);  // 12..22 cm thick 3D ice slabs
    slab.area = area;
    slab.polyCount = static_cast<int>(poly.size());
    double maxR = 0.0;
    for (int k = 0; k < slab.polyCount; k++) {
      const double lx = poly[static_cast<size_t>(k)].x - cx;
      const double lz = poly[static_cast<size_t>(k)].z - cz;
      slab.poly[static_cast<size_t>(k)] = {static_cast<float>(lx), static_cast<float>(lz)};
      maxR = std::max(maxR, std::hypot(lx, lz));
    }
    slab.radius = maxR;

    // Initial Archimedes floating position (snow-crusted river ice ~780 kg/m^3 -> ~22% freeboard visible above water!)
    // + dramatic breakthrough tilt exposing 12-22 cm thick crystalline fractured sidewalls!
    const double distFromCenter = std::hypot(cx, cz);
    const double plungeK = std::clamp(1.0 - distFromCenter / std::max(0.5, radius), 0.18, 1.0);
    slab.y = waterY - slab.thickness * 0.28 - 0.04 * plungeK;
    slab.vy = -0.45 * plungeK;
    const double dirX = (distFromCenter > 0.05) ? (-cx / distFromCenter) : 0.0;
    const double dirZ = (distFromCenter > 0.05) ? (-cz / distFromCenter) : 0.0;
    slab.pitch = dirZ * (0.28 + 0.24 * plungeK);
    slab.roll = -dirX * (0.28 + 0.24 * plungeK);
    slab.vPitch = dirZ * 1.15 * plungeK;
    slab.vRoll = -dirX * 1.15 * plungeK;
    slab.vYaw = (hash2(i, 9, seed) - 0.5) * 0.40;

    if (iceSlabs.size() >= MAX_ICE_SLABS) {
      iceSlabs.erase(iceSlabs.begin());
    }
    iceSlabs.push_back(slab);
    spawned++;
  }

  if (spawned > 0) iceSlabsDirty = true;
  return spawned;
}

void OffroadTerrain::stepIceSlabs(Vehicle& v, double dt, std::vector<OffroadSprayEvent>* outSpray) {
  if (iceSlabs.empty()) return;
  const double h = std::clamp(dt, 0.0, 0.06);
  if (h <= 0.0) return;

  // Porous snow-crusted river ice effective density (780 kg/m^3 -> ~22% freeboard visibly proud of icy water!)
  constexpr double RHO_ICE = 780.0;
  constexpr double RHO_WATER = 1000.0;
  constexpr double GRAVITY = 9.81;

  double totalIceDragK = 0.0;
  double totalIceLiftN = 0.0;

  for (FracturedIceSlab& s : iceSlabs) {
    s.age += h;
    const double mass = std::max(18.0, RHO_ICE * s.area * s.thickness);
    const double inertia = std::max(6.0, mass * s.radius * s.radius * 0.32);

    double wheelPushY = 0.0;
    double wheelTorquePitch = 0.0;
    double wheelTorqueRoll = 0.0;
    bool hitByWheel = false;

    for (int i = 0; i < 4; i++) {
      const WheelState& wh = v.wheels[static_cast<size_t>(i)];
      const double dx = wh.hx - s.cx;
      const double dz = wh.hz - s.cz;
      const double d = std::hypot(dx, dz);
      const double reach = s.radius + 0.55;
      if (d > reach) continue;
      const double tireBot = wh.hy - v.spec.wheelRadius;
      const double slabTop = s.y + s.thickness * 0.52;
      if (tireBot < slabTop + 0.45) {
        hitByWheel = true;
        const double prox = std::clamp(1.0 - d / reach, 0.20, 1.0);
        // Stronger lever-arm tipping torque + moderate vertical push so slabs pivot steeply out of the water around tires!
        const double downForce = std::min(6500.0, std::max(1200.0, wh.load * 0.30)) * prox;
        wheelPushY -= downForce * 0.55;
        wheelTorquePitch += dz * downForce * 2.15;
        wheelTorqueRoll -= dx * downForce * 2.15;

        // Accumulate bounded hydrodynamic ice-chunk breaking resistance & buoyancy counter-push
        totalIceDragK += 0.14 * prox;
        totalIceLiftN += std::min(downForce * 0.14, v.spec.mass * 0.6);

        if (outSpray && (std::abs(s.vy) > 0.25 || std::abs(v.speed) > 0.7)) {
          outSpray->push_back(OffroadSprayEvent{
              wh.hx, s.waterY + 0.06, wh.hz,
              static_cast<double>(s.flowX) * 0.25 - v.vel[0] * 0.25,
              1.4 + std::abs(s.vy) * 1.4,
              static_cast<double>(s.flowZ) * 0.25 - v.vel[2] * 0.25,
              OffroadSurface::RiverBed,
              static_cast<float>(wh.omega),
              0.25f,
              false});
        }
      }
    }

    // Archimedes vertical buoyancy + quadratic water damping
    const double bottomY = s.y - s.thickness * 0.5;
    const double subFrac = std::clamp((s.waterY - bottomY) / std::max(0.05, s.thickness), 0.0, 1.0);
    s.submerged = (s.y + s.thickness * 0.45) < s.waterY;

    const double buoyForce = RHO_WATER * s.area * s.thickness * subFrac * GRAVITY;
    const double weightForce = mass * GRAVITY;
    const double waterDragY = -s.vy * (mass * (1.8 + 5.2 * subFrac) + std::abs(s.vy) * mass * 2.2);
    const double ay = (buoyForce - weightForce + wheelPushY + waterDragY) / mass;

    s.vy += ay * h;
    s.vy = std::clamp(s.vy, -3.5, 3.5);
    s.y += s.vy * h;
    // Clamp to riverbed floor & wave ceiling (zero downward velocity on riverbed contact!)
    if (s.y <= s.waterY - 0.95) {
      s.y = s.waterY - 0.95;
      if (s.vy < 0.0) s.vy = 0.0;
    } else if (s.y >= s.waterY + 0.35) {
      s.y = s.waterY + 0.35;
      if (s.vy > 0.0) s.vy = 0.0;
    }

    // Hydrostatic righting moment + gentle wave bobbing + water angular damping
    const double wavePitch = std::sin(s.age * 1.7 + s.id * 1.3) * 0.04;
    const double waveRoll = std::cos(s.age * 1.4 + s.id * 2.1) * 0.04;
    const double rightingK = inertia * (3.2 + 2.4 * subFrac);
    const double dampAng = inertia * (1.6 + 1.5 * subFrac);
    const double aPitch = (wheelTorquePitch - rightingK * (s.pitch - wavePitch) - dampAng * s.vPitch) / inertia;
    const double aRoll = (wheelTorqueRoll - rightingK * (s.roll - waveRoll) - dampAng * s.vRoll) / inertia;
    s.vPitch += aPitch * h;
    s.vRoll += aRoll * h;
    s.pitch = std::clamp(s.pitch + s.vPitch * h, -0.62, 0.62);
    s.roll = std::clamp(s.roll + s.vRoll * h, -0.62, 0.62);

    // Slow river current drift & gentle yaw rotation (bounded within fractured channel pocket)
    const double targetVx = static_cast<double>(s.flowX) * (hitByWheel ? 0.05 : 0.14);
    const double targetVz = static_cast<double>(s.flowZ) * (hitByWheel ? 0.05 : 0.14);
    s.vx += (targetVx - s.vx) * std::min(1.0, h * 1.6);
    s.vz += (targetVz - s.vz) * std::min(1.0, h * 1.6);
    const double nextX = s.cx + s.vx * h;
    const double nextZ = s.cz + s.vz * h;
    if (std::hypot(nextX - s.anchorX, nextZ - s.anchorZ) < 2.6) {
      s.cx = nextX;
      s.cz = nextZ;
    } else {
      s.vx *= 0.25;
      s.vz *= 0.25;
    }
    s.vYaw *= std::exp(-h * 2.2);
    s.yaw += s.vYaw * h;
  }

  // Apply bounded ice-breaking drag & buoyancy counter-support (never overshoots zero velocity!)
  if (totalIceDragK > 0.0) {
    const double hSpeed = std::hypot(v.vel[0], v.vel[2]);
    const double cappedK = std::min(totalIceDragK, 0.45 / std::max(0.01, h));
    if (hSpeed > 1e-4) {
      v.extForce[0] -= v.vel[0] * v.spec.mass * cappedK;
      v.extForce[2] -= v.vel[2] * v.spec.mass * cappedK;
    }
    v.extForce[1] += std::min(totalIceLiftN, v.spec.mass * 4.0);
  }
  iceSlabsDirty = true;
}

// ----------------------------------------------------------------------------- Ground::sample & Vehicle Physics

void OffroadTerrain::sample(double x, double z, double yRef, GroundSample& out) {
  (void)yRef;

  // Prefer the high-resolution 15 cm active voxel column grid whenever inside it
  if (voxelReady) {
    const double fx = x / VOXEL_CELL_M - static_cast<double>(voxelOriginIx);
    const double fz = z / VOXEL_CELL_M - static_cast<double>(voxelOriginIz);
    const int lx = static_cast<int>(std::floor(fx));
    const int lz = static_cast<int>(std::floor(fz));
    if (lx >= 1 && lx < VOXEL_N - 2 && lz >= 1 && lz < VOXEL_N - 2) {
      const double tx = fx - lx;
      const double tz = fz - lz;
      const VoxelColumn& c00 = voxelAt(lx, lz);
      const VoxelColumn& c10 = voxelAt(lx + 1, lz);
      const VoxelColumn& c01 = voxelAt(lx, lz + 1);
      const VoxelColumn& c11 = voxelAt(lx + 1, lz + 1);

      const double h00 = static_cast<double>(c00.surfaceY());
      const double h10 = static_cast<double>(c10.surfaceY());
      const double h01 = static_cast<double>(c01.surfaceY());
      const double h11 = static_cast<double>(c11.surfaceY());
      out.y = (h00 * (1.0 - tx) + h10 * tx) * (1.0 - tz) + (h01 * (1.0 - tx) + h11 * tx) * tz;

      // Smoothed normal over 2 voxel cells (0.30 m) so 15 cm ruts give crisp feedback without suspension chatter
      const double hL = static_cast<double>(voxelAt(lx - 1, lz).surfaceY());
      const double hR = static_cast<double>(voxelAt(lx + 1, lz).surfaceY());
      const double hD = static_cast<double>(voxelAt(lx, lz - 1).surfaceY());
      const double hU = static_cast<double>(voxelAt(lx, lz + 1).surfaceY());
      const double dhdx = (hR - hL) / (2.0 * VOXEL_CELL_M);
      const double dhdz = (hU - hD) / (2.0 * VOXEL_CELL_M);
      const double invL = 1.0 / std::sqrt(dhdx * dhdx + 1.0 + dhdz * dhdz);
      out.nx = -dhdx * invL;
      out.ny = invL;
      out.nz = -dhdz * invL;

      const float rut = c00.rutDepth();
      const float comp = c00.compaction;
      const float wetPenalty = std::min(0.10f, c00.waterFill * 0.45f);
      switch (c00.surface) {
        case OffroadSurface::LogBridge:
          out.grip = 0.78;
          out.rolling = lowTirePressureActive ? 1.95 : 1.4;
          break;
        case OffroadSurface::Dirt:
          out.grip = std::max(0.45, 0.74 - rut * 0.25 + comp * 0.05);
          out.rolling = (1.8 + rut * 3.0) * (lowTirePressureActive ? 1.38 : 1.0);
          break;
        case OffroadSurface::Mud:
          out.grip = std::max(0.22, 0.48 - rut * 0.36 - wetPenalty + comp * 0.08) * (lowTirePressureActive ? 1.22 : 1.0);
          out.rolling = (3.2 + rut * 7.2 + c00.waterFill * 3.0) * (lowTirePressureActive ? 0.88 : 1.0);
          break;
        case OffroadSurface::DeepSwamp:
          out.grip = std::max(0.16, 0.34 - rut * 0.32 - wetPenalty + comp * 0.06) * (lowTirePressureActive ? 1.22 : 1.0);
          out.rolling = (5.2 + rut * 10.5 + c00.waterFill * 4.5) * (lowTirePressureActive ? 0.86 : 1.0);
          break;
        case OffroadSurface::DeepSnow:
          out.grip = std::max(0.22, 0.44 - rut * 0.26 + comp * 0.09) * (lowTirePressureActive ? 1.22 : 1.0);
          out.rolling = (3.6 + rut * 6.5) * (lowTirePressureActive ? 0.88 : 1.0);
          break;
        case OffroadSurface::RiverBed:
          out.grip = 0.46; out.rolling = 4.2; break;
        case OffroadSurface::ThinIce:
          out.grip = 0.22; out.rolling = 1.1; break;
        case OffroadSurface::ThickIce:
          out.grip = 0.26; out.rolling = 1.15; break;
      }
      return;
    }
  }

  // Fallback outside active 38.4x38.4 m voxel window: bilinear coarse 1.5 m grid
  const double fx = (x - originX) / CELL_M + GRID_N * 0.5;
  const double fz = (z - originZ) / CELL_M + GRID_N * 0.5;
  const int gx = std::clamp(static_cast<int>(std::floor(fx)), 0, GRID_N - 2);
  const int gz = std::clamp(static_cast<int>(std::floor(fz)), 0, GRID_N - 2);
  const double tx = std::clamp(fx - gx, 0.0, 1.0);
  const double tz = std::clamp(fz - gz, 0.0, 1.0);

  const double h00 = cellSurfaceY(gx, gz);
  const double h10 = cellSurfaceY(gx + 1, gz);
  const double h01 = cellSurfaceY(gx, gz + 1);
  const double h11 = cellSurfaceY(gx + 1, gz + 1);
  out.y = (h00 * (1.0 - tx) + h10 * tx) * (1.0 - tz) + (h01 * (1.0 - tx) + h11 * tx) * tz;

  const double dhdx = ((h10 - h00) * (1.0 - tz) + (h11 - h01) * tz) / CELL_M;
  const double dhdz = ((h01 - h00) * (1.0 - tx) + (h11 - h10) * tx) / CELL_M;
  const double invL = 1.0 / std::sqrt(dhdx * dhdx + 1.0 + dhdz * dhdz);
  out.nx = -dhdx * invL;
  out.ny = invL;
  out.nz = -dhdz * invL;

  const Cell& c = cellAt(gx, gz);
  switch (c.surface) {
    case OffroadSurface::LogBridge:
      out.grip = 0.78; out.rolling = 1.4; break;
    case OffroadSurface::Dirt:
      out.grip = 0.74; out.rolling = 1.8; break;
    case OffroadSurface::Mud:
      out.grip = std::max(0.26, 0.48 - c.rutDepth * 0.35);
      out.rolling = 3.2 + c.rutDepth * 6.5;
      break;
    case OffroadSurface::DeepSwamp:
      out.grip = std::max(0.18, 0.34 - c.rutDepth * 0.32);
      out.rolling = 5.2 + c.rutDepth * 9.5;
      break;
    case OffroadSurface::DeepSnow:
      out.grip = std::max(0.24, 0.44 - c.rutDepth * 0.25);
      out.rolling = 3.6 + c.rutDepth * 6.0;
      break;
    case OffroadSurface::RiverBed:
      out.grip = 0.46; out.rolling = 4.2; break;
    case OffroadSurface::ThinIce:
      out.grip = c.iceIntegrity > 0.25f ? 0.22 : 0.42;
      out.rolling = c.iceIntegrity > 0.25f ? 1.1 : 4.5;
      break;
    case OffroadSurface::ThickIce:
      out.grip = 0.26; out.rolling = 1.15; break;
  }
}

void OffroadTerrain::applyBellyDrag(Vehicle& v, double dt) {
  (void)dt;
  lastBellyPenetration = 0.0;
  lastBellyDragN = 0.0;
  lastHighCentered = false;
  if (!voxelReady) return;

  // Floorpan / axle / differential ground clearance in body frame
  const double bellyClearance = v.spec.wheelRadius * 0.74;
  const double bodyFloorY = bellyClearance - v.spec.cgHeight;
  const double halfWb = v.spec.wheelbase * 0.40;
  const double halfLat = std::min(0.42, v.spec.track * 0.24);

  double maxPen = 0.0;
  double sumPen = 0.0;
  double sumVisc = 0.0;
  int hits = 0;

  for (int iz = -2; iz <= 2; iz++) {
    const double bz = (static_cast<double>(iz) / 2.0) * halfWb;
    for (int ix = -1; ix <= 1; ix++) {
      const double bx = static_cast<double>(ix) * halfLat;
      double rx = 0.0, ry = 0.0, rz = 0.0;
      rotateByQuat(v.quat, bx, bodyFloorY, bz, rx, ry, rz);
      const double px = v.pos[0] + rx;
      const double py = v.pos[1] + ry;
      const double pz = v.pos[2] + rz;

      VoxelColumn vc;
      if (!sampleVoxelAt(px, pz, vc)) continue;
      if (!isSoftSurface(vc.surface)) continue;
      const double surfY = voxelSurfaceY(px, pz);
      const double pen = surfY - py;
      if (pen > 0.004) {
        hits++;
        sumPen += pen;
        maxPen = std::max(maxPen, pen);
        sumVisc += std::max(0.4, surfaceViscosity(vc.surface));
      }
    }
  }

  if (hits == 0 || maxPen <= 0.004) return;

  const double meanPen = sumPen / static_cast<double>(hits);
  const double avgVisc = sumVisc / static_cast<double>(hits);
  lastBellyPenetration = maxPen;

  // Belly-drag + viscous mud suction opposing chassis motion (strictly bounded so drag never reverses velocity!)
  const double safeDt = std::max(0.015, dt);
  const double penFrac = std::clamp(meanPen / 0.14, 0.0, 1.4);
  const double hSpeed = std::hypot(v.vel[0], v.vel[2]);
  const double baseDrag = v.spec.mass * (3.2 + 7.5 * penFrac) * avgVisc;
  const double rawDragForce = std::min(v.spec.mass * 11.5, baseDrag * (0.28 + hSpeed * 0.85));
  const double maxStableForce = v.spec.mass * hSpeed * 0.65 / safeDt;
  const double appliedForce = std::min(rawDragForce, maxStableForce);

  if (hSpeed > 0.04) {
    v.extForce[0] -= (v.vel[0] / hSpeed) * appliedForce;
    v.extForce[2] -= (v.vel[2] / hSpeed) * appliedForce;
  } else {
    const double dampK = std::min(baseDrag * 1.2, v.spec.mass * 0.5 / safeDt);
    v.extForce[0] -= v.vel[0] * dampK;
    v.extForce[2] -= v.vel[2] * dampK;
  }

  // Upward normal support from the raised central crown ridge (partially unloads tires -> true high-centering!)
  const double supportLift = std::min(v.spec.mass * 9.81 * 0.52, meanPen * v.spec.mass * 22.0);
  v.extForce[1] += supportLift;

  lastBellyDragN = rawDragForce;
  lastHighCentered = (meanPen > 0.045 || maxPen > 0.095);
}

void OffroadTerrain::stepVehicleInteraction(Vehicle& v, double dt, double& outMaxRut, double& outWaterDepth, OffroadSurface& outDominantSurf, int& outIceCracks,
                                            std::vector<OffroadSprayEvent>* outSpray, int axles, bool lowTirePressure) {
  const double h = std::clamp(dt, 0.0, 0.08);
  if (h <= 0.0) return;

  lowTirePressureActive = lowTirePressure;
  // Keep the 256x256 (38.4 x 38.4 m) active high-res voxel window centered on the vehicle
  recenterVoxelWindow(v.pos[0], v.pos[2], false);

  outMaxRut = 0.0;
  outWaterDepth = 0.0;
  outDominantSurf = OffroadSurface::Dirt;
  lastMiddleAxleThrustN = 0.0;
  lastRutSteerResistN = 0.0;
  lastWaterSurfaceY = -10.0;
  int surfScore = -1;

  // Vehicle horizontal basis: forward is (-sin(yaw), -cos(yaw)), right is (cos(yaw), -sin(yaw))
  const double vehFwdX = -std::sin(v.yaw);
  const double vehFwdZ = -std::cos(v.yaw);
  const double vehRightX = std::cos(v.yaw);
  const double vehRightZ = -std::sin(v.yaw);
  // MudRunner CTIS Tire Pressure Air-Down (0.9 bar): widens contact patch (+25% W, +20% L) & cuts soft sinkage ~28%!
  const double patchWMul = lowTirePressure ? 1.25 : 1.0;
  const double patchLMul = lowTirePressure ? 1.20 : 1.0;
  const double digPressMul = lowTirePressure ? 0.72 : 1.0;
  const double tractionPressMul = lowTirePressure ? 1.22 : 1.0;
  const double tireHalfW = std::clamp(v.spec.wheelRadius * 0.44, 0.18, 0.30) * patchWMul;
  const double tireHalfL = std::clamp(v.spec.wheelRadius * 0.72, 0.28, 0.44) * patchLMul;

  for (int i = 0; i < 4; i++) {
    const WheelState& wh = v.wheels[static_cast<size_t>(i)];
    int gx = 0, gz = 0;
    if (!inGrid(wh.hx, wh.hz, gx, gz)) continue;
    Cell& c = cellAt(gx, gz);

    // Track dominant difficult surface for HUD readout
    const int prio = (c.surface == OffroadSurface::ThinIce) ? 6
                     : (c.surface == OffroadSurface::DeepSwamp) ? 5
                     : (c.surface == OffroadSurface::RiverBed) ? 4
                     : (c.surface == OffroadSurface::Mud) ? 3
                     : (c.surface == OffroadSurface::DeepSnow) ? 2 : 1;
    if (prio > surfScore) {
      surfScore = prio;
      outDominantSurf = c.surface;
    }

    // 1. Volume-conserving 15 cm voxel rut sculpting (outer berm + central crown ridge + forward bow wave)
    const double wheelSpd = std::abs(wh.omega) * v.spec.wheelRadius;
    const double slip = std::abs(wheelSpd - std::abs(v.speed)) + std::abs(wh.slipRatio) * 2.4;
    const double loadNorm = std::clamp(wh.load / std::max(4000.0, v.spec.mass * 2.4), 0.15, 2.5);
    const bool soft = (c.surface == OffroadSurface::Mud || c.surface == OffroadSurface::DeepSwamp ||
                       c.surface == OffroadSurface::DeepSnow || c.surface == OffroadSurface::Dirt);

    // Outward side normal for this wheel (wheels 0,2 are left -> -right; wheels 1,3 are right -> +right)
    const double sideSign = (i == 1 || i == 3) ? 1.0 : -1.0;
    const double travelSign = (wh.omega < -0.2 || v.speed < -0.2) ? -1.0 : 1.0;
    const double steerYaw = v.yaw - wh.steer;
    const double wFwdX = -std::sin(steerYaw) * travelSign;
    const double wFwdZ = -std::cos(steerYaw) * travelSign;
    const double wSideOutX = std::cos(steerYaw) * sideSign;
    const double wSideOutZ = -std::sin(steerYaw) * sideSign;

    if (wh.contact && soft) {
      const double visc = surfaceViscosity(c.surface);
      // Heavy off-roaders carve immediate tactile tracks even in low-range, while aired-down tires cut mud sinkage ~28%
      const double digRate = (0.095 + slip * 0.115) * loadNorm * visc * digPressMul;
      double localRut = 0.0;
      sculptWheelPatch(wh.hx, wh.hz, wFwdX, wFwdZ, wSideOutX, wSideOutZ,
                       tireHalfW, tireHalfL, digRate * h, slip, h,
                       c.surface != OffroadSurface::DeepSnow, &localRut);

      // Keep coarse cell summary synchronized for far terrain & HUD
      const float maxCoarseSink = (c.surface == OffroadSurface::DeepSwamp) ? 0.62f : (c.surface == OffroadSurface::Mud ? 0.46f : 0.36f);
      const float prevRut = c.rutDepth;
      const float nextCoarse = std::min(maxCoarseSink, std::max(c.rutDepth, static_cast<float>(localRut)));
      if (nextCoarse > prevRut + 0.002f) {
        const float delta = nextCoarse - prevRut;
        c.rutDepth = nextCoarse;
        for (const int dx : {-1, 1}) {
          const int nx = std::clamp(gx + dx, 0, GRID_N - 1);
          cellAt(nx, gz).bermH = std::min(0.24f, cellAt(nx, gz).bermH + delta * 0.30f);
        }
        markDirty(gx, gz);
      }

      lastWheelSinkage[static_cast<size_t>(i)] = static_cast<float>(localRut);
      outMaxRut = std::max(outMaxRut, localRut);

      // Progressive wheel & lower-body mud/snow coating buildup
      if (c.surface == OffroadSurface::Mud || c.surface == OffroadSurface::DeepSwamp || c.surface == OffroadSurface::DeepSnow) {
        const float coatRate = static_cast<float>((0.08 + localRut * 1.1 + wheelSpd * 0.04) * h);
        lastWheelMudCoat[static_cast<size_t>(i)] = std::min(1.0f, lastWheelMudCoat[static_cast<size_t>(i)] + coatRate);
        lastBodyMudCoat = std::min(1.0f, lastBodyMudCoat + coatRate * 0.25f);
      }

      // Viscous bog suction drag opposing velocity when deeply sunk (reduced ~18% when aired down to 0.9 bar)
      if (localRut > 0.14) {
        const double dragK = (localRut - 0.12) * v.spec.mass * (c.surface == OffroadSurface::DeepSwamp ? 3.8 : 2.1) *
                             (lowTirePressure ? 0.82 : 1.0);
        v.extForce[0] -= v.vel[0] * dragK * 0.25;
        v.extForce[2] -= v.vel[2] * dragK * 0.25;
      }

      // Aired-down soft-ground traction bonus (+22% extra flotation/bite) vs firm-ground high-speed sidewall drag
      if (lowTirePressure) {
        if ((c.surface == OffroadSurface::Mud || c.surface == OffroadSurface::DeepSwamp || c.surface == OffroadSurface::DeepSnow) &&
            v.engineRunning && v.gear != 0 && v.engineLoad > 0.08 && std::abs(v.speed) < 9.0) {
          const double driveSign = (v.gear < 0) ? -1.0 : 1.0;
          const double biteN = v.spec.mass * 0.42 * std::clamp(v.engineLoad, 0.0, 1.0) * 0.25;
          v.extForce[0] += vehFwdX * driveSign * biteN;
          v.extForce[2] += vehFwdZ * driveSign * biteN;
        } else if (c.surface == OffroadSurface::Dirt && std::abs(v.speed) > 7.5) {
          const double over = std::abs(v.speed) - 7.5;
          const double hystDrag = v.spec.mass * over * 0.35 * 0.25;
          v.extForce[0] -= (v.vel[0] / std::max(0.1, std::abs(v.speed))) * hystDrag;
          v.extForce[2] -= (v.vel[2] / std::max(0.1, std::abs(v.speed))) * hystDrag;
        }
      }

      // MudRunner deep-rut steering wall resistance on front steered wheels (i = 0, 1):
      // when front tires sit buried >12 cm in clay ruts, rut sidewalls resist lateral climb-out
      if (i < 2 && localRut > 0.12 && std::abs(wh.steer) > 0.08) {
        const double wallPen = std::clamp((localRut - 0.12) / 0.28, 0.0, 1.0);
        const double latVel = v.vel[0] * vehRightX + v.vel[2] * vehRightZ;
        const double wallForce = wallPen * v.spec.mass * visc * (1.25 * std::abs(latVel) + 0.55 * std::abs(wh.steer));
        const double resistSign = (wh.steer > 0.0) ? -1.0 : 1.0;
        const double latClamp = std::min(wallForce, v.spec.mass * 3.2);
        v.extForce[0] += vehRightX * resistSign * latClamp * 0.18;
        v.extForce[2] += vehRightZ * resistSign * latClamp * 0.18;
        lastRutSteerResistN += latClamp;
      }

      // Tangential mud flecks & fine spray ejected cleanly from the rear lower quadrant of each spinning tire
      const double flingIntensity = wheelSpd * (0.35 + localRut * 4.0);
      if (outSpray && wheelSpd > 1.3 && (slip > 0.35 || localRut > 0.05)) {
        const double rearX = -wFwdX;
        const double rearZ = -wFwdZ;
        const double ejectSpd = std::clamp(wheelSpd * 0.58, 1.4, 7.8);
        const double liftSpd = std::clamp(1.15 + flingIntensity * 0.36, 1.1, 3.4);
        const double spawnX = wh.hx + rearX * v.spec.wheelRadius * 0.76 + wSideOutX * 0.06;
        const double spawnY = wh.hy - v.spec.wheelRadius * 0.42;
        const double spawnZ = wh.hz + rearZ * v.spec.wheelRadius * 0.76 + wSideOutZ * 0.06;
        // Compact angular mud/snow fleck burst
        outSpray->push_back(OffroadSprayEvent{
            spawnX,
            spawnY,
            spawnZ,
            rearX * ejectSpd + wSideOutX * 0.32,
            liftSpd,
            rearZ * ejectSpd + wSideOutZ * 0.32,
            c.surface,
            static_cast<float>(wh.omega),
            static_cast<float>(std::max(0.06, localRut)),
            true});
        // Fine wet mud mist / snow plume droplets trailing off the spinning tire arc
        if (slip > 0.55 || localRut > 0.08) {
          outSpray->push_back(OffroadSprayEvent{
              spawnX, spawnY + 0.06, spawnZ,
              -v.vel[0] * 0.20 + rearX * ejectSpd * 0.55 + wSideOutX * 0.22,
              0.95 + wheelSpd * 0.22,
              -v.vel[2] * 0.20 + rearZ * ejectSpd * 0.55 + wSideOutZ * 0.22,
              c.surface,
              static_cast<float>(wh.omega),
              static_cast<float>(localRut),
              false});
        }
      }
    }

    // 2. Cracking river ice into 3D interlocking buoyant Voronoi slabs under heavy axle load!
    const bool onCrackableIce = (c.surface == OffroadSurface::ThinIce) ||
                                (c.surface == OffroadSurface::ThickIce && v.spec.mass > 8500.0 && loadNorm > 1.35);
    if (wh.contact && onCrackableIce && c.iceIntegrity > 0.0f) {
      const double iceStrength = (c.surface == OffroadSurface::ThinIce) ? 1.0 : 3.4;
      const double crackRate = ((0.30 + loadNorm * 0.48) / iceStrength) * (std::abs(v.speed) < 2.2 ? 1.4 : 0.85);
      const float before = c.iceIntegrity;
      c.iceIntegrity = std::max(0.0f, c.iceIntegrity - static_cast<float>(crackRate * h));
      if (before >= 0.25f && c.iceIntegrity < 0.25f) {
        outIceCracks++;
        fractureIceZone(wh.hx, wh.hz, 3.6);
      }
    }

    // 3. Water buoyancy, rushing river cross-current, mud wash-off & hydrodynamic splash
    const double waterDepth = static_cast<double>(c.waterY) - (wh.hy - v.spec.wheelRadius);
    if (waterDepth > 0.05 && !(c.surface == OffroadSurface::ThickIce && c.iceIntegrity > 0.25f) &&
        !(c.surface == OffroadSurface::ThinIce && c.iceIntegrity > 0.25f)) {
      outWaterDepth = std::max(outWaterDepth, waterDepth);
      lastWaterSurfaceY = std::max(lastWaterSurfaceY, static_cast<double>(c.waterY));
      const double sub = std::clamp(waterDepth / 1.4, 0.0, 1.0);
      v.extForce[1] += v.spec.mass * 2.2 * sub * 0.25;
      v.extForce[0] += (static_cast<double>(c.flowX) - v.vel[0]) * v.spec.mass * 0.55 * sub * 0.25;
      v.extForce[2] += (static_cast<double>(c.flowZ) - v.vel[2]) * v.spec.mass * 0.55 * sub * 0.25;
      // Clean flowing river water slowly rinses mud off wheels
      if (c.surface == OffroadSurface::RiverBed) {
        lastWheelMudCoat[static_cast<size_t>(i)] = std::max(0.0f, lastWheelMudCoat[static_cast<size_t>(i)] - static_cast<float>(0.15 * h));
      }
      if (outSpray && (std::abs(v.speed) > 1.2 || wheelSpd > 1.5)) {
        outSpray->push_back(OffroadSprayEvent{
            wh.hx, static_cast<double>(c.waterY) + 0.05, wh.hz,
            static_cast<double>(c.flowX) * 0.3, 1.6 + std::abs(v.speed) * 0.35, 0.0,
            OffroadSurface::RiverBed,
            static_cast<float>(wh.omega), 0.15f, false});
      }
    }
  }

  // True multi-axle 6x6 / 8x8 bogie physics: sample each middle axle's exact voxel columns,
  // carve continuous middle tracks, provide independent bogie vertical support & real driven traction!
  const int effAxles = std::max(axles, v.spec.wheelbase >= 5.0 ? 4 : (v.spec.wheelbase >= 3.8 ? 3 : 2));
  if (effAxles >= 3) {
    std::vector<double> midFracs;
    if (effAxles == 3) midFracs = {0.54};
    else midFracs = {0.34, 0.67};

    const double driveSign = (v.gear < 0) ? -1.0 : 1.0;
    const double throttleDrive = (v.engineRunning && v.gear != 0) ? std::clamp(v.engineLoad, 0.0, 1.0) : 0.0;
    const double diffBonus = v.diffLock ? 1.42 : 1.0;
    const double lowBonus = v.lowRange ? 1.38 : 1.0;
    const double awdMul = v.awdActive ? 1.0 : 0.55;

    for (const double frac : midFracs) {
      for (int side = 0; side < 2; side++) {
        const WheelState& wf = v.wheels[static_cast<size_t>(side)];
        const WheelState& wr = v.wheels[static_cast<size_t>(2 + side)];
        if (!wf.contact && !wr.contact) continue;
        const double mx = wf.hx + (wr.hx - wf.hx) * frac;
        const double mz = wf.hz + (wr.hz - wf.hz) * frac;
        const double sideSign = (side == 1) ? 1.0 : -1.0;
        const double omega = (1.0 - frac) * std::abs(wf.omega) + frac * std::abs(wr.omega);
        const double wheelSpd = omega * v.spec.wheelRadius;
        const double slip = std::abs(wheelSpd - std::abs(v.speed)) + 0.5 * (std::abs(wf.slipRatio) + std::abs(wr.slipRatio)) * 2.0;

        VoxelColumn vc;
        if (sampleVoxelAt(mx, mz, vc)) {
          if (isSoftSurface(vc.surface)) {
            const double digRate = (0.042 + slip * 0.075) * surfaceViscosity(vc.surface) * digPressMul;
            sculptWheelPatch(mx, mz, vehFwdX, vehFwdZ, vehRightX * sideSign, vehRightZ * sideSign,
                             tireHalfW, tireHalfL * 0.85, digRate * h, slip, h,
                             vc.surface != OffroadSurface::DeepSnow, &outMaxRut);
          }
          // Independent bogie vertical support + real driven middle-axle clawing thrust!
          const double surfGrip = (vc.surface == OffroadSurface::DeepSwamp) ? 0.42
                                  : (vc.surface == OffroadSurface::Mud) ? 0.62
                                  : (vc.surface == OffroadSurface::DeepSnow) ? 0.58
                                  : (vc.surface == OffroadSurface::ThinIce || vc.surface == OffroadSurface::ThickIce) ? 0.34
                                  : 0.88;
          const double bogieWeight = (v.spec.mass * 9.81) / static_cast<double>(effAxles * 2);
          const double compBoost = 1.0 + 0.28 * static_cast<double>(vc.compaction);
          const double softMul = (vc.surface == OffroadSurface::Mud || vc.surface == OffroadSurface::DeepSwamp || vc.surface == OffroadSurface::DeepSnow)
                                     ? tractionPressMul
                                     : 1.0;
          if (throttleDrive > 0.04 && std::abs(v.speed) < 12.0) {
            const double wheelThrust = bogieWeight * surfGrip * compBoost * throttleDrive * diffBonus * lowBonus * awdMul * softMul * 0.34;
            v.extForce[0] += vehFwdX * driveSign * wheelThrust;
            v.extForce[2] += vehFwdZ * driveSign * wheelThrust;
            lastMiddleAxleThrustN += wheelThrust;
          }
        }
      }
    }
  }

  // Compute live cross-axle chassis frame-flex twist angle from diagonal wheel heights (MudRunner flexible ladder frame!)
  const double frontRoll = (v.wheels[0].hy - v.wheels[1].hy) / std::max(1.2, v.spec.track);
  const double rearRoll = (v.wheels[2].hy - v.wheels[3].hy) / std::max(1.2, v.spec.track);
  const double targetTwist = std::clamp((frontRoll - rearRoll) * 0.48, -0.15, 0.15);
  lastChassisTwistRad += (targetTwist - lastChassisTwistRad) * std::min(1.0, h * 9.0);

  // 4. Chassis belly-drag & high-centering physics against the sculpted central crown ridge
  applyBellyDrag(v, h);

  // 5. Rigid-body buoyancy, tilt & river drift for all dynamically fractured Voronoi ice slabs
  stepIceSlabs(v, h, outSpray);
}

// ----------------------------------------------------------------------------- OffroadSession & Multi-Point Winch

const char* winchSocketName(WinchSocket socket) {
  switch (socket) {
    case WinchSocket::Front: return "FRONT";
    case WinchSocket::Rear: return "REAR";
    case WinchSocket::Left: return "LEFT";
    case WinchSocket::Right: return "RIGHT";
  }
  return "FRONT";
}

std::array<double, 3> winchSocketWorldPos(const Vehicle& v, WinchSocket socket) {
  const double halfL = v.spec.length.value_or(4.6) * 0.48;
  const double halfW = v.spec.width.value_or(2.1) * 0.50;
  double lx = 0.0, ly = 0.12, lz = 0.0;
  switch (socket) {
    case WinchSocket::Front: lz = -halfL; ly = 0.05; break;
    case WinchSocket::Rear:  lz = +halfL; ly = 0.08; break;
    case WinchSocket::Left:  lx = -halfW; ly = 0.65; break;
    case WinchSocket::Right: lx = +halfW; ly = 0.65; break;
  }
  double wx = 0.0, wy = 0.0, wz = 0.0;
  rotateByQuat(v.quat, lx, ly, lz, wx, wy, wz);
  return {v.pos[0] + wx, v.pos[1] + wy, v.pos[2] + wz};
}

void OffroadSession::start(const std::string& mapId, const std::string& rig, double ox, double oy, double oz) {
  rigId = rig;
  const OffroadRigDef* r = findOffroadRig(rig);
  rigAxles = r ? r->axles : 2;
  snorkelHeight = r ? r->snorkelHeight : 1.68;
  fuelCapacityL = r ? r->fuelCapacityL : 110.0;
  fuelLiters = fuelCapacityL;
  fuelBurnLph = 0.0;
  lowTirePressure = false;
  tirePressureBar = 2.4;
  cargoLoaded = false;
  onRefuelPad = false;
  lastStageMessage.clear();
  terrain.generate(mapId, ox, oy, oz);
  winch = WinchState{};
  winch.maxForceN = r ? r->winchForceN : 30000.0;
  nextCheckpoint = 0;
  missionComplete = false;
  maxRutDepth = 0.0;
  currentWaterDepth = 0.0;
  dominantSurface = OffroadSurface::Dirt;
  iceCracksTotal = 0;
  saplingsUprootedTotal = 0;
  bellyDragN = 0.0;
  highCentered = false;
  intakeWaterRatio = 0.0;
  waterDamage = 0.0;
  hydroLocked = false;
  chassisTwistRad = 0.0;
  middleAxleThrustN = 0.0;
  wheelCoating = {0.0f, 0.0f, 0.0f, 0.0f};
  bodyCoating = 0.0f;
  active = true;
}

void OffroadSession::stop() {
  active = false;
  winch.attached = false;
  winch.anchorIndex = -1;
}

void OffroadSession::drainEngineWater() {
  waterDamage = 0.0;
  intakeWaterRatio = 0.0;
  hydroLocked = false;
  if (fuelLiters < fuelCapacityL * 0.25) {
    fuelLiters = fuelCapacityL * 0.50;
  }
}

bool OffroadSession::toggleTirePressure() {
  setTirePressure(!lowTirePressure);
  return lowTirePressure;
}

void OffroadSession::setTirePressure(bool low) {
  lowTirePressure = low;
  tirePressureBar = low ? 0.9 : 2.4;
  terrain.lowTirePressureActive = low;
}

const OffroadStage* OffroadSession::currentStage() const {
  if (nextCheckpoint < terrain.stages.size()) return &terrain.stages[nextCheckpoint];
  return nullptr;
}

int OffroadSession::bestReachableAnchor(const Vehicle& v, WinchSocket* outSocket) const {
  if (!active) return -1;
  std::array<WinchSocket, 4> order = {WinchSocket::Front, WinchSocket::Rear, WinchSocket::Left, WinchSocket::Right};
  if (v.upright < 0.72) {
    const auto pL = winchSocketWorldPos(v, WinchSocket::Left);
    const auto pR = winchSocketWorldPos(v, WinchSocket::Right);
    const WinchSocket upper = (pL[1] >= pR[1]) ? WinchSocket::Left : WinchSocket::Right;
    const WinchSocket lower = (upper == WinchSocket::Left) ? WinchSocket::Right : WinchSocket::Left;
    order = {upper, lower, WinchSocket::Front, WinchSocket::Rear};
  } else if (v.gear == -1) {
    order = {WinchSocket::Rear, WinchSocket::Front, WinchSocket::Left, WinchSocket::Right};
  }
  for (const WinchSocket socket : order) {
    const std::array<double, 3> sockPos = winchSocketWorldPos(v, socket);
    double dirX = -std::sin(v.yaw), dirZ = -std::cos(v.yaw);
    if (socket == WinchSocket::Rear) { dirX = -dirX; dirZ = -dirZ; }
    else if (socket == WinchSocket::Left) { dirX = -std::cos(v.yaw); dirZ = std::sin(v.yaw); }
    else if (socket == WinchSocket::Right) { dirX = std::cos(v.yaw); dirZ = -std::sin(v.yaw); }
    int bestIdx = -1;
    double bestScore = -1e9;
    for (size_t i = 0; i < terrain.anchors.size(); i++) {
      const WinchAnchor& a = terrain.anchors[i];
      if (a.uprooted) continue;
      const double dx = a.x - sockPos[0];
      const double dz = a.z - sockPos[2];
      const double d = std::hypot(dx, dz);
      if (d < 2.0 || d > winch.maxRange) continue;
      const double align = (dx * dirX + dz * dirZ) / d;
      if (align < -0.15) continue;
      const double strengthBonus = a.isSapling ? -2.0 : 2.5;
      const double score = align * 18.0 - std::abs(d - 13.0) * 0.55 + strengthBonus;
      if (score > bestScore) {
        bestScore = score;
        bestIdx = static_cast<int>(i);
      }
    }
    if (bestIdx >= 0) {
      if (outSocket) *outSocket = socket;
      return bestIdx;
    }
  }
  return -1;
}

bool OffroadSession::attachWinchSocket(const Vehicle& v, WinchSocket socket) {
  if (!active) return false;
  const std::array<double, 3> sockPos = winchSocketWorldPos(v, socket);
  // Desired pull direction unit vector in XZ for this socket
  double dirX = -std::sin(v.yaw), dirZ = -std::cos(v.yaw);
  if (socket == WinchSocket::Rear) { dirX = -dirX; dirZ = -dirZ; }
  else if (socket == WinchSocket::Left) { dirX = -std::cos(v.yaw); dirZ = std::sin(v.yaw); }
  else if (socket == WinchSocket::Right) { dirX = std::cos(v.yaw); dirZ = -std::sin(v.yaw); }

  int bestIdx = -1;
  double bestScore = -1e9;
  for (size_t i = 0; i < terrain.anchors.size(); i++) {
    const WinchAnchor& a = terrain.anchors[i];
    if (a.uprooted) continue;
    const double dx = a.x - sockPos[0];
    const double dz = a.z - sockPos[2];
    const double d = std::hypot(dx, dz);
    if (d < 2.0 || d > winch.maxRange) continue;
    const double align = (dx * dirX + dz * dirZ) / d;
    if (align < -0.15) continue;
    // Prefer sturdy mature trees/boulders slightly over weak saplings
    const double strengthBonus = a.isSapling ? -2.0 : 2.5;
    const double score = align * 18.0 - std::abs(d - 13.0) * 0.55 + strengthBonus;
    if (score > bestScore) {
      bestScore = score;
      bestIdx = static_cast<int>(i);
    }
  }
  if (bestIdx < 0) return false;
  winch.attached = true;
  winch.socket = socket;
  winch.anchorIndex = bestIdx;
  winch.anchor = terrain.anchors[static_cast<size_t>(bestIdx)];
  winch.attachWorld = sockPos;
  winch.cableLength = std::hypot(winch.anchor.x - sockPos[0], winch.anchor.z - sockPos[2]);
  winch.lastSnapUprooted = false;
  return true;
}

bool OffroadSession::toggleWinch(const Vehicle& v) {
  if (!active) return false;
  if (winch.attached) {
    winch.attached = false;
    winch.anchorIndex = -1;
    winch.currentTensionN = 0.0;
    return false;
  }
  // Smart MudRunner socket order:
  // 1) Overturned / severely rolled (upright < 0.72): attach upper side rail to winch back upright!
  // 2) Reverse gear: prioritize rear bumper recovery
  // 3) Normal driving: front bumper first, with automatic fallback to rear / left / right!
  std::array<WinchSocket, 4> order = {WinchSocket::Front, WinchSocket::Rear, WinchSocket::Left, WinchSocket::Right};
  if (v.upright < 0.72) {
    // Check which side rail is higher in world Y so pulling rolls the rig back onto its wheels
    const auto pL = winchSocketWorldPos(v, WinchSocket::Left);
    const auto pR = winchSocketWorldPos(v, WinchSocket::Right);
    const WinchSocket upper = (pL[1] >= pR[1]) ? WinchSocket::Left : WinchSocket::Right;
    const WinchSocket lower = (upper == WinchSocket::Left) ? WinchSocket::Right : WinchSocket::Left;
    order = {upper, lower, WinchSocket::Front, WinchSocket::Rear};
  } else if (v.gear == -1) {
    order = {WinchSocket::Rear, WinchSocket::Front, WinchSocket::Left, WinchSocket::Right};
  }
  for (const WinchSocket sock : order) {
    if (attachWinchSocket(v, sock)) return true;
  }
  return false;
}

bool OffroadSession::cycleWinchAnchor(const Vehicle& v) {
  if (!active) return false;
  const int startSock = winch.attached ? ((static_cast<int>(winch.socket) + 1) % 4) : 0;
  for (int k = 0; k < 4; k++) {
    const WinchSocket sock = static_cast<WinchSocket>((startSock + k) % 4);
    if (attachWinchSocket(v, sock)) return true;
  }
  return false;
}

void OffroadSession::step(Vehicle& v, bool winchPull, double dt, std::vector<OffroadSprayEvent>* outSpray) {
  if (!active) return;
  const double safeDt = std::clamp(dt, 0.0, 0.08);
  winch.lastSnapUprooted = false;
  lastStageMessage.clear();

  terrain.stepVehicleInteraction(v, safeDt, maxRutDepth, currentWaterDepth, dominantSurface, iceCracksTotal, outSpray, rigAxles, lowTirePressure);
  bellyDragN = terrain.lastBellyDragN;
  highCentered = terrain.lastHighCentered;
  chassisTwistRad = terrain.lastChassisTwistRad;
  middleAxleThrustN = terrain.lastMiddleAxleThrustN;
  wheelCoating = terrain.lastWheelMudCoat;
  bodyCoating = terrain.lastBodyMudCoat;

  // --- Authentic Snorkel Water Ingress & Hydro-Lock Physics ---
  const double tiltDrop = std::max(0.0, 1.0 - std::clamp(v.upright, 0.0, 1.0)) * 0.85;
  const double effectiveSnorkel = std::max(0.55, snorkelHeight - tiltDrop);
  intakeWaterRatio = (currentWaterDepth > 0.05) ? (currentWaterDepth / effectiveSnorkel) : 0.0;
  if (intakeWaterRatio >= 1.0) {
    // Water above snorkel intake: rapid hydro-lock water ingress!
    const double overM = currentWaterDepth - effectiveSnorkel;
    waterDamage = std::min(1.0, waterDamage + (0.48 + 0.65 * overM) * safeDt);
    if (waterDamage >= 1.0) {
      hydroLocked = true;
      v.engineRunning = false;
      v.rpm = 0.0;
    }
  } else if (intakeWaterRatio < 0.72 && !hydroLocked && waterDamage > 0.0) {
    // Minor splash moisture clears slowly once out of deep water
    waterDamage = std::max(0.0, waterDamage - 0.12 * safeDt);
  }
  if (hydroLocked) {
    // Engine stays hydro-locked until drained/repaired (cannot run underwater!)
    v.engineRunning = false;
  }

  // --- Multi-Point Interactive Winch Physics (Off-Center Torque + Root-Snapping Saplings!) ---
  if (winch.attached) {
    winch.attachWorld = winchSocketWorldPos(v, winch.socket);
    const double dx = winch.anchor.x - winch.attachWorld[0];
    const double dy = (winch.anchor.y + 0.75) - winch.attachWorld[1];
    const double dz = winch.anchor.z - winch.attachWorld[2];
    const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dist > winch.maxRange * 1.18 || dist < 1.6) {
      winch.attached = false;
      winch.anchorIndex = -1;
      winch.currentTensionN = 0.0;
    } else {
      if (winchPull) winch.cableLength = std::max(1.8, std::min(winch.cableLength, dist) - 2.3 * safeDt);
      const double stretch = dist - winch.cableLength;
      double pull = 0.0;
      if (winchPull) pull = winch.maxForceN;
      else if (stretch > 0.02) pull = std::min(winch.maxForceN, stretch * winch.maxForceN * 1.8);
      winch.currentTensionN = pull;

      // Sapling overload check: young saplings bend & SNAP OUT BY THE ROOTS if pulled past maxStrengthN!
      bool snapped = false;
      if (winch.anchorIndex >= 0 && static_cast<size_t>(winch.anchorIndex) < terrain.anchors.size()) {
        WinchAnchor& liveAnchor = terrain.anchors[static_cast<size_t>(winch.anchorIndex)];
        if (liveAnchor.isSapling && pull > liveAnchor.maxStrengthN) {
          const double overload = (pull - liveAnchor.maxStrengthN) / std::max(4000.0, liveAnchor.maxStrengthN);
          liveAnchor.bendFrac = std::min(1.0, liveAnchor.bendFrac + (1.15 + 1.4 * overload) * safeDt);
          winch.anchor.bendFrac = liveAnchor.bendFrac;
          if (liveAnchor.bendFrac >= 1.0) {
            liveAnchor.uprooted = true;
            winch.anchor.uprooted = true;
            winch.attached = false;
            winch.anchorIndex = -1;
            winch.currentTensionN = 0.0;
            winch.lastSnapUprooted = true;
            saplingsUprootedTotal++;
            snapped = true;
          }
        } else if (liveAnchor.bendFrac > 0.0) {
          liveAnchor.bendFrac = std::max(0.0, liveAnchor.bendFrac - 1.5 * safeDt);
          winch.anchor.bendFrac = liveAnchor.bendFrac;
        }
      }

      if (!snapped && pull > 1.0 && dist > 1e-4 && safeDt > 0.0) {
        const double ux = dx / dist, uy = dy / dist, uz = dz / dist;
        // Apply genuine off-center impulse (force + r x F torque!) so front bumper steers nose & side rail rights rolled trucks!
        const double jx = ux * pull * safeDt;
        const double jy = std::max(-0.25, uy) * pull * 0.55 * safeDt;
        const double jz = uz * pull * safeDt;
        v.applyImpulse(winch.attachWorld[0], winch.attachWorld[1], winch.attachWorld[2], jx, jy, jz);
      }
    }
  } else {
    winch.currentTensionN = 0.0;
  }

  // --- Authentic Off-Road Fuel Load & Refuel Pads (scales with AWD, LOW, Diff-Lock & Deep-Mud Load!) ---
  onRefuelPad = false;
  for (const OffroadStage& st : terrain.stages) {
    if (st.refuelPad && std::hypot(v.pos[0] - st.pos[0], v.pos[2] - st.pos[2]) < 9.5) {
      onRefuelPad = true;
      break;
    }
  }
  if (onRefuelPad) {
    fuelLiters = std::min(fuelCapacityL, fuelLiters + 18.0 * safeDt);
  }
  if (v.engineRunning && !hydroLocked) {
    const double idleLph = 2.4 + static_cast<double>(std::max(0, rigAxles - 2)) * 1.1;
    // Account for sustained high-RPM load smoothly even across single-tick rev-limiter cuts
    const double rpmFrac = std::clamp((v.rpm - v.spec.idleRpm) / std::max(1000.0, v.spec.limiterRpm - v.spec.idleRpm), 0.0, 1.0);
    const double effLoad = std::max(std::clamp(v.engineLoad, 0.0, 1.0), rpmFrac * 0.65);
    const double loadLph = effLoad * (14.0 + static_cast<double>(rigAxles) * 6.5);
    const double awdMul = v.awdActive ? 1.18 : 1.0;
    const double lowMul = v.lowRange ? 1.16 : 1.0;
    const double diffMul = v.diffLock ? 1.08 : 1.0;
    const double mudMul = 1.0 + std::min(0.65, maxRutDepth * 1.55) + (bellyDragN > 500.0 ? 0.22 : 0.0) +
                          (winch.currentTensionN > 1000.0 ? 0.14 : 0.0);
    const double instBurn = (idleLph + loadLph) * awdMul * lowMul * diffMul * mudMul;
    fuelBurnLph = (fuelBurnLph <= 0.1) ? instBurn : (fuelBurnLph + (instBurn - fuelBurnLph) * std::min(1.0, safeDt * 8.0));
    // Gameplay-paced burn (6x expedition rate) so long heavy mud hauls reward careful route & fuel management
    fuelLiters = std::max(0.0, fuelLiters - fuelBurnLph * (safeDt / 3600.0) * 6.0);
    if (fuelLiters <= 1e-6) {
      fuelLiters = 0.0;
      v.engineRunning = false;
      v.rpm = 0.0;
    }
  } else {
    fuelBurnLph = 0.0;
  }

  // Advance authentic timber / supply delivery stages
  if (nextCheckpoint < terrain.checkpoints.size()) {
    const auto& cp = terrain.checkpoints[nextCheckpoint];
    if (std::hypot(v.pos[0] - cp[0], v.pos[2] - cp[2]) < 8.0) {
      const std::string doneId = nextCheckpoint < terrain.stages.size() ? terrain.stages[nextCheckpoint].id : "";
      const std::string doneLabel = nextCheckpoint < terrain.stages.size() ? terrain.stages[nextCheckpoint].label : "Stage";
      nextCheckpoint++;
      if (doneId == "loading") {
        cargoLoaded = true;
        const std::string nextLbl = (nextCheckpoint < terrain.stages.size()) ? terrain.stages[nextCheckpoint].label : "Delivery";
        lastStageMessage = "Cargo LOADED at " + doneLabel + " -> " + nextLbl;
      } else if (nextCheckpoint >= terrain.checkpoints.size()) {
        missionComplete = true;
        lastStageMessage = "DELIVERY COMPLETE! " + doneLabel;
      } else {
        const std::string nextLbl = (nextCheckpoint < terrain.stages.size()) ? terrain.stages[nextCheckpoint].label : "Delivery";
        lastStageMessage = doneLabel + " cleared -> " + nextLbl;
      }
    }
  }
}

std::string OffroadSession::statusLine(const Vehicle& v) const {
  char winchTag[40] = "";
  if (winch.attached) {
    std::snprintf(winchTag, sizeof winchTag, "[WINCH:%s] ", winchSocketName(winch.socket));
  }
  const char* waterTag = hydroLocked ? "[HYDRO-LOCK!] " : (intakeWaterRatio > 0.72 ? "[SNORKEL!] " : "");
  const char* stageLbl = currentStage() ? currentStage()->label.c_str() : "Delivered";
  char buf[340];
  std::snprintf(buf, sizeof buf,
                "OFF-ROAD %dx%d · %s%s%s[%.1fb] %s%s%s· %s (rut %.0fcm) · %.0fL (%.0fL/h) · %s (%zu/%zu)",
                rigAxles * 2, rigAxles * 2,
                v.awdActive ? "[AWD] " : "[2WD] ",
                v.diffLock ? "[DIFF] " : "",
                v.lowRange ? "[LOW] " : "[HI] ",
                tirePressureBar,
                winchTag,
                highCentered ? "[BELLY] " : "",
                waterTag,
                surfaceName(dominantSurface),
                maxRutDepth * 100.0,
                fuelLiters,
                fuelBurnLph,
                stageLbl,
                std::min(nextCheckpoint, terrain.checkpoints.size()),
                terrain.checkpoints.size());
  return buf;
}

}  // namespace fs
