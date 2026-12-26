// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Pan-Eurasian coordinate projections for seamless continental maps:
 *   - "utm32n":      Legacy ETRS89 / UTM zone 32N (EPSG:25832) anchored at Baunatal/Kassel
 *                    (or a custom `(originE, originN)` specified by a region manifest).
 *   - "lcc_eurasia": WGS84 Lambert Conformal Conic (2SP) with standard parallels
 *                    phi1 = 47.0 deg N, phi2 = 60.0 deg N, origin (51.2535 deg N, 9.4000 deg E),
 *                    maintaining < 1.2% scale error across 5,500+ km from Western Europe
 *                    through Germany, Poland, Belarus, Ukraine, Moscow, Kazan, Yekaterinburg,
 *                    and Omsk up to the western approach of Novosibirsk (~82.5 deg E).
 *
 * Pipeline role & callers:
 * - Bridges offline continental map builders (`tools/germany/projection.mjs`, which shares
 *   identical WGS84 ellipsoid and LCC-2SP formulas for bit-level parity) with runtime world
 *   streaming (`world/macroworld.h`, `world/mapsource.h`), border checkpoint placement
 *   (`sim/borderkpp.h`), and continental map outline reprojection (`ui/worldoutline.h`).
 * - Why two projections exist: UTM 32N stays sub-millimetre across Germany, but its Transverse
 *   Mercator scale distortion blows up past ~15 deg from 9 deg E. LCC-2SP keeps angular
 *   conformality and bounded linear distortion across the full European-Siberian corridor
 *   while preserving exact origin alignment `(0, 0)` near Baunatal/Kassel.
 *
 * World frame (metres): +X = east, +Y = up (metres ASL), +Z = south (-Z = grid north).
 */
#pragma once

#include <string>
#include <string_view>
#include <utility>

#include "geo/utm.h"

namespace fs {

/**
 * Selects the map-wide planar projection stored in a world/macro-world manifest.
 * - `Utm32N`: legacy regional maps (Baunatal, Germany UTM zone 32N).
 * - `LccEurasia`: seamless continental pan-Eurasian maps (WGS84 LCC-2SP).
 */
enum class ProjectionKind {
  Utm32N = 0,
  LccEurasia = 1,
};

/**
 * Standard WGS84 Lambert Conformal Conic (2SP) parameters for pan-Eurasian maps:
 * - `PHI1`/`PHI2` (47 N, 60 N): secant standard parallels where conformal scale `k = 1.0`,
 *   bracketing the primary European/Russian highway latitudes so scale error stays < 1.2%.
 * - `PHI0`/`LAM0` (51.2535 N, 9.4000 E): projection origin anchored near Baunatal/Kassel
 *   so `(x=0, z=0)` coincides with the legacy home region.
 */
inline constexpr double LCC_EURASIA_PHI1_DEG = 47.0;
inline constexpr double LCC_EURASIA_PHI2_DEG = 60.0;
inline constexpr double LCC_EURASIA_PHI0_DEG = 51.2535;
inline constexpr double LCC_EURASIA_LAM0_DEG = 9.4000;

/**
 * Parse a manifest projection identifier into a `ProjectionKind`.
 * Recognizes `"lcc_eurasia"`, `"eurasia"`, and `"lcc"` as `ProjectionKind::LccEurasia`;
 * any other string (including `"utm32n"` or empty) safely falls back to `ProjectionKind::Utm32N`.
 */
ProjectionKind parseProjection(std::string_view name);

/** Canonical manifest identifier string for serialization (`"utm32n"` or `"lcc_eurasia"`). */
const char* projectionName(ProjectionKind kind);

/**
 * Forward WGS84 Lambert Conformal Conic (2SP) projection:
 * maps geographic `(latDeg, lonDeg)` to pan-Eurasian world metres `(x = east, z = south)`.
 * Input latitude is clamped to `[-85.0, 89.5]` deg to avoid polar cone singularities (`t -> 0`),
 * and longitude difference is wrapped into `[-pi, pi]` around `LCC_EURASIA_LAM0_DEG`.
 */
std::pair<double, double> lccEurasiaLatLonToWorld(double latDeg, double lonDeg);

/**
 * Inverse WGS84 Lambert Conformal Conic (2SP) projection:
 * maps pan-Eurasian world metres `(x = east, z = south)` back to WGS84 `(latDeg, lonDeg)`.
 * Solves geodetic latitude via fixed-point iteration on the ellipsoidal conformal factor
 * (up to 8 iterations, converging to `< 1e-14` rad), with pole guard `rho < 1e-9`.
 */
std::pair<double, double> lccEurasiaWorldToLatLon(double x, double z);

/**
 * Exact analytical meridian convergence angle `gamma` (radians) = `n * wrap(lon - lam0)`.
 * Represents the clockwise angle from true geographic north to projection grid north (`-Z`),
 * needed when aligning true-north compass headings, sun azimuths, or aerial tiles at high eastings.
 */
double lccEurasiaConvergenceRad(double lonDeg);

/**
 * Exact local conformal scale factor `k(lat) = (rho * n) / (a * m)` along the WGS84 ellipsoid.
 * Equals `1.0` on the standard parallels (47 N and 60 N), slightly `< 1` between them, and
 * slightly `> 1` outside; independent of longitude due to rotational symmetry of the cone.
 */
double lccEurasiaScaleFactor(double latDeg);

/**
 * Active map projection descriptor carried by `MapSource`, `MacroWorld`, `WorldOutline`,
 * and `BorderKppSystem`.
 *
 * Encapsulates both the projection family (`Utm32N` vs `LccEurasia`) and, for UTM 32N maps,
 * the local anchor `(originE, originN)` in UTM metres (ignored when `kind == LccEurasia`,
 * whose origin is baked into `LCC_EURASIA_PHI0_DEG`/`LCC_EURASIA_LAM0_DEG`).
 */
struct WorldProjection {
  ProjectionKind kind = ProjectionKind::Utm32N;
  double originE = WORLD_ORIGIN_E;
  double originN = WORLD_ORIGIN_N;

  /**
   * Construct a `WorldProjection` from a manifest projection name and optional UTM origin.
   * Called by `MacroManifest::worldProjection()` when loading regional or continental manifests.
   */
  static WorldProjection fromName(std::string_view name, double originE = WORLD_ORIGIN_E, double originN = WORLD_ORIGIN_N) {
    WorldProjection p;
    p.kind = parseProjection(name);
    p.originE = originE;
    p.originN = originN;
    return p;
  }

  /** Project geographic WGS84/ETRS89 `(latDeg, lonDeg)` into active world metres `(x, z)`. */
  std::pair<double, double> latLonToWorld(double latDeg, double lonDeg) const;
  /** Unproject active world metres `(x, z)` back to geographic `(latDeg, lonDeg)` degrees. */
  std::pair<double, double> worldToLatLon(double x, double z) const;
  /** Meridian convergence angle (radians) between true north and grid north (`-Z`) at `(lat, lon)`. */
  double convergenceRad(double latDeg, double lonDeg) const;
  /** Local linear scale factor `k` (projected distance / true ellipsoidal distance) at `(lat, lon)`. */
  double scaleFactor(double latDeg, double lonDeg) const;
};

}  // namespace fs
