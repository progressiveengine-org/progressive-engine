// SPDX-License-Identifier: AGPL-3.0-only
/**
 * ETRS89 / UTM zone 32N (EPSG:25832) <-> geographic coordinates, plus the
 * simulator's local world frame.
 *
 * Pipeline role & callers:
 * - Foundational geodetic conversion layer used directly by legacy Baunatal/Germany
 *   subsystems and wrapped by `WorldProjection` in `geo/proj.h` for multi-projection
 *   continental maps.
 * - Callers span gameplay (`game/game.cpp`, `game/game_frame.cpp`, `game/game_reality.cpp`,
 *   `game/game_mapreport.cpp`, `game/outdoors.cpp`), UI (`ui/bigmap.cpp`, `ui/geolocate.cpp`,
 *   `ui/geoip.cpp`, `ui/netpanels.cpp`, `ui/editor/aerial.cpp`), reality/aerial imagery
 *   (`reality/aerial.cpp`), online Mapillary/street-level queries (`net/online.cpp`),
 *   road event placement (`sim/roadevents.cpp`), and fuel-station lookups (`world/fuelprices.cpp`).
 *
 * Projection math:
 * - Implements the ellipsoidal Transverse Mercator forward and inverse equations
 *   on GRS80 via the 3rd-order Kruger n-series (sub-millimetre accuracy within UTM zone 32N,
 *   central meridian lambda0 = 9 deg E, scale factor k0 = 0.9996, false easting = 500,000 m).
 *
 * World frame (metres):
 * - Right-handed Y-up Cartesian frame matching WebGL/Three.js defaults:
 *   `+X` = easting offset (`easting - WORLD_ORIGIN_E`),
 *   `+Y` = elevation above sea level (DHHN2016 metres),
 *   `+Z` = south (`-(northing - WORLD_ORIGIN_N)`), so grid north is `-Z`.
 *
 * Origin: src/geo/utm.ts (drivesim-org/driving-simulator.ts @ 5b6ddc7, v0.1.0).
 */
#pragma once

#include <utility>

namespace fs {

/**
 * Convert geographic latitude/longitude (degrees, ETRS89/WGS84) to UTM zone 32N
 * projected coordinates `(easting, northing)` in metres via the 3rd-order Kruger
 * n-series on the GRS80 ellipsoid.
 *
 * Note: accuracy degrades rapidly outside UTM zone 32 (+/- ~6 deg around 9 deg E);
 * for pan-Eurasian distances use `WorldProjection` (`geo/proj.h`).
 */
std::pair<double, double> latLonToUtm32(double latDeg, double lonDeg);

/**
 * Inverse Transverse Mercator projection from UTM zone 32N `(easting, northing)`
 * in metres back to geographic `(latDeg, lonDeg)` in degrees.
 *
 * Uses the inverse 3rd-order Kruger beta-series followed by the conformal-to-geodetic
 * latitude delta-series; exact round-trip inverse of `latLonToUtm32` to < 1 mm inside zone 32.
 */
std::pair<double, double> utm32ToLatLon(double easting, double northing);

/**
 * Default UTM zone 32N anchor `(WORLD_ORIGIN_E, WORLD_ORIGIN_N)` of the legacy
 * Baunatal local world frame (close to the town centre, approx. 51.2535 N, 9.4000 E).
 *
 * Subtracting this anchor keeps world coordinates small in metres so single-precision
 * GPU vertex buffers and 16-bit tile-local quantized positions avoid precision loss.
 */
constexpr double WORLD_ORIGIN_E = 528000;
constexpr double WORLD_ORIGIN_N = 5678000;

/**
 * Extent of the legacy Baunatal simulated world in UTM32 kilometre squares
 * (12 km east-west x 8 km north-south). It is the bounding rectangle of the
 * official 1 km DGM1 elevation tiles published for Baunatal.
 */
constexpr double WORLD_MIN_E = 522000;
constexpr double WORLD_MAX_E = 534000;
constexpr double WORLD_MIN_N = 5674000;
constexpr double WORLD_MAX_N = 5682000;

/**
 * Translate UTM32 `(easting, northing)` in metres into the local Baunatal world frame
 * `(x = east, z = south)` anchored at `(WORLD_ORIGIN_E, WORLD_ORIGIN_N)`.
 *
 * Sign convention: `z = -(northing - WORLD_ORIGIN_N)` so north points along `-Z`.
 */
std::pair<double, double> utmToWorld(double easting, double northing);

/**
 * Inverse of `utmToWorld`: convert local Baunatal world `(x, z)` metres back to
 * UTM32 `(easting, northing)` in metres (`easting = x + WORLD_ORIGIN_E`,
 * `northing = WORLD_ORIGIN_N - z`).
 */
std::pair<double, double> worldToUtm(double x, double z);

/**
 * Convenience composition `utmToWorld(latLonToUtm32(latDeg, lonDeg))`: convert
 * geographic `(latDeg, lonDeg)` directly into local Baunatal UTM32 world metres `(x, z)`.
 */
std::pair<double, double> latLonToWorld(double latDeg, double lonDeg);

/**
 * Convenience composition `utm32ToLatLon(worldToUtm(x, z))`: convert local Baunatal
 * UTM32 world metres `(x, z)` directly into geographic `(latDeg, lonDeg)` degrees.
 */
std::pair<double, double> worldToLatLon(double x, double z);

}  // namespace fs
