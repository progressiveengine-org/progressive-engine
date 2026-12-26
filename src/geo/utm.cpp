// SPDX-License-Identifier: AGPL-3.0-only
/**
 * ETRS89 / UTM zone 32N (EPSG:25832) <-> geographic coordinates, plus the
 * simulator's local world frame.
 *
 * Implementation details:
 * - Uses the GRS80 reference ellipsoid (`a = 6,378,137 m`, `1/f = 298.257222101`),
 *   which matches ETRS89 / EPSG:25832 and differs from WGS84 by < 0.1 mm in semi-minor axis.
 * - Forward and inverse Transverse Mercator mappings are evaluated via Karney/Kruger
 *   3rd-order series in the third flattening `n = f / (2 - f)`:
 *   - `ALPHA[0..2]` map Gauss-Kruger conformal `(xi', eta')` -> ellipsoidal `(xi, eta)`.
 *   - `BETA[0..2]` invert `(xi, eta)` -> `(xi', eta')`.
 *   - `DELTA[0..2]` convert conformal latitude `chi` -> geodetic latitude `phi`.
 * - No external proj library is required, keeping native and WebAssembly builds self-contained
 *   and bit-consistent with the original TypeScript implementation.
 *
 * Origin: src/geo/utm.ts (drivesim-org/driving-simulator.ts @ 5b6ddc7, v0.1.0).
 * The Krüger n-series coefficients are carried over exactly.
 */
#include "geo/utm.h"

#include <cmath>

namespace fs {

namespace {
/** GRS80 ellipsoid & UTM zone 32N constants (central meridian 9 deg E, k0 = 0.9996). */
constexpr double A_GRS80 = 6378137.0;
constexpr double F_GRS80 = 1.0 / 298.257222101;
constexpr double K0 = 0.9996;
constexpr double FALSE_EASTING = 500000;
constexpr double LON0_ZONE32 = (9.0 * 3.14159265358979323846) / 180.0;

/**
 * Third flattening powers `N1..N4` and rectifying radius `A_RECT` (metres) used to
 * scale dimensionless Gauss-Kruger coordinates `(xi, eta)` into metres.
 */
constexpr double N1 = F_GRS80 / (2 - F_GRS80);
constexpr double N2 = N1 * N1;
constexpr double N3 = N2 * N1;
constexpr double N4 = N2 * N2;
constexpr double A_RECT = (A_GRS80 / (1 + N1)) * (1 + N2 / 4 + N4 / 64);

/**
 * 3rd-order Kruger n-series coefficients:
 * - `ALPHA`: forward series (spherical Transverse Mercator -> ellipsoidal UTM).
 * - `BETA`:  inverse series (ellipsoidal UTM -> spherical Transverse Mercator).
 * - `DELTA`: conformal latitude `chi` -> geodetic latitude `phi` expansion.
 */
constexpr double ALPHA[3] = {N1 / 2 - (2 * N2) / 3 + (5 * N3) / 16,
                             (13 * N2) / 48 - (3 * N3) / 5,
                             (61 * N3) / 240};
constexpr double BETA[3] = {N1 / 2 - (2 * N2) / 3 + (37 * N3) / 96,
                            N2 / 48 + N3 / 15,
                            (17 * N3) / 480};
constexpr double DELTA[3] = {2 * N1 - (2 * N2) / 3 - 2 * N3,
                             (7 * N2) / 3 - (8 * N3) / 5,
                             (56 * N3) / 15};
/**
 * First eccentricity `e = 2*sqrt(n)/(1+n)` of GRS80, used for isometric/conformal
 * latitude conversion. Computed lazily because `std::sqrt` was non-constexpr in C++17.
 */
double eConf() { return (2 * std::sqrt(N1)) / (1 + N1); }
constexpr double PI_U = 3.14159265358979323846;

/**
 * Inverse hyperbolic tangent `atanh(x) = 0.5 * ln((1+x)/(1-x))`.
 * Edge-case invariant: valid strictly for `|x| < 1`; Kruger series only pass sines
 * of non-polar latitudes and bounded longitudinal terms.
 */
double atanhD(double x) { return 0.5 * std::log((1 + x) / (1 - x)); }
}  // namespace

/**
 * Forward Kruger Transverse Mercator projection (geographic degrees -> UTM32 metres):
 * 1. Compute conformal latitude parameter `t = sinh(atanh(sin phi) - e * atanh(e * sin phi))`.
 * 2. Form spherical Transverse Mercator coordinates `(xi', eta')` from `(t, dLam)`.
 * 3. Apply the 3-term complex harmonic correction (`ALPHA`) to obtain ellipsoidal `(xi, eta)`.
 * 4. Scale by `K0 * A_RECT` and add `FALSE_EASTING` (500 km) to the easting coordinate.
 */
std::pair<double, double> latLonToUtm32(double latDeg, double lonDeg) {
  double phi = (latDeg * PI_U) / 180;
  double dLam = (lonDeg * PI_U) / 180 - LON0_ZONE32;
  double sinPhi = std::sin(phi);
  double t = std::sinh(atanhD(sinPhi) - eConf() * atanhD(eConf() * sinPhi));
  double xiP = std::atan2(t, std::cos(dLam));
  double etaP = atanhD(std::sin(dLam) / std::sqrt(1 + t * t));
  double xi = xiP;
  double eta = etaP;
  for (int j = 0; j < 3; j++) {
    int k = 2 * (j + 1);
    xi += ALPHA[j] * std::sin(k * xiP) * std::cosh(k * etaP);
    eta += ALPHA[j] * std::cos(k * xiP) * std::sinh(k * etaP);
  }
  return {FALSE_EASTING + K0 * A_RECT * eta, K0 * A_RECT * xi};
}

/**
 * Inverse Kruger Transverse Mercator projection (UTM32 metres -> geographic degrees):
 * 1. Normalize `(easting - 500 km, northing)` by `K0 * A_RECT` into `(eta, xi)`.
 * 2. Invert the ellipsoidal harmonics using `BETA[0..2]` to recover `(xi', eta')`.
 * 3. Extract conformal latitude `chi = asin(sin(xi') / cosh(eta'))`, expand to geodetic
 *    latitude `phi` via `DELTA[0..2]`, and recover longitude relative to `LON0_ZONE32`.
 */
std::pair<double, double> utm32ToLatLon(double easting, double northing) {
  double xi = northing / (K0 * A_RECT);
  double eta = (easting - FALSE_EASTING) / (K0 * A_RECT);
  double xiP = xi;
  double etaP = eta;
  for (int j = 0; j < 3; j++) {
    int k = 2 * (j + 1);
    xiP -= BETA[j] * std::sin(k * xi) * std::cosh(k * eta);
    etaP -= BETA[j] * std::cos(k * xi) * std::sinh(k * eta);
  }
  double chi = std::asin(std::sin(xiP) / std::cosh(etaP));
  double phi = chi;
  for (int j = 0; j < 3; j++) phi += DELTA[j] * std::sin(2 * (j + 1) * chi);
  double lam = LON0_ZONE32 + std::atan2(std::sinh(etaP), std::cos(xiP));
  return {(phi * 180) / PI_U, (lam * 180) / PI_U};
}

std::pair<double, double> utmToWorld(double easting, double northing) {
  return {easting - WORLD_ORIGIN_E, -(northing - WORLD_ORIGIN_N)};
}

std::pair<double, double> worldToUtm(double x, double z) {
  return {x + WORLD_ORIGIN_E, WORLD_ORIGIN_N - z};
}

std::pair<double, double> latLonToWorld(double latDeg, double lonDeg) {
  auto en = latLonToUtm32(latDeg, lonDeg);
  return utmToWorld(en.first, en.second);
}

std::pair<double, double> worldToLatLon(double x, double z) {
  auto en = worldToUtm(x, z);
  return utm32ToLatLon(en.first, en.second);
}

}  // namespace fs
