// SPDX-License-Identifier: AGPL-3.0-only
// Origin: Sierra Water (lake-optics.js, sun.js, optics.js, caustics.js, spectrum.js,
// lake-swell.js, swash.js, runup.js, breaking.js, wake.js, wake-bed.js, wake-detail.js,
// spray-bow.js, flow-map.js, hydro.js, vortex-flow.js, vortex-shader.js, snell.js,
// waterline.js, water.js surfaceAtlas)
#include "water/sierra_water.h"

#include <algorithm>
#include <cstring>
#include <limits>

namespace fs::sierra {

// ---------------------------------------------------------------------------
// Core Math Utilities
// ---------------------------------------------------------------------------

double clampd(double x, double lo, double hi) { return std::max(lo, std::min(x, hi)); }
double saturate(double x) { return clampd(x, 0.0, 1.0); }

double smooth(double a, double b, double x) {
  const double t = clampd((x - a) / (b - a), 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

double smoothstep(double e0, double e1, double x) { return smooth(e0, e1, x); }

double jsSign(double x) { return x > 0.0 ? 1.0 : (x < 0.0 ? -1.0 : 0.0); }

double ease(double x) {
  x = saturate(x);
  return x * x * (3.0 - 2.0 * x);
}

// ---------------------------------------------------------------------------
// 1. Lake Optics
// ---------------------------------------------------------------------------

double clampClarity(double clarity) { return clampd(clarity, kMinClarity, kMaxClarity); }

std::array<double, 3> lakeExtinction() {
  return {kAbsorption[0] + kBeamLoss, kAbsorption[1] + kBeamLoss, kAbsorption[2] + kBeamLoss};
}

RefractedSun refractedSun(Vec3 light) {
  const double n = kWaterIor;
  const double y = std::sqrt(1.0 - (1.0 - light.y * light.y) / (n * n));
  return {light.x / n, y, light.z / n, light.y / y};
}

AirWaterSun airWaterSun(double sunY, double warm, double storm, double haze) {
  const double v = clampd(sunY, 0.0, 1.0);
  const double n = kWaterIor;
  const double t = std::sqrt(1.0 - (1.0 - v * v) / (n * n));
  const double s = (v - n * t) / (v + n * t);
  const double p = (t - n * v) / (t + n * v);
  const double morning = (1.0 - smooth(0.27, 0.45, v)) * (1.0 - 0.82 * warm) *
                         (1.0 - storm) * clampd(haze, 0.0, 1.0);
  AirWaterSun out;
  out.invTransmit = 1.0 / t;
  out.fresnel = 0.5 * (s * s + p * p);
  out.morning = morning;
  out.clearSky = 1.0 - storm;
  return out;
}

double bedReturn(double tau) {
  const double r = kReturnFit[0];
  const double a = kReturnFit[1];
  const double b = kReturnFit[2];
  const double c = kReturnFit[3];
  return r / (1.0 + tau * (a + tau * (b + c * tau)));
}

RGB bedReturnColor(RGB color, double height, double bedTurbidity, double lakeWeight) {
  const double tauScale = -height * bedTurbidity;
  const auto scale = [&](double ch, double ab) {
    const double tau = tauScale * (ab + kDiffuseLoss);
    const double poly = 1.0 + tau * (kReturnFit[1] + tau * (kReturnFit[2] + kReturnFit[3] * tau));
    const double clamped = std::min(ch, 0.81);
    return ch * poly / (poly - kReturnFit[0] * lakeWeight * clamped);
  };
  return {scale(color.r, kAbsorption[0]), scale(color.g, kAbsorption[1]),
          scale(color.b, kAbsorption[2])};
}

std::array<double, 3> lakeOpticalDepth(double path, double incoming, double drop) {
  return {
      kAbsorption[0] * (path + incoming) + kBeamLoss * path + kDiffuseLoss * drop,
      kAbsorption[1] * (path + incoming) + kBeamLoss * path + kDiffuseLoss * drop,
      kAbsorption[2] * (path + incoming) + kBeamLoss * path + kDiffuseLoss * drop,
  };
}

std::array<double, 3> lakeTransmission(double path, double incoming, double drop, double clarity) {
  const double cl = clampClarity(clarity);
  const auto tau = lakeOpticalDepth(path, incoming, drop);
  return {std::exp(-tau[0] / cl), std::exp(-tau[1] / cl), std::exp(-tau[2] / cl)};
}

double filmFresnel(double vDotN, double path) {
  const double v = saturate(vDotN);
  const double t = std::sqrt(0.43722 + 0.56278 * v * v);
  const double rs = (v - kWaterIor * t) / (v + kWaterIor * t);
  const double rp = (t - kWaterIor * v) / (t + kWaterIor * v);
  const double f = 0.5 * (rs * rs + rp * rp);
  return f * (0.43 + 0.57 * smoothstep(0.0, 0.13, path));
}

SnellResult snellRefract(Vec3 incident, Vec3 normal, double eta) {
  SnellResult out;
  const Vec3 I = normalize3(incident);
  Vec3 N = normalize3(normal);
  double cosI = -dot3(I, N);
  if (cosI < 0.0) {
    N = N * -1.0;
    cosI = -cosI;
  }
  const double sin2T = eta * eta * (1.0 - cosI * cosI);
  if (sin2T > 1.0) {
    out.totalInternal = true;
    out.cosI = cosI;
    out.cosT = 0.0;
    out.dir = I - N * (2.0 * cosI);
    return out;
  }
  const double cosT = std::sqrt(std::max(0.0, 1.0 - sin2T));
  out.totalInternal = false;
  out.cosI = cosI;
  out.cosT = cosT;
  out.dir = normalize3(I * eta + N * (eta * cosI - cosT));
  return out;
}

double snellCriticalAngle(double n) {
  return std::asin(clampd(1.0 / n, -1.0, 1.0));
}

DirectSunGGXResult directSunGGX(const DirectSunGGXInput& in) {
  DirectSunGGXResult out;
  const Vec3 V = normalize3(in.V);
  const Vec3 N = normalize3(in.N);
  const Vec3 sun = normalize3(in.sunDir);

  const double nv = saturate(dot3(N, V));
  const double nl = saturate(dot3(N, sun));
  const Vec3 R = N * (2.0 * nv) - V;
  const double ldotr = saturate(dot3(R, sun));
  const Vec3 toRay = R - sun * ldotr;
  const double s = 0.00465;
  const Vec3 closest = normalize3(
      sun + toRay * std::min(1.0, s / std::sqrt(std::max(1e-6, dot3(toRay, toRay)))));
  const Vec3 H = normalize3(V + closest);
  const double nh = saturate(dot3(N, H));
  const double hv = saturate(dot3(H, V));
  const double fresnel = 0.0204 + 0.9796 * std::pow(1.0 - hv, 5.0);
  out.fresnel = fresnel;

  const double lake = saturate(in.lake);
  const double variance = (1.0 - lake) * 0.088 * in.normalVariance + lake * 0.039 * in.normalVariance;
  const double a = 0.009 + 0.014 * in.rough + 0.028 * smoothstep(8.0, 50.0, in.sunRange);
  const double aa = a * a + std::min(0.0034, variance);
  const double ratio = 1.0 + 0.208 * lake * std::min(1.0, in.windForce) * (1.0 - in.rough);

  Vec3 tangent = normalize3(Vec3{0.25708, 0.0, 0.96639});
  tangent = tangent - N * dot3(tangent, N);
  const double along = dot3(tangent, H);
  const double residual = std::max(0.0, 1.0 - nh * nh);
  const double along2 =
      std::min(residual, (along * along) / std::max(0.001, dot3(tangent, tangent)));
  const double dn = along2 / ratio + (residual - along2) * ratio + nh * nh * aa;
  const double D = aa / (kPi * dn * dn);
  const double mask = smoothstep(0.001, 0.09, nl) * smoothstep(0.0, 0.047, nv);
  out.reflection = std::min(25.0, D * fresnel * (0.238 + (0.183 - 0.238) * lake) / std::max(0.19, nv));

  const double spread = 1.0 - smoothstep(0.226, 0.415, sun.y);
  out.spread = spread;
  const double close = smoothstep(0.143, 0.34, V.y);
  out.shoulder = (0.51 + 0.122 * lake) * std::pow(nh, 320.0) * (0.124 + 0.68 * fresnel);

  double haze = 0.0;
  double cluster = 1.0;
  double fringe = 0.0;
  double altitude = R.y;
  if (spread > 0.0) {
    Vec3 source = R;
    double bank = 0.0;
    double core = 1.0;
    double halo = 0.0;
    if (lake > 0.0) {
      const Vec3 planeN = normalize3(N + Vec3{in.longSlope.x, 0.0, in.longSlope.y});
      const Vec3 face = normalize3(planeN + (N - planeN) * 0.092);
      const Vec3 groupRay = normalize3(face * (2.0 * dot3(V, face)) - V);
      source = R + (groupRay - R) * (0.74 * lake);
      altitude = R.y + (groupRay.y - R.y) * (0.77 * lake);
      const double tilt = groupRay.y - sun.y;
      const double across = groupRay.x * sun.z + groupRay.z * (-sun.x);
      const double wing = smoothstep(0.028, 0.232, std::fabs(across));
      const double side = 2.2606893 * std::exp(-201.24 * tilt * tilt - 15.0 * across * across) *
                          wing * smoothstep(0.08, 0.28, source.y);
      core = std::exp(-108.0 * (1.0 - saturate(dot3(groupRay, sun))));
      cluster = 0.14 + 1.23 * core + 19.0 * side * wing;
      fringe = 2.8 * side * spread;
      bank = smoothstep(0.112, 0.29, V.y) * lake * spread;
      const double offset = source.y - sun.y;
      halo = 0.072 * core * smoothstep(0.0, 0.19, groupRay.y) +
             0.33 * side * std::exp(-71.0 * offset * offset);
    }
    const Vec2 srcXZ{source.x + 0.00001, source.z + 0.00001};
    const Vec2 sunXZ{sun.x + 0.00001, sun.z + 0.00001};
    const double phi = saturate(dot2(srcXZ, sunXZ) / (length2(srcXZ) * length2(sunXZ)));
    const double horizon = lake * (1.0 - smoothstep(0.125, 0.291, V.y));
    const double elev = source.y - 0.61 * sun.y;
    const double widthFactor = 1.0 - 0.216 * horizon;
    const double h0 = 15.0;
    const double h1 = 29.0 + 92.0 * close;
    const double h2 = 68.0 * widthFactor;
    const double h3 = 76.0 * widthFactor + 119.0 * close;
    const double v0 = 48.0;
    const double v1 = 723.0 + 2090.0 * close;
    const double v2 = 12.0;
    const double v3 = 215.0 + 660.0 * close;
    const double lphi = std::log2(std::max(1e-6, phi));
    const double ev = 1.442695 * elev * elev;
    const double hl0 = std::exp2(lphi * h0 - ev * v0);
    const double hl1 = std::exp2(lphi * h1 - ev * v1);
    const double hl2 = std::exp2(lphi * h2 - ev * v2);
    const double hl3 = std::exp2(lphi * h3 - ev * v3);

    const double roughArc = lake * in.sunDir.y * std::min(1.0, in.windForce);
    const double incidence = V.y + (altitude - V.y) * (0.18 * roughArc);
    const double shift = 0.11455 * roughArc;
    const double arcC = 1.0 - smoothstep(0.084, 0.223 + 0.019 * lake, incidence);
    const double arcM = 1.0 - smoothstep(0.084, 0.223 + 0.019 * lake, incidence - shift);
    const double arcP = 1.0 - smoothstep(0.084, 0.223 + 0.019 * lake, incidence + shift);
    const double distanceFade = (arcM * 0.5 + (arcC + arcP) * 0.5) * (1.0 + 1.24 * lake);
    haze = (hl0 * 0.255 + hl1 * 3.92 + hl2 * (3.51 * distanceFade) +
            hl3 * (3.47 * (1.0 + 0.14 * horizon))) *
           (in.arcFresnel * 2.15 + 0.024) * spread;
    haze = haze * (1.0 - bank * 0.903 * (1.0 - core)) + bank * halo;
  }

  double penumbra = (0.49 + 0.51 * in.vis) + (1.0 - (0.49 + 0.51 * in.vis)) * (0.316 * lake);
  penumbra *= smoothstep(-0.084, 0.122, altitude);
  penumbra *= 1.0 - lake * (0.45 + 0.215 * close);

  const double clear = in.vis * in.vis * (1.0 - 0.58 * spread);
  const double disk = (out.reflection + out.shoulder) * mask * clear;
  haze *= 1.0 - 0.71 * close * spread;
  haze *= 1.0 + 0.257 * (1.0 - close) * lake * spread;
  haze *= 1.0 + lake * 0.085 * (1.0 - close);

  const double dist = 1.0 - 0.79 * smoothstep(47.0, 135.0, in.sunRange);
  out.warmth = mixRGB({1.0, 0.956, 0.908}, {1.0, 0.489, 0.173}, clampd(in.warm, 0.0, 1.0));
  const double total = (disk + haze * penumbra) * dist;
  out.disk = disk;
  out.haze = haze * penumbra;
  out.combined = {out.warmth.r * total, out.warmth.g * total, out.warmth.b * total};
  // Avoid unused variable warnings for cluster/fringe: they modulate facet flashes in GLSL.
  (void)cluster;
  (void)fringe;
  return out;
}

Vec2 causticFocusProjection(Vec2 n, Vec2 r) {
  const double d = dot2(n, r);
  return {n.x + r.x * d, n.y + r.y * d};
}

CausticBedFocusResult causticBedFocus(const CausticBedFocusInput& in) {
  CausticBedFocusResult out;
  const double ly2 = in.L.y * in.L.y;
  const double invCos = 0.7502 / std::sqrt(0.43720 + 0.56280 * ly2);
  const Vec2 r{in.L.x * invCos, in.L.z * invCos};
  const double h = in.h;
  const double lod = std::max(0.0, in.lod);
  const double visible = in.direct * smoothstep(0.115, 0.77, in.cosine) *
                         smoothstep(0.023, 0.309, h) * (1.0 - smoothstep(1.92, 4.78, h)) *
                         (1.0 - smoothstep(0.4, 2.86, lod));
  out.visible = visible;
  out.entry = {in.m.x + r.x * h, in.m.y + r.y * h};
  if (visible < 0.002 || in.force <= 0.0) {
    out.factor = 1.0;
    out.flux = 1.0;
    return out;
  }
  const double strength = 0.412 * in.force;
  const double travel = strength * std::min(h, 1.63) * (1.0 - in.L.y * invCos);
  const Vec2 slow = causticFocusProjection(in.m, r) * travel;
  const double span = 0.058 + 0.011 * std::min(2.0, h);
  const double power = 0.5 * travel / span;
  Vec2 a = causticFocusProjection(in.diffX, r) * power;
  Vec2 b = causticFocusProjection(in.diffZ, r) * power;
  const Vec2 N{(in.m.x + in.n0.x) * (0.425 * strength), (in.m.y + in.n0.y) * (0.425 * strength)};
  a.x -= r.x * N.x;
  a.y -= r.y * N.x;
  b.x -= r.x * N.y;
  b.y -= r.y * N.y;

  const double trace = a.x + b.y;
  const double J = 1.0 - trace + a.x * b.y - a.y * b.x;
  const double flux = 1.0 + clampd((N.x * in.L.x + N.y * in.L.z) / std::max(0.25, in.L.y), -0.4, 0.47);
  const double strain = dot2(a, a) + dot2(b, b);
  const double stretch = 2.0 - 2.0 * trace + strain;
  const double scatter = 0.176 + 0.052 * lod;
  const double variance = scatter * scatter;
  const double fold = variance / (variance * (stretch + variance + 0.42) + J * J) -
                      variance / (variance * (2.42 + variance) + 1.0);
  const double diffuse = trace / std::sqrt(1.0 + trace * trace);
  const double local = 1.0 + 0.515 * diffuse + 2.22 * fold;
  const double fac = 1.0 + visible * (flux * local - 1.0);
  out.factor = fac;
  out.flux = flux;
  out.fold = fold;
  out.diffuse = diffuse;
  out.trace = trace;
  out.jacobian = J;
  (void)slow;
  return out;
}

// ---------------------------------------------------------------------------
// 2. Multi-Scale Wave Spectrum, Lake Swell, Capillary & Breaking
// ---------------------------------------------------------------------------

double dispersion(double k) { return std::sqrt(kGravity * k + kSurfTensionTerm * k * k * k); }

int spatialFrequency(int i, int n) { return i < n / 2 ? i : i - n; }

namespace {

struct WindSpreadTables {
  double peakK;
  double peakRate;
  double branchMass[2];
  WindSpreadTables() {
    peakK = kTau / kWaveBands[0].peak;
    peakRate = dispersion(peakK);
    const double step = kPi / 1024.0;
    for (int b = 0; b < 2; b++) {
      const double spread = kWaveBands[b].spread;
      double sum = 0.0;
      for (int i = 0; i < 512; i++) {
        sum += std::pow(std::cos((i + 0.5) * step), spread);
      }
      branchMass[b] = sum * step / std::sqrt(kTau);
    }
  }
};

const WindSpreadTables& windTables() {
  static const WindSpreadTables t;
  return t;
}

}  // namespace

double windSpread(double ca, double k, int band) {
  band = clampd(band, 0, 1) >= 1 ? 1 : 0;
  const WindSpreadTables& tab = windTables();
  const double spread = kWaveBands[band].spread;
  double forward = std::pow(std::max(0.0, ca), spread);
  const double weight = smooth(1.15, 2.75, k / tab.peakK);
  if (weight > 0.0) {
    const double inv = tab.peakRate / dispersion(k);
    const double angle = std::min(kPi / 4.0, 2.0 * std::exp(-2.12 * inv));
    const double inv8 = std::pow(inv, 8.0);
    const double width = 0.43 - (0.145 / 3.0) * (4.0 * inv * inv - inv8);
    const double theta = std::acos(clampd(ca, -1.0, 1.0));
    const double a = (theta - angle) / width;
    const double b = (theta + angle) / width;
    const double c = (theta + angle - kTau) / width;
    const double pair =
        (std::exp(-0.5 * a * a) + std::exp(-0.5 * b * b) + std::exp(-0.5 * c * c)) *
        tab.branchMass[band] / width;
    forward += weight * (pair - forward);
  }
  return 0.012 + 0.96 * forward + 0.08 * std::pow(std::max(0.0, -ca), spread * 0.53);
}

double capillaryEnergy(double heightAboveWater, double facing, double gust, double reach, double windForce,
                       double nearWater, double exposure) {
  const double capArg = heightAboveWater + 0.114 * facing;
  const double cap = smoothstep(-0.036, 0.044, capArg);
  const double capMix = 1.0 - 0.79 * nearWater;
  const double shortEnergy = (0.33 + 0.67 * exposure) * (gust + reach * 0.324) *
                             ((1.0 - capMix) + (0.10 + 0.94 * cap * cap) * capMix);
  return shortEnergy * windForce;
}

const std::array<LakeMode, 4>& lakeModes() {
  static const std::array<LakeMode, 4> modes = [] {
    const double raw[4][5] = {
        {0.96, -0.36, 0.01904, 0.35, 3.4},
        {1.15, -0.09, 0.01680, 2.48, 1.3},
        {0.81, 0.31, 0.02240, 3.11, 4.7},
        {1.27, 0.55, 0.01344, 5.80, 0.9},
    };
    std::array<LakeMode, 4> out{};
    for (int i = 0; i < 4; i++) {
      out[i] = {raw[i][0], raw[i][1], raw[i][2], raw[i][3], raw[i][4],
                dispersion(std::hypot(raw[i][0], raw[i][1]))};
    }
    return out;
  }();
  return modes;
}

LakeSwellPhases lakeSwellPhases(double time, double back) {
  LakeSwellPhases out;
  const double norm = 1.0 / std::hypot(1.0 - back, back);
  out.weight[0] = (1.0 - back) * norm;
  out.weight[1] = back * norm;
  const auto& modes = lakeModes();
  for (int i = 0; i < 4; i++) {
    out.phase[i] = std::fmod(time * modes[i].omega, kTau);
  }
  return out;
}

double lakeSwellHeightAt(double x, double z, double station, double time, double back,
                         const double* shift) {
  if (station <= 160.0) return 0.0;
  const LakeSwellPhases ph = lakeSwellPhases(std::max(0.0, time), back);
  const auto& modes = lakeModes();
  const double zeroShift[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  const double* sh = shift ? shift : zeroShift;
  double h = 0.0;
  for (int i = 0; i < 4; i++) {
    const LakeMode& w = modes[i];
    const double a = w.x * x + w.z * z;
    if (ph.weight[0] != 0.0) h += ph.weight[0] * w.a * std::cos(a + w.f - ph.phase[i] + sh[i]);
    if (ph.weight[1] != 0.0) h += ph.weight[1] * w.a * std::cos(a + w.r + ph.phase[i] + sh[i + 4]);
  }
  return h * smooth(160.0, 174.0, station);
}

LakeSwellSample lakeSwellPacket(double x, double z, double station, double time, double back,
                                const double* shift) {
  LakeSwellSample out;
  if (station <= 160.0) return out;
  const LakeSwellPhases ph = lakeSwellPhases(std::max(0.0, time), back);
  const auto& modes = lakeModes();
  const double zeroShift[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  const double* sh = shift ? shift : zeroShift;
  double h = 0.0, dx = 0.0, dz = 0.0;
  for (int i = 0; i < 4; i++) {
    const LakeMode& w = modes[i];
    const double a = w.x * x + w.z * z;
    if (ph.weight[0] != 0.0) {
      const double ang = a + w.f - ph.phase[i] + sh[i];
      h += ph.weight[0] * w.a * std::cos(ang);
      const double dh = -ph.weight[0] * w.a * std::sin(ang);
      dx += dh * w.x;
      dz += dh * w.z;
    }
    if (ph.weight[1] != 0.0) {
      const double ang = a + w.r + ph.phase[i] + sh[i + 4];
      h += ph.weight[1] * w.a * std::cos(ang);
      const double dh = -ph.weight[1] * w.a * std::sin(ang);
      dx += dh * w.x;
      dz += dh * w.z;
    }
  }
  const double t = clampd((station - 160.0) / 14.0, 0.0, 1.0);
  const double taper = t * t * (3.0 - 2.0 * t);
  const double dTaper = (6.0 / 14.0) * t * (1.0 - t);
  out.height = h * taper;
  out.dx = dx * taper;
  out.dz = dz * taper + h * dTaper;
  return out;
}

double spilling(double downslope, double rate, double gust) {
  return smoothstep(-0.074, 0.207, downslope - 0.19 * rate + 0.23 * (gust - 0.5));
}

FixedFrequencyResult fixedFrequency(double h, double reference) {
  if (!(h > 0.0)) throw std::invalid_argument("Depth must be positive");
  if (h > 16.0) return {reference, 1.0};
  double k = std::sqrt(reference * reference + reference / h);
  for (int i = 0; i < 5; i++) {
    const double t = std::tanh(k * h);
    k -= (k * t - reference) / (t + k * h * (1.0 - t * t));
  }
  const double t = std::tanh(k * h);
  const double gain = 1.0 / std::sqrt(t + k * h * (1.0 - t * t));
  return {k, gain};
}

WaveProbeResult surfaceHeightAndSlope(double x, double z, double t, double wind, double depth,
                                      double shoreGainVal) {
  WaveProbeResult out;
  const double gain = clampd(shoreGainVal, 0.0, 1.0);
  if (wind == 0.0 || gain == 0.0) return out;
  const double h = std::max(0.0, depth);
  // Approximate shoal dispersion for the long band (26.4 m).
  double shoalScale = 1.0;
  if (h > 0.01 && h < 16.0) {
    try {
      const FixedFrequencyResult ff = fixedFrequency(h, kTau / kWaveBands[0].length);
      if (std::isfinite(ff.k) && std::isfinite(ff.gain)) shoalScale = clampd(ff.gain, 0.25, 1.5);
    } catch (...) {
      shoalScale = 1.0;
    }
  }
  // Dual-band deterministic phase sum matching GPU wavelengths 26.4 m and 5.82 m.
  const auto& bands = kWaveBands;
  const double strength = gain * wind * shoalScale;
  double height = 0.0, dx = 0.0, dz = 0.0;

  // Band 0: main 26.4 m band (4 directional components).
  {
    const WaveBand& b = bands[0];
    const double k0 = kTau / b.length;
    const double om0 = dispersion(k0);
    const double hx = std::sin(b.heading), hz = std::cos(b.heading);
    struct Comp { double ang, wt; };
    const Comp comps[4] = {{0.0, 0.55}, {0.42, 0.20}, {-0.36, 0.15}, {0.85, 0.10}};
    for (int i = 0; i < 4; i++) {
      const double ca = std::cos(comps[i].ang), sa = std::sin(comps[i].ang);
      const double kx = k0 * (hx * ca - hz * sa);
      const double kz = k0 * (hz * ca + hx * sa);
      const double amp = b.rms * 2.15 * comps[i].wt;
      const double phase = kx * x + kz * z - om0 * t + i * 1.37;
      height += amp * std::cos(phase);
      const double dh = -amp * std::sin(phase);
      dx += dh * kx;
      dz += dh * kz;
    }
  }
  // Band 1: short 5.82 m band.
  {
    const WaveBand& b = bands[1];
    const double k1 = kTau / b.length;
    const double om1 = dispersion(k1);
    const double hx = std::sin(b.heading), hz = std::cos(b.heading);
    struct Comp { double ang, wt; };
    const Comp comps[3] = {{0.0, 0.52}, {0.55, 0.28}, {-0.48, 0.20}};
    for (int i = 0; i < 3; i++) {
      const double ca = std::cos(comps[i].ang), sa = std::sin(comps[i].ang);
      const double kx = k1 * (hx * ca - hz * sa);
      const double kz = k1 * (hz * ca + hx * sa);
      const double amp = b.rms * 1.65 * comps[i].wt;
      const double phase = kx * x + kz * z - om1 * t + i * 2.11 + 0.7;
      height += amp * std::cos(phase);
      const double dh = -amp * std::sin(phase);
      dx += dh * kx;
      dz += dh * kz;
    }
  }
  // Capillary high-frequency ripple modulation when wind > 0.3.
  if (wind > 0.3) {
    const double kc = 12.5;
    const double omc = dispersion(kc);
    const double amp = 0.0045 * (wind - 0.3);
    const double ph = kc * 0.82 * x + kc * 0.57 * z - omc * t;
    height += amp * std::cos(ph);
    dx += -amp * std::sin(ph) * (kc * 0.82);
    dz += -amp * std::sin(ph) * (kc * 0.57);
  }
  out.height = height * strength;
  out.dx = dx * strength;
  out.dz = dz * strength;
  return out;
}

// ---------------------------------------------------------------------------
// 3. Shore Attenuation, Swash & Waterline
// ---------------------------------------------------------------------------

double shoreGain(double offset, double half, double z) {
  const double x = std::fabs(offset);
  const double river = 1.0 - smooth(0.87, 1.02, x / half);
  if (z <= 160.0) return river;
  const double d = half - x;
  const double swash = (0.63 + 0.37 * smooth(0.0, 1.38, d)) * smooth(-0.97, -0.10, d);
  return river + (swash - river) * smooth(160.0, 184.0, z);
}

double waterColumn(int i, int n, double w, double z) {
  const double outer = w + 1.05;
  const double p = (2.0 * i / n - 1.0) * outer;
  if (z <= 160.0) return p;
  const double step = 2.0 * outer / n;
  const double strength = 0.79 * smooth(160.0, 188.0, z) * smooth(0.35, 1.13, step);
  const double d = outer - std::fabs(p);
  const double t = clampd(1.0 - d / std::min(0.75 * outer, std::max(10.0, 8.0 * step)), 0.0, 1.0);
  return p + jsSign(p) * strength * d * t * t;
}

double bankPitch(double z, double side) {
  const double a = z - 0.62;
  const double b = z + 0.62;
  // Width matches land-swell bay opening used in runup.js (width(z) from world.js).
  const auto widthFn = [](double zz) {
    // Simplified inland width curve consistent with Sierra world.js (67*smooth(158,231,z) + 11.6).
    return 11.6 + 67.0 * smooth(158.0, 231.0, zz);
  };
  const auto centerFn = [](double zz) {
    return 5.4 * std::sin((zz + 4.0) * 0.069) + 2.2 * std::sin(zz * 0.108 + 0.2);
  };
  return (widthFn(b) - widthFn(a) + side * (centerFn(b) - centerFn(a))) / 1.24;
}

SwashResult swashState(double t, double shoreDist, double waveEnergy, double z, double side) {
  SwashResult out;
  const double margin = shoreDist;
  if (z <= 166.0 || z >= 250.0 || margin > 8.0 || margin <= -1.05) return out;
  const double pitch = bankPitch(z, jsSign(side) == 0.0 ? 1.0 : jsSign(side));
  const double scale = 1.0 / std::sqrt(1.0 + pitch * pitch);
  const double d = margin * scale;
  if (d >= 2.55) return out;
  constexpr double windX = 0.461779;  // sin(0.48)
  constexpr double windZ = 0.886995;  // cos(0.48)
  const double incident = (windX * jsSign(side) - windZ * pitch) * scale;
  double strength = (0.49 + 0.51 * smooth(-0.69, 0.46, incident)) *
                    smooth(166.0, 173.0, z) * (1.0 - smooth(243.0, 250.0, z)) *
                    (1.0 - smooth(0.55, 2.55, d));
  // Scale with waveEnergy (0..~1.5) while preserving base amplitude at waveEnergy == 1.
  strength *= clampd(waveEnergy, 0.0, 2.0);
  const double phase = d * (1.71 + 1.62 / (1.0 + 0.87 * std::max(0.0, d)));
  const double first = 3.57 * t + 0.43 * z + 1.94 * jsSign(side);
  const double second = 4.73 * t - 0.69 * z;
  const double h = strength * (0.026 * std::sin(first + phase) + 0.013 * std::sin(second + 1.39 * phase) +
                               0.0052 * std::sin(first - phase - 0.51));
  const double slope = strength * (0.026 * std::cos(first + phase) +
                                   0.013 * 1.39 * std::cos(second + 1.39 * phase) -
                                   0.0052 * std::cos(first - phase - 0.51));
  out.height = h;
  out.dx = slope * scale;
  out.dz = 0.0;
  return out;
}

double contactShade(double basePath, double rimDepth) {
  return 0.39 * (1.0 - smoothstep(0.01, 0.14, basePath)) +
         0.28 * (1.0 - smoothstep(0.0, 0.24, rimDepth));
}

MeniscusResult meniscusState(const std::array<double, 13>& a) {
  MeniscusResult out;
  // Indices: 0 = centre, 1,2 = +-0.20 bend, 3,4 = +-0.51 bend, 5..12 = 8 CoC samples.
  const double wet = (0.50 * a[0] + 0.46 * (a[1] + a[2]) + 0.43 * (a[3] + a[4]) + [&] {
                        double s = 0.0;
                        for (int i = 5; i < 13; i++) s += a[i];
                        return s;
                      }()) /
                     10.28;
  out.wetCoverage = wet;
  out.transition = 1.0 - std::fabs(2.0 * wet - 1.0);
  out.dark = smoothstep(0.20, 0.64, wet) * (1.0 - smoothstep(0.64, 0.98, wet));
  out.silver = smoothstep(0.025, 0.245, wet) * (1.0 - smoothstep(0.245, 0.535, wet));
  out.blend = smoothstep(0.014, 0.47, out.transition);
  return out;
}

RGB applyMeniscus(RGB base, RGB film, RGB sky, const MeniscusResult& m) {
  RGB f = film * (1.0 - 0.64 * m.dark);
  f = f + (sky * 0.105 + RGB{0.024, 0.032, 0.029}) * m.silver;
  return mixRGB(base, f, m.blend);
}

double throughPort(double previous, double target, double towards, double dt, double radius) {
  const double a = previous * towards;
  const double b = target * towards;
  if (b <= a || a >= radius || b <= -radius || dt <= 0.0) return target;
  const double enter = std::max(0.0, (-radius - a) / (b - a));
  const double cap = std::max(-radius, a) + dt * (1.0 - enter) * kPortSpeed;
  return towards * std::min(b, cap);
}

double glideThroughPort(double previous, double target, double orientation, double dt, bool autoMode) {
  const double a = orientation * previous;
  const double b = orientation * target;
  if (dt <= 0.0 || b <= a) return target;
  const double pace = kPortSpeed;
  const double accel = autoMode ? 22.0 : (a < 0.0 ? 150.0 : 58.0);
  const double outside = std::fabs(a) - kPortRadius;
  if (outside <= 0.0) return throughPort(previous, target, orientation, dt);
  const double duration = (std::sqrt(pace * pace + 2.0 * accel * outside) - pace) / accel;
  const double left = duration + dt * jsSign(a);
  const double limit = left <= 0.0
                           ? -kPortRadius - left * pace
                           : jsSign(a) * (kPortRadius + left * (pace + 0.5 * accel * left));
  return throughPort(previous, orientation * std::min(limit, b), orientation, dt);
}

double cellularFrothIntensity(double atlasAlpha, double capB, double gainFine, double slopeProjection) {
  // water.js line 1324: pockets = .71*gainFine*(.435 - caps.a) + .84*(caps.b - .5) + slope
  const double pockets = 0.71 * gainFine * (0.435 - atlasAlpha) + 0.84 * (capB - 0.5) + slopeProjection;
  return saturate(pockets);
}

// ---------------------------------------------------------------------------
// 4. Dynamic Vehicle / Hull Kelvin Wake, Bow Wave & Spray
// ---------------------------------------------------------------------------

WakeConfig makeWakeConfig(bool low, bool motor) {
  WakeConfig c;
  c.low = low;
  c.motor = motor;
  c.gridSize = low ? 192 : 384;
  c.extent = motor ? (low ? 26.4 : 38.4) : (low ? 15.0 : 22.5);
  c.cell = c.extent / c.gridSize;
  c.step = kWakeStep;
  c.cInf = motor ? 2.49 : 1.95;
  c.k = kGravity / (c.cInf * c.cInf);
  c.courant = c.cInf * c.step / c.cell;
  if (c.courant >= std::sqrt(0.5)) {
    throw std::runtime_error("Wake Courant limit exceeded");
  }
  c.c2 = c.courant * c.courant;
  c.dispersionNorm = 1.0 / std::tanh(c.k * 2.5);
  return c;
}

double wakeSpeedHead(double speed, double current) {
  const double rel = speed - current;
  return rel * rel / kGravity;
}

double wakeFroudeNumber(double speed, double depth) {
  if (depth <= 1e-4) return speed > 0.0 ? 100.0 : 0.0;
  return speed / std::sqrt(kGravity * depth);
}

double wakeKelvinHalfAngle(double speed, double depth) {
  const double fr = wakeFroudeNumber(speed, depth);
  if (fr <= 0.85) return std::asin(1.0 / 3.0);  // classic Kelvin 19.47 deg half-angle
  if (fr < 1.15) {
    // Transcritical peak wake widening toward ~pi/2.
    const double t = (fr - 0.85) / (1.15 - 0.85);
    const double s = t * t * (3.0 - 2.0 * t);
    return std::asin(1.0 / 3.0) + (kPi * 0.5 - std::asin(1.0 / 3.0)) * s;
  }
  // Supercritical Mach wedge narrowing asin(1 / Fr).
  return std::asin(clampd(1.0 / fr, 0.05, 1.0));
}

double wakeWaveAmplitude(double speed, double depth, double windForce) {
  const double fr = wakeFroudeNumber(speed, depth);
  const double f2 = fr * fr;
  const double critical = (depth < 1.5 ? (1.0 - smooth(0.46, 1.96, depth)) : 0.0) *
                          (1.0 + 5.0 * (f2 - 1.0) * (f2 - 1.0));
  const double base = clampd(fr * 0.55, 0.0, 1.35);
  return base * (1.0 + 0.18 * std::max(0.0, critical - 1.0)) * (0.55 + 0.45 * clampd(windForce, 0.0, 1.5));
}

double wakeBowPressure(Vec2 q) {
  const double r = dot2(q, q);
  return (r - 1.0) * std::exp(-r);
}

uint8_t wakeBathymetryEncode(double h) {
  const double v = clampd(std::floor(64.0 * h + 0.5) + 32.0, 0.0, 255.0);
  return static_cast<uint8_t>(v);
}

double wakeBathymetryDecode(double byteVal) { return (byteVal - 32.0) / 64.0; }

double wakeDepthDecodeNormalized(double normalizedByte) {
  return std::max(0.0, (255.0 * normalizedByte - 32.0) / 64.0);
}

std::vector<uint8_t> wakeClearanceMask(const uint8_t* data, int n) {
  std::vector<uint8_t> out(static_cast<size_t>(n) * static_cast<size_t>(n), 0);
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      const int k = j * n + i;
      const int left = i ? k - 1 : k;
      const int right = i + 1 < n ? k + 1 : k;
      const int down = j ? n : 0;
      const int up = j + 1 < n ? n : 0;
      const int mn = std::min({static_cast<int>(data[left - down]), static_cast<int>(data[k - down]),
                               static_cast<int>(data[right - down]), static_cast<int>(data[left]),
                               static_cast<int>(data[k]), static_cast<int>(data[right]),
                               static_cast<int>(data[left + up]), static_cast<int>(data[k + up]),
                               static_cast<int>(data[right + up])});
      out[static_cast<size_t>(k)] = mn >= kWakeBedWetThreshold ? 255 : 0;
    }
  }
  return out;
}

double wakeBoilDemand(double drive) {
  return 0.11 + 11.03 * std::pow(std::max(0.0, drive), 0.96);
}

double wakeBoilExcess(double drive, double axialInflow) {
  return smoothstep(0.12, 3.12, wakeBoilDemand(drive) - axialInflow);
}

double wakeBoilSweep(double kick) { return -0.22 * kick; }

double WakeClock::accumulate(double dt) {
  dt = clampd(dt, 0.0, 0.08);
  balance_ += dt;
  return balance_;
}

int WakeClock::consumeTicks(double dt) {
  dt = clampd(dt, 0.0, 0.08);
  balance_ += dt;
  const int count = static_cast<int>(std::floor((balance_ + 1e-10) / kWakeStep));
  balance_ = std::max(0.0, balance_ - count * kWakeStep);
  return count;
}

void WakeEmitter::push(const WakeStamp& s) {
  stamps_[static_cast<size_t>(head_)] = s;
  head_ = (head_ + 1) % kMaxStamps;
  if (count_ < kMaxStamps) count_++;
}

void WakeEmitter::clear() {
  head_ = 0;
  count_ = 0;
}

const WakeStamp& WakeEmitter::newest() const {
  static const WakeStamp empty{};
  if (count_ == 0) return empty;
  const int idx = (head_ - 1 + kMaxStamps) % kMaxStamps;
  return stamps_[static_cast<size_t>(idx)];
}

const WakeStamp& WakeEmitter::oldest() const {
  static const WakeStamp empty{};
  if (count_ == 0) return empty;
  const int idx = (head_ - count_ + kMaxStamps) % kMaxStamps;
  return stamps_[static_cast<size_t>(idx)];
}

RGB primaryBow(double mu, double scatter, RGB bowFlux, double sprayLight) {
  if (mu <= 0.73 || mu >= 0.814) return {0.0, 0.0, 0.0};
  const double px = (mu - 0.743632) * 296.87;
  const double py = (mu - 0.747502) * 290.49;
  const double pz = (mu - 0.752923) * 408.85;
  RGB phase{
      0.20031 * std::exp2(-px * px),
      0.15844 * std::exp2(-py * py),
      0.10855 * std::exp2(-pz * pz),
  };
  const auto sstep = [](double a, double b, double x) {
    const double t = clampd((x - a) / (b - a), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
  };
  const RGB edge{
      sstep(0.747279, 0.755964, mu),
      sstep(0.747098, 0.753747, mu),
      sstep(0.751918, 0.756777, mu),
  };
  const double rR = std::max(0.002188, mu - 0.743158);
  const double rG = std::max(0.013973, mu - 0.744430);
  const double rB = std::max(0.003493, mu - 0.754415);
  const RGB tail{
      0.006440 * edge.r / std::sqrt(rR),
      0.006858 * edge.g / std::sqrt(rG),
      0.006838 * edge.b / std::sqrt(rB),
  };
  const double fade = 1.0 - sstep(0.776, 0.814, mu);
  phase = (phase + tail) * fade;
  const RGB tint = phase * (sprayLight * bowFlux.r);
  const double grey = tint.r * 0.2126 + tint.g * 0.7152 + tint.b * 0.0722;
  const double share = std::min(1.0, 0.98 * scatter / std::max(0.0001, grey));
  return phase * bowFlux + (tint - RGB{grey, grey, grey}) * share;
}

SprayEmitterParams sprayEmitterParams(double speed, double depth, double throttle, double bowPressure) {
  SprayEmitterParams p;
  if (depth <= 0.0 || speed <= 0.1) return p;
  const double fr = wakeFroudeNumber(speed, depth);
  const double wet = smooth(0.02, 0.25, depth);
  const double vFactor = clampd(speed / 12.0, 0.0, 1.5);
  p.dropRate = (90.0 * vFactor * vFactor + 60.0 * fr * 0.35) * wet * (0.5 + 0.5 * saturate(throttle));
  p.foamRate = (18.0 + 55.0 * vFactor) * wet;
  p.launchVy = (1.2 + 3.8 * vFactor + 2.2 * std::max(0.0, bowPressure)) * wet;
  p.lateralVx = (0.6 + 2.8 * vFactor) * wet;
  p.dropletSize = 0.06 + 0.04 * vFactor;
  p.foamSize = 0.28 + 0.24 * vFactor;
  p.foamLife = 1.6 + 1.2 * vFactor;
  return p;
}

// ---------------------------------------------------------------------------
// 5. River Hydro & Plunge Vortex
// ---------------------------------------------------------------------------

namespace {

double gateIntegral(double t, double a, double w) {
  if (t >= a + w) return t - a - w * 0.5;
  const double k = saturate((t - a) / w);
  return w * k * k * k * (1.0 - 0.5 * k);
}

}  // namespace

double vortexStrength(double t) {
  return ease((t - 0.08) / 2.12) * (1.0 - ease((t - 9.8) / 2.2));
}

double vortexClock(double t) { return gateIntegral(t, 0.08, 2.12) - gateIntegral(t, 9.8, 2.2); }

VortexState vortexState(double t, double drop) {
  VortexState s;
  const double f = vortexStrength(t);
  const double u = vortexClock(t);
  const double head = std::max(0.0, 17.6 - drop);
  s.strength = f;
  s.clock = u;
  s.x = kEyeX + f * (0.29 * std::sin(1.92 * u) + 0.17 * std::sin(0.86 * u + 0.37));
  s.z = kEyeZ + f * (0.31 * std::cos(1.92 * u) + 0.13 * std::cos(0.75 * u));
  s.radius = (0.47 + 0.53 * std::sqrt(f)) * (0.89 + 0.11 * saturate(head / 10.0));
  s.depth = f * std::min(10.4, 0.89 * head);
  s.time = t;
  return s;
}

double vortexDraw(double r) {
  const double u = r * r / 12.25;
  const double v = r * r / 2.43;
  return (0.67 / (1.0 + u) + 0.33 / (1.0 + v * v * v)) * (1.0 - ease((r - 11.0) / 9.0));
}

double sinkHeight(double x, double z, const VortexState& s) {
  if (!(s.strength > 0.0)) return 0.0;
  const double dx = x - s.x;
  const double dz = z - s.z;
  const double d2 = (dx * dx + dz * dz) / (s.radius * s.radius);
  if (d2 >= 400.0) return 0.0;
  const double t = s.clock;
  const double r = std::sqrt(std::max(0.00001, d2));
  const double a = std::atan2(dz, dx + 0.00001 * s.radius);
  const double neck = ease((r - 0.14) / 1.36);
  const double k = a + 2.42 * std::log(0.65 + r) - 0.75 * t;
  const double warp = 0.041 * std::sin(2.0 * k + 0.71 * std::sin(0.71 * r + t)) +
                      0.027 * std::sin(3.0 * k - 0.41 * r + 0.26 * t) +
                      0.023 * std::sin(5.0 * k - 0.62 * t);
  const double rr = d2 * (1.0 + 2.0 * neck * warp);
  const double v = rr / 2.43;
  const double pressure = 0.67 / (1.0 + rr / 12.25) + 0.33 / (1.0 + v * v * v);
  const double swell = 0.65 * std::sin(4.0 * k + 0.36 * r + 0.61 * t) +
                       0.35 * std::sin(7.0 * k - 1.41 * r - 1.22 * t);
  const double ridge = std::sin(3.0 * a + 3.9 * r + 4.8 * t + 1.3 * std::sin(k - 0.3 * t) +
                                1.8 * std::sin(a + 1.5 * r + 0.7 * t));
  return (1.0 - ease((r - 11.0) / 9.0)) *
         (-s.depth * pressure + s.strength * neck * (0.117 * swell + 0.029 * ridge) / (1.0 + 0.009 * d2));
}

VortexSlope vortexSlope(double x, double z, const VortexState& s, double eps) {
  const double hx = 0.5 * (sinkHeight(x + eps, z, s) - sinkHeight(x - eps, z, s)) / eps;
  const double hz = 0.5 * (sinkHeight(x, z + eps, s) - sinkHeight(x, z - eps, s)) / eps;
  return {hx, hz};
}

double potential(double r) { return 0.5 * r * r + kCore * std::log(r); }

double parcelRadius(double q) {
  double r = std::sqrt(std::max(0.01, 2.0 * q));
  r = q < 1.5 ? std::exp((q - 0.5) / kCore) : std::max(1.0, r);
  for (int i = 0; i < 4; i++) {
    const double step = (potential(r) - q) * r / (r * r + kCore);
    r = std::max(r * 0.3, r - step);
  }
  return r;
}

VortexVelocity velocityAt(double x, double z, const VortexState& s) {
  const double a = x - s.x;
  const double b = z - s.z;
  const double r2 = a * a + b * b;
  const double f = s.strength * (1.0 - ease((std::sqrt(r2) - 11.0) / 9.0)) / (r2 + kCore);
  return {f * (-kDraw * a - kSpin * b), f * (-kDraw * b + kSpin * a)};
}

double hydroConveyance(double depth, double crossBias, double gravel, double wake, double cover,
                       double fall) {
  const double film = std::max(0.0, depth) * (1.0 - 0.87 * fall);
  const double rough = 1.0 + 0.42 * gravel + 0.68 * wake + 0.95 * cover;
  return 0.0004 + std::pow(film, 5.0 / 3.0) * crossBias / rough;
}

void computeConveyanceRow(const double* depth, const double* crossBias, const double* gravel,
                          const double* wake, const double* cover, int nx, double fall,
                          double* psiOut, double* conductanceOut) {
  double sum = 0.0;
  psiOut[0] = 0.0;
  for (int i = 0; i < nx; i++) {
    const double c = hydroConveyance(depth[i], crossBias ? crossBias[i] : 1.0,
                                     gravel ? gravel[i] : 0.0, wake ? wake[i] : 0.0,
                                     cover ? cover[i] : 0.0, fall);
    if (conductanceOut) conductanceOut[i] = c;
    sum += c;
    psiOut[i + 1] = sum;
  }
  if (sum > 0.0) {
    for (int i = 1; i <= nx; i++) psiOut[i] /= sum;
  }
  psiOut[nx] = 1.0;
}

RiverSample sampleConveyanceVelocity(double psiLeft, double psiRight, double totalQ, double depth,
                                     double fall, double bankSlope, double lateralGrad,
                                     double cellWidth, double dx) {
  RiverSample out;
  out.depth = std::max(0.0, depth) * (1.0 - 0.87 * fall);
  out.discharge = totalQ * (psiRight - psiLeft);
  if (dx <= 0.0) dx = 1.0;
  const double h = std::max(0.18, out.depth);
  const double speed = out.discharge / std::max(1e-6, cellWidth) / h;
  out.vz = speed * bankSlope;
  out.vx = (lateralGrad / dx) / h;
  out.speed = std::hypot(out.vx, out.vz);
  return out;
}

// ---------------------------------------------------------------------------
// Half-float IEEE writer matching flow-map.js `halfWriter`
// ---------------------------------------------------------------------------

namespace {

uint16_t toHalfFloatIeee(double value) {
  const float f = static_cast<float>(value);
  uint32_t bits = 0;
  std::memcpy(&bits, &f, sizeof(bits));
  const uint32_t sign = (bits >> 16) & 0x8000u;
  const int32_t exp = static_cast<int32_t>((bits >> 23) & 0xffu) - 127 + 15;
  uint32_t mant = bits & 0x007fffffu;
  if (((bits >> 23) & 0xffu) == 0xffu) return static_cast<uint16_t>(sign | 0x7c00u);
  if (exp >= 31) return static_cast<uint16_t>(sign | 0x7bffu);  // Three.js clamps to 65504
  if (exp <= 0) {
    if (exp < -10) return static_cast<uint16_t>(sign);
    mant |= 0x00800000u;
    const uint32_t shift = static_cast<uint32_t>(14 - exp);
    uint32_t halfMant = mant >> shift;
    // Round to nearest even.
    const uint32_t rem = mant & ((1u << shift) - 1u);
    const uint32_t halfway = 1u << (shift - 1u);
    if (rem > halfway || (rem == halfway && (halfMant & 1u))) halfMant++;
    return static_cast<uint16_t>(sign | halfMant);
  }
  // Round to nearest even.
  const uint32_t rem = mant & 0x1fffu;
  uint32_t halfMant = mant >> 13;
  if (rem > 0x1000u || (rem == 0x1000u && (halfMant & 1u))) {
    halfMant++;
    if (halfMant == 0x400u) {
      halfMant = 0;
      if (exp + 1 >= 31) return static_cast<uint16_t>(sign | 0x7bffu);
      return static_cast<uint16_t>(sign | (static_cast<uint32_t>(exp + 1) << 10));
    }
  }
  return static_cast<uint16_t>(sign | (static_cast<uint32_t>(exp) << 10) | halfMant);
}

}  // namespace

HalfWriter::HalfWriter() {
  for (int i = 0; i < 512; i++) {
    const int exponent = (i & 255) - 127;
    double v = 0.0;
    if (exponent > 15) {
      v = 65504.0;
    } else if (exponent >= -149) {
      v = std::ldexp(1.0, exponent);
    }
    if ((i & 256) != 0) v = -v;
    base_[static_cast<size_t>(i)] = toHalfFloatIeee(v);
    const int sh = exponent > 15 ? 24 : std::min(24, std::max(13, -exponent - 1));
    shift_[static_cast<size_t>(i)] = static_cast<uint8_t>(sh);
  }
}

uint16_t HalfWriter::encode(float value) const {
  uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  const uint32_t index = (bits >> 23) & 0x1ffu;
  const uint32_t mant = bits & 0x7fffffu;
  const uint32_t sh = shift_[index];
  return static_cast<uint16_t>(base_[index] + (sh >= 32 ? 0u : ((mant >> sh) & 0x3ffu)));
}

void HalfWriter::writeRange(const float* src, uint16_t* dst, size_t start, size_t end) const {
  for (size_t i = start; i < end; i++) dst[i] = encode(src[i]);
}

uint16_t halfWriterEncode(float value) {
  static const HalfWriter writer;
  return writer.encode(value);
}

FlowTexel flowAt(const FlowTexel& velocity, const FlowTexel& surface, double flowTime) {
  FlowTexel out;
  out.vx = velocity.vx + (surface.vx - velocity.vx) * flowTime;
  out.vz = velocity.vz + (surface.vz - velocity.vz) * flowTime;
  out.wave = velocity.wave + (surface.wave - velocity.wave) * flowTime;
  out.turbulence = velocity.turbulence + (surface.turbulence - velocity.turbulence) * flowTime;
  return out;
}

void packFlowSurface(double baseWave, double impact, double priorTurbulence, double wave,
                     double turbulence, std::array<float, 4>& out) {
  out[0] = static_cast<float>(baseWave + impact);
  out[1] = static_cast<float>(priorTurbulence);
  out[2] = static_cast<float>(wave);
  out[3] = static_cast<float>(turbulence);
}

// ---------------------------------------------------------------------------
// 6. Deterministic Procedural GPU Textures
// ---------------------------------------------------------------------------

namespace {

struct Lcg {
  uint32_t state;
  explicit Lcg(uint32_t seed) : state(seed) {}
  double next() {
    state = static_cast<uint32_t>(1664525u * state + 1013904223u);
    return static_cast<double>(state) / 4294967296.0;
  }
};

inline uint8_t packByte(double x) {
  const double v = clampd(std::floor(255.0 * x + 0.5), 0.0, 255.0);
  return static_cast<uint8_t>(v);
}

inline uint32_t hash2d(uint32_t x, uint32_t y, uint32_t seed) {
  uint32_t h = x * 374761393u + y * 668265263u + seed * 1442695041u;
  h = (h ^ (h >> 13)) * 1274126177u;
  return h ^ (h >> 16);
}

inline double hashF(uint32_t x, uint32_t y, uint32_t seed) {
  return static_cast<double>(hash2d(x, y, seed) & 0xffffffu) / 16777216.0;
}

}  // namespace

std::vector<uint8_t> generateSurfaceAtlas(int size) {
  if (size <= 0 || (size & (size - 1)) != 0) size = 256;
  const int n = size;
  const int m = n - 1;
  const int total = n * n;
  int log2n = 0;
  while ((1 << log2n) < n) log2n++;

  Lcg rng(0x719cadau);
  auto randomTable = [&]() {
    std::vector<float> t(static_cast<size_t>(total));
    for (int i = 0; i < total; i++) t[static_cast<size_t>(i)] = static_cast<float>(rng.next());
    return t;
  };
  const std::vector<float> random = randomTable();

  const int scaleShift = log2n - 8;  // 0 for 256
  auto scaled = [&](int v256) {
    if (scaleShift >= 0) return v256 << scaleShift;
    return std::max(1, v256 >> (-scaleShift));
  };
  auto tile = [&](double x, double y, int cells256, int offset256) {
    const int cells = std::max(1, scaled(cells256));
    const int offset = static_cast<int>(std::min<size_t>(static_cast<size_t>(n - 1),
                                                         static_cast<size_t>(std::max(0, scaled(offset256)))));
    x *= cells;
    y *= cells;
    const double fx = std::floor(x), fy = std::floor(y);
    const int i = static_cast<int>(fx), j = static_cast<int>(fy);
    const int wrap = cells - 1;
    const int a = std::min(n - 1, (i & wrap) + offset);
    const int b = std::min(n - 1, ((i + 1) & wrap) + offset);
    const int c = (j & wrap) * n;
    const int d = ((j + 1) & wrap) * n;
    double ux = x - fx, vy = y - fy;
    ux = ux * ux * (3.0 - 2.0 * ux);
    vy = vy * vy * (3.0 - 2.0 * vy);
    return (random[static_cast<size_t>(c + a)] * (1.0 - ux) + random[static_cast<size_t>(c + b)] * ux) *
               (1.0 - vy) +
           (random[static_cast<size_t>(d + a)] * (1.0 - ux) + random[static_cast<size_t>(d + b)] * ux) *
               vy;
  };

  const std::vector<float> foamX = randomTable();
  const std::vector<float> foamY = randomTable();
  auto edge = [&](double x, double y) {
    const int cells = std::max(1, scaled(16));
    x *= cells;
    y *= cells;
    const double fx = std::floor(x), fy = std::floor(y);
    const int ix = static_cast<int>(fx), iy = static_cast<int>(fy);
    double d1 = 10.0, d2 = 10.0;
    const int mask = cells - 1;
    for (int j = iy - 1; j <= iy + 1; j++) {
      for (int i = ix - 1; i <= ix + 1; i++) {
        const int p = std::min(total - 1, (i & mask) + (j & mask) * cells);
        const double dx = i + foamX[static_cast<size_t>(p)] - x;
        const double dy = j + foamY[static_cast<size_t>(p)] - y;
        const double d = dx * dx + dy * dy;
        d2 = std::min(d2, std::max(d1, d));
        d1 = std::min(d1, d);
      }
    }
    return std::sqrt(d2) - std::sqrt(d1);
  };

  std::vector<uint8_t> data(static_cast<size_t>(total) * 4, 0);
  std::vector<float> height(static_cast<size_t>(total), 0.0f);
  for (int i = 0; i < total; i++) {
    const double u = static_cast<double>(i & m) / n;
    const double v = static_cast<double>(i >> log2n) / n;
    const double x = u + 0.066 * tile(u, v, 8, 0) + 0.012 * tile(u, v, 16, 16);
    const double y = v + 0.065 * tile(u, v, 8, 32) + 0.012 * tile(u, v, 16, 48);
    const double a = tile(x, y, 4, 60);
    const double b = tile(x, y, 8, 64);
    const double c = tile(x, y, 16, 72);
    const double d = tile(x, y, 32, 88);
    const double e = tile(x, y, 64, 120);
    height[static_cast<size_t>(i)] = static_cast<float>(0.43 * b + 0.33 * c + 0.17 * d + 0.07 * e);
    data[static_cast<size_t>(4 * i + 2)] = packByte(a * 0.41 + b * 0.29 + c * 0.19 + d * 0.18 + e * 0.13 - 0.1);
    data[static_cast<size_t>(4 * i + 3)] = packByte(edge(x, y) * 1.64);
  }
  for (int i = 0; i < total; i++) {
    const int row = i & ~m;
    const double dx = static_cast<double>(height[static_cast<size_t>(row + ((i + 1) & m))]) -
                      static_cast<double>(height[static_cast<size_t>(row + ((i - 1) & m))]);
    const double dz = static_cast<double>(height[static_cast<size_t>((i + n) & (total - 1))]) -
                      static_cast<double>(height[static_cast<size_t>((i - n) & (total - 1))]);
    data[static_cast<size_t>(4 * i)] = packByte(0.5 - dx * 3.6);
    data[static_cast<size_t>(4 * i + 1)] = packByte(0.5 - dz * 3.6);
  }
  return data;
}

std::vector<uint8_t> generateFoamAtlas(int size) {
  if (size <= 0 || (size & (size - 1)) != 0) size = 256;
  const int cellsFine = std::max(8, size / 16);    // 16 cells at 256
  const int cellsMed = std::max(4, size / 32);     // 8 cells at 256
  const int cellsBroad = std::max(2, size / 64);   // 4 cells at 256

  auto worley = [&](double u, double v, int cells, uint32_t seed, double& f1, double& f2) {
    const double x = u * cells, y = v * cells;
    const int ix = static_cast<int>(std::floor(x)), iy = static_cast<int>(std::floor(y));
    f1 = 10.0;
    f2 = 10.0;
    for (int j = iy - 1; j <= iy + 1; j++) {
      for (int i = ix - 1; i <= ix + 1; i++) {
        const uint32_t cx = static_cast<uint32_t>((i % cells + cells) % cells);
        const uint32_t cy = static_cast<uint32_t>((j % cells + cells) % cells);
        const double px = i + 0.15 + 0.70 * hashF(cx, cy, seed);
        const double py = j + 0.15 + 0.70 * hashF(cx, cy, seed ^ 0x9e3779b9u);
        const double dx = px - x, dy = py - y;
        const double d = std::sqrt(dx * dx + dy * dy);
        if (d < f1) {
          f2 = f1;
          f1 = d;
        } else if (d < f2) {
          f2 = d;
        }
      }
    }
  };

  auto valueTile = [&](double u, double v, int cells, uint32_t seed) {
    const double x = u * cells, y = v * cells;
    const int ix = static_cast<int>(std::floor(x)), iy = static_cast<int>(std::floor(y));
    double fx = x - ix, fy = y - iy;
    fx = fx * fx * (3.0 - 2.0 * fx);
    fy = fy * fy * (3.0 - 2.0 * fy);
    const uint32_t x0 = static_cast<uint32_t>((ix % cells + cells) % cells);
    const uint32_t x1 = static_cast<uint32_t>(((ix + 1) % cells + cells) % cells);
    const uint32_t y0 = static_cast<uint32_t>((iy % cells + cells) % cells);
    const uint32_t y1 = static_cast<uint32_t>(((iy + 1) % cells + cells) % cells);
    const double v00 = hashF(x0, y0, seed), v10 = hashF(x1, y0, seed);
    const double v01 = hashF(x0, y1, seed), v11 = hashF(x1, y1, seed);
    return (v00 * (1.0 - fx) + v10 * fx) * (1.0 - fy) + (v01 * (1.0 - fx) + v11 * fx) * fy;
  };

  std::vector<uint8_t> data(static_cast<size_t>(size) * static_cast<size_t>(size) * 4, 0);
  for (int y = 0; y < size; y++) {
    for (int x = 0; x < size; x++) {
      const double u = (x + 0.5) / size;
      const double v = (y + 0.5) / size;
      // R: fine lacy cellular bubble web (F2 - F1 ridge lines).
      double f1 = 0.0, f2 = 0.0;
      worley(u, v, cellsFine, 0x11223344u, f1, f2);
      const double fineEdge = f2 - f1;
      const double fineLace = 1.0 - smoothstep(0.0, 0.28, fineEdge);
      const double fineBubble = (1.0 - smoothstep(0.18, 0.52, f1)) * smoothstep(0.02, 0.16, fineEdge);
      const double r = saturate(0.72 * fineLace + 0.38 * fineBubble);

      // G: medium cellular web with secondary cavity modulation.
      double m1 = 0.0, m2 = 0.0;
      worley(u + 0.031 * valueTile(u, v, 8, 0x55667788u),
             v + 0.031 * valueTile(u, v, 8, 0x99aabbccu), cellsMed, 0xa5a5c3c3u, m1, m2);
      const double medEdge = m2 - m1;
      const double medWeb = 1.0 - smoothstep(0.03, 0.34, medEdge);
      const double medCell = smoothstep(0.32, 0.75, 1.0 - m1) * smoothstep(0.0, 0.20, medEdge);
      const double g = saturate(0.68 * medWeb + 0.42 * medCell);

      // B: broad anisotropic wind streaks (tileable domain-warped FBM).
      const double warpX = 0.12 * (valueTile(u, v, cellsBroad, 0x13579bdfu) - 0.5);
      const double warpY = 0.04 * (valueTile(u, v, cellsBroad, 0x2468ace0u) - 0.5);
      double streak = 0.0, amp = 0.55, freq = 2.0;
      for (int oct = 0; oct < 4; oct++) {
        const int c = static_cast<int>(freq);
        const double n = valueTile((u + warpX) * 1.0, (v + warpY) * 3.2 + oct * 0.17, c, 0x71000000u + oct * 31u);
        const double ridge = 1.0 - std::fabs(2.0 * n - 1.0);
        streak += amp * ridge * ridge;
        amp *= 0.5;
        freq *= 2.0;
      }
      const double b = saturate(streak * 0.85);

      // A: breakup mask combining multi-scale thresholds.
      const double breakupA = valueTile(u, v, 16, 0xdeadbeefu);
      const double breakupB = valueTile(u, v, 32, 0xcafebabeu);
      const double a = saturate(smoothstep(0.22, 0.78, 0.55 * fineLace + 0.45 * medWeb) * (0.5 + 0.5 * breakupA) +
                                0.25 * (breakupB - 0.5));

      const size_t idx = (static_cast<size_t>(y) * size + x) * 4;
      data[idx + 0] = packByte(r);
      data[idx + 1] = packByte(g);
      data[idx + 2] = packByte(b);
      data[idx + 3] = packByte(a);
    }
  }
  return data;
}

std::vector<uint8_t> generateCausticAtlas(int size) {
  if (size <= 0 || (size & (size - 1)) != 0) size = 256;
  const int cellsA = std::max(4, size / 32);  // 8 cells at 256
  const int cellsB = std::max(8, size / 16);  // 16 cells at 256
  auto worley = [&](double u, double v, int cells, uint32_t seed, double& f1, double& f2) {
    const double x = u * cells, y = v * cells;
    const int ix = static_cast<int>(std::floor(x)), iy = static_cast<int>(std::floor(y));
    f1 = 10.0;
    f2 = 10.0;
    for (int j = iy - 1; j <= iy + 1; j++) {
      for (int i = ix - 1; i <= ix + 1; i++) {
        const uint32_t cx = static_cast<uint32_t>((i % cells + cells) % cells);
        const uint32_t cy = static_cast<uint32_t>((j % cells + cells) % cells);
        const double px = i + 0.12 + 0.76 * hashF(cx, cy, seed);
        const double py = j + 0.12 + 0.76 * hashF(cx, cy, seed ^ 0x85ebca6bu);
        const double dx = px - x, dy = py - y;
        const double d = std::sqrt(dx * dx + dy * dy);
        if (d < f1) {
          f2 = f1;
          f1 = d;
        } else if (d < f2) {
          f2 = d;
        }
      }
    }
  };
  auto valueTile = [&](double u, double v, int cells, uint32_t seed) {
    const double x = u * cells, y = v * cells;
    const int ix = static_cast<int>(std::floor(x)), iy = static_cast<int>(std::floor(y));
    double fx = x - ix, fy = y - iy;
    fx = fx * fx * (3.0 - 2.0 * fx);
    fy = fy * fy * (3.0 - 2.0 * fy);
    const uint32_t x0 = static_cast<uint32_t>((ix % cells + cells) % cells);
    const uint32_t x1 = static_cast<uint32_t>(((ix + 1) % cells + cells) % cells);
    const uint32_t y0 = static_cast<uint32_t>((iy % cells + cells) % cells);
    const uint32_t y1 = static_cast<uint32_t>(((iy + 1) % cells + cells) % cells);
    const double v00 = hashF(x0, y0, seed), v10 = hashF(x1, y0, seed);
    const double v01 = hashF(x0, y1, seed), v11 = hashF(x1, y1, seed);
    return (v00 * (1.0 - fx) + v10 * fx) * (1.0 - fy) + (v01 * (1.0 - fx) + v11 * fx) * fy;
  };

  std::vector<uint8_t> data(static_cast<size_t>(size) * static_cast<size_t>(size) * 4, 0);
  for (int y = 0; y < size; y++) {
    for (int x = 0; x < size; x++) {
      const double u = (x + 0.5) / size;
      const double v = (y + 0.5) / size;
      // Domain warp for natural caustic filament curvature (tileable).
      const double wx = 0.045 * std::sin(kTau * 2.0 * v) + 0.025 * (valueTile(u, v, 8, 0x31u) - 0.5);
      const double wy = 0.045 * std::cos(kTau * 2.0 * u) + 0.025 * (valueTile(u, v, 8, 0x47u) - 0.5);
      const double uu = u + wx;
      const double vv = v + wy;

      double f1 = 0.0, f2 = 0.0;
      worley(uu, vv, cellsA, 0x9e3779b9u, f1, f2);
      const double dA = f2 - f1;
      const double J = clampd(dA * 1.85, 0.0, 1.05);
      const double trace = 1.0 - J;
      const double strain = (1.0 - J) * (1.0 - J) * 0.85;
      const double stretch = 1.15 + 2.15 * J + strain;
      const double scatter = 0.176;
      const double variance = scatter * scatter;
      const double fold = variance / (variance * (stretch + variance + 0.42) + J * J) -
                          variance / (variance * (2.42 + variance) + 1.0);
      const double diffuse = trace / std::sqrt(1.0 + trace * trace);
      const double local = 1.0 + 0.515 * diffuse + 2.22 * fold;
      const double filA = saturate(fold * 1.65);

      double g1 = 0.0, g2 = 0.0;
      worley(uu + 0.07, vv - 0.05, cellsB, 0x517cc1b7u, g1, g2);
      const double dB = g2 - g1;
      const double Jb = clampd(dB * 2.1, 0.0, 1.0);
      const double foldB = variance / (variance * (1.0 + 2.0 * Jb + variance + 0.42) + Jb * Jb) -
                           variance / (variance * (2.42 + variance) + 1.0);

      const double caustic = saturate(0.07 + 0.86 * saturate(fold * 1.55 + 0.22 * foldB));
      const double secondary = saturate(0.06 + 0.90 * saturate(foldB * 1.70 + 0.14 * fold));
      const double gradientHint = saturate(0.5 + 0.5 * std::sin((uu - vv) * kTau * 2.0));
      const double mask = saturate(0.20 + 0.80 * saturate((local - 0.75) * 0.70 + 0.15 * filA));

      const size_t idx = (static_cast<size_t>(y) * size + x) * 4;
      data[idx + 0] = packByte(caustic);
      data[idx + 1] = packByte(secondary);
      data[idx + 2] = packByte(gradientHint);
      data[idx + 3] = packByte(mask);
    }
  }
  return data;
}

TexturePtr makeDataTextureRGBA8(const std::vector<uint8_t>& rgba, int size, bool linear) {
  TexturePtr tex = dataTexture(rgba, size, size, PixelFormat::RGBA);
  tex->wrapS = Wrapping::Repeat;
  tex->wrapT = Wrapping::Repeat;
  tex->flipY = false;
  tex->srgb = false;
  if (linear) {
    tex->magFilter = Filter::Linear;
    tex->minFilter = Filter::LinearMipmapLinear;
    tex->generateMipmaps = true;
    tex->anisotropy = 2;
  } else {
    tex->magFilter = Filter::Nearest;
    tex->minFilter = Filter::Nearest;
    tex->generateMipmaps = false;
    tex->anisotropy = 1;
  }
  tex->needsUpdate();
  return tex;
}

// ---------------------------------------------------------------------------
// 7. Snell Window Skyline
// ---------------------------------------------------------------------------

void SnellSkyline::reset() {
  data_.fill(0.0f);
  px_ = 1e30f;
  py_ = 0.0f;
  pz_ = 0.0f;
  initialized_ = false;
  updateCount_ = 0;
}

void SnellSkyline::update(float x, float y, float z, const Crown* crowns, int crownCount,
                          const std::function<float(float, float)>& ledgeAt) {
  if (initialized_) {
    const float dx = x - px_, dz = z - pz_;
    if (dx * dx + dz * dz < 0.0064f && std::fabs(y - py_) < 0.06f) return;
  }
  px_ = x;
  py_ = y;
  pz_ = z;
  initialized_ = true;
  updateCount_++;
  data_.fill(0.0f);

  static constexpr float kAngle = static_cast<float>(kBins) / static_cast<float>(kTau);
  std::array<float, kBins> ux{}, uz{};
  for (int i = 0; i < kBins; i++) {
    const double ang = static_cast<double>(i) / static_cast<double>(kAngle);
    ux[static_cast<size_t>(i)] = static_cast<float>(std::sin(ang));
    uz[static_cast<size_t>(i)] = static_cast<float>(std::cos(ang));
  }

  for (int i = 0; i < crownCount; i++) {
    const double dx = static_cast<double>(crowns[i].x - x);
    const double dz = static_cast<double>(crowns[i].z - z);
    const double h = static_cast<double>(crowns[i].y - y);
    const double d = dx * dx + dz * dz;
    if (d > 9801.0 || h < 1.0 || h * h < 0.035 * d) continue;
    const double a = std::atan2(dx, dz) * static_cast<double>(kAngle);
    const double span = std::min(24.0, 0.57 + static_cast<double>(kAngle) * crowns[i].radius / std::sqrt(d + 0.49));
    const int j0 = static_cast<int>(std::ceil(a - span));
    const int j1 = static_cast<int>(std::floor(a + span));
    for (int j = j0; j <= j1; j++) {
      const double r = (j - a) / span;
      const int k = 2 * (j & (kBins - 1));
      const double tip = h * (1.0 - 0.53 * std::fabs(r));
      const float val = static_cast<float>(tip / std::sqrt(tip * tip + d));
      if (val > data_[static_cast<size_t>(k)]) data_[static_cast<size_t>(k)] = val;
    }
  }

  if (z < 0.0f && ledgeAt) {
    for (int i = 0; i < kBins; i++) {
      double slope = 0.0;
      for (double t = 0.76; t < 43.0; t += 0.42 + 0.061 * t) {
        const double v = static_cast<double>(z) + t * static_cast<double>(uz[static_cast<size_t>(i)]);
        if (v < -50.0) break;
        if (v > -22.0 && uz[static_cast<size_t>(i)] >= 0.0f) break;
        const double ledge = static_cast<double>(
            ledgeAt(static_cast<float>(static_cast<double>(x) + t * ux[static_cast<size_t>(i)]),
                    static_cast<float>(v)));
        const double s = (ledge - static_cast<double>(y)) / t;
        slope = std::max(slope, s);
      }
      data_[static_cast<size_t>(2 * i + 1)] = static_cast<float>(slope / std::sqrt(1.0 + slope * slope));
    }
  }
}

}  // namespace fs::sierra
