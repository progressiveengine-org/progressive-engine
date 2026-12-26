// SPDX-License-Identifier: AGPL-3.0-only
// LINK: water engine core platform
// Origin: Sierra Water test invariants (lake-optics.test.js, solar-path.test.js,
// snell.test.js, vortex-flow.test.js, shore.test.js, wake-depth.test.js,
// wake-boil.test.js, flow-map.test.js, hydro.test.js)
/**
 * @file sierra_water_test.cpp
 * Standalone C++20 verification of all pure Sierra Water math, optical, wave,
 * wake, hydro, vortex, skyline and deterministic procedural texture invariants.
 */
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "water/sierra_water.h"

using namespace fs::sierra;

namespace {

int gChecks = 0;
int gFailures = 0;

void ok(bool cond, const char* msg, const char* file = __FILE__, int line = __LINE__) {
  gChecks++;
  if (!cond) {
    gFailures++;
    std::fprintf(stderr, "FAIL %s:%d: %s\n", file, line, msg);
  }
}

void closeVal(double a, double b, double tol, const char* msg, const char* file = __FILE__, int line = __LINE__) {
  gChecks++;
  if (std::fabs(a - b) > tol) {
    gFailures++;
    std::fprintf(stderr, "FAIL %s:%d: %s (got %.12g expected %.12g +- %.3g)\n", file, line, msg, a, b, tol);
  }
}

void testSection(const char* name, const std::function<void()>& fn) {
  const int before = gFailures;
  fn();
  if (gFailures == before) {
    std::printf("PASS: %s\n", name);
  } else {
    std::printf("FAIL: %s (%d failures)\n", name, gFailures - before);
  }
}

}  // namespace

int main() {
  // =========================================================================
  // 1. lake-optics.test.js
  // =========================================================================
  testSection("lake-optics: refractedSun Snell & unit length", [] {
    for (int i = 0; i <= 180; i++) {
      const double v = static_cast<double>(i) / 180.0;
      const double r = std::sqrt(1.0 - v * v);
      const Vec3 sun{std::cos(i) * r, v, std::sin(i) * r};
      const RefractedSun ray = refractedSun(sun);
      const AirWaterSun flux = airWaterSun(v);
      closeVal(length3({ray.x, ray.y, ray.z}), 1.0, 1e-12, "refractedSun unit length");
      closeVal(ray.x * kWaterIor, sun.x, 1e-12, "ray.x*1.333 == sun.x");
      closeVal(ray.z * kWaterIor, sun.z, 1e-12, "ray.z*1.333 == sun.z");
      closeVal(ray.y * flux.invTransmit, 1.0, 1e-12, "ray.y * flux.x == 1");
      closeVal(ray.y * ray.w, v, 1e-12, "ray.y * ray.w == v");
      ok(ray.y >= v && ray.w >= 0.0 && ray.w <= 1.0 + 1e-12, "monotonic immersion ratio");
    }
  });

  testSection("lake-optics: clear-water spectral absorption & Secchi scale", [] {
    const auto abs = absorption();
    closeVal(abs[0], 0.298, 1e-15, "abs R");
    closeVal(abs[1], 0.058, 1e-15, "abs G");
    closeVal(abs[2], 0.044, 1e-15, "abs B");
    const double expected2m[3] = {0.56, 0.89, 0.92};
    for (int k = 0; k < 3; k++) {
      closeVal(std::exp(-2.0 * abs[static_cast<size_t>(k)]), expected2m[k], 0.012, "2m transmission");
    }
    auto signal = [&](double up, double down, double v) {
      return std::exp(-(v + kBeamLoss) * up - (v + kDiffuseLoss) * down);
    };
    for (double v : abs) {
      closeVal(signal(0, 0, v), 1.0, 1e-12, "zero-path signal = 1");
      ok(signal(0, 2, v) > signal(1, 1, v) && signal(1, 1, v) > signal(2, 0, v),
         "beam loss heavier than diffuse");
      closeVal(signal(1, 1, v), signal(1, 0, v) * signal(0, 1, v), 1e-12, "separable loss");
    }
    closeVal(2.0 * abs[2] + kBeamLoss + kDiffuseLoss, 8.7 / 24.3, 0.025, "Secchi contrast scale");
  });

  testSection("lake-optics: hemispherical Fresnel return integral agrees with returnFit", [] {
    const double n = kWaterIor;
    constexpr int N = 16384;
    std::vector<double> weights(N);
    for (int i = 0; i < N; i++) {
      const double u = (i + 0.5) / N;
      const double t = std::sqrt(std::max(0.0, 1.0 - n * n * (1.0 - u * u)));
      const double rs = (n * u - t) / (n * u + t);
      const double rp = (u - n * t) / (u + n * t);
      weights[static_cast<size_t>(i)] = u * (rs * rs + rp * rp) / N;
    }
    double last = 1.0;
    for (int j = 0; j <= 200; j++) {
      const double frac = static_cast<double>(j) / 200.0;
      const double tau = 3.0 * frac * frac;
      const double returned = bedReturn(tau);
      double exact = 0.0;
      for (int i = 0; i < N; i++) {
        exact += weights[static_cast<size_t>(i)] * std::exp(-2.0 * tau * N / (i + 0.5));
      }
      closeVal(returned, exact, 0.0024, "bedReturn vs hemispherical integral");
      ok(returned > 0.0 && returned < last, "bedReturn strictly decreasing");
      last = returned;
      ok(1.0 / (1.0 - 0.81 * returned) < 1.63, "pale bed round-trip energy loss");
    }
    // Verify lakeOpticalDepth & lakeTransmission + clarity scaling.
    const auto tau = lakeOpticalDepth(2.0, 1.19, 1.0);
    ok(tau[0] > tau[1] && tau[1] > tau[2], "red attenuates fastest");
    const auto t1 = lakeTransmission(1.0, 1.0, 1.0, 1.0);
    const auto tClear = lakeTransmission(1.0, 1.0, 1.0, 1.6);
    const auto tMud = lakeTransmission(1.0, 1.0, 1.0, 0.4);
    ok(tClear[0] > t1[0] && t1[0] > tMud[0], "clarity scaling direction");
    closeVal(clampClarity(0.01), 0.4, 1e-15, "clarity min clamp");
    closeVal(clampClarity(5.0), 1.6, 1e-15, "clarity max clamp");
    // Verify bedReturnColor increases bed visibility as water shallows.
    const RGB cShallow = bedReturnColor({0.5, 0.45, 0.35}, -0.3, 0.2, 1.0);
    const RGB cDeep = bedReturnColor({0.5, 0.45, 0.35}, -3.0, 0.2, 1.0);
    ok(cShallow.r > cDeep.r && cShallow.g > cDeep.g, "shallower bed returns more upwelling");
  });

  // =========================================================================
  // 2. solar-path.test.js
  // =========================================================================
  testSection("solar-path: Snell + unpolarized Fresnel exactness", [] {
    const double n = kWaterIor;
    double previous = 1.0;
    for (int i = 0; i <= 500; i++) {
      const double cosI = static_cast<double>(i) / 500.0;
      const AirWaterSun sun = airWaterSun(cosI);
      const double a = std::acos(clampd(cosI, -1.0, 1.0));
      const double b = std::acos(clampd(1.0 / sun.invTransmit, -1.0, 1.0));
      closeVal(std::sin(a), n * std::sin(b), 1e-12, "Snell air-water law");
      const double intensity =
          i == 500 ? std::pow((1.0 - n) / (1.0 + n), 2.0)
                   : 0.5 * (std::pow(std::sin(a - b) / std::sin(a + b), 2.0) +
                            std::pow(std::tan(a - b) / std::tan(a + b), 2.0));
      closeVal(intensity, sun.fresnel, 1e-10, "unpolarized Fresnel");
      ok(sun.fresnel <= previous && sun.fresnel >= 0.0, "Fresnel monotonic with angle");
      previous = sun.fresnel;
    }
    closeVal(airWaterSun(0.249).fresnel, 0.22462, 1e-5, "F(cos=0.249)");
    closeVal(airWaterSun(0.812).fresnel, 0.02275, 1e-5, "F(cos=0.812)");

    // Uniform diffuse sky integral: T = 0.93359, mean path 1.193.
    double trans = 0.0, length = 0.0;
    for (int i = 0; i < 1024; i++) {
      const double cos = (i + 0.5) / 1024.0;
      const AirWaterSun sun = airWaterSun(cos);
      const double flux = 2.0 * cos * (1.0 - sun.fresnel) / 1024.0;
      trans += flux;
      length += flux * sun.invTransmit;
    }
    closeVal(trans, 0.93359, 0.0005, "uniform sky diffuse transmission");
    closeVal(length / trans, 1.193, 0.0005, "uniform sky mean path factor");

    // Morning veil gating.
    closeVal(airWaterSun(0.249).morning, 1.0, 1e-12, "morning veil clear low sun");
    closeVal(airWaterSun(0.249, 0.0, 0.0, 0.0).morning, 0.0, 1e-12, "morning veil zero haze");
    closeVal(airWaterSun(0.249, 0.0, 1.0).morning, 0.0, 1e-12, "morning veil storm off");
    closeVal(airWaterSun(0.812).morning, 0.0, 1e-12, "morning veil high sun off");
  });

  // =========================================================================
  // 3. Optics: filmFresnel, directSunGGX, causticBedFocus, Snell
  // =========================================================================
  testSection("optics: filmFresnel & Snell critical angle", [] {
    const double fGrazing = filmFresnel(0.0, 1.0);
    const double fMid = filmFresnel(0.5, 1.0);
    const double fNormal = filmFresnel(1.0, 1.0);
    closeVal(fNormal, 0.0204, 0.001, "normal incidence Fresnel ~0.0204");
    ok(fGrazing > 0.99 && fGrazing > fMid && fMid > fNormal, "Fresnel increases toward grazing");
    closeVal(filmFresnel(1.0, 0.0), fNormal * 0.43, 1e-12, "thin film path factor at 0");
    closeVal(filmFresnel(1.0, 0.2), fNormal, 1e-12, "full film path factor past 0.13");

    const double crit = snellCriticalAngle(kWaterIor);
    closeVal(crit, std::asin(1.0 / 1.333), 1e-14, "Snell critical angle");
    // Just below critical angle refracts out; past critical reflects internally.
    const Vec3 normal{0.0, -1.0, 0.0};  // pointing into air from water
    const double sinCrit = std::sin(crit);
    SnellResult inside = snellRefract({sinCrit * 0.99, std::cos(crit), 0.0}, normal, kWaterIor);
    SnellResult outside = snellRefract({sinCrit * 1.01, std::sqrt(1.0 - 1.0201 * sinCrit * sinCrit), 0.0},
                                       normal, kWaterIor);
    ok(!inside.totalInternal, "below critical transmits");
    ok(outside.totalInternal, "above critical total internal reflection");
  });

  testSection("optics: directSunGGX anisotropic glint & low-sun arc", [] {
    DirectSunGGXInput in;
    in.V = normalize3({0.0, 0.4, -1.0});
    in.N = {0.0, 1.0, 0.0};
    const Vec3 R = normalize3(in.N * (2.0 * dot3(in.N, in.V)) - in.V);
    in.sunDir = R;  // exact mirror alignment
    in.rough = 0.1;
    in.sunRange = 20.0;
    in.vis = 1.0;
    const DirectSunGGXResult aligned = directSunGGX(in);
    ok(aligned.reflection > 0.5, "aligned mirror glint strong");
    ok(aligned.disk > 0.0, "aligned disk > 0");
    // Off-axis sun vanishes.
    DirectSunGGXInput off = in;
    off.sunDir = normalize3({1.0, 1.0, 0.0});
    const DirectSunGGXResult unaligned = directSunGGX(off);
    ok(unaligned.disk < aligned.disk * 0.25, "off-axis disk much dimmer");
    // Low sun produces horizon arc haze.
    DirectSunGGXInput dusk = in;
    dusk.sunDir = normalize3({R.x, 0.12, R.z});
    dusk.arcFresnel = 0.2;
    const DirectSunGGXResult duskRes = directSunGGX(dusk);
    ok(duskRes.spread > 0.5, "low-sun spread active");
    ok(duskRes.haze > 0.0, "low-sun horizon arc haze positive");
    ok(duskRes.warmth.r > duskRes.warmth.g && duskRes.warmth.g > duskRes.warmth.b, "warm golden-hour tint");
  });

  testSection("caustics: focusProjection & depths visibility gating", [] {
    const Vec2 p = causticFocusProjection({1.0, 0.0}, {0.0, 2.0});
    closeVal(p.x, 1.0, 1e-15, "focusProjection x");
    closeVal(p.y, 0.0, 1e-15, "focusProjection y");

    CausticBedFocusInput in;
    in.m = {0.08, -0.03};
    in.n0 = {-0.05, 0.04};
    in.diffX = {0.21, 0.05};
    in.diffZ = {-0.08, 0.19};
    in.h = 5.0;  // out of visible depth band (fades 1.92..4.78)
    const CausticBedFocusResult deep = causticBedFocus(in);
    closeVal(deep.factor, 1.0, 1e-12, "deep water caustics fade to 1");
    in.h = 0.05;  // below 0.023..0.309 gate -> near zero visibility
    const CausticBedFocusResult edge = causticBedFocus(in);
    ok(edge.visible < 0.05, "ultra-shallow edge visibility small");
    in.h = 0.45;
    const CausticBedFocusResult mid = causticBedFocus(in);
    ok(mid.visible > 0.7, "shallow bed caustics visible");
    ok(mid.factor > 0.5 && mid.factor < 5.0, "caustic focus factor bounded and finite");
    ok(std::isfinite(mid.factor) && std::isfinite(mid.fold) && std::isfinite(mid.jacobian), "finite caustic");
  });

  // =========================================================================
  // 4. spectrum, lake-swell, breaking, capillary
  // =========================================================================
  testSection("waves: dispersion, wind spread, lake swell & breaking", [] {
    const double k0 = kTau / kWaveBands[0].length;
    const double k1 = kTau / kWaveBands[1].length;
    ok(dispersion(k1) > dispersion(k0), "shorter waves have higher frequency");
    // Capillary term contributes at high k.
    const double kHi = 100.0;
    const double expectedHi = std::sqrt(9.81 * kHi + 0.000074 * kHi * kHi * kHi);
    closeVal(dispersion(kHi), expectedHi, 1e-12, "dispersion formula exact");
    // windSpread positive, finite everywhere.
    for (int b = 0; b < 2; b++) {
      for (double ca = -1.0; ca <= 1.0; ca += 0.25) {
        const double ws = windSpread(ca, k0 * 1.5, b);
        ok(std::isfinite(ws) && ws > 0.0, "windSpread positive finite");
      }
    }
    ok(windSpread(1.0, k0, 0) > windSpread(-1.0, k0, 0), "windSpread favors forward direction");

    // Lake swell inactive before station 160, active beyond 174.
    closeVal(lakeSwellHeightAt(0.0, 0.0, 150.0, 2.0, 0.0), 0.0, 1e-15, "lake swallow before station 160");
    double sumAbs = 0.0;
    for (double t = 0.0; t < 20.0; t += 0.5) {
      const double h = lakeSwellHeightAt(10.0, 200.0, 200.0, t, 0.3);
      ok(std::fabs(h) < 0.15 && std::isfinite(h), "lake swell bounded");
      sumAbs += std::fabs(h);
    }
    ok(sumAbs > 0.05, "lake swell oscillates");
    // Forward/backward weight norm is 1.
    for (double back = 0.0; back <= 1.0; back += 0.25) {
      const LakeSwellPhases ph = lakeSwellPhases(3.0, back);
      closeVal(std::hypot(ph.weight[0], ph.weight[1]), 1.0, 1e-12, "lake swell weight norm = 1");
    }
    // Breaking threshold.
    closeVal(spilling(-0.2, 0.0, 0.5), 0.0, 1e-12, "spilling calm -> 0");
    closeVal(spilling(0.4, 0.0, 0.5), 1.0, 1e-12, "spilling steep -> 1");
    // Capillary energy scales with windForce.
    const double cap1 = capillaryEnergy(0.1, 0.0, 0.5, 0.2, 1.0);
    const double cap2 = capillaryEnergy(0.1, 0.0, 0.5, 0.2, 2.0);
    closeVal(cap2, 2.0 * cap1, 1e-12, "capillary scales linearly with windForce");

    // Surface probe determinism and bounds.
    const WaveProbeResult w1 = surfaceHeightAndSlope(12.3, -45.6, 4.2, 1.0, 3.0);
    const WaveProbeResult w2 = surfaceHeightAndSlope(12.3, -45.6, 4.2, 1.0, 3.0);
    closeVal(w1.height, w2.height, 1e-15, "surface probe deterministic height");
    closeVal(w1.dx, w2.dx, 1e-15, "surface probe deterministic dx");
    ok(std::isfinite(w1.height) && std::fabs(w1.height) < 1.0, "surface probe height bounded");
    const WaveProbeResult wDry = surfaceHeightAndSlope(12.3, -45.6, 4.2, 0.0, 3.0);
    closeVal(wDry.height, 0.0, 1e-15, "zero wind -> flat surface");
  });

  // =========================================================================
  // 5. shore.test.js (swash.js, runup.js)
  // =========================================================================
  testSection("shore: waterColumn monotonicity & symmetry, shoreGain bounds", [] {
    const double zs[] = {35.0, 105.0, 159.9, 160.0, 167.0, 178.0, 185.0, 199.0, 227.0, 255.0, 301.0};
    const double widths[] = {13.0, 20.0, 26.0, 12.0, 45.0, 65.0, 75.0, 78.0, 76.0, 72.0, 70.0};
    const int cols[] = {36, 58, 144};
    for (double z : zs) {
      const double half = widths[0];
      for (int columns : cols) {
        double prior = -1e30;
        const double outer = half + 1.05;
        for (int i = 0; i <= columns; i++) {
          const double x = waterColumn(i, columns, half, z);
          ok(x > prior, "waterColumn strictly increasing");
          closeVal(x + waterColumn(columns - i, columns, half, z), 0.0, 1e-12, "waterColumn mirror symmetry");
          const double g = shoreGain(x, half, z);
          ok(g >= -1e-12 && g <= 1.0 + 1e-12, "shoreGain in [0,1]");
          if (i == 0 || i == columns) {
            closeVal(std::fabs(x), outer, 1e-12, "outer boundary preserved");
            closeVal(g, 0.0, 1e-12, "outer gain = 0");
          }
          prior = x;
        }
        if (z > 200.0) {
          ok(shoreGain(half, half, z) > 0.6, "shoreGain(half) > 0.6 for z>200");
          closeVal(shoreGain(half - 2.0, half, z), 1.0, 1e-12, "inner shoreGain = 1");
          if (columns == 144) {
            ok(outer - waterColumn(143, 144, half, z) < 0.56, "littoral compression near shore");
          }
        }
      }
    }
  });

  testSection("shore: fixedFrequency shelf solver & swash/waterline", [] {
    const double k0 = kTau / kWaveBands[0].peak;
    for (double h : {0.04, 0.18, 0.23, 0.5, 0.5848, 1.0, 2.0, 3.0, 7.0, 80.0}) {
      const FixedFrequencyResult r = fixedFrequency(h);
      ok(r.k >= k0, "finite depth k >= k0");
      closeVal(r.k * std::tanh(r.k * h), k0, 1e-10, "k*tanh(k*h) == k0");
      auto w = [&](double n) { return std::sqrt(9.81 * n * std::tanh(n * h)); };
      const double cg = (w(r.k + 1e-5) - w(r.k - 1e-5)) / 2e-5;
      closeVal(cg * r.gain * r.gain, 0.5 * std::sqrt(9.81 / k0), 2e-9, "energy flux derivative");
    }
    bool threw = false;
    try {
      fixedFrequency(0.0);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    ok(threw, "fixedFrequency(0) throws");

    // Swash oscillation & bounds.
    for (double t = 0.0; t < 10.0; t += 0.5) {
      const SwashResult s = swashState(t, 1.0, 1.0, 190.0, 1.0);
      ok(std::fabs(s.height) < 0.06 && std::isfinite(s.dx), "swash bounded");
    }
    const SwashResult far = swashState(1.0, 5.0, 1.0, 190.0, 1.0);
    closeVal(far.height, 0.0, 1e-15, "swash fades beyond 2.55 m");

    // Contact shade & froth intensity.
    const double csEdge = contactShade(0.0, 0.0);
    const double csDeep = contactShade(1.0, 1.0);
    closeVal(csEdge, 0.67, 1e-12, "full contact shade at waterline");
    closeVal(csDeep, 0.0, 1e-12, "zero contact shade far from bank");
    ok(cellularFrothIntensity(0.1, 0.8, 1.0, 0.1) > cellularFrothIntensity(0.8, 0.2, 1.0, -0.1),
       "cellular froth peaks near bubble edges");

    // Waterline port limiter & meniscus.
    closeVal(kPortRadius, 0.204, 1e-15, "portRadius");
    closeVal(kPortSpeed, 2.14, 1e-15, "portSpeed");
    closeVal(throughPort(0.0, 1.0, 1.0, 0.0), 1.0, 1e-15, "zero-dt placement bypass");
    closeVal(throughPort(-kPortRadius - 0.15, -kPortRadius + 0.35, 1.0, 0.1),
             -kPortRadius + 0.7 * 0.1 * kPortSpeed, 1e-12, "partial-step port entry integral");
    closeVal(throughPort(0.0, 1.0, 1.0, 1.0 / 60.0), kPortSpeed / 60.0, 1e-12, "port speed cap");
    std::array<double, 13> taps{};
    taps[0] = 0.0;
    for (int i = 1; i < 13; i++) taps[static_cast<size_t>(i)] = 0.0;
    const MeniscusResult mr = meniscusState(taps);
    closeVal(mr.wetCoverage, 0.0, 1e-12, "all-zero coverage has 0 wet");
    closeVal(mr.transition, 0.0, 1e-12, "all-zero coverage has zero transition");
    for (int i = 0; i < 13; i++) taps[static_cast<size_t>(i)] = 0.5;
    const MeniscusResult mid = meniscusState(taps);
    closeVal(mid.wetCoverage, 0.5, 1e-12, "uniform 0.5 coverage preserves wet");
    closeVal(mid.transition, 1.0, 1e-12, "uniform 0.5 coverage lies on transition");
  });

  // =========================================================================
  // 6. snell.test.js
  // =========================================================================
  testSection("snell: SnellSkyline 128-bin profile, seam wrap, rock roof & reuse", [] {
    SnellSkyline sky;
    const Crown crowns[] = {
        {0.0f, 20.0f, 195.0f, 3.0f},
        {0.0f, 8.0f, 195.0f, 4.0f},
        {10.0f, 10.0f, 180.0f, 2.0f},
        {-10.0f, 10.0f, 180.0f, 2.0f},
    };
    sky.update(0.0f, 0.0f, 180.0f, crowns, 4, nullptr);
    const auto& d = sky.data();
    closeVal(d.size() * sizeof(float), 1024u, 0u, "128 bins * 2 = 1024 bytes");
    closeVal(d[0], 0.8, 1e-6, "tallest crown 0.8");
    closeVal(d[64], std::sqrt(0.5), 1e-6, "east crown");
    closeVal(d[192], std::sqrt(0.5), 1e-6, "west crown");
    closeVal(d[128], 0.0, 1e-6, "downstream clear");
    ok(d[2] > 0.0f && d[2] < d[0], "tapered crown falls off");
    closeVal(d[2], d[254], 1e-6, "seam wrap symmetry");
    for (float v : d) ok(std::isfinite(v) && v >= 0.0f && v <= 1.0f, "profile finite in [0,1]");

    // Rock roof follows submersion and stays out of the lake.
    SnellSkyline roof;
    int taps = 0;
    auto ledge = [&](float x, float z) -> float {
      taps++;
      return (z < -34.0f && std::fabs(x) < 2.0f) ? 10.0f : 0.0f;
    };
    roof.update(0.0f, 0.14f, -25.0f, nullptr, 0, ledge);
    const float oldRoof = roof.data()[129];
    const int count1 = taps;
    ok(oldRoof > 0.69f && oldRoof < 0.75f, "rock roof silhouette ~0.72");
    closeVal(roof.data()[1], 0.0f, 0.0, "lake side clear");
    // Small move reuses survey.
    roof.update(0.005f, 0.15f, -25.01f, nullptr, 0, ledge);
    closeVal(taps, count1, 0.0, "small move reuses survey");
    // Higher stage exposes less rock.
    roof.update(0.0f, 0.7f, -25.0f, nullptr, 0, ledge);
    ok(taps > count1, "larger move resurveys");
    ok(roof.data()[129] < oldRoof, "higher stage leaves less exposed rock");
    // Lake positions skip ledge survey and clear profile.
    const int endTaps = taps;
    roof.update(15.0f, -6.182f, 190.0f, nullptr, 0, ledge);
    closeVal(taps, endTaps, 0.0, "lake skips rock ledge survey");
    for (float v : roof.data()) closeVal(v, 0.0f, 0.0, "lake profile clears to zero");
  });

  // =========================================================================
  // 7. vortex-flow.test.js
  // =========================================================================
  testSection("vortex-flow: clock derivative, parcel tracks, pressure core & dry bounds", [] {
    const double dt = 1e-5;
    const double dry = kDrawSpanEnd;
    closeVal(vortexClock(0.0), 0.0, 1e-12, "vortexClock(0)=0");
    closeVal(vortexStrength(0.0), 0.0, 1e-12, "vortexStrength(0)=0");
    closeVal(vortexStrength(dry), 0.0, 1e-12, "vortexStrength(dry)=0");
    closeVal(vortexStrength(dry * 0.5), 1.0, 1e-12, "vortexStrength(mid)=1");
    for (int frame = 0; frame <= static_cast<int>(kCycleLength * 30.0); frame++) {
      const double t = frame / 30.0;
      const double f = vortexStrength(t);
      ok(f >= 0.0 && f <= 1.0, "strength in [0,1]");
      closeVal((vortexClock(t + dt) - vortexClock(t - dt)) / (2.0 * dt), f, 1e-7,
               "vortexClock derivative == vortexStrength");
      if (t >= dry) closeVal(vortexClock(t), vortexClock(dry), 1e-7, "clock holds after dry");
    }

    // Closed-form parcel tracks match velocityAt.
    for (double t : {0.5, 5.0, 11.0}) {
      const VortexState s = vortexState(t, 4.0);
      for (double r : {0.5, 1.2, 3.0, 6.0, 10.0}) {
        closeVal(parcelRadius(potential(r)), r, 1e-7, "parcelRadius(potential(r)) == r");
        for (double angle : {0.0, 1.6, 3.7}) {
          auto position = [&](double tm) {
            const double d = parcelRadius(potential(r) - kDraw * (vortexClock(tm) - s.clock));
            const double a = angle + (kSpin / kDraw) * std::log(r / d);
            return Vec2{d * std::cos(a), d * std::sin(a)};
          };
          const Vec2 pNow = position(t);
          const Vec2 pPrev = position(t - dt);
          const Vec2 pNext = position(t + dt);
          const VortexVelocity v = velocityAt(pNow.x + s.x, pNow.y + s.z, s);
          ok(pNow.x * v.vx + pNow.y * v.vz < 0.0 && pNow.x * v.vz - pNow.y * v.vx > 0.0,
             "parcel inward & turning");
          closeVal((pNext.x - pPrev.x) / (2.0 * dt), v.vx, 1e-7, "closed-form vx");
          closeVal((pNext.y - pPrev.y) / (2.0 * dt), v.vz, 1e-7, "closed-form vz");
        }
      }
    }

    // Pressure profile & sink height bounds.
    closeVal(vortexDraw(0.0), 1.0, 1e-12, "vortexDraw(0) == 1");
    double lastP = 1.0;
    for (int i = 1; i <= 220; i++) {
      const double p = vortexDraw(i / 10.0);
      ok(p >= 0.0 && p <= lastP, "vortexDraw monotonic decreasing");
      lastP = p;
    }
    closeVal(lastP, 0.0, 1e-12, "vortexDraw(22) == 0");

    const double cases[7][2] = {{0, 0}, {1, 0}, {5, 4}, {9, 11}, {11, 15}, {17, 14}, {23, 0}};
    for (auto& tc : cases) {
      const VortexState s = vortexState(tc[0], tc[1]);
      ok(s.radius > 0.0 && s.depth >= 0.0 && s.depth + tc[1] < 20.0, "state bounds");
      closeVal(sinkHeight(s.x, s.z, s), -s.depth, 1e-7, "sinkHeight(center) == -depth");
      const VortexVelocity core = velocityAt(s.x, s.z, s);
      closeVal(core.vx, 0.0, 1e-15, "velocityAt(center).vx == 0");
      closeVal(core.vz, 0.0, 1e-15, "velocityAt(center).vz == 0");
      for (int i = 0; i < 16; i++) {
        for (double r : {0.01, 0.5, 1.0, 2.0, 4.0, 9.0, 16.0, 21.0}) {
          const double x = s.x + r * std::cos(i);
          const double z = s.z + r * std::sin(i);
          const double h = sinkHeight(x, z, s);
          const VortexVelocity v = velocityAt(x, z, s);
          ok(h >= -s.depth - 0.2 && h <= 0.2, "funnel height bounded");
          if (r > 20.0 || s.strength == 0.0) {
            closeVal(h, 0.0, 1e-7, "far sinkHeight == 0");
            closeVal(v.vx, 0.0, 1e-7, "far vx == 0");
            closeVal(v.vz, 0.0, 1e-7, "far vz == 0");
          }
        }
      }
    }
    ok(vortexState(5.0, 12.0).depth < vortexState(5.0, 0.0).depth, "lower head reduces depth");
    // Analytical funnel slope (vortex-shader.js).
    const VortexState sv = vortexState(5.0, 4.0);
    const VortexSlope sl = vortexSlope(sv.x + 2.0, sv.z + 1.0, sv, 1e-3);
    ok(std::isfinite(sl.dx) && std::isfinite(sl.dz), "vortexSlope finite");
  });

  // =========================================================================
  // 8. wake-depth.test.js, wake-boil.test.js, spray-bow.js
  // =========================================================================
  testSection("wake: dispersion, Courant, bathymetry encoding, boil & transom sweep", [] {
    for (bool low : {true, false}) {
      for (bool motor : {true, false}) {
        const WakeConfig c = makeWakeConfig(low, motor);
        closeVal(c.k, 9.81 / (c.cInf * c.cInf), 1e-12, "dispersion k = g/cInf^2");
        closeVal(c.dispersionNorm * std::tanh(c.k * 2.5), 1.0, 1e-9, "norm*tanh(k*2.5) == 1");
        closeVal(c.c2, 9.81 / c.k / std::pow(60.0 * c.cell, 2.0), 1e-9, "c2 == (g/k)/(60*dx)^2");
        ok(c.c2 < 0.5, "2D Courant limit c2 < 0.5");
      }
    }
    closeVal(wakeSpeedHead(6.0, 0.25), std::pow(5.75, 2.0) / 9.81, 1e-12, "speedHead relative current");

    // Bathymetry encoding & decode + wide clearance mask.
    closeVal(wakeBathymetryDecode(wakeBathymetryEncode(1.25)), 1.25, 1.0 / 128.0 + 1e-12,
             "bathymetry encode/decode 1.25");
    closeVal(wakeBathymetryDecode(wakeBathymetryEncode(-0.5)), -0.5, 1e-12, "min depth -0.50");
    closeVal(wakeBathymetryDecode(wakeBathymetryEncode(3.48)), 3.48, 1.0 / 64.0 + 1e-12, "max depth 3.48");
    std::vector<uint8_t> bed(kWakeBedSize * kWakeBedSize, wakeBathymetryEncode(2.0));
    bed[0] = wakeBathymetryEncode(0.0);  // dry corner (raw 32 < 34)
    const auto mask = wakeClearanceMask(bed.data(), kWakeBedSize);
    closeVal(mask[0], 0, 0.0, "dry node fails clearance");
    closeVal(mask[1], 0, 0.0, "1-cell neighbour fails clearance");
    closeVal(mask[kWakeBedSize + 1], 0, 0.0, "diagonal neighbour fails clearance");
    closeVal(mask[kWakeBedSize * 5 + 5], 255, 0.0, "distant wet node passes clearance");

    // Boil demand & excess (wake-boil.test.js).
    closeVal(wakeBoilDemand(0.52), 0.11 + 11.03 * std::pow(0.52, 0.96), 1e-12, "boil demand");
    closeVal(wakeBoilExcess(1.0, 3.0), 1.0, 1e-12, "boil excess saturated at low axial inflow");
    closeVal(wakeBoilExcess(0.0, 0.11), 0.0, 1e-12, "boil excess zero at idle");
    for (double kick = -1.0; kick <= 1.0; kick += 0.25) {
      closeVal(wakeBoilSweep(-kick), -wakeBoilSweep(kick), 1e-15, "antisymmetric transom sweep");
    }

    // Frame-rate independence of 60 Hz WakeClock across 15..120 Hz (2 s => 120 ticks).
    for (int hz : {15, 24, 60, 85, 120}) {
      WakeClock clk;
      int ticks = 0;
      for (int i = 1; i <= 2 * hz; i++) ticks += clk.consumeTicks(1.0 / hz);
      closeVal(ticks, 120, 0.0, "frame-rate independent 60 Hz tick count");
    }

    // Froude wedge shift & amplitude boost.
    closeVal(wakeFroudeNumber(3.0, 1.0), 3.0 / std::sqrt(9.81), 1e-12, "Froude number");
    const double angDeep = wakeKelvinHalfAngle(3.0, 10.0);
    const double angShallow = wakeKelvinHalfAngle(3.0, 0.5);          // Fr ~ 1.35 (supercritical)
    const double angCritical = wakeKelvinHalfAngle(3.0, 9.0 / 9.81);  // Fr == 1.0 (critical)
    closeVal(angDeep, std::asin(1.0 / 3.0), 1e-12, "subcritical Kelvin 19.47 deg");
    ok(angCritical > angDeep && angShallow < angCritical, "Froude transcritical widening then supercritical narrowing");
    ok(wakeWaveAmplitude(3.0, 0.8) > wakeWaveAmplitude(3.0, 5.0), "shallow water boosts wave amplitude");
    closeVal(wakeBowPressure({1.0, 0.0}), 0.0, 1e-12, "bow pressure ring zero at r=1");
    ok(wakeBowPressure({0.0, 0.0}) < 0.0 && wakeBowPressure({1.4, 0.0}) > 0.0, "bow pressure dipole");

    // WakeEmitter ring buffer (32 stamps FIFO).
    WakeEmitter em;
    for (int i = 0; i < 40; i++) {
      WakeStamp s;
      s.x = i;
      s.time = i * 0.1;
      em.push(s);
    }
    closeVal(em.count(), WakeEmitter::kMaxStamps, 0.0, "ring buffer capped at 32");
    closeVal(em.oldest().x, 8.0, 1e-15, "oldest stamp = 8");
    closeVal(em.newest().x, 39.0, 1e-15, "newest stamp = 39");

    // Spray emitter parameters & primary Airy bow.
    ok(sprayEmitterParams(0.0, 0.5, 1.0).dropRate == 0.0, "spray zero when stopped");
    ok(sprayEmitterParams(8.0, 0.6, 1.0).dropRate > 0.0, "spray active when wading");
    ok(sprayEmitterParams(8.0, 0.0, 1.0).dropRate == 0.0, "spray zero when dry");
    closeVal(primaryBow(0.70, 0.1, {1.0, 1.0, 1.0}).r, 0.0, 0.0, "primaryBow cut off below 0.73");
    const RGB bowPeak = primaryBow(0.748, 0.05, {1.0, 1.0, 1.0}, 1.0);
    ok(bowPeak.g > 0.05 && bowPeak.g > bowPeak.b, "primaryBow green peak > blue");
  });

  // =========================================================================
  // 9. flow-map.test.js halfWriter & hydro.test.js conveyance
  // =========================================================================
  testSection("flow-map: halfWriter IEEE-754 truncation & flowAt interpolation", [] {
    const HalfWriter hw;
    closeVal(hw.encode(0.0f), 0x0000u, 0u, "halfWriter +0");
    closeVal(hw.encode(-0.0f), 0x8000u, 0u, "halfWriter -0");
    closeVal(hw.encode(1.0f), 0x3c00u, 0u, "halfWriter 1.0");
    closeVal(hw.encode(-1.0f), 0xbc00u, 0u, "halfWriter -1.0");
    closeVal(hw.encode(2.0f), 0x4000u, 0u, "halfWriter 2.0");
    closeVal(hw.encode(0.5f), 0x3800u, 0u, "halfWriter 0.5");
    closeVal(hw.encode(65504.0f), 0x7bffu, 0u, "halfWriter +max");
    closeVal(hw.encode(-65504.0f), 0xfbffu, 0u, "halfWriter -max");
    // Verify monotonic encoding across positive range.
    uint16_t prev = 0;
    for (int i = 0; i <= 1024; i++) {
      const float v = static_cast<float>(i) / 512.0f;
      const uint16_t bits = hw.encode(v);
      ok(bits >= prev, "halfWriter monotonic positive slope");
      prev = bits;
    }
    // Flow attribution interpolation.
    FlowTexel vel{1.0, 2.0, 0.5, 0.2};
    FlowTexel surf{3.0, 4.0, 1.5, 0.6};
    const FlowTexel mid = flowAt(vel, surf, 0.25);
    closeVal(mid.vx, 1.5, 1e-12, "flowAt vx lerp");
    closeVal(mid.vz, 2.5, 1e-12, "flowAt vz lerp");
    closeVal(mid.wave, 0.75, 1e-12, "flowAt wave lerp");
    closeVal(mid.turbulence, 0.3, 1e-12, "flowAt turbulence lerp");
    std::array<float, 4> packed{};
    packFlowSurface(0.4, 0.15, 0.25, 0.55, 0.3, packed);
    closeVal(packed[0], 0.55, 1e-7, "packFlowSurface wave = baseWave + impact");
    closeVal(packed[1], 0.25, 1e-7, "packFlowSurface priorTurbulence");
  });

  testSection("hydro: cross-section discharge conservation, conductance & velocity", [] {
    constexpr int nx = 44;
    std::vector<double> depth(nx), crossBias(nx), gravel(nx), wake(nx), cover(nx);
    std::vector<double> psi(nx + 1), cond(nx);
    for (int i = 0; i < nx; i++) {
      const double u = 2.0 * (i + 0.5) / nx - 1.0;  // [-1, 1]
      depth[static_cast<size_t>(i)] = std::max(0.0, 2.8 * (1.0 - u * u));
      crossBias[static_cast<size_t>(i)] = 1.0 - 0.7 * u * 0.4;
      gravel[static_cast<size_t>(i)] = 0.25;
      wake[static_cast<size_t>(i)] = 0.1;
      cover[static_cast<size_t>(i)] = 0.15;
    }
    computeConveyanceRow(depth.data(), crossBias.data(), gravel.data(), wake.data(), cover.data(),
                         nx, 0.0, psi.data(), cond.data());
    closeVal(psi[0], 0.0, 1e-15, "psi[0] == 0");
    closeVal(psi[nx], 1.0, 1e-15, "psi[nx] == 1");
    for (int i = 0; i < nx; i++) {
      ok(psi[i + 1] > psi[i], "psi strictly increasing across wet cells");
      const double expected =
          0.0004 + std::pow(depth[static_cast<size_t>(i)], 5.0 / 3.0) * crossBias[static_cast<size_t>(i)] /
                       (1.0 + 0.42 * gravel[static_cast<size_t>(i)] + 0.68 * wake[static_cast<size_t>(i)] +
                        0.95 * cover[static_cast<size_t>(i)]);
      closeVal(cond[static_cast<size_t>(i)], expected, 1e-12, "Manning conductance exact");
    }
    // Discharge conservation: sum of row splits == 60 * flow.
    for (double flow : {0.35, 1.0, 2.5}) {
      const double totalQ = 60.0 * flow;
      double qSum = 0.0;
      for (int i = 0; i < nx; i++) {
        const RiverSample s = sampleConveyanceVelocity(psi[i], psi[i + 1], totalQ,
                                                       depth[static_cast<size_t>(i)], 0.0, 0.2,
                                                       0.01, 1.0, 1.0);
        ok(s.discharge >= 0.0, "non-negative local discharge");
        qSum += s.discharge;
      }
      closeVal(qSum, totalQ, 5e-6, "cross-section discharge conservation");
      // Higher flow gives stronger velocity when bed stays wet.
      const RiverSample centre = sampleConveyanceVelocity(psi[nx / 2], psi[nx / 2 + 1], totalQ,
                                                          depth[nx / 2], 0.0, 0.3, 0.0, 1.0, 1.0);
      ok(std::isfinite(centre.vz) && centre.vz > 0.0, "centre downstream velocity positive");
    }
  });

  // =========================================================================
  // 10. Deterministic Procedural GPU Textures (surfaceAtlas, foam, caustics)
  // =========================================================================
  testSection("textures: deterministic 256x256 RGBA8 atlases, bounds & tileability", [] {
    const auto a1 = generateSurfaceAtlas(256);
    const auto a2 = generateSurfaceAtlas(256);
    ok(a1.size() == 256u * 256u * 4u, "surfaceAtlas byte size 256*256*4");
    ok(a1 == a2, "surfaceAtlas deterministic across calls");

    // Verify surfaceAtlas channel means, variance (no flat/NaN), and periodic tileability.
    double meanR = 0, meanG = 0, meanB = 0, meanA = 0;
    for (size_t i = 0; i < a1.size(); i += 4) {
      meanR += a1[i + 0];
      meanG += a1[i + 1];
      meanB += a1[i + 2];
      meanA += a1[i + 3];
    }
    const double npix = 256.0 * 256.0;
    meanR /= npix * 255.0;
    meanG /= npix * 255.0;
    meanB /= npix * 255.0;
    meanA /= npix * 255.0;
    closeVal(meanR, 0.50, 0.03, "surfaceAtlas R slope mean ~0.5");
    closeVal(meanG, 0.50, 0.03, "surfaceAtlas G slope mean ~0.5");
    ok(meanB > 0.35 && meanB < 0.75, "surfaceAtlas B height mean in range");
    ok(meanA > 0.25 && meanA < 0.70, "surfaceAtlas A Worley edge mean in range (~0.435)");
    // Periodic seam continuity: wrap difference (col 255 vs col 0) should be comparable to interior neighbor diff.
    double seamDiff = 0.0, interiorDiff = 0.0;
    for (int y = 0; y < 256; y++) {
      const size_t row = static_cast<size_t>(y) * 256u * 4u;
      seamDiff += std::fabs(static_cast<double>(a1[row + 0]) - static_cast<double>(a1[row + 255u * 4u]));
      interiorDiff += std::fabs(static_cast<double>(a1[row + 4u * 128u]) - static_cast<double>(a1[row + 4u * 127u]));
    }
    ok(seamDiff < interiorDiff * 2.2 + 100.0, "surfaceAtlas periodic seam continuous");

    // Foam froth atlas determinism & non-trivial multi-channel structure.
    const auto f1 = generateFoamAtlas(256);
    const auto f2 = generateFoamAtlas(256);
    ok(f1.size() == 256u * 256u * 4u, "foamAtlas byte size 256*256*4");
    ok(f1 == f2, "foamAtlas deterministic across calls");
    double fMean[4] = {0, 0, 0, 0};
    for (size_t i = 0; i < f1.size(); i += 4) {
      for (int c = 0; c < 4; c++) fMean[c] += f1[i + c];
    }
    for (int c = 0; c < 4; c++) {
      fMean[c] /= npix * 255.0;
      ok(fMean[c] > 0.08 && fMean[c] < 0.92, "foamAtlas channel non-degenerate");
    }
    ok(f1 != a1, "foamAtlas distinct from surfaceAtlas");

    // Caustic atlas determinism & non-trivial structure.
    const auto c1 = generateCausticAtlas(256);
    const auto c2 = generateCausticAtlas(256);
    ok(c1.size() == 256u * 256u * 4u, "causticAtlas byte size 256*256*4");
    ok(c1 == c2, "causticAtlas deterministic across calls");
    double cMin = 255, cMax = 0, cMean = 0;
    for (size_t i = 0; i < c1.size(); i += 4) {
      const double v = c1[i + 0];
      cMin = std::min(cMin, v);
      cMax = std::max(cMax, v);
      cMean += v;
    }
    cMean /= npix * 255.0;
    ok(cMax - cMin > 140.0, "causticAtlas has strong bright/dark caustic contrast");
    ok(cMean > 0.18 && cMean < 0.75, "causticAtlas mean intensity reasonable");
  });

  std::printf("\nsierra_water_test: %d checks, %d failures\n", gChecks, gFailures);
  return gFailures == 0 ? 0 : 1;
}
