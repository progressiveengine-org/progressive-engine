// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Acoustic environment classification, door occlusion and Combat Audio 2.0 procedural clips.
 *
 * Everything here is clean-room and self-contained: the zone presets and the door slab test are
 * pure numbers, and every clip is synthesized from a deterministic SplitMix64 stream so a replay
 * of the same seed always yields bit-identical PCM.
 */
#include "audio/acoustics_env.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace fs::audio {

namespace {

constexpr double kTwoPi = 6.283185307179586476925286766559;
constexpr double kDefaultSampleRate = 48000.0;

/** Deterministic 64-bit PRNG - the same generator the base spatial clip synthesizers use. */
struct SplitMix64 {
  std::uint64_t state = 0;

  explicit SplitMix64(std::uint64_t seed) : state(seed) {}

  std::uint64_t nextU64() {
    std::uint64_t z = (state += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
  }

  double nextUnit() {
    return static_cast<double>(nextU64() >> 11) * (1.0 / 9007199254740992.0);
  }

  double nextBipolar() {
    return nextUnit() * 2.0 - 1.0;
  }
};

void normalizeClipSamples(std::vector<float>& samples, float peakTarget) {
  float peak = 0.0f;
  for (float& s : samples) {
    if (!std::isfinite(s)) s = 0.0f;
    peak = std::max(peak, std::fabs(s));
  }
  const float scale = peak > 1e-6f ? (peakTarget / peak) : 0.0f;
  for (float& s : samples) {
    s = std::clamp(s * scale, -0.95f, 0.95f);
  }
}

AudioBuffer uploadMonoClip(AudioContext& ctx, std::vector<float>& samples, int sampleRate) {
  normalizeClipSamples(samples, 0.90f);
  if (!ctx || samples.empty()) return AudioBuffer();
  AudioBuffer buf = ctx.createBuffer(1, static_cast<int>(samples.size()), static_cast<double>(sampleRate));
  if (buf) buf.copyToChannel(samples, 0, 0);
  return buf;
}

int resolveSampleRate(const AudioContext& ctx) {
  const double sr = ctx.sampleRate();
  if (std::isfinite(sr) && sr >= 8000.0 && sr <= 192000.0) {
    return static_cast<int>(sr);
  }
  return static_cast<int>(kDefaultSampleRate);
}

std::size_t frameCountForSeconds(int sampleRate, double seconds) {
  return static_cast<std::size_t>(std::ceil(static_cast<double>(sampleRate) * seconds));
}

/**
 * Direct-form-I biquad with the RBJ cookbook coefficients - small, stable, and enough for the
 * short noise bands these clips need.
 */
struct Biquad {
  double b0 = 1.0, b1 = 0.0, b2 = 0.0, a1 = 0.0, a2 = 0.0;
  double x1 = 0.0, x2 = 0.0, y1 = 0.0, y2 = 0.0;

  double process(double x) {
    const double y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    x2 = x1;
    x1 = x;
    y2 = y1;
    y1 = y;
    return y;
  }

  void setBandpass(double sampleRate, double freq, double q) {
    const double w0 = kTwoPi * clampFreq(sampleRate, freq) / sampleRate;
    const double cosw = std::cos(w0);
    const double alpha = std::sin(w0) / (2.0 * std::max(1e-3, q));
    const double a0 = 1.0 + alpha;
    b0 = alpha / a0;
    b1 = 0.0;
    b2 = -alpha / a0;
    a1 = (-2.0 * cosw) / a0;
    a2 = (1.0 - alpha) / a0;
  }

  void setLowpass(double sampleRate, double freq, double q) {
    const double w0 = kTwoPi * clampFreq(sampleRate, freq) / sampleRate;
    const double cosw = std::cos(w0);
    const double alpha = std::sin(w0) / (2.0 * std::max(1e-3, q));
    const double a0 = 1.0 + alpha;
    b0 = ((1.0 - cosw) * 0.5) / a0;
    b1 = (1.0 - cosw) / a0;
    b2 = ((1.0 - cosw) * 0.5) / a0;
    a1 = (-2.0 * cosw) / a0;
    a2 = (1.0 - alpha) / a0;
  }

  void setHighpass(double sampleRate, double freq, double q) {
    const double w0 = kTwoPi * clampFreq(sampleRate, freq) / sampleRate;
    const double cosw = std::cos(w0);
    const double alpha = std::sin(w0) / (2.0 * std::max(1e-3, q));
    const double a0 = 1.0 + alpha;
    b0 = ((1.0 + cosw) * 0.5) / a0;
    b1 = (-(1.0 + cosw)) / a0;
    b2 = ((1.0 + cosw) * 0.5) / a0;
    a1 = (-2.0 * cosw) / a0;
    a2 = (1.0 - alpha) / a0;
  }

 private:
  static double clampFreq(double sampleRate, double freq) {
    const double nyquist = 0.45 * std::max(8000.0, sampleRate);
    if (!std::isfinite(freq)) return 1000.0;
    return std::clamp(freq, 20.0, nyquist);
  }
};

bool finiteVec(const Vector3& v) {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

/**
 * Intersects the segment A..B with the axis aligned box `lo`..`hi` (slab method).
 * A degenerate axis (both ends on the same coordinate) only rejects when it lies outside.
 */
bool segmentHitsBox(const Vector3& a, const Vector3& b,
                    double loX, double hiX,
                    double loY, double hiY,
                    double loZ, double hiZ) {
  double enter = 0.0;
  double exit = 1.0;
  const double aComp[3] = {a.x, a.y, a.z};
  const double bComp[3] = {b.x, b.y, b.z};
  const double lo[3] = {loX, loY, loZ};
  const double hi[3] = {hiX, hiY, hiZ};

  for (int axis = 0; axis < 3; ++axis) {
    const double start = aComp[axis];
    const double delta = bComp[axis] - start;
    if (std::fabs(delta) < 1e-12) {
      if (start < lo[axis] || start > hi[axis]) return false;
      continue;
    }
    double t0 = (lo[axis] - start) / delta;
    double t1 = (hi[axis] - start) / delta;
    if (t0 > t1) std::swap(t0, t1);
    enter = std::max(enter, t0);
    exit = std::min(exit, t1);
    if (enter > exit) return false;
  }
  return true;
}

}  // namespace

// ---------------------------------------------------------------------------
// Zone presets & classification
// ---------------------------------------------------------------------------

AcousticZoneProfile presetAcousticZone(AcousticZoneKind kind) noexcept {
  AcousticZoneProfile profile;
  profile.kind = kind;
  switch (kind) {
    case AcousticZoneKind::ConcreteGarage:
      profile.label = "CONCRETE GARAGE";
      profile.indoor_factor = 0.82;
      profile.delay_left_s = 0.044;
      profile.delay_right_s = 0.069;
      profile.filter_hz = 3800.0;
      profile.return_gain = 0.68;
      break;
    case AcousticZoneKind::SteelCorridor:
      profile.label = "STEEL CORRIDOR";
      profile.indoor_factor = 0.72;
      profile.delay_left_s = 0.028;
      profile.delay_right_s = 0.047;
      profile.filter_hz = 4600.0;
      profile.return_gain = 0.58;
      break;
    case AcousticZoneKind::TightRoom:
      profile.label = "ENCLOSED ROOM";
      profile.indoor_factor = 0.55;
      profile.delay_left_s = 0.017;
      profile.delay_right_s = 0.027;
      profile.filter_hz = 2400.0;
      profile.return_gain = 0.42;
      break;
    case AcousticZoneKind::OpenAir:
    default:
      profile.kind = AcousticZoneKind::OpenAir;
      profile.label = "OPEN ROOFTOP";
      profile.indoor_factor = 0.08;
      profile.delay_left_s = 0.014;
      profile.delay_right_s = 0.022;
      profile.filter_hz = 1900.0;
      profile.return_gain = 0.10;
      break;
  }
  return profile;
}

AcousticZoneProfile classifyAcousticEnvironment(bool has_roof,
                                                double roof_clearance_m,
                                                int nearby_wall_hits) noexcept {
  if (!has_roof) return presetAcousticZone(AcousticZoneKind::OpenAir);

  const int walls = std::clamp(nearby_wall_hits, 0, 4);
  const bool lowCeiling = std::isfinite(roof_clearance_m) && roof_clearance_m <= 2.9;

  if (lowCeiling && walls >= 3) return presetAcousticZone(AcousticZoneKind::TightRoom);
  if (std::isfinite(roof_clearance_m) && roof_clearance_m <= 5.5 && walls >= 2) {
    return presetAcousticZone(AcousticZoneKind::ConcreteGarage);
  }

  // Roomy roof above the listener: still indoors, but the early reflections spread out as the
  // walls fall away (0.85 with four walls around, 0.62 in the open middle of the deck).
  AcousticZoneProfile profile = presetAcousticZone(AcousticZoneKind::ConcreteGarage);
  const double t = static_cast<double>(walls) / 4.0;
  profile.indoor_factor = 0.62 + (0.85 - 0.62) * t;
  return profile;
}

// ---------------------------------------------------------------------------
// Door occlusion
// ---------------------------------------------------------------------------

double evaluateDoorAcousticOcclusion(const Vector3& source_pos,
                                     const Vector3& listener_pos,
                                     const std::vector<AcousticDoorObstacle>& doors) noexcept {
  if (!finiteVec(source_pos) || !finiteVec(listener_pos)) return 0.0;

  double total = 0.0;
  for (const AcousticDoorObstacle& door : doors) {
    if (!finiteVec(door.hinge_pos) || !finiteVec(door.half_extents)) continue;
    if (!std::isfinite(door.yaw_rad) || !std::isfinite(door.open_ratio)) continue;

    const double halfX = std::fabs(door.half_extents.x);
    const double halfY = std::fabs(door.half_extents.y);
    const double halfZ = std::fabs(door.half_extents.z);
    if (halfX <= 1e-6 || halfY <= 1e-6) continue;

    // The door's local frame: origin at the hinge, +X running along the slab, +Y up, +Z across
    // its thickness.  A yaw of 0 leaves the slab axis aligned with world X.
    const double cosYaw = std::cos(door.yaw_rad);
    const double sinYaw = std::sin(door.yaw_rad);

    const auto toLocal = [&](const Vector3& p) {
      const double dx = p.x - door.hinge_pos.x;
      const double dz = p.z - door.hinge_pos.z;
      return Vector3(cosYaw * dx - sinYaw * dz,
                     p.y - door.hinge_pos.y,
                     sinYaw * dx + cosYaw * dz);
    };

    // The hinge sits at one edge, so the slab runs from local x = 0 (hinge) to 2 * halfX (the
    // far stile), through the door centre at halfX; the slab is padded a little for the frame.
    const double skin = halfZ + 0.12;
    const bool hits = segmentHitsBox(toLocal(source_pos), toLocal(listener_pos),
                                     0.0, 2.0 * halfX,
                                     0.0, 2.0 * halfY,
                                     -skin, skin);
    if (!hits) continue;

    const double openRatio = std::clamp(door.open_ratio, 0.0, 1.0);
    total += (1.0 - openRatio) * 0.58;
  }

  return std::clamp(total, 0.0, 0.78);
}

void applyAcousticZoneToEngine(SpatialAudioEngine& engine,
                               const AcousticZoneProfile& profile) {
  engine.setReverbProfile(profile.delay_left_s, profile.delay_right_s, profile.filter_hz,
                          profile.return_gain);
}

const char* footstepClipName(FootstepSurface surface) noexcept {
  switch (surface) {
    case FootstepSurface::Metal:
      return "footstep_metal";
    case FootstepSurface::Glass:
      return "footstep_glass";
    case FootstepSurface::WetPuddle:
      return "footstep_wet";
    case FootstepSurface::Wood:
      return "footstep_wood";
    case FootstepSurface::Concrete:
    default:
      return "footstep_concrete";
  }
}

// ---------------------------------------------------------------------------
// Procedural Combat Audio 2.0 clips
// ---------------------------------------------------------------------------

AudioBuffer synthesizeFootstepClip(AudioContext& ctx, FootstepSurface surface) {
  const int sr = resolveSampleRate(ctx);
  double duration = 0.20;
  std::uint64_t seed = 0xF0575C01ULL;

  switch (surface) {
    case FootstepSurface::Metal:
      duration = 0.19;
      seed = 0xF0575C02ULL;
      break;
    case FootstepSurface::Glass:
      duration = 0.17;
      seed = 0xF0575C03ULL;
      break;
    case FootstepSurface::WetPuddle:
      duration = 0.21;
      seed = 0xF0575C04ULL;
      break;
    case FootstepSurface::Wood:
      duration = 0.18;
      seed = 0xF0575C05ULL;
      break;
    case FootstepSurface::Concrete:
    default:
      duration = 0.20;
      seed = 0xF0575C01ULL;
      break;
  }

  const std::size_t n = frameCountForSeconds(sr, duration);
  std::vector<float> samples(n, 0.0f);
  SplitMix64 rng(seed);
  const double srD = static_cast<double>(sr);

  Biquad band;   // gravel grit / glass crackle / wet splash / metallic ring
  Biquad body;   // low cabinet of the step
  switch (surface) {
    case FootstepSurface::Concrete:
      band.setBandpass(sr, 1750.0, 1.0);
      body.setLowpass(sr, 540.0, 0.7);
      break;
    case FootstepSurface::Metal:
      band.setBandpass(sr, 2640.0, 3.0);
      body.setLowpass(sr, 330.0, 0.7);
      break;
    case FootstepSurface::Glass:
      band.setHighpass(sr, 3500.0, 0.8);
      body.setLowpass(sr, 1200.0, 0.7);
      break;
    case FootstepSurface::WetPuddle:
      band.setBandpass(sr, 1480.0, 0.9);
      body.setLowpass(sr, 390.0, 0.7);
      break;
    case FootstepSurface::Wood:
      band.setBandpass(sr, 820.0, 1.6);
      body.setLowpass(sr, 900.0, 0.9);
      break;
  }

  double thumpPhase = 0.0;
  double hollowLow = 0.0;
  double hollowMid = 0.0;
  double creakPhase = 0.0;
  double dropletPhase[4] = {0.0, 0.0, 0.0, 0.0};

  constexpr double kDropletTimes[4] = {0.030, 0.064, 0.102, 0.141};

  for (std::size_t i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / srD;
    const double noise = rng.nextBipolar();
    const double attack = 1.0 - std::exp(-t / 0.0008);
    double mixed = 0.0;

    switch (surface) {
      case FootstepSurface::Concrete: {
        // Punchy mid-low thump landing from 150 Hz down to a 62 Hz body.
        const double f = 62.0 + 88.0 * std::exp(-t * 42.0);
        thumpPhase += kTwoPi * f / srD;
        if (thumpPhase >= kTwoPi) thumpPhase -= kTwoPi;
        const double thump = std::sin(thumpPhase) * (1.0 - std::exp(-t / 0.0009)) *
                             std::exp(-t / 0.034) * 0.95;
        // Gravel grit rubbed under the sole.
        const double grit = band.process(noise) * attack * std::exp(-t / 0.028) * 1.55 *
                            (0.55 + 0.45 * std::sin(kTwoPi * 37.0 * t));
        // Dull scuff of the whole boot.
        const double scuff = body.process(noise) * attack * std::exp(-t / 0.055) * 1.30;
        mixed = thump + grit + scuff * 0.55;
        break;
      }
      case FootstepSurface::Metal: {
        // Resonant clang: the three plate modes ring longer than the boot tap.
        const double clang = (std::sin(kTwoPi * 740.0 * t) * std::exp(-t / 0.085) * 0.42 +
                              std::sin(kTwoPi * 1180.0 * t) * std::exp(-t / 0.062) * 0.34 +
                              std::sin(kTwoPi * 1940.0 * t) * std::exp(-t / 0.044) * 0.26);
        const double ring = band.process(noise) * std::exp(-t / 0.030) * 1.05;
        const double tap = noise * std::exp(-t / 0.0035) * 0.72;
        const double step = std::sin(kTwoPi * 148.0 * t) * (1.0 - std::exp(-t / 0.0012)) *
                            std::exp(-t / 0.022) * 0.55;
        mixed = clang * attack + ring * attack + tap + step;
        break;
      }
      case FootstepSurface::Glass: {
        // Crystalline crackle: shards of 3.5-7.5 kHz breaking under the sole.
        const double hiss = band.process(noise) * attack * std::exp(-t / 0.020) * 1.15;
        const double shardA = std::sin(kTwoPi * 3550.0 * t) * std::exp(-t / 0.026) * 0.30;
        const double shardB = std::sin(kTwoPi * 4820.0 * t) * std::exp(-t / 0.020) * 0.26;
        const double shardC = std::sin(kTwoPi * 6130.0 * t) * std::exp(-t / 0.015) * 0.22;
        const double shardD = std::sin(kTwoPi * 7450.0 * t) * std::exp(-t / 0.011) * 0.18;
        const double crackle = (0.35 + 0.65 * std::fabs(rng.nextBipolar())) * std::exp(-t / 0.014);
        const double tick = noise * crackle * 0.65;
        mixed = hiss + (shardA + shardB + shardC + shardD) * attack + tick;
        break;
      }
      case FootstepSurface::WetPuddle: {
        // Splash of standing water plus a few droplets thrown off the sole.
        const double splash = band.process(noise) * (1.0 - std::exp(-t / 0.0012)) *
                              std::exp(-t / 0.048) * 1.35;
        const double slap = body.process(noise) * attack * std::exp(-t / 0.024) * 0.85;
        double droplets = 0.0;
        for (int d = 0; d < 4; ++d) {
          const double dt = t - kDropletTimes[d];
          if (dt < 0.0 || dt > 0.06) continue;
          const double f = 620.0 + 2050.0 * std::exp(-dt * 30.0);
          dropletPhase[d] += kTwoPi * f / srD;
          if (dropletPhase[d] >= kTwoPi) dropletPhase[d] -= kTwoPi;
          droplets += std::sin(dropletPhase[d]) * std::exp(-dt / 0.011) * 0.26 *
                      (1.0 - 0.17 * static_cast<double>(d));
        }
        mixed = splash + slap + droplets;
        break;
      }
      case FootstepSurface::Wood: {
        // Hollow warm plank resonance plus a creak of the boards giving way.
        hollowLow += kTwoPi * 160.0 / srD;
        if (hollowLow >= kTwoPi) hollowLow -= kTwoPi;
        hollowMid += kTwoPi * 280.0 / srD;
        if (hollowMid >= kTwoPi) hollowMid -= kTwoPi;
        const double plank = std::sin(hollowLow) * (1.0 - std::exp(-t / 0.0010)) *
                             std::exp(-t / 0.055) * 0.72 +
                             std::sin(hollowMid) * (1.0 - std::exp(-t / 0.0010)) *
                                 std::exp(-t / 0.032) * 0.42;
        const double bell = std::exp(-std::pow((t - 0.055) / 0.045, 2.0));
        const double creakFreq = 96.0 * (1.0 + 0.10 * std::sin(kTwoPi * 7.5 * t));
        creakPhase += kTwoPi * creakFreq / srD;
        if (creakPhase >= kTwoPi) creakPhase -= kTwoPi;
        const double creak = std::sin(creakPhase) * bell * 0.34 * (0.72 + 0.28 * band.process(noise));
        const double tap = noise * std::exp(-t / 0.0045) * 0.42;
        mixed = plank * attack + creak + tap;
        break;
      }
    }

    samples[i] = static_cast<float>(std::tanh(mixed * 1.25));
  }

  return uploadMonoClip(ctx, samples, sr);
}

AudioBuffer synthesizeRadioClickClip(AudioContext& ctx, bool closing_squelch) {
  const int sr = resolveSampleRate(ctx);
  const double duration = closing_squelch ? 0.13 : 0.12;
  const std::size_t n = frameCountForSeconds(sr, duration);
  std::vector<float> samples(n, 0.0f);
  SplitMix64 rng(closing_squelch ? 0x7AD10C02ULL : 0x7AD10C01ULL);
  const double srD = static_cast<double>(sr);

  // Closing a PTT sits a little lower in the band than opening it.
  const double toneA = closing_squelch ? 1180.0 : 1450.0;
  const double toneB = closing_squelch ? 1520.0 : 1850.0;

  Biquad squelch;
  squelch.setBandpass(sr, closing_squelch ? 2050.0 : 2380.0, 1.5);

  for (std::size_t i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / srD;
    const double noise = rng.nextBipolar();

    // PTT contact click right at t = 0.
    const double click = noise * std::exp(-t / 0.0022) * 0.85;

    // Sharp dual-tone VHF chirp over the first ~30 ms.
    double chirp = 0.0;
    if (t < 0.032) {
      const double env = (1.0 - std::exp(-t / 0.00035)) * std::exp(-t / 0.011);
      chirp = (std::sin(kTwoPi * toneA * t) * 0.85 +
               std::sin(kTwoPi * toneB * t) * 0.62 +
               std::sin(kTwoPi * toneB * 2.0 * t) * 0.16) *
              env;
    }

    // Gated static squelch burst - the burst of the radio's noise gate opening.
    double staticBurst = 0.0;
    const double gateStart = 0.034;
    const double gateEnd = closing_squelch ? 0.104 : 0.094;
    if (t >= gateStart && t <= gateEnd) {
      const double bt = t - gateStart;
      const double gateCell = 1.0 / 48.0;
      const double phase = std::fmod(bt, gateCell);
      const bool gateOpen = phase < gateCell * 0.58;
      const double env = std::exp(-bt / 0.045) * (1.0 - std::exp(-bt / 0.004));
      if (gateOpen) staticBurst = squelch.process(noise) * env * 1.15;
    } else {
      squelch.process(noise);  // keep the filter's state running through the closed gate
    }

    const double tail = std::sin(kTwoPi * (closing_squelch ? 720.0 : 880.0) * t) *
                        std::exp(-t / 0.02) * 0.18;
    samples[i] = static_cast<float>(std::tanh((click + chirp + staticBurst + tail) * 1.2));
  }

  return uploadMonoClip(ctx, samples, sr);
}

AudioBuffer synthesizeAlertChirpClip(AudioContext& ctx) {
  const int sr = resolveSampleRate(ctx);
  constexpr double duration = 0.26;
  const std::size_t n = frameCountForSeconds(sr, duration);
  std::vector<float> samples(n, 0.0f);
  SplitMix64 rng(0xA1E27C01ULL);
  const double srD = static_cast<double>(sr);

  constexpr double kPulseStart[2] = {0.0, 0.130};
  constexpr double kPulseFreq[2] = {1760.0, 2349.0};
  constexpr double kPulseGain[2] = {0.85, 1.0};

  double ringPhase = 0.0;

  for (std::size_t i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / srD;
    const double noise = rng.nextBipolar();
    double pulses = 0.0;

    for (int p = 0; p < 2; ++p) {
      const double dt = t - kPulseStart[p];
      if (dt < 0.0 || dt > 0.075) continue;
      const double f = kPulseFreq[p];
      const double env = (1.0 - std::exp(-dt / 0.0012)) * std::exp(-dt / 0.034);
      const double tone = std::sin(kTwoPi * f * dt) * 0.78 +
                          std::sin(kTwoPi * f * 2.0 * dt) * 0.14 +
                          std::sin(kTwoPi * f * 3.0 * dt) * 0.06;
      pulses += tone * env * kPulseGain[p];
    }

    // A thin radar-like ring that outlives the beep and a touch of room air.
    ringPhase += kTwoPi * 3520.0 / srD;
    if (ringPhase >= kTwoPi) ringPhase -= kTwoPi;
    const double ring = std::sin(ringPhase) * std::exp(-t / 0.070) * 0.10;
    const double air = noise * std::exp(-t / 0.012) * 0.12;

    samples[i] = static_cast<float>(std::tanh((pulses + ring + air) * 1.15));
  }

  return uploadMonoClip(ctx, samples, sr);
}

AudioBuffer synthesizeTurretShotClip(AudioContext& ctx) {
  const int sr = resolveSampleRate(ctx);
  constexpr double duration = 0.18;
  const std::size_t n = frameCountForSeconds(sr, duration);
  std::vector<float> samples(n, 0.0f);
  SplitMix64 rng(0x7B227401ULL);
  const double srD = static_cast<double>(sr);

  Biquad snapBand;
  snapBand.setHighpass(sr, 2400.0, 0.7);
  Biquad crackBand;
  crackBand.setBandpass(sr, 1700.0, 1.2);

  double servoPhase = 0.0;
  double punchPhase = 0.0;

  for (std::size_t i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / srD;
    const double noise = rng.nextBipolar();

    // Pneumatic snap of the pressure valve.
    const double snap = snapBand.process(noise) * (1.0 - std::exp(-t / 0.0002)) *
                        std::exp(-t / 0.0065) * 1.10;

    // Servo slewing the barrel back as it fires.
    const double servoFreq = 170.0 + 260.0 * std::exp(-t * 55.0);
    servoPhase += kTwoPi * servoFreq / srD;
    if (servoPhase >= kTwoPi) servoPhase -= kTwoPi;
    const double servo = std::sin(servoPhase) * (1.0 - std::exp(-t / 0.0022)) *
                         std::exp(-t / 0.032) * 0.42;

    // Punchy mechanical muzzle crack.
    const double crack = crackBand.process(noise) * (1.0 - std::exp(-t / 0.0004)) *
                         std::exp(-t / 0.013) * 1.25;

    // Low pressure punch under the crack.
    const double punchFreq = 58.0 + 62.0 * std::exp(-t * 34.0);
    punchPhase += kTwoPi * punchFreq / srD;
    if (punchPhase >= kTwoPi) punchPhase -= kTwoPi;
    const double punch = std::sin(punchPhase) * (1.0 - std::exp(-t / 0.0014)) *
                         std::exp(-t / 0.042) * 0.70;

    // Mechanical clack of the bolt returning home.
    double clack = 0.0;
    if (t >= 0.058) {
      const double bt = t - 0.058;
      clack = (noise * 0.55 + std::sin(kTwoPi * 1360.0 * bt) * 0.45) *
              std::exp(-bt / 0.010) * 0.30;
    }

    samples[i] = static_cast<float>(std::tanh((snap + servo + crack + punch + clack) * 1.2));
  }

  return uploadMonoClip(ctx, samples, sr);
}

void registerExtendedCombatClips(SpatialAudioEngine& engine) {
  if (!engine.initialized()) return;
  AudioContext& ctx = engine.context();

  engine.registerClip("footstep_concrete", synthesizeFootstepClip(ctx, FootstepSurface::Concrete));
  engine.registerClip("footstep_metal", synthesizeFootstepClip(ctx, FootstepSurface::Metal));
  engine.registerClip("footstep_glass", synthesizeFootstepClip(ctx, FootstepSurface::Glass));
  engine.registerClip("footstep_wet", synthesizeFootstepClip(ctx, FootstepSurface::WetPuddle));
  engine.registerClip("footstep_wood", synthesizeFootstepClip(ctx, FootstepSurface::Wood));

  engine.registerClip("radio_ptt_open", synthesizeRadioClickClip(ctx, false));
  engine.registerClip("radio_ptt_close", synthesizeRadioClickClip(ctx, true));

  engine.registerClip("camera_alert", synthesizeAlertChirpClip(ctx));
  engine.registerClip("turret_fire", synthesizeTurretShotClip(ctx));
}

}  // namespace fs::audio
