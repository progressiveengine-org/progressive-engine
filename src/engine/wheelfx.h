// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file wheelfx.h
 * Unified deterministic wheel particle system for tyre smoke, loose-surface
 * dust, and wet-road spray mist (`WheelFx`).
 *
 * Architectural role and caller integration:
 *  - Owned by `Game::C26::wheelFx` (`src/game/c26.h`) and mounted into `app.scene`.
 *  - Driven identically during live driving and replay playback by
 *    `Game::wheelEffects()` (`src/game/game_wheelfx.cpp`) from a unified
 *    `ReplayFx` snapshot (disabled on `lowGraphics()` presets; cleared on replay
 *    seek).
 *  - Coordinates with adjacent wheel systems:
 *      - `SkidMarks` (`render/skidmarks.h`): supplies the `slide` intensity
 *        (`SkidMarks::strength()`) that drives dry-asphalt tyre smoke;
 *      - `Wading` / `WaterSpray` (`game/wading.h`, `render/water.h`): whenever a
 *        wheel stands in standing water (`water > 0.01 m`), all three `WheelFx`
 *        regimes mute so `WaterSpray` handles splashes and wake exclusively.
 *
 * Determinism and GPU efficiency:
 *  - Maintains a private mulberry32 PRNG (`seed_ = 0x2600c`, reset in `clear()`)
 *    and per-wheel/per-kind fractional emission accumulators `carry_[4][3]` so
 *    replay playback and offline movie renders produce frame-identical plumes.
 *  - Draws all three particle kinds in a single `Points` draw call (`capacity = 700`,
 *    `renderOrder = 3`, `depthWrite = false`, `fog = true`, `frustumCulled = false`)
 *    with active-prefix compaction and tight GPU partial-buffer updates.
 */
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

#include "engine/engine.h"

namespace fs {

/**
 * Single-draw-call deterministic particle pool emitting three tyre-ground
 * plumes (`kind = 0`: smoke, `1`: dust, `2`: road spray mist).
 */
class WheelFx {
 public:
  /** Scene `Points` object added once to `app.scene` (`renderOrder = 3`, `frustumCulled = false`). */
  std::shared_ptr<Points> points;
  /** Ambient daylight multiplier (`hemi->intensity / 1.2`, clamped to `[0.08, 1.2]` in `uLight_`). */
  double light = 1;
  /** Maximum concurrent particles in the ring/compacted pool. */
  const int capacity;

  explicit WheelFx(int capacity = 700);
  WheelFx(const WheelFx&) = delete;
  WheelFx& operator=(const WheelFx&) = delete;

  /** Per-wheel ground contact and slip state for one frame. */
  struct Wheel {
    bool contact = false;
    /** World-space tyre-ground contact patch coordinates (metres). */
    double x = 0, y = 0, z = 0;
    /** Combined rubber slide intensity `[0, 1]` from `SkidMarks::strength()`. */
    double slide = 0;
    /** Longitudinal slip ratio (`+` wheelspin, `-` braking lockup). */
    double slip = 0;
    /** True on hard surfaces (asphalt/concrete/paved -> smoke/spray); false on loose soil/gravel (-> dust). */
    bool hard = true;
    /** Standing water depth at this wheel (m); > `0.01 m` mutes `WheelFx` in favour of `Wading::spray`. */
    double water = 0;
    /** Longitudinal wheel slip speed `|omega * radius - vLong|` (m/s); drives thick burnout/donut plumes. */
    double slipSpeed = 0;
  };
  /** Per-frame vehicle motion and weather inputs driving emission across all 4 wheels. */
  struct Input {
    std::array<Wheel, 4> wheels{};
    /** Signed longitudinal vehicle speed (m/s, negative in reverse) and heading yaw (rad). */
    double speed = 0;
    double yaw = 0;
    /** Road wetness `[0, 1]` (suppresses smoke/dust, enables road spray >= 0.25) and ground snow cover `[0, 1]`. */
    double wet = 0;
    double snow = 0;
  };

  /**
   * Tyre-smoke emission rate (particles/s per wheel) on dry hard surfaces:
   * active when `slide >= 0.45` and `wet <= 0.6`, scaling up to `46/s` at full
   * slide on dry asphalt and tapering linearly to zero as `wet -> 0.6`.
   */
  static double smokeRate(double slide, double wet);
  /**
   * Loose-surface dust emission rate (particles/s per wheel):
   * muted when `wet > 0.2` or `snow > 0.08`; combines rolling wake (`|speed| > 3 m/s`,
   * up to `16/s`) with wheelspin/braking digging (`|slip| * 3`, up to `26/s`).
   */
  static double dustRate(double speed, double slip, double wet, double snow);
  /**
   * Wet-road mist emission rate (particles/s per wheel) on hard surfaces:
   * active when `wet >= 0.25` and `|speed| >= 8 m/s` (~29 km/h), ramping up to `34/s`.
   */
  static double sprayRate(double speed, double wet);

  /**
   * Emit new puffs from `in` (or zero emission accumulators if `in == nullptr`),
   * integrate kinematics and drag/gravity by `min(dt, 0.1) s`, compact living
   * particles to `[0, live_)`, and upload active vertex ranges to the GPU.
   */
  void update(double dt, const Input* in);
  /** Kill all particles, reset the deterministic PRNG seed and emission accumulators, and hide `points`. */
  void clear();

  /** Count of currently alive particles — total, or filtered by `kind` (`0` smoke, `1` dust, `2` spray). */
  int count() const { return live_; }
  int count(int kind) const;

 private:
  /** Internal kinematic and visual record for one active puff. */
  struct Particle {
    double x = 0, y = 0, z = 0, vx = 0, vy = 0, vz = 0;
    double age = 1, life = 0, size0 = 0, size1 = 0, alpha = 0;
    int kind = 0;
  };
  /** Insert a particle into `[live_++]`, or overwrite cyclically at `next_` when the pool is full. */
  void emit(const Particle& p);
  /** Deterministic mulberry32 uniform draw in `[0, 1)` (24-bit mantissa precision). */
  double draw();

  std::vector<Particle> pool_;
  int live_ = 0;
  int next_ = 0;
  /** Private mulberry32 PRNG state (reset to `0x2600c` on `clear()` for reproducible replays). */
  uint32_t seed_ = 0x2600c;
  /** Fractional particle emission carry `[wheel 0..3][kind 0..2]` for frame-rate-independent spawn cadence. */
  std::array<std::array<double, 3>, 4> carry_{};
  GeometryPtr geo_;
  MaterialPtr mat_;
  /** Dynamic GPU attributes: `position` (`vec3`), `aSize` (`float` metres), `aTint` (`vec4` RGB + alpha). */
  AttrPtr pos_, size_, tint_;
  UniformPtr uViewH_ = uniform(800.0);
  UniformPtr uLight_ = uniform(1.0);
};

}  // namespace fs
