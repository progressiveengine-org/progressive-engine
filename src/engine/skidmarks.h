// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file skidmarks.h
 * Ring-buffer asphalt tyre skid-mark ribbons (`SkidMarks`).
 *
 * Architectural role and caller integration:
 *  - Owned by `Game::skidMarks` (`src/game/game.h`) and added once to `app.scene`.
 *  - Driven every frame by `Game::wheelEffects()` (`src/game/game_wheelfx.cpp`),
 *    which feeds either the live driven vehicle's `Vehicle::wheels` or recorded
 *    `ReplayFx::wheels` during replay playback (excluding trams on rails; cleared
 *    automatically on replay seek or map reload).
 *  - Surface gating: callers pass a `paved(x, y, z)` predicate backed by
 *    `WorldGround::hard()` (`sim/ground.h`) in live drives or recorded per-wheel
 *    `ReplayFx::hard` flags in replays, ensuring rubber ribbons only appear on
 *    asphalt, concrete, paving, or setts.
 *
 * Bounded-memory ring-buffer & anti-z-fighting design:
 *  - Pre-allocates one indexed `BufferGeometry` of `CAPACITY = 2400` independent
 *    quads (`9600` vertices, `14400` `uint16_t` indices — fits inside 16-bit
 *    indices) drawn in a single call (`mesh->visible = false` when empty).
 *  - Combines a `LIFT = 2.5 cm` physical offset above road contact height with
 *    `polygonOffset` (`factor = -3`, `units = -6`), `depthWrite = false`, and
 *    `renderOrder = 2` (after road surfaces at `0` and painted markings at `1`,
 *    co-layered with snow tracks) so marks receive shadows (`receiveShadow = true`)
 *    without z-fighting across sloped or crowned carriageways.
 *  - Per-vertex RGBA colours hold full white RGB (tinted by material `RUBBER`)
 *    and per-endpoint rubber opacity in vertex alpha, refreshed every `0.5 s`
 *    by `refade()` (`hold = 90 s` full darkness, then `fade = 60 s` linear fade).
 */
#pragma once

#include <array>
#include <functional>
#include <memory>
#include <vector>

#include "engine/engine.h"
#include "physics/vehicle/types.h"

namespace fs {

/**
 * Single-draw-call ring buffer rendering up to `CAPACITY` tyre-rubber ribbon
 * segments for a 4-wheel vehicle (and 2-wheel motorcycles via their active wheels).
 */
class SkidMarks {
 public:
  /** Maximum retained quad segments (`2400 * 4 = 9600` vertices, within `uint16_t` index limits). */
  static constexpr int CAPACITY = 2400;
  /** Scene mesh added once to `app.scene` (`renderOrder = 2`, `frustumCulled = false`, `receiveShadow = true`). */
  std::shared_ptr<Mesh> mesh;
  /** Seconds a laid segment remains at peak darkness (`hold`) before linearly fading out over `fade` seconds. */
  double hold = 90;
  double fade = 60;

  SkidMarks();
  SkidMarks(const SkidMarks&) = delete;
  SkidMarks& operator=(const SkidMarks&) = delete;

  /**
   * Snapshot of the vehicle's wheels and tyre parameters passed to `update()`.
   * Leave `wheels == nullptr` when no wheeled vehicle is active (on foot, aircraft, tram).
   */
  struct Wheels {
    /** Pointer to the 4 `WheelState` contact/slip records (`sim/vehicle/types.h`). */
    const std::array<WheelState, 4>* wheels = nullptr;
    /** Loaded tyre radius (m) subtracted from hub height `wh.hy` to find ground contact Y. */
    double wheelRadius = 0.3;
    /** Rendered rubber ribbon width (m): e.g. 0.12 motorcycle, 0.20 car, 0.28 heavy vehicle. */
    double width = 0.2;
    /** Peak-grip longitudinal slip ratio (`VehicleSpec::slipRatioPeak`) used to detect lockup braking. */
    double slipRatioPeak = 0.1;
    /** Signed longitudinal vehicle speed (m/s) gating braking skid detection (`|speed| > 2`). */
    double speed = 0;
  };

  /**
   * Sample all four wheels for the current frame at simulation time `time` (s),
   * extrude new ribbon quads whenever a sliding wheel moves >= `STEP` (0.35 m)
   * on a `paved` surface, and run throttled `refade()` every 0.5 s.
   *
   * @param paved  Predicate returning true on hard road/paved surfaces (null accepts all surfaces).
   */
  void update(double time, const Wheels& w, const std::function<bool(double x, double y, double z)>& paved);

  /**
   * Compute combined rubber-deposition intensity `[0, 1]` for one wheel:
   * takes the maximum of `wh.skid` (lateral slide / wheelspin) and hard-braking
   * lockup slip exceeding `0.9 * slipRatioPeak` at `|speed| > 2 m/s`:
   *   `braking = clamp((-slipRatio / max(0.02, |slipRatioPeak|) - 0.9) / 1.5, 0, 0.7)`.
   */
  static double strength(const WheelState& wh, double slipRatioPeak, double speed);

  /** Reset the ring buffer, break active wheel trails, and hide `mesh` (map change or replay seek). */
  void clear();
  /** Count currently visible (non-zero-alpha) segments in the ring buffer (diagnostics/tests). */
  int count() const;

 private:
  /** Per-wheel trailing anchor point `(x, y, z)` and endpoint strength `a` for continuous ribbon stitching. */
  struct Trail {
    bool on = false;
    double x = 0, y = 0, z = 0, a = 0;
    /** the ring slot of the piece from here to the wheel as it is now (−1: none yet) – it grows with the wheel each
     *  frame, so the mark ends under the tyre and not up to a STEP behind it */
    int tip = -1;
  };
  /** Emit one quad from `trail_[wheel]` to `(x, y, z)` into ring slot `next_` and advance `trail_[wheel]`. */
  void lay(int wheel, double x, double y, double z, double a, double width, double time, bool done = true);
  /** Recompute time-faded vertex alphas across all `used_` quads and hide the mesh once all fade to zero. */
  void refade(double time);

  std::array<Trail, 4> trail_{};
  /** Dynamic GPU vertex position (`vec3`) and RGBA colour (`vec4`) attributes. */
  AttrPtr pos_, col_;
  /** Creation timestamp (s) per quad slot for age-based hold/fade calculation. */
  std::vector<double> born_;
  /** Original un-faded vertex alpha (`4 * CAPACITY`) multiplied by fade factor `k` during `refade()`. */
  std::vector<float> alpha_;
  /** Next ring write index `[0, CAPACITY)` and high-water active quad count `[0, CAPACITY]`. */
  int next_ = 0;
  int used_ = 0;
  /** Simulation timestamp of the previous `refade()` sweep (throttled to 2 Hz). */
  double fadedAt_ = -1;
};

}  // namespace fs
