// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic Procedural 3D VFX Pools (`pe_engine`) for dynamic electric/energy
 * beam arcs and expanding radial shockwave rings.
 *
 * Designed for shared reuse across Progressive Engine projects (DriveSim,
 * BodySim, MaterialSim, Shooter) with zero dynamic `fs::Light` allocations
 * so WebGL 2 and OpenGL ES 3 shaders never recompile at runtime:
 * - `BeamArcPool`: single batched `fs::LineSegments` buffer supporting jagged
 *   chain-lightning arcs and smooth energy/telekinetic tether beams
 * - `ShockwaveRingPool`: pre-allocated additive expanding 3D rings for seismic
 *   floor waves, explosion pulses, and sonar/radar sweeps
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "engine/engine.h"

namespace fs::vfx {

struct BeamArcDesc {
  Vector3 start{};
  Vector3 end{};
  std::uint32_t color_hex = 0x60a5fa;
  double jitter_m = 0.22;  // 0.0 = smooth tether beam, >0 = jagged electric arc
  int segments = 8;        // clamped to [1..24]
  std::uint32_t seed = 1;
};

struct ShockwaveRingDesc {
  Vector3 center{};
  double start_radius_m = 0.5;
  double end_radius_m = 12.0;
  double thickness_m = 0.45;
  double duration_s = 0.9;
  std::uint32_t color_hex = 0xf59e0b;
};

/**
 * Reusable dynamic `fs::LineSegments` pool for electric arcs and energy beams.
 * Call `beginFrame()`, emit zero or more `pushArc(...)`, then `commit()`.
 */
class BeamArcPool {
 public:
  void init(const std::shared_ptr<Scene>& scene,
            std::size_t max_segments = 512);

  void beginFrame() noexcept;
  void pushArc(const BeamArcDesc& desc);
  void commit();

  [[nodiscard]] bool isInitialized() const noexcept { return lines_ != nullptr; }
  [[nodiscard]] std::size_t activeSegmentCount() const noexcept { return active_segments_; }
  [[nodiscard]] std::size_t maxSegments() const noexcept { return max_segments_; }

 private:
  std::shared_ptr<Scene> scene_;
  std::shared_ptr<LineSegments> lines_;
  std::size_t max_segments_ = 0;
  std::size_t active_segments_ = 0;
  std::vector<float> pos_scratch_;
  std::vector<float> col_scratch_;
};

/**
 * Reusable expanding/fading horizontal 3D ring pool (zero runtime allocations
 * after `init`, zero dynamic lights).
 */
class ShockwaveRingPool {
 public:
  void init(const std::shared_ptr<Scene>& scene,
            std::size_t max_rings = 16);

  void spawn(const ShockwaveRingDesc& desc);
  void step(double dt_s);
  void clear();

  [[nodiscard]] bool isInitialized() const noexcept { return root_ != nullptr; }
  [[nodiscard]] std::size_t activeCount() const noexcept;
  [[nodiscard]] std::size_t capacity() const noexcept { return slots_.size(); }

 private:
  struct Slot {
    std::shared_ptr<Mesh> mesh;
    ShockwaveRingDesc desc{};
    double age_s = 0.0;
    bool active = false;
  };

  std::shared_ptr<Scene> scene_;
  std::shared_ptr<Group> root_;
  std::vector<Slot> slots_;
  std::size_t next_slot_ = 0;
};

}  // namespace fs::vfx
