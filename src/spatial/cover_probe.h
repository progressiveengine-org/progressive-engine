// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic 3D Tactical Cover, Window Aperture, and Height-over-Bore Clearance
 * Analyzer (`pe_spatial`) operating on any `fs::spatial::Bvh3D` world geometry.
 *
 * Designed for shared reuse across tactical shooters, AI cover/peek navigation,
 * and arbitrary interior-modeled `.glb` buildings (DriveSim Parkhaus, Blender
 * interiors, procedural arenas):
 * - Automatically classifies nearby cover into `LowCover`, `WindowSill`,
 *   `CornerLeft`, `CornerRight`, and `NarrowSlit` apertures
 * - Computes exact auto-peek eye offsets, weapon-bracing anchor ledges, and
 *   head-sheltered blind-fire muzzle offsets
 * - Evaluates physical Height-over-Bore clearance (`probeBoreClearance`) to
 *   detect when the optic sightline is clear while the weapon barrel is blocked
 *   by a sill/jamb or needs close-wall collision tuck
 */
#pragma once

#include <cstdint>

#include "spatial/bvh3d.h"

namespace fs::spatial {

enum class CoverApertureKind : std::uint8_t {
  None = 0,
  LowCover = 1,
  WindowSill = 2,
  CornerLeft = 3,
  CornerRight = 4,
  NarrowSlit = 5,
};

[[nodiscard]] const char* coverApertureKindName(CoverApertureKind kind) noexcept;

struct CoverProbeConfig {
  double reach_m = 1.35;
  double stance_eye_height_m = 1.62;
  double min_sill_height_m = 0.48;
  double max_sill_height_m = 1.52;
  double peek_lateral_m = 0.52;
  double peek_up_max_m = 0.42;
  double sight_clear_dist_m = 4.0;
  std::uint32_t layer_mask = Layer::kWorldStatic | Layer::kDrivable;
};

struct CoverProbeResult {
  CoverApertureKind kind = CoverApertureKind::None;
  bool valid = false;
  Vector3 cover_hit_point{};
  Vector3 cover_normal{0.0, 0.0, 1.0};
  double wall_distance_m = 100.0;
  double sill_height_m = 0.0;
  double aperture_top_m = 0.0;
  bool can_peek_over = false;
  bool can_peek_left = false;
  bool can_peek_right = false;
  bool can_brace_weapon = false;
  Vector3 peek_eye_offset{};
  Vector3 brace_point{};
  Vector3 blind_fire_muzzle_offset{};
  double recommended_lean = 0.0;  // -1 left, 0 over/center, +1 right
};

struct BoreClearanceResult {
  bool bore_blocked = false;
  bool wall_tuck_needed = false;
  double wall_tuck_alpha = 0.0;  // [0..1] close-wall barrel pullback factor
  Vector3 block_point{};
  double sight_hit_dist_m = 100.0;
  double bore_hit_dist_m = 100.0;
};

/**
 * Probes `bvh` ahead of `foot_pos` along `yaw_rad` (right-handed Y-up: yaw=0 looks -Z)
 * to classify low cover, window sills with lintels, left/right doorway corners, and
 * narrow firing slits, returning exact auto-peek and weapon-brace geometry.
 */
[[nodiscard]] CoverProbeResult probeCoverAperture(
    const Bvh3D& bvh,
    const Vector3& foot_pos,
    double yaw_rad,
    const CoverProbeConfig& cfg = {}) noexcept;

/**
 * Evaluates Height-over-Bore occlusion and close-wall weapon tuck by comparing a
 * ray from `eye_pos` along `aim_dir` against a physical barrel ray from `muzzle_pos`.
 */
[[nodiscard]] BoreClearanceResult probeBoreClearance(
    const Bvh3D& bvh,
    const Vector3& eye_pos,
    const Vector3& muzzle_pos,
    const Vector3& aim_dir,
    double barrel_length_m,
    double check_dist_m = 40.0,
    std::uint32_t layer_mask = Layer::kWorldStatic | Layer::kDrivable) noexcept;

}  // namespace fs::spatial
