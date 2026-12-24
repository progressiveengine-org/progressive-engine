// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file cover_probe_test.cpp
 * @brief Unit tests for fs::spatial::probeCoverAperture and fs::spatial::probeBoreClearance.
 */

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "spatial/bvh3d.h"
#include "spatial/cover_probe.h"

namespace {

using fs::Vector3;
using fs::spatial::appendBoxTriangles;
using fs::spatial::BoreClearanceResult;
using fs::spatial::Bvh3D;
using fs::spatial::CoverApertureKind;
using fs::spatial::CoverProbeConfig;
using fs::spatial::CoverProbeResult;
namespace Layer = fs::spatial::Layer;
using fs::spatial::probeBoreClearance;
using fs::spatial::probeCoverAperture;
using fs::spatial::Triangle;

inline constexpr double kEps = 1e-4;

int failures = 0;

#define CHECK(cond, ...)                                       \
  do {                                                         \
    if (!(cond)) {                                             \
      std::printf("FAIL (%s:%d): ", __FILE__, __LINE__);       \
      std::printf(__VA_ARGS__);                                \
      std::printf("\n");                                       \
      ++failures;                                              \
    }                                                          \
  } while (0)

[[nodiscard]] inline bool approxEqual(double a, double b, double eps = kEps) noexcept {
  return std::abs(a - b) <= eps;
}

/** Appends an axis-aligned world box described by its opposite corners. */
void addBox(std::vector<Triangle>& out, const Vector3& min_pt, const Vector3& max_pt,
            std::uint64_t id, std::uint32_t layer = Layer::kWorldStatic) {
  const Vector3 center{0.5 * (min_pt.x + max_pt.x), 0.5 * (min_pt.y + max_pt.y),
                       0.5 * (min_pt.z + max_pt.z)};
  const Vector3 half{0.5 * (max_pt.x - min_pt.x), 0.5 * (max_pt.y - min_pt.y),
                     0.5 * (max_pt.z - min_pt.z)};
  appendBoxTriangles(out, center, half, id, layer);
}

/** A `CoverProbeConfig` tuned for a crouched shooter behind an aperture. */
[[nodiscard]] CoverProbeConfig crouchedConfig() {
  CoverProbeConfig cfg{};
  cfg.stance_eye_height_m = 0.95;
  return cfg;
}

// ---------------------------------------------------------------------------
// Naming
// ---------------------------------------------------------------------------

void testKindNames() {
  using fs::spatial::coverApertureKindName;
  CHECK(std::string(coverApertureKindName(CoverApertureKind::None)) == "NONE",
        "None is NONE (got %s)", coverApertureKindName(CoverApertureKind::None));
  CHECK(std::string(coverApertureKindName(CoverApertureKind::LowCover)) == "LOW COVER",
        "LowCover is LOW COVER (got %s)", coverApertureKindName(CoverApertureKind::LowCover));
  CHECK(std::string(coverApertureKindName(CoverApertureKind::WindowSill)) == "WINDOW SILL",
        "WindowSill is WINDOW SILL (got %s)",
        coverApertureKindName(CoverApertureKind::WindowSill));
  CHECK(std::string(coverApertureKindName(CoverApertureKind::CornerLeft)) == "CORNER LEFT",
        "CornerLeft is CORNER LEFT (got %s)",
        coverApertureKindName(CoverApertureKind::CornerLeft));
  CHECK(std::string(coverApertureKindName(CoverApertureKind::CornerRight)) == "CORNER RIGHT",
        "CornerRight is CORNER RIGHT (got %s)",
        coverApertureKindName(CoverApertureKind::CornerRight));
  CHECK(std::string(coverApertureKindName(CoverApertureKind::NarrowSlit)) == "NARROW SLIT",
        "NarrowSlit is NARROW SLIT (got %s)",
        coverApertureKindName(CoverApertureKind::NarrowSlit));
}

// ---------------------------------------------------------------------------
// Empty world
// ---------------------------------------------------------------------------

void testEmptyWorld() {
  const Bvh3D empty;
  const CoverProbeResult probe = probeCoverAperture(empty, Vector3{0.0, 0.0, 0.0}, 0.0);
  CHECK(!probe.valid, "an empty BVH yields an invalid cover probe");
  CHECK(probe.kind == CoverApertureKind::None, "an empty BVH yields no aperture kind");

  const BoreClearanceResult bore =
      probeBoreClearance(empty, Vector3{0.0, 1.6, 0.0}, Vector3{0.0, 1.5, -0.5},
                         Vector3{0.0, 0.0, -1.0}, 0.9, 25.0);
  CHECK(!bore.bore_blocked, "an empty BVH never blocks the bore");
  CHECK(!bore.wall_tuck_needed, "an empty BVH never needs a tuck");
  CHECK(approxEqual(bore.sight_hit_dist_m, 25.0), "an empty BVH reports the full check distance (got %.3f)",
        bore.sight_hit_dist_m);
}

// ---------------------------------------------------------------------------
// 1. Window frame: sill 0..1.05, open 1.05..2.05, lintel 2.05..2.75, side jambs
// ---------------------------------------------------------------------------

void testWindowFrame() {
  std::vector<Triangle> tris;
  const std::uint64_t id = 1;
  // Sill block spanning the whole frame width.
  addBox(tris, {-2.0, 0.0, -1.15}, {2.0, 1.05, -0.95}, id);
  // Side jambs flanking the 1.2 m wide opening.
  addBox(tris, {-2.0, 0.0, -1.15}, {-0.6, 2.75, -0.95}, id);
  addBox(tris, {0.6, 0.0, -1.15}, {2.0, 2.75, -0.95}, id);
  // Lintel / header above the opening.
  addBox(tris, {-2.0, 2.05, -1.15}, {2.0, 2.75, -0.95}, id);

  Bvh3D bvh;
  bvh.build(tris);
  CHECK(!bvh.empty(), "the window rig builds a non-empty BVH");

  const CoverProbeConfig cfg = crouchedConfig();
  const CoverProbeResult probe = probeCoverAperture(bvh, Vector3{0.0, 0.0, 0.0}, 0.0, cfg);

  CHECK(probe.valid, "the window frame produces a valid probe");
  CHECK(probe.kind == CoverApertureKind::WindowSill, "the window frame is a WindowSill (got %s)",
        fs::spatial::coverApertureKindName(probe.kind));
  CHECK(probe.can_peek_over, "the window can be peeked over");
  CHECK(probe.can_brace_weapon, "the window sill braces the weapon");
  CHECK(approxEqual(probe.sill_height_m, 1.05, 1e-3), "sill height is 1.05 m (got %.4f)",
        probe.sill_height_m);
  CHECK(approxEqual(probe.aperture_top_m, 2.05, 1e-3), "aperture top is 2.05 m (got %.4f)",
        probe.aperture_top_m);
  CHECK(approxEqual(probe.wall_distance_m, 0.95, 1e-3), "the wall face is 0.95 m away (got %.4f)",
        probe.wall_distance_m);
  CHECK(probe.cover_normal.z > 0.9, "the cover normal faces the shooter (got %.3f %.3f %.3f)",
        probe.cover_normal.x, probe.cover_normal.y, probe.cover_normal.z);
  CHECK(approxEqual(probe.brace_point.y, 1.05, 1e-3), "the brace ledge sits on the sill lip (got %.4f)",
        probe.brace_point.y);

  // Crouching must lift the camera above the sill.
  const double crouched_eye_y = cfg.stance_eye_height_m + probe.peek_eye_offset.y;
  CHECK(probe.peek_eye_offset.y > 0.05, "crouched auto-peek raises the eye (got %.4f)",
        probe.peek_eye_offset.y);
  CHECK(crouched_eye_y > probe.sill_height_m,
        "the crouched peek eye (%.3f) clears the sill (%.3f)", crouched_eye_y, probe.sill_height_m);
  CHECK(probe.peek_eye_offset.y <= cfg.peek_up_max_m, "peek-up stays within the budget (got %.4f)",
        probe.peek_eye_offset.y);
  CHECK(probe.peek_eye_offset.z < 0.0, "the peek eye leans towards the aperture (got %.4f)",
        probe.peek_eye_offset.z);
  CHECK(probe.blind_fire_muzzle_offset.y > 0.2, "the blind-fire muzzle rises over the sill (got %.4f)",
        probe.blind_fire_muzzle_offset.y);
  CHECK(probe.blind_fire_muzzle_offset.z < 0.0, "the blind-fire muzzle pushes forward (got %.4f)",
        probe.blind_fire_muzzle_offset.z);

  // Standing tall behind the same window reports no useful peek-up.
  CoverProbeConfig standing{};
  const CoverProbeResult tall = probeCoverAperture(bvh, Vector3{0.0, 0.0, 0.0}, 0.0, standing);
  CHECK(tall.kind == CoverApertureKind::WindowSill, "a standing probe still sees the window sill");
  CHECK(approxEqual(tall.peek_eye_offset.y, 0.0, 1e-9),
        "a standing shooter needs no peek-up over a 1.05 m sill (got %.4f)", tall.peek_eye_offset.y);
}

// ---------------------------------------------------------------------------
// 2. Low parapet: solid 0..1.05, open sky above
// ---------------------------------------------------------------------------

void testLowParapet() {
  std::vector<Triangle> tris;
  addBox(tris, {-2.0, 0.0, -1.15}, {2.0, 1.05, -0.95}, 2);

  Bvh3D bvh;
  bvh.build(tris);

  const CoverProbeConfig cfg = crouchedConfig();
  const CoverProbeResult probe = probeCoverAperture(bvh, Vector3{0.0, 0.0, 0.0}, 0.0, cfg);
  CHECK(probe.valid, "the parapet produces a valid probe");
  CHECK(probe.kind == CoverApertureKind::LowCover, "the parapet is LowCover (got %s)",
        fs::spatial::coverApertureKindName(probe.kind));
  CHECK(probe.can_peek_over, "the parapet can be peeked over");
  CHECK(probe.can_brace_weapon, "the parapet braces the weapon");
  CHECK(approxEqual(probe.sill_height_m, 1.05, 1e-3), "parapet height is 1.05 m (got %.4f)",
        probe.sill_height_m);
  CHECK(approxEqual(probe.aperture_top_m, 0.0, 1e-9), "no lintel means no aperture top (got %.4f)",
        probe.aperture_top_m);
  CHECK(probe.recommended_lean == 0.0, "a parapet needs no lateral lean (got %.2f)",
        probe.recommended_lean);
  CHECK(!probe.can_peek_left && !probe.can_peek_right,
        "a crouched shooter has no open flank around the parapet");
  CHECK(probe.peek_eye_offset.y > 0.05, "the parapet peek lifts a crouched eye (got %.4f)",
        probe.peek_eye_offset.y);
  CHECK(cfg.stance_eye_height_m + probe.peek_eye_offset.y > probe.sill_height_m,
        "the crouched peek eye clears the parapet lip");

  // A standing shooter already sees over the parapet and needs no automatic lift.
  CoverProbeConfig standing{};
  const CoverProbeResult tall = probeCoverAperture(bvh, Vector3{0.0, 0.0, 0.0}, 0.0, standing);
  CHECK(tall.kind == CoverApertureKind::LowCover, "a standing probe still sees the parapet");
  CHECK(approxEqual(tall.peek_eye_offset.y, 0.0, 1e-9),
        "a standing shooter needs no peek-up over a parapet (got %.4f)", tall.peek_eye_offset.y);
}

// ---------------------------------------------------------------------------
// 3. Doorway corners: a 2.6 m wall blocking the center, open to one side
// ---------------------------------------------------------------------------

void testCornerLeft() {
  std::vector<Triangle> tris;
  // The wall covers the center and the whole right flank, leaving a left opening.
  addBox(tris, {-0.35, 0.0, -1.15}, {1.40, 2.60, -0.95}, 3);

  Bvh3D bvh;
  bvh.build(tris);

  const CoverProbeResult probe = probeCoverAperture(bvh, Vector3{0.0, 0.0, 0.0}, 0.0);
  CHECK(probe.valid, "the left doorway produces a valid probe");
  CHECK(probe.kind == CoverApertureKind::CornerLeft, "the left doorway is CornerLeft (got %s)",
        fs::spatial::coverApertureKindName(probe.kind));
  CHECK(probe.can_peek_left, "the left flank is open");
  CHECK(!probe.can_peek_right, "the right flank is walled");
  CHECK(!probe.can_peek_over, "the 2.6 m doorway cannot be peeked over");
  CHECK(approxEqual(probe.recommended_lean, -1.0), "a left corner recommends leaning left (got %.2f)",
        probe.recommended_lean);
  CHECK(probe.can_brace_weapon, "the doorway jamb braces the weapon");
  CHECK(probe.peek_eye_offset.x < -0.3, "the peek eye shifts left (got %.3f)",
        probe.peek_eye_offset.x);
  CHECK(probe.blind_fire_muzzle_offset.x <= probe.peek_eye_offset.x,
        "the blind-fire muzzle clears further left (%.3f <= %.3f)",
        probe.blind_fire_muzzle_offset.x, probe.peek_eye_offset.x);
  CHECK(probe.brace_point.x < 0.0, "the brace point sits on the left jamb (got %.3f)",
        probe.brace_point.x);
  CHECK(approxEqual(probe.wall_distance_m, 0.95, 1e-3), "the wall face is 0.95 m away (got %.4f)",
        probe.wall_distance_m);
}

void testCornerRight() {
  std::vector<Triangle> tris;
  addBox(tris, {-1.40, 0.0, -1.15}, {0.35, 2.60, -0.95}, 4);

  Bvh3D bvh;
  bvh.build(tris);

  const CoverProbeResult probe = probeCoverAperture(bvh, Vector3{0.0, 0.0, 0.0}, 0.0);
  CHECK(probe.valid, "the right doorway produces a valid probe");
  CHECK(probe.kind == CoverApertureKind::CornerRight, "the right doorway is CornerRight (got %s)",
        fs::spatial::coverApertureKindName(probe.kind));
  CHECK(probe.can_peek_right, "the right flank is open");
  CHECK(!probe.can_peek_left, "the left flank is walled");
  CHECK(approxEqual(probe.recommended_lean, 1.0), "a right corner recommends leaning right (got %.2f)",
        probe.recommended_lean);
  CHECK(probe.peek_eye_offset.x > 0.3, "the peek eye shifts right (got %.3f)",
        probe.peek_eye_offset.x);
  CHECK(probe.blind_fire_muzzle_offset.x >= probe.peek_eye_offset.x,
        "the blind-fire muzzle clears further right (%.3f >= %.3f)",
        probe.blind_fire_muzzle_offset.x, probe.peek_eye_offset.x);
  CHECK(probe.brace_point.x > 0.0, "the brace point sits on the right jamb (got %.3f)",
        probe.brace_point.x);
}

// ---------------------------------------------------------------------------
// 4. Narrow firing slit: two tall pillars with a 0.55 m gap
// ---------------------------------------------------------------------------

void testNarrowSlit() {
  std::vector<Triangle> tris;
  addBox(tris, {-1.60, 0.0, -1.15}, {-0.275, 2.60, -0.95}, 5);
  addBox(tris, {0.275, 0.0, -1.15}, {1.60, 2.60, -0.95}, 6);

  Bvh3D bvh;
  bvh.build(tris);

  const CoverProbeResult probe = probeCoverAperture(bvh, Vector3{0.0, 0.0, 0.0}, 0.0);
  CHECK(probe.valid, "the firing slit produces a valid probe");
  CHECK(probe.kind == CoverApertureKind::NarrowSlit, "the firing slit is NarrowSlit (got %s)",
        fs::spatial::coverApertureKindName(probe.kind));
  CHECK(probe.can_brace_weapon, "the slit braces the weapon on its jambs");
  CHECK(std::abs(probe.brace_point.x) < 0.1, "the brace point sits between the jambs (got %.3f)",
        probe.brace_point.x);
  CHECK(approxEqual(probe.brace_point.z, -0.95, 1e-3),
        "the brace point sits on the jamb faces (got %.3f)", probe.brace_point.z);
  CHECK(!probe.can_peek_over, "a full-height slit has nothing to peek over");
}

// ---------------------------------------------------------------------------
// 5. Height-over-bore: the eye clears the sill, the muzzle does not
// ---------------------------------------------------------------------------

void testHeightOverBoreSill() {
  std::vector<Triangle> tris;
  // A 1.05 m sill wall; the eye looks over it, the muzzle sits below the lip.
  addBox(tris, {-3.0, 0.0, -1.05}, {3.0, 1.05, -0.75}, 7);

  Bvh3D bvh;
  bvh.build(tris);

  const Vector3 eye{0.0, 1.12, 0.0};
  const Vector3 muzzle{0.0, 0.96, -0.5};
  const BoreClearanceResult bore =
      probeBoreClearance(bvh, eye, muzzle, Vector3{0.0, 0.0, -1.0}, 0.75, 20.0);

  CHECK(bore.sight_hit_dist_m > 15.0,
        "the optic sightline clears the 1.05 m sill (got %.3f)", bore.sight_hit_dist_m);
  CHECK(bore.bore_blocked, "the lower muzzle is blocked by the sill");
  CHECK(approxEqual(bore.block_point.z, -0.75, 1e-3),
        "the block point sits on the sill face (got %.4f)", bore.block_point.z);
  CHECK(bore.block_point.y > 0.90 && bore.block_point.y < 1.06,
        "the block point sits below the sill lip (got %.4f)", bore.block_point.y);
  CHECK(bore.bore_hit_dist_m > 0.0 && bore.bore_hit_dist_m < 1.5,
        "the bore is blocked right at the sill (got %.4f)", bore.bore_hit_dist_m);

  // Lifting the muzzle over the same sill clears the bore entirely.
  const Vector3 high_muzzle{0.0, 1.20, -0.5};
  const BoreClearanceResult clear =
      probeBoreClearance(bvh, eye, high_muzzle, Vector3{0.0, 0.0, -1.0}, 0.75, 20.0);
  CHECK(!clear.bore_blocked, "a muzzle above the sill keeps the bore clear");
}

// ---------------------------------------------------------------------------
// 6. Close-wall weapon tuck: long bolt rifle versus short pistol
// ---------------------------------------------------------------------------

void testWeaponTuck() {
  std::vector<Triangle> tris;
  // A solid wall whose near face is 0.35 m ahead of the eye.
  addBox(tris, {-3.0, 0.0, -0.50}, {3.0, 3.00, -0.35}, 8);

  Bvh3D bvh;
  bvh.build(tris);

  const Vector3 eye{0.0, 1.60, 0.0};
  const Vector3 muzzle{0.0, 1.50, -0.02};
  const Vector3 aim{0.0, 0.0, -1.0};

  const BoreClearanceResult rifle = probeBoreClearance(bvh, eye, muzzle, aim, 1.04, 30.0);
  CHECK(rifle.wall_tuck_needed, "the 1.04 m rifle needs a close-wall tuck");
  CHECK(rifle.wall_tuck_alpha > 0.6, "the rifle tuck factor is high (got %.3f)",
        rifle.wall_tuck_alpha);
  CHECK(rifle.wall_tuck_alpha <= 1.0, "the rifle tuck factor stays normalized (got %.3f)",
        rifle.wall_tuck_alpha);
  CHECK(rifle.sight_hit_dist_m < 1.0, "the wall stops the sightline at 0.35 m (got %.3f)",
        rifle.sight_hit_dist_m);

  const BoreClearanceResult pistol = probeBoreClearance(bvh, eye, muzzle, aim, 0.36, 30.0);
  CHECK(pistol.wall_tuck_alpha < 0.1, "the 0.36 m pistol stays un-tucked (got %.3f)",
        pistol.wall_tuck_alpha);
  CHECK(pistol.wall_tuck_alpha < rifle.wall_tuck_alpha,
        "the pistol tucks far less than the rifle (%.3f < %.3f)", pistol.wall_tuck_alpha,
        rifle.wall_tuck_alpha);
}

}  // namespace

int main() {
  testKindNames();
  testEmptyWorld();
  testWindowFrame();
  testLowParapet();
  testCornerLeft();
  testCornerRight();
  testNarrowSlit();
  testHeightOverBoreSill();
  testWeaponTuck();

  if (failures > 0) {
    std::printf("cover_probe_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("cover_probe_test: OK\n");
  return 0;
}
