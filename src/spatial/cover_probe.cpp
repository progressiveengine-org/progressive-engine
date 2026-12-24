// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file cover_probe.cpp
 * @brief Generic 3D cover, window aperture, and height-over-bore analyzer (`pe_spatial`).
 */

#include "spatial/cover_probe.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace fs::spatial {

namespace {

/** Hits closer than this are treated as standing geometry, not as cover ahead. */
inline constexpr double kMinWallDistM = 0.18;

/** Waist / chest / shoulder column used to find the solid cover wall ahead. */
inline constexpr std::array<double, 3> kBodyProbeHeights{0.65, 0.95, 1.25};

/** Vertical profile used to find the sill lip, the open band, and the lintel. */
inline constexpr std::array<double, 8> kProfileHeights{0.60, 0.80, 1.00, 1.20,
                                                       1.40, 1.65, 1.90, 2.15};

/** The lip is probed slightly past the hit face so the ray lands on the sill top. */
inline constexpr double kLipProbeAheadM = 0.14;
inline constexpr double kLipProbeClearanceM = 0.35;
inline constexpr double kLipProbeExtraDropM = 0.20;

/** An open band has to stay clear this far above the sill top. */
inline constexpr double kOpenBandAboveSillM = 0.25;

/** The eye has to rise at least this far above the sill lip to see over it. */
inline constexpr double kPeekOverSillM = 0.22;

/** A head must stay this far below a detected lintel. */
inline constexpr double kHeadClearanceM = 0.10;

inline constexpr double kPeekForwardMaxM = 0.18;
inline constexpr double kPeekBackoffM = 0.38;

/** Blind fire lifts the muzzle just above the sill while the head stays sheltered. */
inline constexpr double kBlindFireMuzzleMinRiseM = 0.28;
inline constexpr double kBlindFireSillRiseM = 0.16;
inline constexpr double kBlindFireMuzzleAddM = 0.14;
inline constexpr double kBlindFireForwardM = 0.22;

/** Narrow firing slit sampling. */
inline constexpr std::array<double, 2> kSlitCenterHeights{1.25, 1.55};
inline constexpr double kSlitJambOffsetM = 0.48;

/** Corner / doorway jamb sampling. */
inline constexpr double kCornerEyeDropM = 0.12;
inline constexpr double kCornerEyeMinM = 0.85;
inline constexpr double kCornerEyeMaxM = 1.55;
inline constexpr double kCornerBraceOffsetM = 0.28;
inline constexpr double kCornerEyeForwardM = 0.08;
inline constexpr double kCornerMuzzleLateralAddM = 0.18;
inline constexpr double kCornerMuzzleForwardM = 0.18;

/** Bisection refinement of a silhouette height (sill lip or lintel underside). */
inline constexpr int kBisectionSteps = 14;

/** Close-wall weapon tuck. */
inline constexpr double kTuckRayPadM = 0.12;
inline constexpr double kTuckNormalizerMinM = 0.18;
inline constexpr double kTuckNormalizerScale = 0.65;

/** Height-over-bore slack and the maximum obstacle distance that still matters. */
inline constexpr double kBoreSlackM = 0.35;
inline constexpr double kBoreMaxObstacleDistM = 4.5;
inline constexpr double kSegmentMinT = 1.0e-3;

inline constexpr double kMinBarrelM = 0.25;
inline constexpr double kMaxBarrelM = 1.40;
inline constexpr double kMinCheckDistM = 2.0;
inline constexpr double kMaxCheckDistM = 200.0;

/** Right-handed Y-up facing basis for a heading of `yaw_rad` (yaw 0 looks -Z). */
struct ProbeFrame {
  Vector3 fwd{0.0, 0.0, -1.0};
  Vector3 right{1.0, 0.0, 0.0};
};

[[nodiscard]] inline double clampValue(double value, double lo, double hi) noexcept {
  if (!std::isfinite(value)) {
    return lo;
  }
  return value < lo ? lo : (value > hi ? hi : value);
}

[[nodiscard]] inline bool isFiniteVector(const Vector3& v) noexcept {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

[[nodiscard]] inline ProbeFrame frameFor(double yaw_rad) noexcept {
  const double s = std::sin(yaw_rad);
  const double c = std::cos(yaw_rad);
  ProbeFrame frame{};
  frame.fwd = Vector3{-s, 0.0, -c};
  frame.right = Vector3{c, 0.0, -s};
  return frame;
}

[[nodiscard]] RayQuery makeQuery(const Vector3& origin,
                                 const Vector3& dir,
                                 double t_min,
                                 double t_max,
                                 std::uint32_t layer_mask) noexcept {
  RayQuery query{};
  query.origin = origin;
  query.dir = dir;
  query.tMin = std::max(0.0, t_min);
  query.tMax = std::max(query.tMin, t_max);
  query.layerMask = layer_mask;
  query.backfaceCull = false;
  return query;
}

[[nodiscard]] RayHit castRay(const Bvh3D& bvh,
                             const Vector3& origin,
                             const Vector3& dir,
                             double t_max,
                             std::uint32_t layer_mask,
                             double t_min = 0.0) noexcept {
  return bvh.raycast(makeQuery(origin, dir, t_min, t_max, layer_mask));
}

[[nodiscard]] bool isClear(const Bvh3D& bvh,
                           const Vector3& origin,
                           const Vector3& dir,
                           double dist,
                           std::uint32_t layer_mask) noexcept {
  return !bvh.anyHit(makeQuery(origin, dir, 0.0, dist, layer_mask));
}

/** Turns a surface normal into one that faces the probing player. */
[[nodiscard]] inline Vector3 facingNormal(const Vector3& normal, const Vector3& fwd) noexcept {
  if (!isFiniteVector(normal) || normal.lengthSq() < 1.0e-12) {
    return fwd * -1.0;
  }
  return normal.dot(fwd) > 0.0 ? normal * -1.0 : normal;
}

}  // namespace

const char* coverApertureKindName(CoverApertureKind kind) noexcept {
  switch (kind) {
    case CoverApertureKind::None:
      return "NONE";
    case CoverApertureKind::LowCover:
      return "LOW COVER";
    case CoverApertureKind::WindowSill:
      return "WINDOW SILL";
    case CoverApertureKind::CornerLeft:
      return "CORNER LEFT";
    case CoverApertureKind::CornerRight:
      return "CORNER RIGHT";
    case CoverApertureKind::NarrowSlit:
      return "NARROW SLIT";
  }
  return "NONE";
}

CoverProbeResult probeCoverAperture(const Bvh3D& bvh,
                                    const Vector3& foot_pos,
                                    double yaw_rad,
                                    const CoverProbeConfig& cfg) noexcept {
  CoverProbeResult result{};
  if (bvh.empty() || !isFiniteVector(foot_pos) || !std::isfinite(yaw_rad)) {
    return result;
  }
  if (cfg.layer_mask == Layer::kNone) {
    return result;
  }

  const std::uint32_t mask = cfg.layer_mask;
  const ProbeFrame frame = frameFor(yaw_rad);
  const Vector3 column{foot_pos.x, foot_pos.y, foot_pos.z};

  const double reach = std::max(kMinWallDistM, cfg.reach_m);
  const double sight = std::max(0.5, cfg.sight_clear_dist_m);
  const double lateral = std::max(0.0, cfg.peek_lateral_m);
  const double eye_h = cfg.stance_eye_height_m;
  const double peek_up_max = std::max(0.0, cfg.peek_up_max_m);
  const double min_sill = std::max(0.0, std::min(cfg.min_sill_height_m, cfg.max_sill_height_m));
  const double max_sill = std::max(min_sill, std::max(cfg.min_sill_height_m, cfg.max_sill_height_m));

  // -------------------------------------------------------------------------
  // Step 1a: narrow firing slit.  The center corridor is fully open while both
  // jambs sit within reach, so the weapon can be braced against either jamb.
  // -------------------------------------------------------------------------
  bool slit_center_clear = true;
  for (double h : kSlitCenterHeights) {
    if (!isClear(bvh, Vector3{column.x, column.y + h, column.z}, frame.fwd, sight, mask)) {
      slit_center_clear = false;
      break;
    }
  }
  if (slit_center_clear) {
    const double chest_h = 0.5 * (kSlitCenterHeights.front() + kSlitCenterHeights.back());
    const Vector3 chest{column.x, column.y + chest_h, column.z};
    const RayHit left =
        castRay(bvh, chest - frame.right * kSlitJambOffsetM, frame.fwd, reach, mask, kMinWallDistM);
    const RayHit right =
        castRay(bvh, chest + frame.right * kSlitJambOffsetM, frame.fwd, reach, mask, kMinWallDistM);
    if (left.hit && right.hit) {
      result.kind = CoverApertureKind::NarrowSlit;
      result.valid = true;
      result.cover_hit_point = (left.point + right.point) * 0.5;
      result.cover_normal = facingNormal(left.normal, frame.fwd);
      result.wall_distance_m = 0.5 * (left.t + right.t);
      result.can_brace_weapon = true;
      result.brace_point = result.cover_hit_point;
      result.blind_fire_muzzle_offset = frame.fwd * kBlindFireForwardM;
      return result;
    }
  }

  // -------------------------------------------------------------------------
  // Step 1b: solid cover wall directly ahead at waist / chest / shoulder height.
  // -------------------------------------------------------------------------
  bool wall_found = false;
  RayHit wall_hit{};
  for (double h : kBodyProbeHeights) {
    const RayHit hit =
        castRay(bvh, Vector3{column.x, column.y + h, column.z}, frame.fwd, reach, mask, kMinWallDistM);
    if (hit.hit && (!wall_found || hit.t < wall_hit.t)) {
      wall_hit = hit;
      wall_found = true;
    }
  }
  if (!wall_found) {
    return result;
  }

  result.valid = true;
  result.cover_hit_point = wall_hit.point;
  result.cover_normal = facingNormal(wall_hit.normal, frame.fwd);
  result.wall_distance_m = wall_hit.t;

  // -------------------------------------------------------------------------
  // Step 2: over-cover / window sill profiling.
  // -------------------------------------------------------------------------
  const double near_limit = result.wall_distance_m + 0.55;
  const double scan_reach = std::max(reach, near_limit) + 0.10;

  /** Solid ahead at profile height `h`, i.e. a hit on this wall (not the far world). */
  auto solidAt = [&](double h) noexcept {
    const RayHit hit =
        castRay(bvh, Vector3{column.x, column.y + h, column.z}, frame.fwd, scan_reach, mask);
    return hit.hit && hit.t <= near_limit;
  };

  std::array<bool, kProfileHeights.size()> profile_solid{};
  for (std::size_t i = 0; i < kProfileHeights.size(); ++i) {
    profile_solid[i] = solidAt(kProfileHeights[i]);
  }

  // Lowest profile sample that is open while the sample below it is solid: the
  // sill lip.  Bisected so a coarse sample grid still reports a sharp height.
  auto refineSillLip = [&](std::size_t open_index) noexcept {
    double lo = kProfileHeights[open_index - 1];
    double hi = kProfileHeights[open_index];
    for (int step = 0; step < kBisectionSteps; ++step) {
      const double mid = 0.5 * (lo + hi);
      if (solidAt(mid)) {
        lo = mid;
      } else {
        hi = mid;
      }
    }
    return 0.5 * (lo + hi);
  };

  // Lowest solid sample above the aperture: the lintel underside.
  auto refineLintelBottom = [&](std::size_t solid_index) noexcept {
    double lo = kProfileHeights[solid_index - 1];
    double hi = kProfileHeights[solid_index];
    for (int step = 0; step < kBisectionSteps; ++step) {
      const double mid = 0.5 * (lo + hi);
      if (solidAt(mid)) {
        hi = mid;
      } else {
        lo = mid;
      }
    }
    return 0.5 * (lo + hi);
  };

  // Sill lip: probe straight down onto the ledge just past the hit face.
  bool sill_found = false;
  double sill_height = 0.0;
  {
    const Vector3 lip_origin{wall_hit.point.x + frame.fwd.x * kLipProbeAheadM,
                             foot_pos.y + max_sill + kLipProbeClearanceM,
                             wall_hit.point.z + frame.fwd.z * kLipProbeAheadM};
    const double drop = max_sill + kLipProbeClearanceM + kLipProbeExtraDropM;
    const RayHit lip = castRay(bvh, lip_origin, Vector3{0.0, -1.0, 0.0}, drop, mask);
    if (lip.hit) {
      const double candidate = lip.point.y - foot_pos.y;
      if (candidate >= min_sill && candidate <= max_sill) {
        sill_height = candidate;
        sill_found = true;
      }
    }
  }

  // Forward profile fallback for the lip height (also sharpens the reading).
  if (!sill_found) {
    for (std::size_t i = 1; i < kProfileHeights.size(); ++i) {
      if (profile_solid[i] || !profile_solid[i - 1]) {
        continue;
      }
      const double candidate = refineSillLip(i);
      if (candidate >= min_sill && candidate <= max_sill) {
        sill_height = candidate;
        sill_found = true;
      }
      break;
    }
  }

  if (sill_found) {
    result.sill_height_m = sill_height;
    const Vector3 band_origin{column.x, column.y + sill_height + kOpenBandAboveSillM, column.z};
    const bool open_band = isClear(bvh, band_origin, frame.fwd, sight, mask);
    if (open_band) {
      double peek_up = clampValue((sill_height + kPeekOverSillM) - eye_h, 0.0, peek_up_max);

      // Solid header above the aperture turns the low cover into a window sill.
      bool lintel_found = false;
      double lintel_y = 0.0;
      const double search_bottom = sill_height + 0.55;
      for (std::size_t i = 1; i < kProfileHeights.size(); ++i) {
        if (kProfileHeights[i] < search_bottom || kProfileHeights[i] > 2.35) {
          continue;
        }
        if (!profile_solid[i] || profile_solid[i - 1]) {
          continue;
        }
        lintel_y = refineLintelBottom(i);
        lintel_found = true;
        break;
      }

      if (lintel_found) {
        result.kind = CoverApertureKind::WindowSill;
        result.aperture_top_m = std::max(0.0, lintel_y - foot_pos.y);
        const double headroom = result.aperture_top_m - kHeadClearanceM - eye_h;
        peek_up = std::min(peek_up, std::max(0.0, headroom));
      } else {
        result.kind = CoverApertureKind::LowCover;
        result.aperture_top_m = 0.0;
      }

      result.can_peek_over = true;
      result.can_brace_weapon = true;
      result.brace_point =
          Vector3{wall_hit.point.x, foot_pos.y + sill_height, wall_hit.point.z};
      result.peek_eye_offset =
          Vector3{0.0, peek_up, 0.0} +
          frame.fwd * std::min(kPeekForwardMaxM, std::max(0.0, result.wall_distance_m - kPeekBackoffM));
      const double muzzle_rise =
          std::max(kBlindFireMuzzleMinRiseM,
                   (sill_height + kBlindFireSillRiseM) - eye_h + kBlindFireMuzzleAddM);
      result.blind_fire_muzzle_offset =
          Vector3{0.0, muzzle_rise, 0.0} + frame.fwd * kBlindFireForwardM;
    }
  }

  // -------------------------------------------------------------------------
  // Step 3: left / right corner and doorway jambs.
  // -------------------------------------------------------------------------
  const double corner_y =
      foot_pos.y + clampValue(eye_h - kCornerEyeDropM, kCornerEyeMinM, kCornerEyeMaxM);

  /** True when the body can shift `side` ways and then look down the opening. */
  auto sideOpen = [&](double side) noexcept {
    const Vector3 start{column.x, corner_y, column.z};
    const Vector3 outward = frame.right * side;
    const RayHit blocked = castRay(bvh, start, outward, lateral, mask);
    if (blocked.hit) {
      return false;
    }
    const Vector3 shifted = start + outward * lateral;
    return isClear(bvh, shifted, frame.fwd, sight, mask);
  };

  const bool left_open = sideOpen(-1.0);
  const bool right_open = sideOpen(1.0);
  result.can_peek_left = left_open;
  result.can_peek_right = right_open;

  if (!result.can_peek_over && (left_open || right_open)) {
    // A single open side decides the lean; with both sides open the left corner
    // wins so the answer stays deterministic.
    const double lean = (right_open && !left_open) ? 1.0 : -1.0;
    result.kind =
        lean < 0.0 ? CoverApertureKind::CornerLeft : CoverApertureKind::CornerRight;
    result.recommended_lean = lean;
    result.can_brace_weapon = true;
    result.brace_point = wall_hit.point + frame.right * (lean * kCornerBraceOffsetM);
    result.peek_eye_offset =
        frame.right * (lean * lateral) + frame.fwd * kCornerEyeForwardM;
    result.blind_fire_muzzle_offset =
        frame.right * (lean * (lateral + kCornerMuzzleLateralAddM)) +
        frame.fwd * kCornerMuzzleForwardM;
  }

  return result;
}

BoreClearanceResult probeBoreClearance(const Bvh3D& bvh,
                                       const Vector3& eye_pos,
                                       const Vector3& muzzle_pos,
                                       const Vector3& aim_dir,
                                       double barrel_length_m,
                                       double check_dist_m,
                                       std::uint32_t layer_mask) noexcept {
  BoreClearanceResult result{};
  if (!isFiniteVector(eye_pos) || !isFiniteVector(muzzle_pos) || !isFiniteVector(aim_dir)) {
    return result;
  }
  if (aim_dir.lengthSq() < 1.0e-12) {
    return result;
  }

  Vector3 aim = aim_dir;
  aim.normalize();
  const double barrel = clampValue(barrel_length_m, kMinBarrelM, kMaxBarrelM);
  const double check = clampValue(check_dist_m, kMinCheckDistM, kMaxCheckDistM);

  result.sight_hit_dist_m = check;
  if (bvh.empty() || layer_mask == Layer::kNone) {
    return result;
  }

  // 1) Optic sightline: how far the eye can actually see along the aim.
  const RayHit sight = castRay(bvh, eye_pos, aim, check, layer_mask);
  if (sight.hit) {
    result.sight_hit_dist_m = sight.t;
  }

  // 2) Close-wall tuck: a long barrel has to be pulled back against the wall.
  const RayHit tuck = castRay(bvh, eye_pos, aim, barrel + kTuckRayPadM, layer_mask);
  if (tuck.hit && tuck.t < barrel) {
    result.wall_tuck_needed = true;
    const double span = std::max(kTuckNormalizerMinM, barrel * kTuckNormalizerScale);
    result.wall_tuck_alpha = clampValue((barrel - tuck.t) / span, 0.0, 1.0);
  }

  // 3) Height over bore: the sight may clear a sill or jamb the barrel cannot.
  const Vector3 eye_to_muzzle = muzzle_pos - eye_pos;
  const double eye_to_muzzle_len = eye_to_muzzle.length();
  if (eye_to_muzzle_len > kSegmentMinT) {
    const RayHit segment =
        castRay(bvh, eye_pos, eye_to_muzzle * (1.0 / eye_to_muzzle_len), eye_to_muzzle_len,
                layer_mask, kSegmentMinT);
    if (segment.hit) {
      result.bore_blocked = true;
      result.block_point = segment.point;
      result.bore_hit_dist_m = (segment.point - muzzle_pos).length();
    }
  }

  const Vector3 target_pt = eye_pos + aim * result.sight_hit_dist_m;
  const Vector3 bore_vec = target_pt - muzzle_pos;
  const double bore_len = bore_vec.length();
  if (bore_len > 1.0e-6) {
    const RayHit bore =
        castRay(bvh, muzzle_pos, bore_vec * (1.0 / bore_len), bore_len, layer_mask);
    if (bore.hit && bore.t < bore_len - kBoreSlackM && bore.t <= kBoreMaxObstacleDistM) {
      if (!result.bore_blocked || bore.t < result.bore_hit_dist_m) {
        result.bore_blocked = true;
        result.block_point = bore.point;
        result.bore_hit_dist_m = bore.t;
      }
    }
  }

  return result;
}

}  // namespace fs::spatial
