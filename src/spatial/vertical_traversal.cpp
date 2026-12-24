// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file vertical_traversal.cpp
 * @brief Generic ladders, fast-ropes, and sagged tactical ziplines (`pe_spatial`).
 */

#include "spatial/vertical_traversal.h"

#include <algorithm>
#include <cmath>

namespace fs::spatial {

namespace {

/** The climber's body stands this far in front of the rung plane. */
inline constexpr double kDefaultStandoffM = 0.42;

/** Vertical slack around the ladder so the bottom and the top lip stay grabbable. */
inline constexpr double kAttachVerticalSlackM = 0.8;

/** Lower bound that keeps a degenerate ladder height out of the divisions. */
inline constexpr double kMinLadderHeightM = 0.1;

/** Lower bound that keeps a degenerate zipline chord out of the divisions. */
inline constexpr double kMinZiplineChordM = 0.25;

/** A progress value this close to an end counts as standing on it. */
inline constexpr double kEndTolerance = 1.0e-4;

[[nodiscard]] inline double clampValue(double value, double lo, double hi) noexcept {
  if (!std::isfinite(value)) {
    return lo;
  }
  return value < lo ? lo : (value > hi ? hi : value);
}

[[nodiscard]] inline bool isFiniteVector(const Vector3& v) noexcept {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

/** Horizontal part of `v` normalized; falls back to +Z for a degenerate normal. */
[[nodiscard]] inline Vector3 horizontalUnit(const Vector3& v) noexcept {
  if (!isFiniteVector(v)) {
    return Vector3{0.0, 0.0, 1.0};
  }
  const double length = std::sqrt(v.x * v.x + v.z * v.z);
  if (!std::isfinite(length) || length < 1.0e-9) {
    return Vector3{0.0, 0.0, 1.0};
  }
  return Vector3{v.x / length, 0.0, v.z / length};
}

/** Horizontal distance between two points: the ladder is climbed on the plane XZ. */
[[nodiscard]] inline double horizontalDistance(const Vector3& a, const Vector3& b) noexcept {
  const double dx = a.x - b.x;
  const double dz = a.z - b.z;
  return std::sqrt(dx * dx + dz * dz);
}

}  // namespace

// ---------------------------------------------------------------------------
// LadderVolume
// ---------------------------------------------------------------------------

Vector3 LadderVolume::sampleClimberPos(double t, double standoff_m) const noexcept {
  const Vector3 normal = horizontalUnit(facing_normal);
  const double clamped_t = clampValue(t, 0.0, 1.0);
  const double offset = std::isfinite(standoff_m) ? standoff_m : kDefaultStandoffM;
  return Vector3{bottom_pos.x + normal.x * offset,
                 bottom_pos.y + clamped_t * height_m,
                 bottom_pos.z + normal.z * offset};
}

bool LadderVolume::canAttach(const Vector3& pos, double* out_initial_t) const noexcept {
  if (out_initial_t != nullptr) {
    *out_initial_t = 0.0;
  }
  if (!isFiniteVector(pos) || !isFiniteVector(bottom_pos) || !std::isfinite(height_m)) {
    return false;
  }

  // The grabbable spine sits slightly in front of the rung plane, where the
  // climber's hands and shoulders actually reach the rails.
  const Vector3 normal = horizontalUnit(facing_normal);
  const Vector3 spine{bottom_pos.x + normal.x * kDefaultStandoffM, bottom_pos.y,
                      bottom_pos.z + normal.z * kDefaultStandoffM};

  const double radius = std::isfinite(attach_radius_m) ? std::max(0.0, attach_radius_m) : 0.0;
  if (horizontalDistance(pos, spine) > radius) {
    return false;
  }

  const double height = std::max(height_m, 0.0);
  const double low_y = bottom_pos.y - kAttachVerticalSlackM;
  const double high_y = bottom_pos.y + height + kAttachVerticalSlackM;
  if (pos.y < low_y || pos.y > high_y) {
    return false;
  }

  if (out_initial_t != nullptr) {
    *out_initial_t = clampValue((pos.y - bottom_pos.y) / std::max(height_m, kMinLadderHeightM),
                                0.0, 1.0);
  }
  return true;
}

// ---------------------------------------------------------------------------
// ZiplineTrack
// ---------------------------------------------------------------------------

double ZiplineTrack::horizontalLength() const noexcept {
  return horizontalDistance(start_pos, end_pos);
}

double ZiplineTrack::chordLength() const noexcept {
  return start_pos.distanceTo(end_pos);
}

Vector3 ZiplineTrack::samplePoint(double t) const noexcept {
  const double clamped_t = clampValue(t, 0.0, 1.0);
  const double sag = std::isfinite(sag_m) ? sag_m : 0.0;

  // Straight chord, then the parabolic catenary-like dip that vanishes at both
  // anchors and reaches its full `sag_m` exactly at the midpoint.
  Vector3 point{start_pos.x + (end_pos.x - start_pos.x) * clamped_t,
                start_pos.y + (end_pos.y - start_pos.y) * clamped_t,
                start_pos.z + (end_pos.z - start_pos.z) * clamped_t};
  point.y -= 4.0 * sag * clamped_t * (1.0 - clamped_t);
  return point;
}

Vector3 ZiplineTrack::tangent(double t) const noexcept {
  const double clamped_t = clampValue(t, 0.0, 1.0);
  const double sag = std::isfinite(sag_m) ? sag_m : 0.0;

  // Derivative of `samplePoint`: the chord direction with the sag term
  // -4 * sag * t * (1 - t), whose own derivative is -4 * sag * (1 - 2t).
  Vector3 dir{end_pos.x - start_pos.x, end_pos.y - start_pos.y, end_pos.z - start_pos.z};
  dir.y -= 4.0 * sag * (1.0 - 2.0 * clamped_t);

  const double length = dir.length();
  if (!std::isfinite(length) || length < 1.0e-9) {
    return Vector3{0.0, 0.0, 0.0};
  }
  return Vector3{dir.x / length, dir.y / length, dir.z / length};
}

bool ZiplineTrack::canAttach(const Vector3& pos,
                             bool bidirectional,
                             bool* out_reverse) const noexcept {
  if (out_reverse != nullptr) {
    *out_reverse = false;
  }
  if (!isFiniteVector(pos) || !isFiniteVector(start_pos) || !isFiniteVector(end_pos)) {
    return false;
  }

  const double radius = std::isfinite(attach_radius_m) ? std::max(0.0, attach_radius_m) : 0.0;

  // Forward anchors first: they win when both ends are in reach.
  if (pos.distanceTo(start_pos) <= radius) {
    return true;
  }
  if (bidirectional && pos.distanceTo(end_pos) <= radius) {
    if (out_reverse != nullptr) {
      *out_reverse = true;
    }
    return true;
  }
  return false;
}

// ---------------------------------------------------------------------------
// Stepping
// ---------------------------------------------------------------------------

LadderStepOutput stepLadderClimb(const LadderVolume& ladder,
                                 double current_t,
                                 double vertical_input,
                                 double dt_s,
                                 double standoff_m) noexcept {
  LadderStepOutput out{};

  const double height = std::max(ladder.height_m, kMinLadderHeightM);
  const double speed = std::isfinite(ladder.climb_speed_mps) ? ladder.climb_speed_mps : 0.0;
  const double dt = (std::isfinite(dt_s) && dt_s > 0.0) ? dt_s : 0.0;
  const double input = std::isfinite(vertical_input) ? vertical_input : 0.0;

  const double delta_t = (input * speed * dt) / height;
  const double t0 = clampValue(current_t, 0.0, 1.0);
  out.progress_t = clampValue(t0 + delta_t, 0.0, 1.0);

  out.reached_top = out.progress_t >= 1.0 - kEndTolerance && input > 0.0;
  out.reached_bottom = out.progress_t <= kEndTolerance && input < 0.0;
  out.position = ladder.sampleClimberPos(out.progress_t, standoff_m);
  return out;
}

ZiplineStepOutput stepZiplineRide(const ZiplineTrack& zip,
                                  double current_t,
                                  bool reverse,
                                  double dt_s,
                                  double hang_offset_y_m) noexcept {
  ZiplineStepOutput out{};

  const double dir_sign = reverse ? -1.0 : 1.0;
  const double speed = std::isfinite(zip.speed_mps) ? std::max(0.0, zip.speed_mps) : 0.0;
  const double dt = (std::isfinite(dt_s) && dt_s > 0.0) ? dt_s : 0.0;
  const double chord = std::max(zip.chordLength(), kMinZiplineChordM);
  const double hang = std::isfinite(hang_offset_y_m) ? hang_offset_y_m : 0.0;

  const double delta_t = (speed * dt) / chord;
  const double t0 = clampValue(current_t, 0.0, 1.0);
  const double raw_t = t0 + dir_sign * delta_t;

  out.finished = reverse ? (raw_t <= 0.0) : (raw_t >= 1.0);
  out.progress_t = clampValue(raw_t, 0.0, 1.0);

  const Vector3 cable = zip.samplePoint(out.progress_t);
  out.position = Vector3{cable.x, cable.y - hang, cable.z};
  out.velocity = zip.tangent(out.progress_t) * (dir_sign * speed);
  return out;
}

// ---------------------------------------------------------------------------
// VerticalTraversalGraph
// ---------------------------------------------------------------------------

void VerticalTraversalGraph::clear() {
  next_ladder_id_ = 1;
  next_zipline_id_ = 1;
  ladders_.clear();
  ziplines_.clear();
}

std::uint32_t VerticalTraversalGraph::addLadder(const LadderVolume& ladder) {
  LadderVolume stored = ladder;
  if (stored.id == 0) {
    stored.id = next_ladder_id_++;
  } else if (stored.id >= next_ladder_id_) {
    next_ladder_id_ = stored.id + 1;
  }
  ladders_.push_back(stored);
  return stored.id;
}

std::uint32_t VerticalTraversalGraph::addZipline(const ZiplineTrack& zipline) {
  ZiplineTrack stored = zipline;
  if (stored.id == 0) {
    stored.id = next_zipline_id_++;
  } else if (stored.id >= next_zipline_id_) {
    next_zipline_id_ = stored.id + 1;
  }
  ziplines_.push_back(stored);
  return stored.id;
}

const LadderVolume* VerticalTraversalGraph::findLadder(std::uint32_t id) const noexcept {
  if (id == 0) {
    return nullptr;
  }
  for (const LadderVolume& ladder : ladders_) {
    if (ladder.id == id) {
      return &ladder;
    }
  }
  return nullptr;
}

const ZiplineTrack* VerticalTraversalGraph::findZipline(std::uint32_t id) const noexcept {
  if (id == 0) {
    return nullptr;
  }
  for (const ZiplineTrack& zipline : ziplines_) {
    if (zipline.id == id) {
      return &zipline;
    }
  }
  return nullptr;
}

const LadderVolume* VerticalTraversalGraph::findNearestAttachableLadder(
    const Vector3& pos,
    double* out_initial_t) const noexcept {
  if (out_initial_t != nullptr) {
    *out_initial_t = 0.0;
  }
  if (!isFiniteVector(pos)) {
    return nullptr;
  }

  const LadderVolume* best = nullptr;
  double best_t = 0.0;
  double best_dist_sq = 0.0;

  for (const LadderVolume& ladder : ladders_) {
    double candidate_t = 0.0;
    if (!ladder.canAttach(pos, &candidate_t)) {
      continue;
    }
    // Rank by the climber's own attach pose so a ladder whose bottom is behind
    // the query still loses to one the body is actually standing in front of.
    const Vector3 pose = ladder.sampleClimberPos(candidate_t, kDefaultStandoffM);
    const double dist_sq = pos.distanceToSquared(pose);
    if (best == nullptr || dist_sq < best_dist_sq) {
      best = &ladder;
      best_t = candidate_t;
      best_dist_sq = dist_sq;
    }
  }

  if (best != nullptr && out_initial_t != nullptr) {
    *out_initial_t = best_t;
  }
  return best;
}

const ZiplineTrack* VerticalTraversalGraph::findNearestAttachableZipline(
    const Vector3& pos,
    bool bidirectional,
    bool* out_reverse) const noexcept {
  if (out_reverse != nullptr) {
    *out_reverse = false;
  }
  if (!isFiniteVector(pos)) {
    return nullptr;
  }

  const ZiplineTrack* best = nullptr;
  bool best_reverse = false;
  double best_dist_sq = 0.0;

  for (const ZiplineTrack& zipline : ziplines_) {
    bool candidate_reverse = false;
    if (!zipline.canAttach(pos, bidirectional, &candidate_reverse)) {
      continue;
    }
    const Vector3 anchor = candidate_reverse ? zipline.end_pos : zipline.start_pos;
    const double dist_sq = pos.distanceToSquared(anchor);
    if (best == nullptr || dist_sq < best_dist_sq) {
      best = &zipline;
      best_reverse = candidate_reverse;
      best_dist_sq = dist_sq;
    }
  }

  if (best != nullptr && out_reverse != nullptr) {
    *out_reverse = best_reverse;
  }
  return best;
}

}  // namespace fs::spatial
