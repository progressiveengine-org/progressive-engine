// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic 3D Vertical Traversal Primitives (`pe_spatial`) for ladders,
 * fast-ropes, and sagged tactical ziplines across multi-story buildings.
 *
 * Strictly additive and independent of any specific game or character physics:
 * any Progressive Engine project (DriveSim, BodySim, Shooter) can register
 * `LadderVolume` and `ZiplineTrack` segments, query nearest attach candidates,
 * and evaluate smooth parametric climb or catenary-sagged zipline kinematics.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "engine/math.h"

namespace fs::spatial {

struct LadderVolume {
  std::uint32_t id = 0;
  Vector3 bottom_pos{};
  double height_m = 4.0;
  Vector3 facing_normal{0.0, 0.0, 1.0};  // unit horizontal normal pointing toward climber
  double width_m = 0.72;
  double climb_speed_mps = 3.2;
  double attach_radius_m = 1.45;

  [[nodiscard]] Vector3 topPos() const noexcept {
    return {bottom_pos.x, bottom_pos.y + height_m, bottom_pos.z};
  }

  /** World position of the climber at normalized rung progress `t` in [0, 1]. */
  [[nodiscard]] Vector3 sampleClimberPos(double t, double standoff_m = 0.42) const noexcept;

  /** Returns true when `pos` is close enough to attach at bottom, middle, or top lip. */
  [[nodiscard]] bool canAttach(const Vector3& pos, double* out_initial_t = nullptr) const noexcept;
};

struct ZiplineTrack {
  std::uint32_t id = 0;
  Vector3 start_pos{};
  Vector3 end_pos{};
  double speed_mps = 12.5;
  double sag_m = 0.55;  // downward parabolic sag at midpoint t = 0.5
  double attach_radius_m = 2.0;

  [[nodiscard]] double horizontalLength() const noexcept;
  [[nodiscard]] double chordLength() const noexcept;

  /** World point on the sagged cable for parametric `t` in [0, 1]. */
  [[nodiscard]] Vector3 samplePoint(double t) const noexcept;

  /** Unit tangent along travel direction (start -> end) at `t` in [0, 1]. */
  [[nodiscard]] Vector3 tangent(double t) const noexcept;

  /** Returns true when `pos` is within attach radius of the start anchor (or end if bidirectional). */
  [[nodiscard]] bool canAttach(const Vector3& pos,
                               bool bidirectional = false,
                               bool* out_reverse = nullptr) const noexcept;
};

struct LadderStepOutput {
  Vector3 position{};
  double progress_t = 0.0;
  bool reached_top = false;
  bool reached_bottom = false;
};

struct ZiplineStepOutput {
  Vector3 position{};
  Vector3 velocity{};
  double progress_t = 0.0;
  bool finished = false;
};

/** Advances a climber along `ladder` with normalized `vertical_input` in [-1, +1]. */
[[nodiscard]] LadderStepOutput stepLadderClimb(const LadderVolume& ladder,
                                               double current_t,
                                               double vertical_input,
                                               double dt_s,
                                               double standoff_m = 0.42) noexcept;

/** Advances a rider along `zip` with optional `reverse` traversal and hang offset. */
[[nodiscard]] ZiplineStepOutput stepZiplineRide(const ZiplineTrack& zip,
                                                double current_t,
                                                bool reverse,
                                                double dt_s,
                                                double hang_offset_y_m = 1.68) noexcept;

/**
 * Spatial registry storing ladders and ziplines for a multi-story building or
 * open-world chunk and performing fast nearest-attach queries.
 */
class VerticalTraversalGraph {
 public:
  void clear();

  std::uint32_t addLadder(const LadderVolume& ladder);
  std::uint32_t addZipline(const ZiplineTrack& zipline);

  [[nodiscard]] const LadderVolume* findLadder(std::uint32_t id) const noexcept;
  [[nodiscard]] const ZiplineTrack* findZipline(std::uint32_t id) const noexcept;

  [[nodiscard]] const LadderVolume* findNearestAttachableLadder(
      const Vector3& pos,
      double* out_initial_t = nullptr) const noexcept;

  [[nodiscard]] const ZiplineTrack* findNearestAttachableZipline(
      const Vector3& pos,
      bool bidirectional = false,
      bool* out_reverse = nullptr) const noexcept;

  [[nodiscard]] const std::vector<LadderVolume>& ladders() const noexcept { return ladders_; }
  [[nodiscard]] const std::vector<ZiplineTrack>& ziplines() const noexcept { return ziplines_; }

 private:
  std::uint32_t next_ladder_id_ = 1;
  std::uint32_t next_zipline_id_ = 1;
  std::vector<LadderVolume> ladders_;
  std::vector<ZiplineTrack> ziplines_;
};

}  // namespace fs::spatial
