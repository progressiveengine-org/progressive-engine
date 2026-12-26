// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 3.1.9: Obstacle-aware showcase camera for the main menu (`Game::menuShow`).
 *
 * Replaces blind 360-degree orbiting (which routinely clipped through station buildings,
 * canopies, and trees around trams at Baunatal ZOB and narrow streets) with a 3D
 * clearance & multi-anchor sightline planner:
 *  - Evaluates extruded building polygons (`Footprints`), custom 3D landmark walls/canopies,
 *    and stock + Poly Haven tree canopies.
 *  - Checks both camera-sphere clearance and unobstructed sightlines to the vehicle's
 *    key anchors (front, center, rear — keeping full-length trams clearly framed).
 *  - Smoothly orbits 360 degrees when open space allows, or gracefully sweeps back and forth
 *    across the widest unobstructed scenic arc (biased toward hero 3/4 front angles) when
 *    buildings or trees block part of the surroundings.
 */
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <vector>

#include "engine/engine.h"

namespace fs {

/** 3D obstacle snapshot collected around the menu showcase vehicle. */
struct MenuCamObstacles {
  struct BuildingPrism {
    /** flat x,z polygon ring vertices */
    std::vector<double> ring;
    double minX = 0, minZ = 0, maxX = 0, maxZ = 0;
    double baseY = 0;
    double topY = 0;
  };
  struct WallSeg {
    double x1 = 0, z1 = 0, x2 = 0, z2 = 0;
    double y0 = -1e5, y1 = 1e5;
  };
  struct TreeVol {
    double x = 0, baseY = 0, z = 0;
    double topY = 0;
    double crownR = 2.5;
  };

  std::vector<BuildingPrism> buildings;
  std::vector<WallSeg> walls;
  std::vector<TreeVol> trees;
  /** Optional ground elevation query (returns NaN if unavailable). */
  std::function<double(double x, double z)> terrainY;

  bool empty() const { return buildings.empty() && walls.empty() && trees.empty(); }
};

/** Vehicle pose & anchor points the showcase camera wants to keep unobstructed in frame. */
struct MenuCamTarget {
  Vector3 center;
  /** Key points along the vehicle (e.g. front, middle, rear of a tram consist). */
  std::vector<Vector3> anchors;
  /** Vehicle heading yaw (radians; 0 faces -Z, matching DriveSim vehicle/rail yaw). */
  double yaw = 0.0;
  /** Preferred horizontal orbit distance (m). */
  double dist = 10.0;
  /** Preferred camera elevation above `center.y` (m). */
  double rise = 3.0;
  /** Look-at vertical offset relative to `center.y` (m). */
  double aimOffsetY = 0.0;
  /** Desired vertical field of view (degrees). */
  double fov = 50.0;
};

/** Resulting camera pose for one menu frame. */
struct MenuCamPose {
  Vector3 position;
  Vector3 lookAt;
  double fov = 50.0;
  /** True when the camera chose a bounded scenic sweep arc rather than full 360-degree rotation. */
  bool boundedArc = false;
  /** Active clear-arc span in radians (2*pi when full 360-degree orbit is clear). */
  double clearSpanRad = 6.283185307179586;
  /** Visibility score [0..1] of the chosen pose against `obstacles`. */
  double visibility = 1.0;
};

/**
 * Stateful, obstacle-aware showcase camera planner & smoother.
 * Call `reset()` whenever the showcased vehicle or location changes, `planArc(...)`
 * whenever surrounding obstacles update, and `evaluate(time, dt, target, obs)` per frame.
 */
class SmartMenuCam {
 public:
  static constexpr int NUM_SAMPLES = 72;  // 5-degree azimuth steps

  /** Reset planned arc and smoothing state (e.g. when switching vehicle or spawn). */
  void reset();

  /** True if point `(x, y, z)` penetrates any building, wall, tree canopy, or ground clearance. */
  static bool pointBlocked(double x, double y, double z, const MenuCamObstacles& obs, double margin = 1.5);

  /**
   * Estimate how cleanly `camPos` sees `anchor` (1.0 = completely unobstructed, 0.0 = blocked by wall/building/tree).
   */
  static double sightlineScore(const Vector3& camPos, const Vector3& anchor, const MenuCamObstacles& obs);

  /** Re-analyze all 72 azimuth directions around `target` and pick either full 360° orbit or best scenic clear arc. */
  void analyze(const MenuCamTarget& target, const MenuCamObstacles& obs, double nowTime);

  /** Compute smoothed, obstacle-safe camera pose at `time` (seconds) with frame step `dt`. */
  MenuCamPose update(double time, double dt, const MenuCamTarget& target, const MenuCamObstacles& obs, double orbitSpeed = 0.09);

  bool analyzed() const { return analyzed_; }
  bool boundedArc() const { return boundedArc_; }
  double clearSpanRad() const { return clearSpanRad_; }

 private:
  struct Sample {
    double score = 1.0;       // combined clearance + visibility [0..1]
    double vis = 1.0;         // pure sightline visibility [0..1]
    double dist = 10.0;       // best collision-free distance at this azimuth
    double rise = 3.0;        // best collision-free rise at this azimuth
    bool clear = true;
  };

  bool analyzed_ = false;
  bool boundedArc_ = false;
  double arcStart_ = 0.0;
  double arcEnd_ = 6.283185307179586;
  double clearSpanRad_ = 6.283185307179586;
  double startAngle_ = 0.6;
  double sweepOriginTime_ = 0.0;
  double sweepInitPhase_ = 0.0;
  std::array<Sample, NUM_SAMPLES> ring_{};

  bool hasSmoothed_ = false;
  Vector3 smoothPos_;
  Vector3 smoothLook_;
  double smoothFov_ = 50.0;

  Sample sampleRing(double angle) const;
};

}  // namespace fs
