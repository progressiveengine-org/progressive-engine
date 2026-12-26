// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file camera.h
 * @brief Four-mode 3D world/scene editor camera (`top`, `orbit`, `fly`, `walk`),
 *        migrated from DriveSim (`src/editor/camera.h`) into Progressive Engine (`pe_worldedit`).
 *
 * Free of DOM and game-specific world types: numbers in, eye position and FOV out,
 * plus a direct adapter to position any `fs::Camera`.
 */
#pragma once

#include <functional>

#include "engine/engine.h"

namespace fs::worldedit {

class EditCamera {
 public:
  /** World-space focus point looked at (m). */
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  /** Orbit distance (m), heading yaw (rad, 0 = -Z/north), and pitch downward (rad, 0..pi/2). */
  double dist = 12.0;
  double yaw = 0.0;
  double pitch = 0.72;

  /** Mode flags matching DriveSim's editor camera (`top`, `orbit`, `fly`, `walk`). */
  bool top = false;
  bool fly = false;
  bool walk = false;

  /** Configurable distance bounds (defaults support both millimeter lab parts and multi-km maps). */
  double minDist = 0.15;
  double maxDist = 2000.0;

  static constexpr double kEyeHeight = 1.7;
  static constexpr double kDefaultMinDist = 4.0;
  static constexpr double kDefaultMaxDist = 1500.0;
  static constexpr double EYE_HEIGHT = kEyeHeight;
  static constexpr double MIN_DIST = kDefaultMinDist;
  static constexpr double MAX_DIST = kDefaultMaxDist;

  /** Active mode string: `"top"`, `"orbit"`, `"fly"`, or `"walk"`. */
  [[nodiscard]] const char* mode() const noexcept {
    return top ? "top" : (walk ? "walk" : (fly ? "fly" : "orbit"));
  }

  /** Switches camera mode preserving the eye position when entering `fly`/`walk`. */
  void setMode(const char* name);

  /** Places the eye explicitly at `(ex, ey, ez)` looking along `(yawTo, pitchDown)`. */
  void setEye(double ex, double ey, double ez, double yawTo, double pitchDown);

  /** Focuses `(px, py, pz)` from an initial eye `(ex, ey, ez)`. */
  void lookAt(double px, double py, double pz, double ex, double ey, double ez);

  /** Toggles top-down plan view. */
  void setTop(bool on);

  /** Drag delta normalized by viewport height: orbits in 3D, pans in top-down, looks around in fly/walk. */
  void drag(double dx, double dy, double aspect);

  /** Pans focus point across the horizontal ground plane. */
  void pan(double dx, double dy);

  /** Zooms orbit distance (`factor < 1` moves closer) or flies forward/backward in fly/walk mode. */
  void zoom(double factor);

  /** Twists yaw around focus (or around eye in fly/walk mode). */
  void turn(double angle);

  /** Clamps focus/eye elevation against an optional heightfield callback `ground(x, z)`. */
  void settle(const std::function<double(double x, double z)>& ground);

  /** Computes current world-space eye coordinates `(ex, ey, ez)`. */
  void eye(double& ex, double& ey, double& ez) const;

  /** Vertical field of view in degrees (`30` top, `60` fly/walk, `50` orbit). */
  [[nodiscard]] double fov() const noexcept {
    return top ? 30.0 : ((fly || walk) ? 60.0 : 50.0);
  }

  /** Applies current camera eye, lookAt target, FOV, and aspect ratio directly to an `fs::Camera`. */
  void applyTo(fs::Camera& cam, double aspect) const;

 private:
  [[nodiscard]] double pitchNow() const noexcept { return top ? 1.5533 : pitch; }
};

}  // namespace fs::worldedit
