// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic atmospheric Day/Night sky dome and directional spotlight/volumetric
 * beam rig (`pe_engine`) graduated from DriveSim's sky & headlamp renderer.
 *
 * Designed for shared reuse across driving simulators, shooters, and open-world
 * games (Native GLES 3.2 + WebAssembly WebGL 2).
 */
#pragma once

#include <memory>

#include "engine/engine.h"

namespace fs::env {

enum class TimePreset : int {
  Dawn = 0,   // 06:10
  Noon = 1,   // 13:30
  Dusk = 2,   // 19:20
  Night = 3,  // 23:15
};

/**
 * Arcade + physical Day/Night sky dome, sun directional light, hemisphere
 * ambient bounce, and matching linear distance fog.
 */
class DayNightSky {
 public:
  std::shared_ptr<Mesh> dome;
  LightPtr sun;
  LightPtr hemi;
  std::shared_ptr<Fog> fog;

  UniformPtr uSunDir;
  UniformPtr uZenith;
  UniformPtr uHorizon;
  UniformPtr uSunColor;

  DayNightSky();

  /** Attaches sky dome, sun, sun->target, hemi, and fog cleanly to `scene`. */
  void attachToScene(const std::shared_ptr<Scene>& scene,
                     double fog_near = 32.0,
                     double fog_far = 160.0);

  /** Sets sun elevation (deg above horizon) and compass azimuth (deg, 0=N, 90=E). */
  void setSun(double elevation_deg, double azimuth_deg);

  /** Sets arcade time of day in hours [0, 24) and updates sun/sky/fog colors. */
  void setTimeHours(double hours_0_24);

  /** Jumps to a curated time-of-day preset (Dawn, Noon, Dusk, Night). */
  void setPreset(TimePreset preset);

  /** Advances arcade clock by `dt_s * hours_per_second` (wrapping 0..24). */
  void advance(double dt_s, double hours_per_second = 0.08);

  /** Keeps dome centered on `camera` and texel-snapped sun shadow box on `focus`. */
  void follow(const Camera& camera, const Vector3& focus);

  [[nodiscard]] double timeHours() const noexcept { return time_hours_; }
  [[nodiscard]] double sunElevationDeg() const noexcept { return elevation_deg_; }
  [[nodiscard]] double sunAzimuthDeg() const noexcept { return azimuth_deg_; }
  /** Normalized night darkness in [0 (bright day), 1 (full night)]. */
  [[nodiscard]] double darkness() const noexcept { return darkness_; }

 private:
  double time_hours_ = 13.5;
  double elevation_deg_ = 52.0;
  double azimuth_deg_ = 215.0;
  double darkness_ = 0.0;
  Vector3 light_right_{};
  Vector3 light_up_{};
};

/**
 * Reusable directional SpotLight + subtle translucent volumetric cone beam rig
 * for weapon-mounted flashlights, vehicle headlamps, or guard searchlights.
 */
class BeamSpotlightRig {
 public:
  void attachToScene(const std::shared_ptr<Scene>& scene,
                     const Color& color = Color(0xFFF6E6),
                     double intensity = 4.5,
                     double distance_m = 42.0,
                     double angle_rad = 0.42,
                     double penumbra = 0.35);

  void setEnabled(bool enabled) noexcept;
  [[nodiscard]] bool isEnabled() const noexcept { return enabled_; }

  /** Updates spotlight world origin, forward direction, and volumetric haze cone. */
  void update(const Vector3& origin,
              const Vector3& forward_dir,
              double darkness = 0.5,
              double range_m = 42.0);

  [[nodiscard]] const LightPtr& spotLight() const noexcept { return spot_; }

 private:
  LightPtr spot_;
  std::shared_ptr<Mesh> cone_mesh_;
  bool enabled_ = false;
  double base_intensity_ = 4.5;
};

}  // namespace fs::env
