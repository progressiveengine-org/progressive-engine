// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic Dynamic Weather & Thunderstorm system (`pe_engine`) layering cleanly
 * over `fs::env::DayNightSky` for shared reuse across DriveSim, shooters, and
 * open-world apps (Native GLES 3.2 + WebAssembly WebGL 2).
 *
 * Provides animated camera-following rain streaks, fog density modulation,
 * storm lightning flashes, and speed-of-sound delayed thunder triggers.
 */
#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "engine/atmosphere.h"
#include "engine/engine.h"

namespace fs::env {

enum class WeatherPreset : int {
  Clear = 0,
  Overcast = 1,
  Fog = 2,
  Rain = 3,
  Storm = 4,
};

struct WeatherAudioEvent {
  bool lightning_flash_now = false;
  bool thunder_now = false;
  double lightning_distance_m = 0.0;
  double intensity = 0.0;
};

class DynamicWeather {
 public:
  DynamicWeather();

  /** Attaches the raindrop streak mesh cleanly to `scene` (safe no-op if null). */
  void attachToScene(const std::shared_ptr<Scene>& scene);

  void setPreset(WeatherPreset preset);
  void cyclePreset();

  /**
   * Advances rain streak animation, modulates `sky` fog/light during storms,
   * and triggers lightning flashes + speed-of-sound delayed thunder events.
   */
  void update(double dt_s,
              const Camera& camera,
              DayNightSky* sky = nullptr,
              WeatherAudioEvent* out_audio = nullptr);

  [[nodiscard]] WeatherPreset preset() const noexcept { return preset_; }
  [[nodiscard]] const char* presetName() const noexcept;
  [[nodiscard]] double rainIntensity() const noexcept { return rain_intensity_; }
  [[nodiscard]] double fogDensityScale() const noexcept { return fog_scale_; }
  [[nodiscard]] double lightningFlashAlpha() const noexcept { return lightning_alpha_; }
  [[nodiscard]] double visibilityPenalty() const noexcept { return visibility_penalty_; }
  [[nodiscard]] bool isRainVisible() const noexcept {
    return rain_lines_ != nullptr && rain_lines_->visible;
  }

 private:
  struct RainDrop {
    Vector3 offset{};  // local offset in [-box, +box] around camera
    double speed_mps = 18.0;
    double length_m = 0.55;
  };

  WeatherPreset preset_ = WeatherPreset::Clear;
  double rain_intensity_ = 0.0;
  double fog_scale_ = 1.0;
  double visibility_penalty_ = 0.0;  // [0 clear .. 0.55 dense fog/storm]
  double base_fog_near_ = 32.0;
  double base_fog_far_ = 160.0;
  bool base_fog_captured_ = false;

  double lightning_alpha_ = 0.0;
  double next_lightning_s_ = 6.0;
  double pending_thunder_delay_s_ = -1.0;
  double pending_thunder_dist_m_ = 0.0;
  std::uint64_t rng_state_ = 0x51A7F00DCAFE1234ULL;

  Vector3 wind_mps_{1.8, 0.0, 0.9};
  std::vector<RainDrop> drops_;
  std::vector<float> line_pos_;
  std::shared_ptr<LineSegments> rain_lines_;

  double nextUniform01() noexcept;
};

}  // namespace fs::env
