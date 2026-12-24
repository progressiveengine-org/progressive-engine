// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic Dynamic Weather & Thunderstorm system (pe_engine).
 */
#include "engine/weather.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace fs::env {

namespace {

constexpr size_t kRainDropCount = 420u;
constexpr double kBoxExtentXZ = 14.0;
constexpr double kBoxMinY = -4.0;
constexpr double kBoxMaxY = 14.0;
constexpr double kBaseRainOpacity = 0.42;
constexpr double kSpeedOfSoundMps = 343.0;

constexpr double clampUnit(double v) noexcept {
  if (v <= 0.0) return 0.0;
  if (v >= 1.0) return 1.0;
  return v;
}

double wrapRange(double val, double lo, double hi) noexcept {
  const double span = hi - lo;
  double w = std::fmod(val - lo, span);
  if (w < 0.0) w += span;
  return lo + w;
}

}  // namespace

DynamicWeather::DynamicWeather() {
  drops_.resize(kRainDropCount);
  for (RainDrop& d : drops_) {
    d.offset.set(-kBoxExtentXZ + nextUniform01() * (kBoxExtentXZ * 2.0),
                 kBoxMinY + nextUniform01() * (kBoxMaxY - kBoxMinY),
                 -kBoxExtentXZ + nextUniform01() * (kBoxExtentXZ * 2.0));
    d.speed_mps = 16.0 + nextUniform01() * 8.0;
    d.length_m = 0.42 + nextUniform01() * 0.36;
  }
  line_pos_.reserve(kRainDropCount * 6u);

  GeometryPtr geo = make<BufferGeometry>();
  geo->name = "pe_weather_rain_geometry";
  AttrPtr pos = attr(std::vector<float>{}, 3);
  pos->setDynamic();
  geo->setAttribute("position", pos);
  geo->setDrawRange(0, 0);

  MaterialParams params;
  params.color = Color(0xB8CFE8);
  params.transparent = true;
  params.opacity = kBaseRainOpacity;
  params.depthWrite = false;
  params.fog = false;
  params.toneMapped = false;
  MaterialPtr mat = lineBasic(params);
  mat->name = "pe_weather_rain_material";

  rain_lines_ = make<LineSegments>(geo, mat);
  rain_lines_->name = "pe_weather_rain_lines";
  rain_lines_->frustumCulled = false;
  rain_lines_->renderOrder = 910;
  rain_lines_->visible = false;

  // Initialize to Clear preset values while keeping base material opacity intact.
  preset_ = WeatherPreset::Clear;
  rain_intensity_ = 0.0;
  fog_scale_ = 1.0;
  visibility_penalty_ = 0.0;
  wind_mps_.set(1.0, 0.0, 0.5);
}

void DynamicWeather::attachToScene(const std::shared_ptr<Scene>& scene) {
  if (!scene || !rain_lines_) return;
  if (rain_lines_->parent != scene.get()) {
    scene->add(rain_lines_);
  }
}

void DynamicWeather::setPreset(WeatherPreset preset) {
  preset_ = preset;
  switch (preset_) {
    case WeatherPreset::Clear:
      rain_intensity_ = 0.0;
      fog_scale_ = 1.0;
      visibility_penalty_ = 0.0;
      wind_mps_.set(1.0, 0.0, 0.5);
      break;
    case WeatherPreset::Overcast:
      rain_intensity_ = 0.0;
      fog_scale_ = 0.80;
      visibility_penalty_ = 0.12;
      wind_mps_.set(2.5, 0.0, 1.2);
      break;
    case WeatherPreset::Fog:
      rain_intensity_ = 0.0;
      fog_scale_ = 0.28;
      visibility_penalty_ = 0.45;
      wind_mps_.set(0.8, 0.0, 0.4);
      break;
    case WeatherPreset::Rain:
      rain_intensity_ = 0.65;
      fog_scale_ = 0.55;
      visibility_penalty_ = 0.28;
      wind_mps_.set(3.8, 0.0, 2.0);
      break;
    case WeatherPreset::Storm:
      rain_intensity_ = 1.0;
      fog_scale_ = 0.38;
      visibility_penalty_ = 0.42;
      wind_mps_.set(7.2, 0.0, 3.8);
      next_lightning_s_ = 2.5;
      pending_thunder_delay_s_ = -1.0;
      pending_thunder_dist_m_ = 0.0;
      break;
  }

  if (rain_lines_) {
    rain_lines_->visible = (rain_intensity_ > 0.01);
    if (rain_lines_->material) {
      rain_lines_->material->opacity = kBaseRainOpacity * rain_intensity_;
    }
  }
}

void DynamicWeather::cyclePreset() {
  const int next_idx = (static_cast<int>(preset_) + 1) % 5;
  setPreset(static_cast<WeatherPreset>(next_idx));
}

const char* DynamicWeather::presetName() const noexcept {
  switch (preset_) {
    case WeatherPreset::Clear:
      return "CLEAR";
    case WeatherPreset::Overcast:
      return "OVERCAST";
    case WeatherPreset::Fog:
      return "FOG";
    case WeatherPreset::Rain:
      return "RAIN";
    case WeatherPreset::Storm:
      return "STORM";
  }
  return "CLEAR";
}

void DynamicWeather::update(double dt_s,
                            const Camera& camera,
                            DayNightSky* sky,
                            WeatherAudioEvent* out_audio) {
  double dt = 0.0;
  if (std::isfinite(dt_s) && dt_s > 0.0) {
    dt = std::min(dt_s, 0.25);
  }

  if (out_audio != nullptr) {
    *out_audio = WeatherAudioEvent{};
  }

  // Smoothly decay lightning flash brightness.
  lightning_alpha_ = std::max(0.0, lightning_alpha_ - dt * 3.8);

  if (preset_ == WeatherPreset::Storm) {
    // Deliver any pending thunder after its speed-of-sound propagation delay.
    if (pending_thunder_delay_s_ > 0.0) {
      pending_thunder_delay_s_ -= dt;
      if (pending_thunder_delay_s_ <= 0.0) {
        if (out_audio != nullptr) {
          out_audio->thunder_now = true;
          out_audio->lightning_distance_m = pending_thunder_dist_m_;
          out_audio->intensity =
              std::clamp(1.0 - pending_thunder_dist_m_ / 1400.0, 0.25, 1.0);
        }
        pending_thunder_delay_s_ = -1.0;
      }
    }

    // Trigger periodic lightning flashes in storm mode.
    next_lightning_s_ -= dt;
    if (next_lightning_s_ <= 0.0) {
      lightning_alpha_ = 1.0;
      pending_thunder_dist_m_ = 180.0 + nextUniform01() * 850.0;
      pending_thunder_delay_s_ = pending_thunder_dist_m_ / kSpeedOfSoundMps;
      if (out_audio != nullptr) {
        out_audio->lightning_flash_now = true;
        out_audio->lightning_distance_m = pending_thunder_dist_m_;
      }
      next_lightning_s_ = 4.5 + nextUniform01() * 5.5;
    }
  }

  // Modulate sky fog density and temporary hemisphere flash brightness.
  if (sky != nullptr) {
    if (sky->fog) {
      if (!base_fog_captured_) {
        if (std::isfinite(sky->fog->near) && sky->fog->near > 0.0) {
          base_fog_near_ = sky->fog->near;
        }
        if (std::isfinite(sky->fog->far) && sky->fog->far > 0.0) {
          base_fog_far_ = sky->fog->far;
        }
        base_fog_captured_ = true;
      }
      sky->fog->near = std::max(4.0, base_fog_near_ * fog_scale_);
      sky->fog->far = std::max(18.0, base_fog_far_ * fog_scale_);
    }
    if (sky->hemi) {
      const double darkness = clampUnit(sky->darkness());
      const double base_hemi = 0.24 + 0.96 * (1.0 - darkness);
      const double flash_boost = (lightning_alpha_ > 0.01) ? (lightning_alpha_ * 2.4) : 0.0;
      sky->hemi->intensity = base_hemi + flash_boost;
    }
  }

  // Animate camera-following rain streaks.
  if (rain_intensity_ <= 0.01) {
    if (rain_lines_) rain_lines_->visible = false;
    return;
  }

  const size_t active_count =
      std::min(drops_.size(), static_cast<size_t>(drops_.size() * rain_intensity_));
  if (active_count == 0u) {
    if (rain_lines_) rain_lines_->visible = false;
    return;
  }

  const double cam_x = std::isfinite(camera.position.x) ? camera.position.x : 0.0;
  const double cam_y = std::isfinite(camera.position.y) ? camera.position.y : 0.0;
  const double cam_z = std::isfinite(camera.position.z) ? camera.position.z : 0.0;

  line_pos_.resize(active_count * 6u);
  size_t out_idx = 0;
  for (size_t i = 0; i < drops_.size(); ++i) {
    RainDrop& d = drops_[i];
    const double vx = wind_mps_.x;
    const double vy = -d.speed_mps;
    const double vz = wind_mps_.z;

    if (dt > 0.0) {
      d.offset.x = wrapRange(d.offset.x + vx * dt, -kBoxExtentXZ, kBoxExtentXZ);
      d.offset.y = wrapRange(d.offset.y + vy * dt, kBoxMinY, kBoxMaxY);
      d.offset.z = wrapRange(d.offset.z + vz * dt, -kBoxExtentXZ, kBoxExtentXZ);
    }

    if (i >= active_count) continue;

    const double speed = std::sqrt(vx * vx + vy * vy + vz * vz);
    double dir_x = 0.0;
    double dir_y = -1.0;
    double dir_z = 0.0;
    if (speed > 1e-6) {
      const double inv = 1.0 / speed;
      dir_x = vx * inv;
      dir_y = vy * inv;
      dir_z = vz * inv;
    }

    const double px = cam_x + d.offset.x;
    const double py = cam_y + d.offset.y;
    const double pz = cam_z + d.offset.z;
    const double qx = px - dir_x * d.length_m;
    const double qy = py - dir_y * d.length_m;
    const double qz = pz - dir_z * d.length_m;

    line_pos_[out_idx++] = static_cast<float>(px);
    line_pos_[out_idx++] = static_cast<float>(py);
    line_pos_[out_idx++] = static_cast<float>(pz);
    line_pos_[out_idx++] = static_cast<float>(qx);
    line_pos_[out_idx++] = static_cast<float>(qy);
    line_pos_[out_idx++] = static_cast<float>(qz);
  }

  if (rain_lines_ && rain_lines_->geometry) {
    if (const AttrPtr pos_attr = rain_lines_->geometry->getAttribute("position")) {
      pos_attr->f32 = line_pos_;
      pos_attr->needsUpdate();
      const size_t vert_count = pos_attr->count();
      rain_lines_->geometry->setDrawRange(0, static_cast<int>(vert_count));
      rain_lines_->geometry->computeBoundingSphere();
    }
    rain_lines_->visible = true;
  }
}

double DynamicWeather::nextUniform01() noexcept {
  std::uint64_t x = rng_state_;
  if (x == 0u) {
    x = 0x51A7F00DCAFE1234ULL;
  }
  x ^= x >> 12;
  x ^= x << 25;
  x ^= x >> 27;
  rng_state_ = x;
  const std::uint64_t bits = x * 0x2545F4914F6CDD1DULL;
  return static_cast<double>(bits >> 11) * (1.0 / 9007199254740992.0);
}

}  // namespace fs::env
