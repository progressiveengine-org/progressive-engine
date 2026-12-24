// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Acoustic Environment & Combat Audio 2.0 extension for `pe_audio`.
 *
 * Provides:
 * - Indoor concrete parking garage vs open rooftop reverb classification & live tuning
 * - Segment-vs-door acoustic occlusion attenuation when closed doors sit between source and listener
 * - Surface-specific procedural footsteps (concrete, metal, glass, wet rain puddle, wood)
 * - Tactical squad radio PTT click/squelch, security camera alert chirp, and turret burst clips
 */
#pragma once

#include <cstdint>
#include <vector>

#include "audio/spatial3d.h"
#include "engine/math/linear.h"

namespace fs::audio {

enum class AcousticZoneKind : std::uint8_t {
  OpenAir = 0,
  ConcreteGarage = 1,
  SteelCorridor = 2,
  TightRoom = 3,
};

struct AcousticZoneProfile {
  AcousticZoneKind kind = AcousticZoneKind::OpenAir;
  const char* label = "OPEN ROOFTOP";
  double indoor_factor = 0.08;      // [0..1] passed to SpatialSourceParams::indoorFactor
  double delay_left_s = 0.014;      // [0.005..0.22]
  double delay_right_s = 0.022;     // [0.005..0.22]
  double filter_hz = 1900.0;        // reverb return LPF cutoff
  double return_gain = 0.12;        // reverb bus return gain
};

struct AcousticDoorObstacle {
  Vector3 hinge_pos{0, 0, 0};
  Vector3 half_extents{0.62, 1.15, 0.08};
  double yaw_rad = 0.0;
  double open_ratio = 0.0;  // 0 = fully closed (max occlusion), 1 = fully open (no occlusion)
};

enum class FootstepSurface : std::uint8_t {
  Concrete = 0,
  Metal = 1,
  Glass = 2,
  WetPuddle = 3,
  Wood = 4,
};

/** Returns canonical reverb/delay tuning for `kind`. */
[[nodiscard]] AcousticZoneProfile presetAcousticZone(AcousticZoneKind kind) noexcept;

/**
 * Classifies the listener's live acoustic environment from overhead ceiling hit
 * (`has_roof`, `roof_clearance_m`) and lateral wall proximity (`nearby_wall_hits` in 0..4).
 */
[[nodiscard]] AcousticZoneProfile classifyAcousticEnvironment(bool has_roof,
                                                              double roof_clearance_m,
                                                              int nearby_wall_hits) noexcept;

/**
 * Computes extra acoustic occlusion in [0, 0.78] caused by closed or partially closed
 * doors intersecting the straight 3D segment from `source_pos` to `listener_pos`.
 */
[[nodiscard]] double evaluateDoorAcousticOcclusion(
    const Vector3& source_pos,
    const Vector3& listener_pos,
    const std::vector<AcousticDoorObstacle>& doors) noexcept;

/** Applies `profile` directly onto an initialized `SpatialAudioEngine` reverb bus. */
void applyAcousticZoneToEngine(SpatialAudioEngine& engine,
                               const AcousticZoneProfile& profile);

/** Surface-specific procedural footstep clip name matching `registerExtendedCombatClips`. */
[[nodiscard]] const char* footstepClipName(FootstepSurface surface) noexcept;

/** Procedural PCM synthesizers (clean-room, deterministic, zero external assets). */
AudioBuffer synthesizeFootstepClip(AudioContext& ctx, FootstepSurface surface);
AudioBuffer synthesizeRadioClickClip(AudioContext& ctx, bool closing_squelch);
AudioBuffer synthesizeAlertChirpClip(AudioContext& ctx);
AudioBuffer synthesizeTurretShotClip(AudioContext& ctx);

/**
 * Registers all extended Combat Audio 2.0 clips on `engine`:
 *   "footstep_concrete", "footstep_metal", "footstep_glass", "footstep_wet", "footstep_wood",
 *   "radio_ptt_open", "radio_ptt_close", "camera_alert", "turret_fire"
 */
void registerExtendedCombatClips(SpatialAudioEngine& engine);

}  // namespace fs::audio
