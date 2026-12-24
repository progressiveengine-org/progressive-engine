// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Cross-platform 3D spatial audio engine layered cleanly on top of Progressive Engine's
 * Web Audio / native software mixer graph (`platform/audio.h`).
 *
 * Features:
 * - Right-handed Y-up 3D listener & moving voices (azimuth ILD pan, front/back & elevation
 *   pinna filtering, inverse/linear/exponential distance rolloff, Doppler pitch shift)
 * - Wall/cover acoustic occlusion (`occlusion` in [0, 1] -> dynamic LPF + attenuation)
 * - Indoor/outdoor early reflection reverb bus (`indoorFactor` in [0, 1])
 * - Optional speed-of-sound propagation delay (343 m/s) for distant gunfire & explosions
 * - Built-in procedural combat/game audio clip synthesizers + arbitrary WAV clip registry
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "audio/wavdec.h"
#include "engine/math/linear.h"
#include "platform/audio.h"

namespace fs::audio {

enum class DistanceModel : std::uint8_t {
  Inverse = 0,
  Linear = 1,
  Exponential = 2,
};

struct Listener3D {
  Vector3 position{0, 0, 0};
  Vector3 forward{0, 0, -1};
  Vector3 up{0, 1, 0};
  Vector3 velocity{0, 0, 0};
};

struct SpatialSourceParams {
  Vector3 position{0, 0, 0};
  Vector3 velocity{0, 0, 0};
  double gain = 1.0;
  double pitch = 1.0;
  double refDistance = 2.0;
  double maxDistance = 180.0;
  double rolloff = 1.0;
  DistanceModel distanceModel = DistanceModel::Inverse;
  /** Wall/cover acoustic occlusion in [0 (clear LOS), 1 (heavy wall)]. */
  double occlusion = 0.0;
  /** Room/corridor early-reflection send in [0 (open air), 1 (hard indoor hall)]. */
  double indoorFactor = 0.0;
  bool loop = false;
  bool enableDoppler = true;
  bool enableSpeedOfSoundDelay = false;
  double speedOfSoundMps = 343.0;
};

struct SpatialEvaluation {
  double distance = 0.0;
  double distanceGain = 1.0;
  double occlusionGain = 1.0;
  double finalGain = 1.0;
  double pan = 0.0;              // [-1 left, +1 right]
  double lowpassHz = 20000.0;    // Combined pinna (back/elevation) + wall occlusion LPF
  double playbackRate = 1.0;     // Pitch * Doppler ratio
  double propagationDelayS = 0.0;
  double reverbSendGain = 0.0;
};

using VoiceHandle = std::uint32_t;
inline constexpr VoiceHandle kInvalidVoice = 0;

/**
 * Pure math evaluator for 3D attenuation, stereo azimuth pan, pinna/occlusion LPF,
 * Doppler playback rate, propagation delay, and indoor reverb send.
 */
[[nodiscard]] SpatialEvaluation evaluateSpatial3D(const Listener3D& listener,
                                                  const SpatialSourceParams& source) noexcept;

enum class GunshotCaliber : std::uint8_t {
  Carbine556 = 0,
  Pistol9mm = 1,
  Dmr762 = 2,
};

enum class ImpactSurfaceKind : std::uint8_t {
  Concrete = 0,
  Wood = 1,
  Steel = 2,
  Glass = 3,
  Flesh = 4,
};

class SpatialAudioEngine {
 public:
  SpatialAudioEngine() = default;
  ~SpatialAudioEngine();

  SpatialAudioEngine(const SpatialAudioEngine&) = delete;
  SpatialAudioEngine& operator=(const SpatialAudioEngine&) = delete;

  /** Initializes with an existing AudioContext (or creates one if null). */
  bool init(AudioContext ctx = AudioContext());
  void shutdown();
  [[nodiscard]] bool initialized() const noexcept { return initialized_; }
  [[nodiscard]] AudioContext& context() noexcept { return ctx_; }

  void setMasterGain(double gain);
  /** Dynamically tunes the shared early-reflection reverb bus (e.g. concrete garage vs open rooftop). */
  void setReverbProfile(double delayLeftS, double delayRightS, double filterHz, double returnGain);
  void setListener(const Listener3D& listener);
  [[nodiscard]] const Listener3D& listener() const noexcept { return listener_; }

  /** Clip registry (supports decoded WAVs and procedural clips). */
  void registerClip(const std::string& name, AudioBuffer buffer);
  bool loadWavClip(const std::string& name,
                   const std::uint8_t* wavBytes,
                   std::size_t size,
                   std::string* why = nullptr);
  [[nodiscard]] bool hasClip(const std::string& name) const;
  [[nodiscard]] AudioBuffer getClip(const std::string& name) const;

  /** Registers built-in procedural combat/game clips (gunshots, bullet crack, explosion, impacts, dryfire, shell). */
  void registerDefaultCombatClips();

  VoiceHandle playBuffer3D(const AudioBuffer& buffer, const SpatialSourceParams& params);
  VoiceHandle playClip3D(const std::string& clipName, const SpatialSourceParams& params);

  bool updateVoice(VoiceHandle handle, const SpatialSourceParams& params);
  void stopVoice(VoiceHandle handle);
  void stopAll();

  /** Recomputes spatialization for all active voices against the current listener and prunes finished voices. */
  void updateAll();

  [[nodiscard]] std::size_t activeVoiceCount() const noexcept { return voices_.size(); }

 private:
  struct ActiveVoice {
    VoiceHandle handle = kInvalidVoice;
    SpatialSourceParams params{};
    AudioBufferSourceNode source;
    BiquadFilterNode filter;
    GainNode gain;
    StereoPannerNode panner;
    GainNode reverbSend;
    double endTimeS = 0.0;
    bool loop = false;
  };

  bool initialized_ = false;
  AudioContext ctx_;
  GainNode masterGain_;
  // Shared lightweight indoor early-reflection bus.
  GainNode reverbInput_;
  DelayNode reverbDelayL_;
  DelayNode reverbDelayR_;
  BiquadFilterNode reverbFilter_;
  GainNode reverbReturn_;

  Listener3D listener_{};
  VoiceHandle nextHandle_ = 1;
  std::unordered_map<std::string, AudioBuffer> clips_;
  std::vector<ActiveVoice> voices_;

  void applyVoiceEval(ActiveVoice& v, const SpatialEvaluation& ev, double nowS);
};

/** Procedural PCM buffer generators (clean-room, deterministic, zero external assets). */
AudioBuffer synthesizeGunshotClip(AudioContext& ctx, GunshotCaliber caliber);
AudioBuffer synthesizeSupersonicCrackClip(AudioContext& ctx);
AudioBuffer synthesizeExplosionClip(AudioContext& ctx);
AudioBuffer synthesizeImpactClip(AudioContext& ctx, ImpactSurfaceKind surface);
AudioBuffer synthesizeDryFireClip(AudioContext& ctx);
AudioBuffer synthesizeShellCasingClip(AudioContext& ctx);

}  // namespace fs::audio
