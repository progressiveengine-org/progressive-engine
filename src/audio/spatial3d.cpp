// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Cross-platform 3D spatial audio engine and procedural combat clip synthesizers.
 */
#include "audio/spatial3d.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fs::audio {

namespace {

constexpr double kTwoPi = 6.283185307179586476925286766559;
constexpr double kDefaultSampleRate = 48000.0;

Vector3 safeNormalize(const Vector3& v, const Vector3& fallback) {
  const double lenSq = v.lengthSq();
  if (!std::isfinite(lenSq) || lenSq < 1e-12) return fallback;
  const double inv = 1.0 / std::sqrt(lenSq);
  return Vector3(v.x * inv, v.y * inv, v.z * inv);
}

struct SplitMix64 {
  std::uint64_t state = 0;

  explicit SplitMix64(std::uint64_t seed) : state(seed) {}

  std::uint64_t nextU64() {
    std::uint64_t z = (state += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
  }

  double nextUnit() {
    return static_cast<double>(nextU64() >> 11) * (1.0 / 9007199254740992.0);
  }

  double nextBipolar() {
    return nextUnit() * 2.0 - 1.0;
  }
};

void normalizeClipSamples(std::vector<float>& samples, float peakTarget) {
  float peak = 0.0f;
  for (float& s : samples) {
    if (!std::isfinite(s)) s = 0.0f;
    peak = std::max(peak, std::fabs(s));
  }
  const float scale = peak > 1e-6f ? (peakTarget / peak) : 0.0f;
  for (float& s : samples) {
    s = std::clamp(s * scale, -0.95f, 0.95f);
  }
}

AudioBuffer uploadMonoClip(AudioContext& ctx, std::vector<float>& samples, int sampleRate) {
  normalizeClipSamples(samples, 0.90f);
  if (!ctx || samples.empty()) return AudioBuffer();
  AudioBuffer buf = ctx.createBuffer(1, static_cast<int>(samples.size()), static_cast<double>(sampleRate));
  if (buf) buf.copyToChannel(samples, 0, 0);
  return buf;
}

int resolveSampleRate(const AudioContext& ctx) {
  const double sr = ctx.sampleRate();
  if (std::isfinite(sr) && sr >= 8000.0 && sr <= 192000.0) {
    return static_cast<int>(sr);
  }
  return static_cast<int>(kDefaultSampleRate);
}

std::size_t frameCountForSeconds(int sampleRate, double seconds) {
  return static_cast<std::size_t>(std::ceil(static_cast<double>(sampleRate) * seconds));
}

}  // namespace

SpatialEvaluation evaluateSpatial3D(const Listener3D& listener,
                                    const SpatialSourceParams& source) noexcept {
  SpatialEvaluation ev{};

  const Vector3 fwd = safeNormalize(listener.forward, Vector3(0.0, 0.0, -1.0));
  Vector3 rawUp = safeNormalize(listener.up, Vector3(0.0, 1.0, 0.0));
  Vector3 rightRaw = fwd;
  rightRaw.cross(rawUp);
  if (rightRaw.lengthSq() < 1e-12) {
    rawUp = Vector3(0.0, 0.0, 1.0);
    rightRaw = fwd;
    rightRaw.cross(rawUp);
    if (rightRaw.lengthSq() < 1e-12) {
      rawUp = Vector3(1.0, 0.0, 0.0);
      rightRaw = fwd;
      rightRaw.cross(rawUp);
    }
  }
  const Vector3 right = safeNormalize(rightRaw, Vector3(1.0, 0.0, 0.0));
  Vector3 up = right;
  up.cross(fwd);
  up = safeNormalize(up, Vector3(0.0, 1.0, 0.0));

  const Vector3 rel = source.position - listener.position;
  const double d = rel.length();
  const double safeD = std::isfinite(d) ? std::max(0.0, d) : 0.0;
  const Vector3 toSourceDir = (safeD > 1e-6) ? (rel * (1.0 / safeD)) : fwd;

  const double ref = std::isfinite(source.refDistance) ? std::max(1e-4, source.refDistance) : 2.0;
  const double maxDist = std::isfinite(source.maxDistance) ? std::max(ref + 1e-4, source.maxDistance) : 180.0;
  const double rolloff = std::isfinite(source.rolloff) ? std::max(0.0, source.rolloff) : 1.0;

  double distanceGain = 1.0;
  switch (source.distanceModel) {
    case DistanceModel::Inverse: {
      const double denom = ref + rolloff * std::max(0.0, safeD - ref);
      distanceGain = ref / std::max(1e-9, denom);
      if (safeD > maxDist) {
        const double fadeSpan = std::max(1.0, 0.25 * maxDist);
        distanceGain *= std::clamp(1.0 - (safeD - maxDist) / fadeSpan, 0.0, 1.0);
      }
      break;
    }
    case DistanceModel::Linear: {
      const double span = std::max(1e-6, maxDist - ref);
      const double t = std::clamp((safeD - ref) / span, 0.0, 1.0);
      distanceGain = std::clamp(1.0 - rolloff * t, 0.0, 1.0);
      break;
    }
    case DistanceModel::Exponential: {
      distanceGain = std::pow(std::max(safeD, ref) / ref, -rolloff);
      break;
    }
  }
  if (!std::isfinite(distanceGain)) distanceGain = 0.0;
  distanceGain = std::clamp(distanceGain, 0.0, 1.0);

  const double rawPan = std::clamp(toSourceDir.dot(right), -1.0, 1.0);
  const double nearRadius = std::max(1e-4, 0.25 * ref);
  const double nearT = std::clamp(safeD / nearRadius, 0.0, 1.0);
  const double nearScale = nearT * nearT * (3.0 - 2.0 * nearT);
  const double pan = std::clamp(rawPan * nearScale, -1.0, 1.0);

  const double frontDot = std::clamp(toSourceDir.dot(fwd), -1.0, 1.0);
  const double upDot = std::clamp(toSourceDir.dot(up), -1.0, 1.0);
  const double backAmount = std::clamp(-frontDot, 0.0, 1.0);
  const double elevAmount = std::fabs(upDot);
  const double dirCutoff = 18000.0 * (1.0 - 0.64 * backAmount) * (1.0 - 0.10 * elevAmount);

  const double occ = std::isfinite(source.occlusion) ? std::clamp(source.occlusion, 0.0, 1.0) : 0.0;
  const double occCutoff = 18000.0 * std::pow(650.0 / 18000.0, occ);
  const double lowpassHz = std::clamp(std::min(dirCutoff, occCutoff), 200.0, 20000.0);

  const double occlusionGain = 1.0 - 0.80 * occ;
  const double baseGain = std::isfinite(source.gain) ? std::max(0.0, source.gain) : 0.0;
  const double finalGain = baseGain * distanceGain * occlusionGain;

  const double c = (std::isfinite(source.speedOfSoundMps) && source.speedOfSoundMps > 1.0)
                       ? source.speedOfSoundMps
                       : 343.0;
  const double vListenerToward = listener.velocity.dot(toSourceDir);
  const double vSourceAway = source.velocity.dot(toSourceDir);
  const double numer = std::max(0.1 * c, c + vListenerToward);
  const double denom = std::max(0.1 * c, c + vSourceAway);
  const double dopplerRatio = source.enableDoppler ? (numer / denom) : 1.0;
  const double pitch = (std::isfinite(source.pitch) && source.pitch > 0.0) ? source.pitch : 1.0;
  const double playbackRate = std::clamp(pitch * dopplerRatio, 0.5, 2.0);

  const double propagationDelayS = source.enableSpeedOfSoundDelay
                                       ? std::clamp(safeD / c, 0.0, 0.8)
                                       : 0.0;

  const double indoor = std::isfinite(source.indoorFactor)
                            ? std::clamp(source.indoorFactor, 0.0, 1.0)
                            : 0.0;
  const double reverbSendGain = indoor * distanceGain * (1.0 - 0.5 * occ) * 0.45;

  ev.distance = safeD;
  ev.distanceGain = distanceGain;
  ev.occlusionGain = occlusionGain;
  ev.finalGain = finalGain;
  ev.pan = pan;
  ev.lowpassHz = lowpassHz;
  ev.playbackRate = playbackRate;
  ev.propagationDelayS = propagationDelayS;
  ev.reverbSendGain = reverbSendGain;
  return ev;
}

SpatialAudioEngine::~SpatialAudioEngine() {
  shutdown();
}

bool SpatialAudioEngine::init(AudioContext ctx) {
  if (initialized_) shutdown();
  if (!ctx) ctx = AudioContext::create();
  if (!ctx) return false;
  ctx_ = ctx;
  listener_ = Listener3D{};
  nextHandle_ = 1;

  masterGain_ = ctx_.createGain();
  masterGain_.gain.value(1.0);
  masterGain_.connect(ctx_.destination());

  reverbInput_ = ctx_.createGain();
  reverbInput_.gain.value(1.0);
  reverbDelayL_ = ctx_.createDelay(0.25);
  reverbDelayL_.delayTime.value(0.019);
  reverbDelayR_ = ctx_.createDelay(0.25);
  reverbDelayR_.delayTime.value(0.031);
  reverbFilter_ = ctx_.createBiquadFilter();
  reverbFilter_.type("lowpass");
  reverbFilter_.frequency.value(2600.0);
  reverbFilter_.Q.value(0.0);
  reverbReturn_ = ctx_.createGain();
  reverbReturn_.gain.value(0.45);

  reverbInput_.connect(reverbDelayL_);
  reverbInput_.connect(reverbDelayR_);
  reverbDelayL_.connect(reverbFilter_);
  reverbDelayR_.connect(reverbFilter_);
  reverbFilter_.connect(reverbReturn_);
  reverbReturn_.connect(masterGain_);

  initialized_ = true;
  return true;
}

void SpatialAudioEngine::shutdown() {
  if (initialized_) {
    stopAll();
  }
  masterGain_ = GainNode();
  reverbInput_ = GainNode();
  reverbDelayL_ = DelayNode();
  reverbDelayR_ = DelayNode();
  reverbFilter_ = BiquadFilterNode();
  reverbReturn_ = GainNode();
  clips_.clear();
  voices_.clear();
  ctx_ = AudioContext();
  initialized_ = false;
}

void SpatialAudioEngine::setMasterGain(double gain) {
  if (masterGain_) {
    masterGain_.gain.value(std::isfinite(gain) ? std::max(0.0, gain) : 0.0);
  }
}

void SpatialAudioEngine::setReverbProfile(double delayLeftS,
                                          double delayRightS,
                                          double filterHz,
                                          double returnGain) {
  if (!initialized_) return;
  // Non-finite requests (NaN, +/-inf) collapse onto the safe end of their band, so the graph
  // never receives a delay or a cutoff it cannot render.
  const auto clampSafe = [](double v, double lo, double hi) {
    if (std::isnan(v)) return lo;
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
  };
  const double leftDelay = clampSafe(delayLeftS, 0.005, 0.24);
  const double rightDelay = clampSafe(delayRightS, 0.005, 0.24);
  const double cutoff = clampSafe(filterHz, 400.0, 14000.0);
  const double gain = clampSafe(returnGain, 0.0, 1.0);
  if (reverbDelayL_) reverbDelayL_.delayTime.value(leftDelay);
  if (reverbDelayR_) reverbDelayR_.delayTime.value(rightDelay);
  if (reverbFilter_) reverbFilter_.frequency.value(cutoff);
  if (reverbReturn_) reverbReturn_.gain.value(gain);
}

void SpatialAudioEngine::setListener(const Listener3D& listener) {
  listener_ = listener;
}

void SpatialAudioEngine::registerClip(const std::string& name, AudioBuffer buffer) {
  clips_[name] = std::move(buffer);
}

bool SpatialAudioEngine::loadWavClip(const std::string& name,
                                     const std::uint8_t* wavBytes,
                                     std::size_t size,
                                     std::string* why) {
  if (!initialized_) {
    if (why) *why = "SpatialAudioEngine is not initialized";
    return false;
  }
  WavData wav;
  if (!decodeWav(wavBytes, size, wav, why)) return false;
  AudioBuffer buf = makeWavAudioBuffer(ctx_, wav);
  if (!buf) {
    if (why) *why = "Failed to create AudioBuffer from decoded WAV";
    return false;
  }
  clips_[name] = std::move(buf);
  return true;
}

bool SpatialAudioEngine::hasClip(const std::string& name) const {
  const auto it = clips_.find(name);
  return it != clips_.end() && static_cast<bool>(it->second);
}

AudioBuffer SpatialAudioEngine::getClip(const std::string& name) const {
  const auto it = clips_.find(name);
  return it != clips_.end() ? it->second : AudioBuffer();
}

void SpatialAudioEngine::registerDefaultCombatClips() {
  if (!initialized_) return;
  registerClip("gunshot_carbine556", synthesizeGunshotClip(ctx_, GunshotCaliber::Carbine556));
  registerClip("gunshot_pistol9mm", synthesizeGunshotClip(ctx_, GunshotCaliber::Pistol9mm));
  registerClip("gunshot_dmr762", synthesizeGunshotClip(ctx_, GunshotCaliber::Dmr762));
  registerClip("supersonic_crack", synthesizeSupersonicCrackClip(ctx_));
  registerClip("explosion", synthesizeExplosionClip(ctx_));
  registerClip("impact_concrete", synthesizeImpactClip(ctx_, ImpactSurfaceKind::Concrete));
  registerClip("impact_wood", synthesizeImpactClip(ctx_, ImpactSurfaceKind::Wood));
  registerClip("impact_steel", synthesizeImpactClip(ctx_, ImpactSurfaceKind::Steel));
  registerClip("impact_glass", synthesizeImpactClip(ctx_, ImpactSurfaceKind::Glass));
  registerClip("impact_flesh", synthesizeImpactClip(ctx_, ImpactSurfaceKind::Flesh));
  registerClip("dryfire", synthesizeDryFireClip(ctx_));
  registerClip("shell_casing", synthesizeShellCasingClip(ctx_));
}

void SpatialAudioEngine::applyVoiceEval(ActiveVoice& v, const SpatialEvaluation& ev, double nowS) {
  if (v.gain) v.gain.gain.setValueAtTime(ev.finalGain, nowS);
  if (v.panner) v.panner.pan.setValueAtTime(ev.pan, nowS);
  if (v.filter) v.filter.frequency.setValueAtTime(ev.lowpassHz, nowS);
  if (v.source) v.source.playbackRate.setValueAtTime(ev.playbackRate, nowS);
  if (v.reverbSend) v.reverbSend.gain.setValueAtTime(ev.reverbSendGain, nowS);
}

VoiceHandle SpatialAudioEngine::playBuffer3D(const AudioBuffer& buffer, const SpatialSourceParams& params) {
  if (!initialized_ || !buffer) return kInvalidVoice;

  ActiveVoice v;
  v.handle = nextHandle_++;
  if (nextHandle_ == kInvalidVoice) nextHandle_ = 1;
  v.params = params;
  v.loop = params.loop;

  v.source = ctx_.createBufferSource();
  v.source.buffer(buffer);
  v.source.loop(params.loop);

  v.filter = ctx_.createBiquadFilter();
  v.filter.type("lowpass");
  v.filter.Q.value(0.0);

  v.gain = ctx_.createGain();
  v.panner = ctx_.createStereoPanner();
  v.reverbSend = ctx_.createGain();
  v.reverbSend.gain.value(0.0);

  v.source.connect(v.filter);
  v.filter.connect(v.gain);
  v.gain.connect(v.panner);
  v.panner.connect(masterGain_);

  v.filter.connect(v.reverbSend);
  v.reverbSend.connect(reverbInput_);

  const SpatialEvaluation ev = evaluateSpatial3D(listener_, v.params);
  const double nowS = ctx_.currentTime();
  const double rate = std::max(0.1, ev.playbackRate);
  const double startS = nowS + ev.propagationDelayS;
  v.endTimeS = params.loop ? std::numeric_limits<double>::infinity()
                           : (startS + buffer.duration() / rate);

  applyVoiceEval(v, ev, nowS);
  v.source.start(startS);

  const VoiceHandle handle = v.handle;
  voices_.push_back(std::move(v));
  return handle;
}

VoiceHandle SpatialAudioEngine::playClip3D(const std::string& clipName, const SpatialSourceParams& params) {
  const AudioBuffer buf = getClip(clipName);
  if (!buf) return kInvalidVoice;
  return playBuffer3D(buf, params);
}

bool SpatialAudioEngine::updateVoice(VoiceHandle handle, const SpatialSourceParams& params) {
  if (!initialized_ || handle == kInvalidVoice) return false;
  for (ActiveVoice& v : voices_) {
    if (v.handle != handle) continue;
    v.params = params;
    if (params.loop != v.loop) {
      v.loop = params.loop;
      v.source.loop(params.loop);
      if (params.loop) {
        v.endTimeS = std::numeric_limits<double>::infinity();
      } else {
        v.endTimeS = ctx_.currentTime() + 1.0;
      }
    }
    const SpatialEvaluation ev = evaluateSpatial3D(listener_, v.params);
    applyVoiceEval(v, ev, ctx_.currentTime());
    return true;
  }
  return false;
}

void SpatialAudioEngine::stopVoice(VoiceHandle handle) {
  if (!initialized_ || handle == kInvalidVoice) return;
  const double nowS = ctx_.currentTime();
  for (auto it = voices_.begin(); it != voices_.end(); ++it) {
    if (it->handle == handle) {
      it->source.stop(nowS);
      voices_.erase(it);
      return;
    }
  }
}

void SpatialAudioEngine::stopAll() {
  const double nowS = initialized_ ? ctx_.currentTime() : 0.0;
  for (ActiveVoice& v : voices_) {
    if (v.source) v.source.stop(nowS);
  }
  voices_.clear();
}

void SpatialAudioEngine::updateAll() {
  if (!initialized_) return;
  const double nowS = ctx_.currentTime();

  std::erase_if(voices_, [nowS](const ActiveVoice& v) {
    return !v.loop && nowS >= v.endTimeS;
  });

  for (ActiveVoice& v : voices_) {
    const SpatialEvaluation ev = evaluateSpatial3D(listener_, v.params);
    applyVoiceEval(v, ev, nowS);
  }
}

// ---------------------------------------------------------------------------
// Procedural combat clip synthesizers
// ---------------------------------------------------------------------------

AudioBuffer synthesizeGunshotClip(AudioContext& ctx, GunshotCaliber caliber) {
  const int sr = resolveSampleRate(ctx);
  double duration = 0.42;
  std::uint64_t seed = 0x51A7F001ULL;
  double crackTau = 0.018;
  double crackMix = 0.72;
  double bodyStartHz = 190.0;
  double bodyEndHz = 62.0;
  double bodySweep = 26.0;
  double bodyTau = 0.075;
  double bodyMix = 0.55;
  double boomFreq = 74.0;
  double boomTau = 0.140;
  double boomMix = 0.50;
  double boltTime = 0.088;
  double boltMix = 0.16;

  switch (caliber) {
    case GunshotCaliber::Pistol9mm:
      duration = 0.30;
      seed = 0x51A7F009ULL;
      crackTau = 0.013;
      crackMix = 0.78;
      bodyStartHz = 235.0;
      bodyEndHz = 86.0;
      bodySweep = 34.0;
      bodyTau = 0.052;
      bodyMix = 0.48;
      boomFreq = 96.0;
      boomTau = 0.095;
      boomMix = 0.36;
      boltTime = 0.072;
      boltMix = 0.14;
      break;
    case GunshotCaliber::Dmr762:
      duration = 0.64;
      seed = 0x51A7F762ULL;
      crackTau = 0.024;
      crackMix = 0.80;
      bodyStartHz = 155.0;
      bodyEndHz = 44.0;
      bodySweep = 18.0;
      bodyTau = 0.105;
      bodyMix = 0.60;
      boomFreq = 56.0;
      boomTau = 0.210;
      boomMix = 0.62;
      boltTime = 0.105;
      boltMix = 0.13;
      break;
    case GunshotCaliber::Carbine556:
    default:
      break;
  }

  const std::size_t n = frameCountForSeconds(sr, duration);
  std::vector<float> samples(n, 0.0f);
  SplitMix64 rng(seed);

  double hpPrevIn = 0.0;
  double hpPrevOut = 0.0;
  double lpState = 0.0;
  double bodyPhase = 0.0;
  double boltPhase = 0.0;

  for (std::size_t i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(sr);
    const double noise = rng.nextBipolar();

    // Sharp high-passed supersonic muzzle crack.
    const double hpAlpha = 0.72;
    const double hp = hpAlpha * (hpPrevOut + noise - hpPrevIn);
    hpPrevIn = noise;
    hpPrevOut = hp;

    const double attack = 1.0 - std::exp(-t / 0.0004);
    const double crackEnv = attack * std::exp(-t / crackTau) * crackMix;

    // Mid/low body punch with downward frequency sweep.
    const double bodyFreq = bodyEndHz + (bodyStartHz - bodyEndHz) * std::exp(-t * bodySweep);
    bodyPhase += kTwoPi * bodyFreq / static_cast<double>(sr);
    if (bodyPhase >= kTwoPi) bodyPhase -= kTwoPi;
    const double bodyEnv = attack * std::exp(-t / bodyTau) * bodyMix;
    const double body = std::sin(bodyPhase) * bodyEnv;

    // Sub-bass pressure boom.
    const double boomEnv = (1.0 - std::exp(-t / 0.0012)) * std::exp(-t / boomTau) * boomMix;
    const double boom = std::sin(kTwoPi * boomFreq * t + 0.35 * std::sin(kTwoPi * boomFreq * 0.5 * t)) * boomEnv;

    // Low-passed air pressure tail.
    lpState += 0.12 * (noise - lpState);
    const double tailEnv = std::exp(-t / (duration * 0.35)) * 0.22 * (t > 0.006 ? 1.0 : t / 0.006);
    const double tail = lpState * tailEnv;

    // Mechanical bolt/slide clack slightly after firing.
    double bolt = 0.0;
    if (t >= boltTime) {
      const double bt = t - boltTime;
      const double bEnv = std::exp(-bt / 0.014);
      const double bNoise = rng.nextBipolar();
      boltPhase += kTwoPi * 1480.0 / static_cast<double>(sr);
      bolt = (bNoise * 0.55 + std::sin(boltPhase) * 0.45) * bEnv * boltMix;
    }

    const double mixed = hp * crackEnv + body * 0.85 + boom + tail + bolt;
    samples[i] = static_cast<float>(std::tanh(mixed * 1.35));
  }

  return uploadMonoClip(ctx, samples, sr);
}

AudioBuffer synthesizeSupersonicCrackClip(AudioContext& ctx) {
  const int sr = resolveSampleRate(ctx);
  const std::size_t n = frameCountForSeconds(sr, 0.16);
  std::vector<float> samples(n, 0.0f);
  SplitMix64 rng(0xC4ACC001ULL);

  double hpPrevIn = 0.0;
  double hpPrevOut = 0.0;
  double bpState = 0.0;

  for (std::size_t i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(sr);
    const double noise = rng.nextBipolar();

    // Sharp N-wave impulse combined with high-passed snap noise.
    const double hpAlpha = 0.86;
    const double hp = hpAlpha * (hpPrevOut + noise - hpPrevIn);
    hpPrevIn = noise;
    hpPrevOut = hp;

    const double impulse = std::sin(kTwoPi * 2350.0 * t) * std::exp(-t / 0.0018) * 0.9;
    const double snapEnv = (1.0 - std::exp(-t / 0.00015)) * std::exp(-t / 0.017);
    bpState += 0.45 * (hp - bpState);
    const double whipEnv = std::exp(-t / 0.042) * 0.22 * std::sin(kTwoPi * 1150.0 * t);

    const double mixed = (hp * snapEnv * 1.1) + impulse + bpState * whipEnv;
    samples[i] = static_cast<float>(std::tanh(mixed * 1.4));
  }

  return uploadMonoClip(ctx, samples, sr);
}

AudioBuffer synthesizeExplosionClip(AudioContext& ctx) {
  const int sr = resolveSampleRate(ctx);
  const std::size_t n = frameCountForSeconds(sr, 1.85);
  std::vector<float> samples(n, 0.0f);
  SplitMix64 rng(0xE8701001ULL);

  double lpRumble = 0.0;
  double lpDebris = 0.0;
  double hpPrevIn = 0.0;
  double hpPrevOut = 0.0;
  double thumpPhase = 0.0;

  for (std::size_t i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(sr);
    const double noise = rng.nextBipolar();

    // Initial bright blast transient.
    const double hpAlpha = 0.65;
    const double hp = hpAlpha * (hpPrevOut + noise - hpPrevIn);
    hpPrevIn = noise;
    hpPrevOut = hp;

    const double blastEnv = (1.0 - std::exp(-t / 0.0008)) * std::exp(-t / 0.065) * 0.65;

    // Deep sub-bass shockwave sweeping down.
    const double thumpFreq = 32.0 + 88.0 * std::exp(-t * 10.5);
    thumpPhase += kTwoPi * thumpFreq / static_cast<double>(sr);
    if (thumpPhase >= kTwoPi) thumpPhase -= kTwoPi;
    const double thumpEnv = (1.0 - std::exp(-t / 0.004)) * std::exp(-t / 0.34) * 0.85;
    const double thump = std::sin(thumpPhase) * thumpEnv;

    // Low-passed roaring fireball rumble.
    lpRumble += 0.025 * (noise - lpRumble);
    const double rumbleEnv = (1.0 - std::exp(-t / 0.015)) * std::exp(-t / 0.52) * 2.4;
    const double rumble = lpRumble * rumbleEnv;

    // Mid-band crackle and falling debris.
    lpDebris += 0.18 * (noise - lpDebris);
    const double debrisEnv = std::exp(-t / 0.72) * (0.35 + 0.65 * (0.5 + 0.5 * std::sin(kTwoPi * 13.0 * t)));
    const double debris = std::max(0.0, lpDebris) * debrisEnv * 0.45;

    const double mixed = thump + rumble + hp * blastEnv + debris;
    samples[i] = static_cast<float>(std::tanh(mixed * 1.25));
  }

  return uploadMonoClip(ctx, samples, sr);
}

AudioBuffer synthesizeImpactClip(AudioContext& ctx, ImpactSurfaceKind surface) {
  const int sr = resolveSampleRate(ctx);
  double duration = 0.22;
  double peakScale = 1.0;

  switch (surface) {
    case ImpactSurfaceKind::Concrete:
      duration = 0.22;
      break;
    case ImpactSurfaceKind::Wood:
      duration = 0.18;
      break;
    case ImpactSurfaceKind::Steel:
      duration = 0.56;
      break;
    case ImpactSurfaceKind::Glass:
      duration = 0.36;
      break;
    case ImpactSurfaceKind::Flesh:
      duration = 0.15;
      break;
  }

  const std::size_t n = frameCountForSeconds(sr, duration);
  std::vector<float> samples(n, 0.0f);
  SplitMix64 rng(0x1A9AC700ULL + static_cast<std::uint64_t>(surface) * 17ULL);

  double lpNoise = 0.0;
  double hpPrevIn = 0.0;
  double hpPrevOut = 0.0;

  for (std::size_t i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(sr);
    const double noise = rng.nextBipolar();
    const double attack = 1.0 - std::exp(-t / 0.0005);

    double mixed = 0.0;
    switch (surface) {
      case ImpactSurfaceKind::Concrete: {
        const double hpAlpha = 0.45;
        const double hp = hpAlpha * (hpPrevOut + noise - hpPrevIn);
        hpPrevIn = noise;
        hpPrevOut = hp;
        lpNoise += 0.25 * (noise - lpNoise);
        const double crunch = (hp * 0.75 + lpNoise * 0.45) * attack * std::exp(-t / 0.035);
        const double thud = std::sin(kTwoPi * 155.0 * t) * attack * std::exp(-t / 0.032) * 0.55;
        mixed = (crunch + thud) * 1.15;
        break;
      }
      case ImpactSurfaceKind::Wood: {
        const double m1 = std::sin(kTwoPi * 310.0 * t) * 0.65 * std::exp(-t / 0.036);
        const double m2 = std::sin(kTwoPi * 685.0 * t) * 0.45 * std::exp(-t / 0.025);
        const double m3 = std::sin(kTwoPi * 1180.0 * t) * 0.25 * std::exp(-t / 0.015);
        const double click = noise * attack * std::exp(-t / 0.006) * 0.55;
        mixed = (m1 + m2 + m3 + click) * 1.15;
        break;
      }
      case ImpactSurfaceKind::Steel: {
        const double m1 = std::sin(kTwoPi * 915.0 * t) * 0.50 * std::exp(-t / 0.16);
        const double m2 = std::sin(kTwoPi * 1485.0 * t) * 0.42 * std::exp(-t / 0.12);
        const double m3 = std::sin(kTwoPi * 2310.0 * t) * 0.34 * std::exp(-t / 0.085);
        const double m4 = std::sin(kTwoPi * 3170.0 * t) * 0.26 * std::exp(-t / 0.055);
        const double ping = noise * attack * std::exp(-t / 0.005) * 0.65;
        mixed = (m1 + m2 + m3 + m4 + ping) * 1.05;
        break;
      }
      case ImpactSurfaceKind::Glass: {
        const double hpAlpha = 0.80;
        const double hp = hpAlpha * (hpPrevOut + noise - hpPrevIn);
        hpPrevIn = noise;
        hpPrevOut = hp;
        const double m1 = std::sin(kTwoPi * 2620.0 * t) * 0.34 * std::exp(-t / 0.075);
        const double m2 = std::sin(kTwoPi * 4130.0 * t) * 0.32 * std::exp(-t / 0.060);
        const double m3 = std::sin(kTwoPi * 5890.0 * t) * 0.28 * std::exp(-t / 0.045);
        const double m4 = std::sin(kTwoPi * 7640.0 * t) * 0.24 * std::exp(-t / 0.032);
        const double shatter = hp * attack * std::exp(-t / 0.022) * 0.90;
        mixed = (m1 + m2 + m3 + m4 + shatter) * 1.10;
        break;
      }
      case ImpactSurfaceKind::Flesh: {
        lpNoise += 0.08 * (noise - lpNoise);
        const double thump = std::sin(kTwoPi * 118.0 * t) * attack * std::exp(-t / 0.036) * 0.75;
        const double wet = lpNoise * attack * std::exp(-t / 0.028) * 1.15;
        mixed = (thump + wet) * 1.10;
        break;
      }
    }

    samples[i] = static_cast<float>(std::tanh(mixed * peakScale));
  }

  return uploadMonoClip(ctx, samples, sr);
}

AudioBuffer synthesizeDryFireClip(AudioContext& ctx) {
  const int sr = resolveSampleRate(ctx);
  const std::size_t n = frameCountForSeconds(sr, 0.12);
  std::vector<float> samples(n, 0.0f);
  SplitMix64 rng(0xD2F12001ULL);

  for (std::size_t i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(sr);
    const double noise = rng.nextBipolar();

    // Primary firing-pin click at t = 0.
    const double env1 = (1.0 - std::exp(-t / 0.0003)) * std::exp(-t / 0.009);
    const double click1 = (noise * 0.75 + std::sin(kTwoPi * 1820.0 * t) * 0.55 +
                           std::sin(kTwoPi * 3290.0 * t) * 0.35) *
                          env1;

    // Secondary sear reset click at t = 28 ms.
    double click2 = 0.0;
    if (t >= 0.028) {
      const double t2 = t - 0.028;
      const double env2 = std::exp(-t2 / 0.011);
      click2 = (noise * 0.55 + std::sin(kTwoPi * 2380.0 * t2) * 0.50 +
                std::sin(kTwoPi * 1410.0 * t2) * 0.35) *
               env2 * 0.65;
    }

    samples[i] = static_cast<float>(std::tanh((click1 + click2) * 1.2));
  }

  return uploadMonoClip(ctx, samples, sr);
}

AudioBuffer synthesizeShellCasingClip(AudioContext& ctx) {
  const int sr = resolveSampleRate(ctx);
  const std::size_t n = frameCountForSeconds(sr, 0.34);
  std::vector<float> samples(n, 0.0f);
  SplitMix64 rng(0x5E11CA01ULL);

  constexpr double kBounceTimes[4] = {0.0, 0.072, 0.156, 0.232};
  constexpr double kBounceGains[4] = {1.0, 0.68, 0.44, 0.26};

  for (std::size_t i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(sr);
    const double noise = rng.nextBipolar();
    double mixed = 0.0;

    for (int b = 0; b < 4; ++b) {
      const double bt = t - kBounceTimes[b];
      if (bt < 0.0) continue;
      const double g = kBounceGains[b];
      const double ping = (std::sin(kTwoPi * 3720.0 * bt) * 0.42 +
                           std::sin(kTwoPi * 5480.0 * bt) * 0.36 +
                           std::sin(kTwoPi * 7860.0 * bt) * 0.28 +
                           std::sin(kTwoPi * 2140.0 * bt) * 0.22) *
                          std::exp(-bt / 0.030) * g;
      const double clack = noise * std::exp(-bt / 0.0035) * 0.55 * g;
      mixed += ping + clack;
    }

    samples[i] = static_cast<float>(std::tanh(mixed * 1.15));
  }

  return uploadMonoClip(ctx, samples, sr);
}

}  // namespace fs::audio
