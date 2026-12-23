// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Unit tests for clean-room WAV decoder/encoder (`wavdec.h`) and
 * 3D spatial audio engine + procedural combat synthesizers (`spatial3d.h`).
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "audio/spatial3d.h"
#include "audio/wavdec.h"
#include "platform/audio.h"
#include "platform/native/audio_native.h"
#include "platform/native/native.h"

using namespace fs;
using namespace fs::audio;

namespace {

void check(bool ok, const char* what) {
  if (ok) return;
  std::fprintf(stderr, "audio3d_test: FAIL: %s\n", what);
  std::abort();
}

void checkNear(double actual, double expected, double tol, const char* what) {
  if (std::fabs(actual - expected) <= tol) return;
  std::fprintf(stderr, "audio3d_test: FAIL: %s (actual=%.6f, expected=%.6f, tol=%.6f)\n",
               what, actual, expected, tol);
  std::abort();
}

void appendU16LE(std::vector<std::uint8_t>& out, std::uint16_t v) {
  out.push_back(static_cast<std::uint8_t>(v & 0xFFu));
  out.push_back(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
}

void appendU32LE(std::vector<std::uint8_t>& out, std::uint32_t v) {
  out.push_back(static_cast<std::uint8_t>(v & 0xFFu));
  out.push_back(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
  out.push_back(static_cast<std::uint8_t>((v >> 16) & 0xFFu));
  out.push_back(static_cast<std::uint8_t>((v >> 24) & 0xFFu));
}

void appendTag(std::vector<std::uint8_t>& out, const char tag[4]) {
  for (int i = 0; i < 4; ++i) out.push_back(static_cast<std::uint8_t>(tag[i]));
}

std::vector<std::uint8_t> buildCustomWav(std::uint16_t formatTag,
                                         std::uint16_t channels,
                                         std::uint32_t sampleRate,
                                         std::uint16_t bitsPerSample,
                                         const std::vector<std::uint8_t>& dataBytes,
                                         bool extensible,
                                         std::uint16_t subformatTag,
                                         bool addOddJunkChunk) {
  const std::uint16_t blockAlign = static_cast<std::uint16_t>(channels * (bitsPerSample / 8));
  std::vector<std::uint8_t> body;
  appendTag(body, "WAVE");

  if (addOddJunkChunk) {
    appendTag(body, "JUNK");
    appendU32LE(body, 3u);
    body.push_back(0x11);
    body.push_back(0x22);
    body.push_back(0x33);
    body.push_back(0x00);  // RIFF word-alignment pad byte
  }

  appendTag(body, "fmt ");
  if (extensible) {
    appendU32LE(body, 40u);
    appendU16LE(body, 0xFFFEu);
    appendU16LE(body, channels);
    appendU32LE(body, sampleRate);
    appendU32LE(body, sampleRate * blockAlign);
    appendU16LE(body, blockAlign);
    appendU16LE(body, bitsPerSample);
    appendU16LE(body, 22u);
    appendU16LE(body, bitsPerSample);
    appendU32LE(body, 0u);
    appendU16LE(body, subformatTag);
    const std::uint8_t tail[14] = {0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x80,
                                   0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71};
    body.insert(body.end(), std::begin(tail), std::end(tail));
  } else {
    appendU32LE(body, 16u);
    appendU16LE(body, formatTag);
    appendU16LE(body, channels);
    appendU32LE(body, sampleRate);
    appendU32LE(body, sampleRate * blockAlign);
    appendU16LE(body, blockAlign);
    appendU16LE(body, bitsPerSample);
  }

  appendTag(body, "data");
  appendU32LE(body, static_cast<std::uint32_t>(dataBytes.size()));
  body.insert(body.end(), dataBytes.begin(), dataBytes.end());
  if ((dataBytes.size() & 1u) != 0u) body.push_back(0x00);

  std::vector<std::uint8_t> file;
  appendTag(file, "RIFF");
  appendU32LE(file, static_cast<std::uint32_t>(body.size()));
  file.insert(file.end(), body.begin(), body.end());
  return file;
}

// ---------------------------------------------------------------------------
// WAV tests
// ---------------------------------------------------------------------------

void testWavRoundTripAndFormats() {
  // Mono 16-bit round-trip
  {
    constexpr int sr = 44100;
    constexpr std::size_t n = 256;
    std::vector<float> mono(n);
    for (std::size_t i = 0; i < n; ++i) {
      mono[i] = static_cast<float>(0.75 * std::sin(2.0 * 3.141592653589793 * 440.0 * i / sr));
    }
    const std::vector<std::uint8_t> bytes = encodeWav16({mono}, sr);
    check(bytes.size() == 44 + n * 2, "mono encodeWav16 size");
    WavData wav;
    std::string why;
    check(decodeWav(bytes, wav, &why), "mono decodeWav");
    check(wav.channels == 1 && wav.sampleRate == sr && wav.bitsPerSample == 16 && wav.frameCount == n,
          "mono decoded metadata");
    for (std::size_t i = 0; i < n; ++i) {
      check(std::fabs(wav.channelData[0][i] - mono[i]) < 5e-4f, "mono round-trip sample error");
    }
  }

  // Stereo 16-bit round-trip + clamping
  {
    constexpr int sr = 48000;
    constexpr std::size_t n = 128;
    std::vector<float> left(n), right(n);
    for (std::size_t i = 0; i < n; ++i) {
      left[i] = static_cast<float>((static_cast<double>(i) / (n - 1)) * 2.0 - 1.0);
      right[i] = static_cast<float>(i == 0 ? 1.5 : (i == 1 ? -1.5 : -left[i] * 0.5));
    }
    const std::vector<std::uint8_t> bytes = encodeWav16({left, right}, sr);
    check(bytes.size() == 44 + n * 4, "stereo encodeWav16 size");
    WavData wav;
    check(decodeWav(bytes, wav), "stereo decodeWav");
    check(wav.channels == 2 && wav.sampleRate == sr && wav.frameCount == n, "stereo metadata");
    checkNear(wav.channelData[1][0], 1.0, 1e-3, "clamped positive peak");
    checkNear(wav.channelData[1][1], -1.0, 1e-3, "clamped negative peak");
    for (std::size_t i = 2; i < n; ++i) {
      check(std::fabs(wav.channelData[0][i] - left[i]) < 5e-4f, "stereo left match");
      check(std::fabs(wav.channelData[1][i] - right[i]) < 5e-4f, "stereo right match");
    }
  }

  // 8-bit unsigned PCM with odd JUNK chunk padding
  {
    std::vector<std::uint8_t> pcm8 = {0u, 128u, 255u, 64u};
    const std::vector<std::uint8_t> bytes =
        buildCustomWav(1, 1, 22050, 8, pcm8, false, 0, true);
    WavData wav;
    std::string why;
    check(decodeWav(bytes, wav, &why), "8-bit decodeWav with JUNK pad");
    check(wav.channels == 1 && wav.sampleRate == 22050 && wav.bitsPerSample == 8 && wav.frameCount == 4,
          "8-bit metadata");
    checkNear(wav.channelData[0][0], -1.0, 1e-3, "8-bit min");
    checkNear(wav.channelData[0][1], 0.0, 1e-3, "8-bit zero");
    checkNear(wav.channelData[0][2], 127.0 / 128.0, 1e-3, "8-bit max");
    checkNear(wav.channelData[0][3], -0.5, 1e-3, "8-bit quarter");
  }

  // 24-bit signed PCM
  {
    std::vector<std::uint8_t> pcm24;
    // +0.5 (0x400000) and -0.25 (-0x200000 = 0xE00000)
    const std::uint8_t s0[3] = {0x00, 0x00, 0x40};
    const std::uint8_t s1[3] = {0x00, 0x00, 0xE0};
    pcm24.insert(pcm24.end(), std::begin(s0), std::end(s0));
    pcm24.insert(pcm24.end(), std::begin(s1), std::end(s1));
    const std::vector<std::uint8_t> bytes =
        buildCustomWav(1, 1, 48000, 24, pcm24, false, 0, false);
    WavData wav;
    check(decodeWav(bytes, wav), "24-bit decodeWav");
    check(wav.bitsPerSample == 24 && wav.frameCount == 2, "24-bit metadata");
    checkNear(wav.channelData[0][0], 0.5, 1e-5, "24-bit +0.5");
    checkNear(wav.channelData[0][1], -0.25, 1e-5, "24-bit -0.25");
  }

  // 32-bit IEEE float PCM + WAVE_FORMAT_EXTENSIBLE PCM
  {
    std::vector<std::uint8_t> pcmF;
    auto appendFloat = [&](float f) {
      std::uint32_t bits = 0;
      std::memcpy(&bits, &f, sizeof(bits));
      appendU32LE(pcmF, bits);
    };
    appendFloat(0.375f);
    appendFloat(-0.625f);
    const std::vector<std::uint8_t> bytes =
        buildCustomWav(3, 1, 96000, 32, pcmF, false, 0, false);
    WavData wav;
    check(decodeWav(bytes, wav), "32-bit float decodeWav");
    check(wav.bitsPerSample == 32 && wav.sampleRate == 96000 && wav.frameCount == 2,
          "32-bit float metadata");
    checkNear(wav.channelData[0][0], 0.375, 1e-6, "32-bit float +0.375");
    checkNear(wav.channelData[0][1], -0.625, 1e-6, "32-bit float -0.625");

    // WAVE_FORMAT_EXTENSIBLE with PCM subformat
    std::vector<std::uint8_t> pcm16;
    appendU16LE(pcm16, static_cast<std::uint16_t>(static_cast<std::int16_t>(16384)));
    const std::vector<std::uint8_t> extBytes =
        buildCustomWav(0xFFFE, 1, 48000, 16, pcm16, true, 1, false);
    WavData extWav;
    check(decodeWav(extBytes, extWav), "WAVE_FORMAT_EXTENSIBLE PCM decodeWav");
    checkNear(extWav.channelData[0][0], 0.5, 1e-4, "extensible PCM sample");
  }

  // Malformed header rejections
  {
    WavData wav;
    check(!decodeWav(nullptr, 0, wav), "reject null buffer");
    check(!decodeWav(std::vector<std::uint8_t>{}, wav), "reject empty buffer");

    std::vector<std::uint8_t> badRiff = encodeWav16({{0.0f, 0.1f}}, 48000);
    badRiff[0] = 'X';
    check(!decodeWav(badRiff, wav), "reject bad RIFF magic");

    std::vector<std::uint8_t> badWave = encodeWav16({{0.0f, 0.1f}}, 48000);
    badWave[8] = 'X';
    check(!decodeWav(badWave, wav), "reject bad WAVE magic");

    std::vector<std::uint8_t> truncated = encodeWav16({{0.0f, 0.1f}}, 48000);
    truncated.resize(truncated.size() - 2);
    check(!decodeWav(truncated, wav), "reject truncated data");

    const std::vector<std::uint8_t> badChannels =
        buildCustomWav(1, 9, 48000, 16, {0, 0}, false, 0, false);
    check(!decodeWav(badChannels, wav), "reject 9 channels");

    const std::vector<std::uint8_t> badRate =
        buildCustomWav(1, 1, 4000, 16, {0, 0}, false, 0, false);
    check(!decodeWav(badRate, wav), "reject low sample rate");

    const std::vector<std::uint8_t> badBits =
        buildCustomWav(1, 1, 48000, 12, {0, 0}, false, 0, false);
    check(!decodeWav(badBits, wav), "reject 12-bit PCM");

    const std::vector<std::uint8_t> badTag =
        buildCustomWav(6, 1, 48000, 16, {0, 0}, false, 0, false);
    check(!decodeWav(badTag, wav), "reject unsupported format tag");

    const std::vector<std::uint8_t> badAlign =
        buildCustomWav(1, 1, 48000, 16, {0, 0, 0}, false, 0, false);
    check(!decodeWav(badAlign, wav), "reject unaligned data length");
  }

  // makeWavAudioBuffer upload check
  {
    AudioContext ctx = AudioContext::create();
    check(static_cast<bool>(ctx), "create AudioContext for WAV upload");
    std::vector<float> ch = {0.25f, -0.5f, 0.75f, -0.125f};
    const std::vector<std::uint8_t> bytes = encodeWav16({ch}, 32000);
    WavData wav;
    check(decodeWav(bytes, wav), "decode before upload");
    const AudioBuffer buf = makeWavAudioBuffer(ctx, wav);
    check(static_cast<bool>(buf), "makeWavAudioBuffer returned valid buffer");
    check(buf.numberOfChannels() == 1 && buf.length() == 4, "uploaded buffer shape");
    const std::vector<float> uploaded = buf.getChannelData(0);
    check(uploaded.size() == ch.size(), "uploaded channel size");
    for (std::size_t i = 0; i < ch.size(); ++i) {
      checkNear(uploaded[i], ch[i], 5e-4, "uploaded channel sample");
    }
  }
}

// ---------------------------------------------------------------------------
// Spatial math tests
// ---------------------------------------------------------------------------

void testSpatialMath() {
  Listener3D listener;
  listener.position = Vector3(0.0, 0.0, 0.0);
  listener.forward = Vector3(0.0, 0.0, -1.0);
  listener.up = Vector3(0.0, 1.0, 0.0);

  // Left vs right azimuth when facing -Z
  {
    SpatialSourceParams rightSrc;
    rightSrc.position = Vector3(5.0, 0.0, 0.0);
    rightSrc.enableDoppler = false;
    const SpatialEvaluation evR = evaluateSpatial3D(listener, rightSrc);
    check(evR.pan > 0.99, "source at +X pans right");

    SpatialSourceParams leftSrc = rightSrc;
    leftSrc.position = Vector3(-5.0, 0.0, 0.0);
    const SpatialEvaluation evL = evaluateSpatial3D(listener, leftSrc);
    check(evL.pan < -0.99, "source at -X pans left");

    // Near-head pan smoothing
    SpatialSourceParams nearSrc = rightSrc;
    nearSrc.position = Vector3(0.05, 0.0, 0.0);
    const SpatialEvaluation evNear = evaluateSpatial3D(listener, nearSrc);
    check(std::fabs(evNear.pan) < 0.1, "pan softens when source is directly on head");
  }

  // Front vs behind pinna LPF, elevation, and occlusion
  {
    SpatialSourceParams frontSrc;
    frontSrc.position = Vector3(0.0, 0.0, -2.0);
    const SpatialEvaluation evFront = evaluateSpatial3D(listener, frontSrc);
    check(evFront.lowpassHz > 15000.0, "front clear LPF is open");

    SpatialSourceParams behindSrc = frontSrc;
    behindSrc.position = Vector3(0.0, 0.0, 2.0);
    const SpatialEvaluation evBehind = evaluateSpatial3D(listener, behindSrc);
    check(evBehind.lowpassHz < 7000.0 && evBehind.lowpassHz < evFront.lowpassHz,
          "behind listener pinna LPF rolls off highs");

    SpatialSourceParams aboveSrc = frontSrc;
    aboveSrc.position = Vector3(0.0, 5.0, 0.0);
    const SpatialEvaluation evAbove = evaluateSpatial3D(listener, aboveSrc);
    check(evAbove.lowpassHz < evFront.lowpassHz, "elevation pinna LPF slightly darkens");

    SpatialSourceParams occSrc = frontSrc;
    occSrc.occlusion = 1.0;
    const SpatialEvaluation evOcc = evaluateSpatial3D(listener, occSrc);
    check(evOcc.occlusionGain < evFront.occlusionGain, "occlusion lowers gain");
    checkNear(evOcc.occlusionGain, 0.20, 1e-6, "full occlusion gain factor");
    check(evOcc.finalGain < evFront.finalGain, "occluded final gain lower");
    check(evOcc.lowpassHz < 800.0 && evOcc.lowpassHz > 500.0, "full occlusion LPF ~650 Hz");
  }

  // Distance attenuation models
  {
    SpatialSourceParams src;
    src.refDistance = 2.0;
    src.maxDistance = 102.0;
    src.rolloff = 1.0;
    src.enableDoppler = false;

    src.distanceModel = DistanceModel::Inverse;
    src.position = Vector3(0.0, 0.0, -2.0);
    checkNear(evaluateSpatial3D(listener, src).distanceGain, 1.0, 1e-9, "inverse at ref");
    src.position = Vector3(0.0, 0.0, -10.0);
    checkNear(evaluateSpatial3D(listener, src).distanceGain, 0.2, 1e-9, "inverse at 10m");

    src.distanceModel = DistanceModel::Linear;
    src.position = Vector3(0.0, 0.0, -2.0);
    checkNear(evaluateSpatial3D(listener, src).distanceGain, 1.0, 1e-9, "linear at ref");
    src.position = Vector3(0.0, 0.0, -52.0);
    checkNear(evaluateSpatial3D(listener, src).distanceGain, 0.5, 1e-9, "linear at midpoint");
    src.position = Vector3(0.0, 0.0, -102.0);
    checkNear(evaluateSpatial3D(listener, src).distanceGain, 0.0, 1e-9, "linear at max");

    src.distanceModel = DistanceModel::Exponential;
    src.position = Vector3(0.0, 0.0, -2.0);
    checkNear(evaluateSpatial3D(listener, src).distanceGain, 1.0, 1e-9, "exponential at ref");
    src.position = Vector3(0.0, 0.0, -4.0);
    checkNear(evaluateSpatial3D(listener, src).distanceGain, 0.5, 1e-9, "exponential at 2x ref");
    src.position = Vector3(0.0, 0.0, -8.0);
    checkNear(evaluateSpatial3D(listener, src).distanceGain, 0.25, 1e-9, "exponential at 4x ref");
  }

  // Doppler and speed-of-sound delay
  {
    SpatialSourceParams src;
    src.position = Vector3(0.0, 0.0, -20.0);
    src.enableDoppler = true;
    src.velocity = Vector3(0.0, 0.0, 30.0);  // approaching listener at origin
    const SpatialEvaluation approaching = evaluateSpatial3D(listener, src);
    check(approaching.playbackRate > 1.0, "approaching Doppler > 1");

    src.velocity = Vector3(0.0, 0.0, -30.0);  // receding
    const SpatialEvaluation receding = evaluateSpatial3D(listener, src);
    check(receding.playbackRate < 1.0, "receding Doppler < 1");

    src.position = Vector3(0.0, 0.0, -100.0);
    src.velocity = Vector3(0.0, 0.0, 0.0);
    src.enableSpeedOfSoundDelay = true;
    src.speedOfSoundMps = 343.0;
    const SpatialEvaluation delayed = evaluateSpatial3D(listener, src);
    checkNear(delayed.propagationDelayS, 100.0 / 343.0, 0.002, "speed-of-sound delay at 100m");

    src.enableSpeedOfSoundDelay = false;
    checkNear(evaluateSpatial3D(listener, src).propagationDelayS, 0.0, 1e-12,
              "delay disabled yields 0");
  }

  // Indoor reverb send
  {
    SpatialSourceParams src;
    src.position = Vector3(0.0, 0.0, -2.0);
    src.indoorFactor = 1.0;
    checkNear(evaluateSpatial3D(listener, src).reverbSendGain, 0.45, 1e-9,
              "full indoor reverb send");
    src.occlusion = 1.0;
    checkNear(evaluateSpatial3D(listener, src).reverbSendGain, 0.225, 1e-9,
              "occluded indoor reverb send");
    src.indoorFactor = 0.0;
    checkNear(evaluateSpatial3D(listener, src).reverbSendGain, 0.0, 1e-12,
              "outdoor reverb send is zero");
  }
}

// ---------------------------------------------------------------------------
// Live SpatialAudioEngine mixing tests
// ---------------------------------------------------------------------------

void mixStereo(std::vector<float>& out, int frames, double sampleRate = 48000.0) {
  out.assign(static_cast<std::size_t>(frames) * 2, 0.0f);
  audioNative::mix(out.data(), frames, sampleRate);
}

void computeStats(const std::vector<float>& interleaved,
                  double& rmsL,
                  double& rmsR,
                  double& diffRms,
                  double& peak) {
  const std::size_t frames = interleaved.size() / 2;
  double sumL = 0.0, sumR = 0.0, sumDiff = 0.0;
  float prevL = 0.0f, prevR = 0.0f;
  peak = 0.0;
  for (std::size_t i = 0; i < frames; ++i) {
    const float l = interleaved[i * 2];
    const float r = interleaved[i * 2 + 1];
    check(std::isfinite(l) && std::isfinite(r), "mixed sample must be finite");
    peak = std::max(peak, static_cast<double>(std::max(std::fabs(l), std::fabs(r))));
    sumL += static_cast<double>(l) * l;
    sumR += static_cast<double>(r) * r;
    const double dl = static_cast<double>(l) - prevL;
    const double dr = static_cast<double>(r) - prevR;
    sumDiff += dl * dl + dr * dr;
    prevL = l;
    prevR = r;
  }
  rmsL = std::sqrt(sumL / static_cast<double>(frames));
  rmsR = std::sqrt(sumR / static_cast<double>(frames));
  diffRms = std::sqrt(sumDiff / static_cast<double>(2 * frames));
}

void testEngineStereoPanAndOcclusion() {
  plat::native::manualClock(true);
  audioNative::setAutoplayAllowed(true);
  audioNative::setStereoPanner(true);

  // Build a broadband mono noise clip for pan and occlusion checks.
  {
    AudioContext ctx = AudioContext::create();
    check(static_cast<bool>(ctx), "create context for noise clip");
    constexpr int sr = 48000;
    constexpr int n = 12000;  // 0.25 s
    std::vector<float> noise(static_cast<std::size_t>(n));
    std::uint64_t state = 0x123456789ABCDEF0ULL;
    for (int i = 0; i < n; ++i) {
      state += 0x9E3779B97F4A7C15ULL;
      std::uint64_t z = (state ^ (state >> 30)) * 0xBF58476D1CE4E5B9ULL;
      z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
      z = z ^ (z >> 31);
      const double u = static_cast<double>(z >> 11) * (1.0 / 9007199254740992.0);
      noise[static_cast<std::size_t>(i)] = static_cast<float>((u * 2.0 - 1.0) * 0.45);
    }
    const std::vector<std::uint8_t> wavBytes = encodeWav16({noise}, sr);
    WavData wav;
    check(decodeWav(wavBytes, wav), "decode synthetic noise WAV");
    const AudioBuffer noiseBuf = makeWavAudioBuffer(ctx, wav);

    // Left source
    double rmsL = 0.0, rmsR = 0.0, diffRms = 0.0, peak = 0.0;
    {
      SpatialAudioEngine engine;
      check(engine.init(ctx), "init left-pan engine");
      check(engine.loadWavClip("noise", wavBytes.data(), wavBytes.size()), "load clip into engine");
      SpatialSourceParams p;
      p.position = Vector3(-4.0, 0.0, -2.0);
      p.refDistance = 2.0;
      p.enableDoppler = false;
      const VoiceHandle h = engine.playClip3D("noise", p);
      check(h != kInvalidVoice, "play left-pan voice");
      check(engine.activeVoiceCount() == 1, "one active voice");

      std::vector<float> pcm;
      mixStereo(pcm, 4096);
      computeStats(pcm, rmsL, rmsR, diffRms, peak);
      check(rmsL > 0.01, "left-pan output is audible");
      check(rmsL > rmsR * 2.5, "left-pan source has much stronger Left channel RMS");
      engine.stopAll();
      engine.shutdown();
    }

    // Right source (fresh context / engine)
    plat::native::manualClock(true);
    double rightL = 0.0, rightR = 0.0;
    {
      SpatialAudioEngine engine;
      check(engine.init(), "init right-pan engine with own context");
      engine.registerClip("noise", noiseBuf);
      SpatialSourceParams p;
      p.position = Vector3(4.0, 0.0, -2.0);
      p.refDistance = 2.0;
      p.enableDoppler = false;
      check(engine.playClip3D("noise", p) != kInvalidVoice, "play right-pan voice");

      std::vector<float> pcm;
      mixStereo(pcm, 4096);
      computeStats(pcm, rightL, rightR, diffRms, peak);
      check(rightR > 0.01, "right-pan output is audible");
      check(rightR > rightL * 2.5, "right-pan source has much stronger Right channel RMS");
      engine.stopAll();
      engine.shutdown();
    }

    // Clear LOS vs occluded wall source (same proximity, compare total & HF energy)
    plat::native::manualClock(true);
    double clearRmsL = 0.0, clearRmsR = 0.0, clearDiff = 0.0, clearPeak = 0.0;
    {
      SpatialAudioEngine engine;
      check(engine.init(), "init clear-LOS engine");
      engine.registerClip("noise", noiseBuf);
      SpatialSourceParams p;
      p.position = Vector3(0.0, 0.0, -2.0);
      p.refDistance = 2.0;
      p.occlusion = 0.0;
      p.enableDoppler = false;
      check(engine.playClip3D("noise", p) != kInvalidVoice, "play clear-LOS voice");
      std::vector<float> pcm;
      mixStereo(pcm, 4096);
      computeStats(pcm, clearRmsL, clearRmsR, clearDiff, clearPeak);
      check(clearRmsL > 0.02, "clear-LOS output is audible");
      engine.stopAll();
      engine.shutdown();
    }

    plat::native::manualClock(true);
    double occRmsL = 0.0, occRmsR = 0.0, occDiff = 0.0, occPeak = 0.0;
    {
      SpatialAudioEngine engine;
      check(engine.init(), "init occluded engine");
      engine.registerClip("noise", noiseBuf);
      SpatialSourceParams p;
      p.position = Vector3(0.0, 0.0, -2.0);
      p.refDistance = 2.0;
      p.occlusion = 1.0;
      p.enableDoppler = false;
      check(engine.playClip3D("noise", p) != kInvalidVoice, "play occluded voice");
      std::vector<float> pcm;
      mixStereo(pcm, 4096);
      computeStats(pcm, occRmsL, occRmsR, occDiff, occPeak);
      const double clearTotal = std::sqrt(clearRmsL * clearRmsL + clearRmsR * clearRmsR);
      const double occTotal = std::sqrt(occRmsL * occRmsL + occRmsR * occRmsR);
      check(occTotal < clearTotal * 0.5, "occluded source has much lower total RMS");
      check(occDiff < clearDiff * 0.5, "occluded source has much lower high-frequency energy");
      engine.stopAll();
      engine.shutdown();
    }
  }
}

void testProceduralClipsAndLifecycle() {
  plat::native::manualClock(true);
  audioNative::setAutoplayAllowed(true);

  std::size_t probeAlive = 0;
  {
    SpatialAudioEngine engine;
    check(engine.init(), "init engine for procedural clips");
    engine.registerDefaultCombatClips();

    const char* const clipNames[] = {
        "gunshot_carbine556", "gunshot_pistol9mm", "gunshot_dmr762", "supersonic_crack",
        "explosion",          "impact_concrete",   "impact_wood",       "impact_steel",
        "impact_glass",       "impact_flesh",      "dryfire",           "shell_casing",
    };

    for (const char* name : clipNames) {
      check(engine.hasClip(name), "registered default combat clip exists");
      const AudioBuffer buf = engine.getClip(name);
      check(static_cast<bool>(buf), "clip buffer valid");
      check(buf.length() > 256, "clip buffer has meaningful duration");
      const std::vector<float> data = buf.getChannelData(0);
      float peak = 0.0f;
      double sumSq = 0.0;
      for (float s : data) {
        check(std::isfinite(s), "procedural clip sample finite");
        check(s >= -0.951f && s <= 0.951f, "procedural clip sample non-clipping");
        peak = std::max(peak, std::fabs(s));
        sumSq += static_cast<double>(s) * s;
      }
      check(peak > 0.2f, "procedural clip non-silent peak");
      check(std::sqrt(sumSq / static_cast<double>(data.size())) > 0.01,
            "procedural clip non-silent RMS");
    }

    // Also exercise every synthesizer function directly.
    {
      AudioContext ctx = engine.context();
      const std::array<AudioBuffer, 6> directClips = {
          synthesizeGunshotClip(ctx, GunshotCaliber::Carbine556),
          synthesizeSupersonicCrackClip(ctx),
          synthesizeExplosionClip(ctx),
          synthesizeImpactClip(ctx, ImpactSurfaceKind::Steel),
          synthesizeDryFireClip(ctx),
          synthesizeShellCasingClip(ctx),
      };
      for (const AudioBuffer& buf : directClips) {
        check(static_cast<bool>(buf) && buf.length() > 0, "direct synth clip valid");
        const std::vector<float> data = buf.getChannelData(0);
        float peak = 0.0f;
        for (float s : data) {
          check(std::isfinite(s), "direct synth sample finite");
          check(s >= -0.951f && s <= 0.951f, "direct synth sample non-clipping");
          peak = std::max(peak, std::fabs(s));
        }
        check(peak > 0.2f, "direct synth non-silent");
      }
    }

    // Mix a salvo of multiple procedural clips and verify finite, bounded, audible stereo PCM.
    SpatialSourceParams p;
    p.refDistance = 2.0;
    p.enableDoppler = false;
    p.position = Vector3(-3.0, 0.0, -2.0);
    check(engine.playClip3D("gunshot_carbine556", p) != kInvalidVoice, "play carbine");
    p.position = Vector3(3.0, 0.0, -2.0);
    check(engine.playClip3D("explosion", p) != kInvalidVoice, "play explosion");
    p.position = Vector3(0.0, 0.0, -2.0);
    p.indoorFactor = 0.8;
    check(engine.playClip3D("impact_steel", p) != kInvalidVoice, "play impact steel");

    std::vector<float> pcm;
    mixStereo(pcm, 4096);
    double rmsL = 0.0, rmsR = 0.0, diffRms = 0.0, peak = 0.0;
    computeStats(pcm, rmsL, rmsR, diffRms, peak);
    check(rmsL > 0.005 || rmsR > 0.005, "combat salvo mix is audible");
    check(peak <= 1.001, "combat salvo mix stays within [-1, 1]");

    // Voice lifecycle: non-looping voice is pruned after its duration.
    engine.stopAll();
    check(engine.activeVoiceCount() == 0, "stopAll clears voices");
    plat::native::manualClock(true);
    SpatialSourceParams dry;
    dry.position = Vector3(0.0, 0.0, -2.0);
    dry.enableDoppler = false;
    dry.loop = false;
    const VoiceHandle dryHandle = engine.playClip3D("dryfire", dry);
    check(dryHandle != kInvalidVoice, "play dryfire voice");
    check(engine.activeVoiceCount() == 1, "dryfire voice active");
    check(engine.updateVoice(dryHandle, dry), "updateVoice succeeds");
    plat::native::advance(300.0);
    engine.updateAll();
    check(engine.activeVoiceCount() == 0, "finished non-looping voice pruned by updateAll");

    // Looping voice persists until stopped.
    SpatialSourceParams loopP = dry;
    loopP.loop = true;
    const VoiceHandle loopHandle = engine.playClip3D("shell_casing", loopP);
    check(loopHandle != kInvalidVoice, "play looping voice");
    plat::native::advance(1500.0);
    engine.updateAll();
    check(engine.activeVoiceCount() == 1, "looping voice stays active");
    engine.stopAll();
    check(engine.activeVoiceCount() == 0, "looping voice cleared by stopAll");

    // Shutdown releases all held nodes/clips.
    engine.shutdown();
    check(!engine.initialized(), "engine reports uninitialized after shutdown");
    probeAlive = static_cast<std::size_t>(audioNative::alive());
  }

  check(audioDetail::endedCount() == 0, "no leaked ended handlers");
  check(probeAlive == 0, "no leaked audio host objects after engine shutdown");
}

}  // namespace

int main() {
  testWavRoundTripAndFormats();
  testSpatialMath();
  testEngineStereoPanAndOcclusion();
  testProceduralClipsAndLifecycle();
  std::printf("audio3d_test: ALL PASSED\n");
  return 0;
}
