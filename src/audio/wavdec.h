// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Clean-room RIFF/WAVE PCM & IEEE-float audio decoder and encoder for Progressive Engine.
 * Works identically on native (Linux/Windows/macOS/Android) and WebAssembly without
 * external codec dependencies.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "platform/audio.h"

namespace fs::audio {

struct WavData {
  int channels = 0;
  int sampleRate = 0;
  int bitsPerSample = 0;
  std::size_t frameCount = 0;
  /** One float vector per channel, normalized to [-1, 1], each of length `frameCount`. */
  std::vector<std::vector<float>> channelData;
};

/**
 * Decodes an in-memory RIFF/WAVE file supporting 8-bit unsigned PCM, 16-bit signed PCM,
 * 24-bit signed PCM, and 32-bit IEEE float PCM (mono or multi-channel).
 */
bool decodeWav(const std::uint8_t* bytes,
               std::size_t size,
               WavData& out,
               std::string* why = nullptr);

bool decodeWav(const std::vector<std::uint8_t>& bytes,
               WavData& out,
               std::string* why = nullptr);

/**
 * Encodes normalized float channel samples into a 16-bit signed PCM RIFF/WAVE byte stream.
 */
std::vector<std::uint8_t> encodeWav16(const std::vector<std::vector<float>>& channelData,
                                      int sampleRate);

/**
 * Uploads decoded WAV channels into a Progressive Engine `fs::AudioBuffer`.
 */
AudioBuffer makeWavAudioBuffer(AudioContext& ctx, const WavData& wav);

}  // namespace fs::audio
