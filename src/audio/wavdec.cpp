// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Clean-room RIFF/WAVE PCM & IEEE-float audio decoder and encoder for Progressive Engine.
 */
#include "audio/wavdec.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace fs::audio {

namespace {

constexpr std::uint16_t kFormatPcm = 0x0001;
constexpr std::uint16_t kFormatIeeeFloat = 0x0003;
constexpr std::uint16_t kFormatExtensible = 0xFFFE;

constexpr std::uint8_t kSubformatTail[14] = {
    0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x80,
    0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71,
};

bool readU16LE(const std::uint8_t* p, std::uint16_t& out) {
  out = static_cast<std::uint16_t>(p[0]) | (static_cast<std::uint16_t>(p[1]) << 8);
  return true;
}

bool readU32LE(const std::uint8_t* p, std::uint32_t& out) {
  out = static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
        (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
  return true;
}

void writeU16LE(std::uint8_t* p, std::uint16_t v) {
  p[0] = static_cast<std::uint8_t>(v & 0xFFu);
  p[1] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
}

void writeU32LE(std::uint8_t* p, std::uint32_t v) {
  p[0] = static_cast<std::uint8_t>(v & 0xFFu);
  p[1] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
  p[2] = static_cast<std::uint8_t>((v >> 16) & 0xFFu);
  p[3] = static_cast<std::uint8_t>((v >> 24) & 0xFFu);
}

bool chunkIdEquals(const std::uint8_t* p, const char tag[4]) {
  return p[0] == static_cast<std::uint8_t>(tag[0]) && p[1] == static_cast<std::uint8_t>(tag[1]) &&
         p[2] == static_cast<std::uint8_t>(tag[2]) && p[3] == static_cast<std::uint8_t>(tag[3]);
}

bool fail(std::string* why, const char* message) {
  if (why) *why = message;
  return false;
}

bool subformatMatches(const std::uint8_t* guid, std::uint16_t expectedTag) {
  std::uint16_t tag = 0;
  readU16LE(guid, tag);
  if (tag != expectedTag) return false;
  return std::memcmp(guid + 2, kSubformatTail, sizeof(kSubformatTail)) == 0;
}

}  // namespace

bool decodeWav(const std::uint8_t* bytes,
               std::size_t size,
               WavData& out,
               std::string* why) {
  out = WavData{};
  if (!bytes || size < 12) return fail(why, "WAV buffer is empty or shorter than 12-byte RIFF header");
  if (!chunkIdEquals(bytes, "RIFF")) return fail(why, "Missing RIFF header signature");
  if (!chunkIdEquals(bytes + 8, "WAVE")) return fail(why, "Missing WAVE format signature");

  std::uint32_t riffSize = 0;
  readU32LE(bytes + 4, riffSize);
  if (riffSize < 4) return fail(why, "Invalid RIFF payload size");
  const std::uint64_t declaredEnd = 8ULL + static_cast<std::uint64_t>(riffSize);
  if (declaredEnd > size) return fail(why, "RIFF payload extends past end of buffer");
  const std::size_t limit = static_cast<std::size_t>(declaredEnd);

  bool haveFmt = false;
  bool haveData = false;
  std::uint16_t formatTag = 0;
  std::uint16_t channels = 0;
  std::uint32_t sampleRate = 0;
  std::uint16_t blockAlign = 0;
  std::uint16_t bitsPerSample = 0;
  std::size_t dataOffset = 0;
  std::size_t dataSize = 0;

  std::size_t pos = 12;
  while (pos + 8 <= limit) {
    const std::uint8_t* chunkId = bytes + pos;
    std::uint32_t chunkSize = 0;
    readU32LE(bytes + pos + 4, chunkSize);
    pos += 8;

    if (static_cast<std::size_t>(chunkSize) > limit - pos) {
      return fail(why, "Sub-chunk payload extends past RIFF end");
    }

    if (chunkIdEquals(chunkId, "fmt ")) {
      if (chunkSize < 16) return fail(why, "fmt chunk is shorter than 16 bytes");
      const std::uint8_t* p = bytes + pos;
      readU16LE(p + 0, formatTag);
      readU16LE(p + 2, channels);
      readU32LE(p + 4, sampleRate);
      readU16LE(p + 12, blockAlign);
      readU16LE(p + 14, bitsPerSample);

      if (formatTag == kFormatExtensible) {
        if (chunkSize < 40) return fail(why, "WAVE_FORMAT_EXTENSIBLE fmt chunk is shorter than 40 bytes");
        std::uint16_t cbSize = 0;
        readU16LE(p + 16, cbSize);
        if (cbSize < 22 || static_cast<std::size_t>(cbSize) + 18 > static_cast<std::size_t>(chunkSize)) {
          return fail(why, "Invalid WAVE_FORMAT_EXTENSIBLE extension size");
        }
        std::uint16_t validBits = 0;
        readU16LE(p + 18, validBits);
        if (validBits > bitsPerSample) return fail(why, "Valid bits exceed container bits per sample");
        const std::uint8_t* guid = p + 24;
        if (subformatMatches(guid, kFormatPcm)) {
          formatTag = kFormatPcm;
        } else if (subformatMatches(guid, kFormatIeeeFloat)) {
          formatTag = kFormatIeeeFloat;
        } else {
          return fail(why, "Unsupported WAVE_FORMAT_EXTENSIBLE subformat GUID");
        }
      }

      if (formatTag != kFormatPcm && formatTag != kFormatIeeeFloat) {
        return fail(why, "Unsupported WAV format tag");
      }
      if (channels < 1 || channels > 8) return fail(why, "Unsupported WAV channel count");
      if (sampleRate < 8000 || sampleRate > 384000) return fail(why, "Unsupported WAV sample rate");
      if (formatTag == kFormatPcm) {
        if (bitsPerSample != 8 && bitsPerSample != 16 && bitsPerSample != 24 && bitsPerSample != 32) {
          return fail(why, "Unsupported PCM bit depth");
        }
      } else {
        if (bitsPerSample != 32) return fail(why, "Unsupported IEEE float bit depth");
      }
      const std::uint16_t bytesPerSample = static_cast<std::uint16_t>(bitsPerSample / 8);
      const std::uint16_t expectedAlign = static_cast<std::uint16_t>(channels * bytesPerSample);
      if (blockAlign != expectedAlign) return fail(why, "Invalid WAV block alignment");
      haveFmt = true;
    } else if (chunkIdEquals(chunkId, "data")) {
      if (!haveData) {
        dataOffset = pos;
        dataSize = static_cast<std::size_t>(chunkSize);
        haveData = true;
      }
    }

    pos += static_cast<std::size_t>(chunkSize);
    if ((chunkSize & 1u) != 0u && pos < limit) {
      ++pos;  // RIFF word-alignment pad byte after odd-sized chunks
    }
  }

  if (!haveFmt) return fail(why, "Missing fmt chunk");
  if (!haveData) return fail(why, "Missing data chunk");

  const std::size_t frameBytes = static_cast<std::size_t>(blockAlign);
  if (frameBytes == 0 || dataSize % frameBytes != 0) {
    return fail(why, "WAV data chunk length is not frame-aligned");
  }
  const std::size_t frameCount = dataSize / frameBytes;

  out.channels = static_cast<int>(channels);
  out.sampleRate = static_cast<int>(sampleRate);
  out.bitsPerSample = static_cast<int>(bitsPerSample);
  out.frameCount = frameCount;
  out.channelData.assign(out.channels, std::vector<float>(frameCount, 0.0f));

  const std::uint8_t* dp = bytes + dataOffset;
  const std::size_t bytesPerSample = static_cast<std::size_t>(bitsPerSample / 8);

  for (std::size_t i = 0; i < frameCount; ++i) {
    const std::uint8_t* frame = dp + i * frameBytes;
    for (int c = 0; c < out.channels; ++c) {
      const std::uint8_t* sp = frame + static_cast<std::size_t>(c) * bytesPerSample;
      float sample = 0.0f;
      if (formatTag == kFormatIeeeFloat) {
        std::uint32_t raw = 0;
        readU32LE(sp, raw);
        float f = 0.0f;
        std::memcpy(&f, &raw, sizeof(f));
        sample = std::isfinite(f) ? std::clamp(f, -1.0f, 1.0f) : 0.0f;
      } else if (bitsPerSample == 8) {
        sample = (static_cast<float>(sp[0]) - 128.0f) / 128.0f;
      } else if (bitsPerSample == 16) {
        std::uint16_t raw = 0;
        readU16LE(sp, raw);
        const std::int16_t s = static_cast<std::int16_t>(raw);
        sample = static_cast<float>(s) / 32768.0f;
      } else if (bitsPerSample == 24) {
        std::uint32_t raw = static_cast<std::uint32_t>(sp[0]) |
                            (static_cast<std::uint32_t>(sp[1]) << 8) |
                            (static_cast<std::uint32_t>(sp[2]) << 16);
        if ((raw & 0x800000u) != 0u) raw |= 0xFF000000u;
        const std::int32_t s = static_cast<std::int32_t>(raw);
        sample = static_cast<float>(static_cast<double>(s) / 8388608.0);
      } else {
        std::uint32_t raw = 0;
        readU32LE(sp, raw);
        const std::int32_t s = static_cast<std::int32_t>(raw);
        sample = static_cast<float>(static_cast<double>(s) / 2147483648.0);
      }
      out.channelData[static_cast<std::size_t>(c)][i] = sample;
    }
  }

  if (why) why->clear();
  return true;
}

bool decodeWav(const std::vector<std::uint8_t>& bytes,
               WavData& out,
               std::string* why) {
  return decodeWav(bytes.data(), bytes.size(), out, why);
}

std::vector<std::uint8_t> encodeWav16(const std::vector<std::vector<float>>& channelData,
                                      int sampleRate) {
  if (channelData.empty() || sampleRate <= 0) return {};
  const std::size_t channels = channelData.size();
  if (channels > 8 || sampleRate < 8000 || sampleRate > 384000) return {};

  std::size_t frameCount = channelData[0].size();
  for (std::size_t c = 1; c < channels; ++c) {
    frameCount = std::min(frameCount, channelData[c].size());
  }

  const std::uint64_t dataBytes64 = static_cast<std::uint64_t>(frameCount) * channels * 2ULL;
  if (dataBytes64 > std::numeric_limits<std::uint32_t>::max() - 36ULL) return {};
  const std::uint32_t dataBytes = static_cast<std::uint32_t>(dataBytes64);
  const std::uint32_t riffSize = 36u + dataBytes;
  const std::uint16_t blockAlign = static_cast<std::uint16_t>(channels * 2u);
  const std::uint32_t byteRate = static_cast<std::uint32_t>(sampleRate) * blockAlign;

  std::vector<std::uint8_t> out(static_cast<std::size_t>(44u + dataBytes), 0);
  std::memcpy(out.data() + 0, "RIFF", 4);
  writeU32LE(out.data() + 4, riffSize);
  std::memcpy(out.data() + 8, "WAVE", 4);
  std::memcpy(out.data() + 12, "fmt ", 4);
  writeU32LE(out.data() + 16, 16);
  writeU16LE(out.data() + 20, kFormatPcm);
  writeU16LE(out.data() + 22, static_cast<std::uint16_t>(channels));
  writeU32LE(out.data() + 24, static_cast<std::uint32_t>(sampleRate));
  writeU32LE(out.data() + 28, byteRate);
  writeU16LE(out.data() + 32, blockAlign);
  writeU16LE(out.data() + 34, 16);
  std::memcpy(out.data() + 36, "data", 4);
  writeU32LE(out.data() + 40, dataBytes);

  std::uint8_t* dp = out.data() + 44;
  for (std::size_t i = 0; i < frameCount; ++i) {
    for (std::size_t c = 0; c < channels; ++c) {
      float v = channelData[c][i];
      if (!std::isfinite(v)) v = 0.0f;
      v = std::clamp(v, -1.0f, 1.0f);
      const long rounded = std::lround(static_cast<double>(v) * 32767.0);
      const long clamped = std::clamp(rounded, -32768L, 32767L);
      writeU16LE(dp, static_cast<std::uint16_t>(static_cast<std::int16_t>(clamped)));
      dp += 2;
    }
  }
  return out;
}

AudioBuffer makeWavAudioBuffer(AudioContext& ctx, const WavData& wav) {
  if (!ctx) return AudioBuffer();
  if (wav.channels < 1 || wav.channels > 8 || wav.sampleRate <= 0 || wav.frameCount == 0) {
    return AudioBuffer();
  }
  if (wav.frameCount > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    return AudioBuffer();
  }
  AudioBuffer buf = ctx.createBuffer(wav.channels, static_cast<int>(wav.frameCount),
                                     static_cast<double>(wav.sampleRate));
  if (!buf) return buf;
  for (int c = 0; c < wav.channels; ++c) {
    if (static_cast<std::size_t>(c) < wav.channelData.size()) {
      const std::vector<float>& ch = wav.channelData[static_cast<std::size_t>(c)];
      if (!ch.empty()) buf.copyToChannel(ch, c, 0);
    }
  }
  return buf;
}

}  // namespace fs::audio
