// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/world/tarindex.ts @ v1.7.7
/**
 * Streaming, O(1)-memory TAR archive indexer used to build byte-offset lookup tables
 * (`MTI1` indices in `world/mappack.cpp` and shared-part tar tables in `world/sharedparts.cpp`).
 *
 * Pipeline role & callers:
 * - Called by `world/mappack.cpp` when indexing multi-gigabyte release `map.tar` packs
 *   as they stream from disk or browser storage, and by `world/sharedparts.cpp` when
 *   indexing modular shared map parts.
 * - Unlike `readTar()` in `world/mappart.h` (which buffers small archives in memory),
 *   `TarIndexer` holds at most one 512-byte header block (plus an optional `<= 1 MiB`
 *   metadata payload for GNU `'L'` long names or POSIX `'x'` pax headers) so gigabyte
 *   archives can be indexed in arbitrary chunk sizes without RAM spikes.
 *
 * Format coverage & path normalization:
 * - Supports V7 old-style headers, POSIX ustar (`magic == "ustar"`, concatenating
 *   345..499 prefix with 0..99 name), GNU long-name extensions (type `'L'`), POSIX pax
 *   extended headers (type `'x'`, extracting `path` and `size`), and both ASCII octal
 *   and GNU base-256 (`high bit 0x80`) numeric fields for > 8 GiB offsets/sizes.
 * - Normalizes entry paths via `mapPath()`: backslashes -> `/`, strips leading `./`, `/`,
 *   and the release wrapper prefix `"map/"`, so `"./map/tiles/270_458.fsb"` becomes
 *   `"tiles/270_458.fsb"`.
 * - Offsets and sizes use IEEE-754 `double` (exact integer precision up to 2^53 ~= 9 PB)
 *   for parity with the original JS/WASM32 file-API offsets.
 */
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs {

/**
 * Single regular file located inside a tar archive by `TarIndexer`.
 * `offset` points directly to the first payload byte (past the 512-byte header), shifted
 * by the indexer's `base` offset for concatenated multi-part archives.
 */
struct TarIndexEntry {
  /** Normalized map-relative file path (e.g., `"map.json"`, `"tiles/270_458.fsb"`). */
  std::string path;
  /** Byte offset of the first file byte (`base` + archive offset; exact up to 2^53). */
  double offset = 0;
  /** Unpadded regular file length in bytes. */
  double size = 0;
};

/** Exception thrown on invalid tar checksums, non-octal sizes, oversized metadata, or truncation. */
class TarError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

/**
 * Normalize a raw archive entry name into a canonical map-relative lookup key:
 * replaces `\` with `/`, strips repeated leading `./` and `/`, and removes a leading `"map/"`.
 */
std::string mapPath(const std::string& name);

/**
 * Incremental byte-stream state machine that parses 512-byte tar blocks and invokes
 * `onEntry` for each regular file (`type == '0'`, `'\0'`, or `'7'`).
 *
 * Edge-case invariants:
 * - An all-zero 512-byte block sets `ended = true`; any trailing padding blocks are still
 *   counted in `pos` but not parsed.
 * - `finish()` rejects streams cut off mid-header (`have_ > 0`) or mid-entry (`skip_ > 0`),
 *   while tolerating archives that omit the standard two trailing zero blocks.
 */
class TarIndexer {
 public:
  explicit TarIndexer(std::function<void(const TarIndexEntry&)> onEntry, double base = 0);

  /** the place of the next byte pushed: `base` plus what came before */
  double pos = 0;
  /** the archive's end was seen (what comes after it is ignored) */
  bool ended = false;
  /** how many files were reported */
  int count = 0;

  /** the next piece of the stream (throws TarError when it is no tar) */
  void push(const uint8_t* chunk, size_t length);
  void push(const std::vector<uint8_t>& chunk) { push(chunk.data(), chunk.size()); }
  /** The stream is over: was the archive whole?  (throws TarError when not) */
  void finish();

 private:
  std::function<void(const TarIndexEntry&)> onEntry_;
  std::array<uint8_t, 512> header_{};
  size_t have_ = 0;
  /** bytes of the current entry (with its padding) still to come */
  double skip_ = 0;
  /** a long name or pax header being read: its bytes, how many of them are wanted */
  std::optional<std::vector<uint8_t>> meta_;
  size_t metaHave_ = 0;
  char metaKind_ = 0;
  std::optional<std::string> longName_, paxPath_;
  std::optional<double> paxSize_;

  void readHeader();
  void endMeta();
};

}  // namespace fs
