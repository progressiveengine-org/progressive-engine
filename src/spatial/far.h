// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/world/far.ts @ v1.7.7
/**
 * Coarse 100 m horizon terrain and urban-density grid (`FarGround`, `"FAR1"` / `"FAR2"`
 * binary container `far.bin.gz`).
 *
 * Pipeline role & callers (11 source files + 7 tests):
 * - Generated offline (`tools/build-far.ts`), synthesized for blank editor maps (`world/newmap.h`),
 *   re-baked or cropped by `editor/bake.h` and `patch/mapcut.cpp`, and rendered beyond the
 *   loaded 500 m tile window by `render/far.h` and airplane/trip camera systems (`game/farfollow.h`,
 *   `game/game_plane.cpp`, `game/game_trips.cpp`).
 *
 * Exact `"FAR1"` / `"FAR2"` binary wire layout (little-endian, uncompressed inside `.gz`):
 * ```
 *   Header (32 bytes):
 *     [0..3]   ASCII magic "FAR1" (no buildings) or "FAR2" (with building height layer)
 *     [4..23]  5 x i32: minX, minZ, cell (typically 100 m), w, h
 *     [24..31] 2 x f32: base (metres ASL), step (metres per u16 tick)
 *   Payload (N = w * h samples, row-major in Z then X):
 *     heights[N]    (u16 LE, 2*N bytes): height = base + v * step, or FAR_NONE (65535) if absent
 *     cover[N]      (u8,     N bytes):   Cover enum class (world/cover.h)
 *     buildings[N]  (u8,     N bytes, FAR2 only): mean building height in half-metres (0 = none)
 * ```
 */
#pragma once

#include <cstdint>
#include <optional>
#include <vector>

namespace fs {

/** metres between the points */
inline constexpr double FAR_CELL = 100;
/** the height of a point where no ground is known */
inline constexpr int FAR_NONE = 65535;

struct FarGround {
  int minX = 0;
  int minZ = 0;
  int cell = 0;
  int w = 0;
  int h = 0;
  /** metres: base + v · step, FAR_NONE where none */
  double base = 0;
  double step = 0;
  std::vector<uint16_t> heights;
  std::vector<uint8_t> cover;
  /** how tall the buildings around each point are (half metres; 0: none there) – null in a file without them */
  std::optional<std::vector<uint8_t>> buildings;
};

/** Read far.bin (already inflated); null if it is not one. */
std::optional<FarGround> parseFar(const std::vector<uint8_t>& buf);
/** 2.4 (N6, editor/bake.h): far.bin written (not deflated) as tools/build-far.ts writes it – "FAR2" with the buildings, "FAR1" without. */
std::vector<uint8_t> packFar(const FarGround& f);

/**
 * What kind of place a point lies in, by the buildings around it: 0 no
 * buildings (the open country), 1 small houses (up to two storeys), 2 rows
 * of houses and blocks of flats, 3 tall buildings (the middle of a town) –
 * -1 if the file does not say.
 */
int farBuilt(const FarGround& f, double x, double z);

/** The far ground's height at a place (bilinear between its points), NaN outside it. */
double farHeight(const FarGround& f, double x, double z);

}  // namespace fs
