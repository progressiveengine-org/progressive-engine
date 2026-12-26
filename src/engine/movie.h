// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic offline & tiled frame-sequence / WebCodecs movie renderer contract and helpers (`pe_engine`).
 *
 * Supports arbitrary target resolutions up to 8K (`7680x4320`) by tiling renders larger than
 * the GPU's maximum framebuffer/viewport side via `movieParts()`, plus ETA and memory estimation.
 */
#pragma once

#include <functional>
#include <string>

namespace fs {

struct MovieJob {
  /** Scene document serialized as text. */
  std::string scene;
  /** Output picture size and frame rate (`0`: use scene defaults). */
  int width = 0;
  int height = 0;
  double fps = 0;
  /** Native host output directory for PNG frames (`""`: step scene without writing files). */
  std::string out;
  /** Maximum tile edge in pixels when splitting oversized frames (`0`: 4096 or GPU max). */
  int tile = 0;
  /** Maximum number of frames to render (`0`: entire scene duration). */
  int maxFrames = 0;
  /** Browser download filename. */
  std::string file = "movie.webm";
  /** Progress callback `(doneFrames, totalFrames)`. */
  std::function<void(int done, int total)> progress;
  /** Completion callback `(ok, outputPathOrError)`. */
  std::function<void(bool ok, const std::string& what)> finished;
};

/** Standard resolution presets ("720p" .. "8K"). */
struct MovieSize {
  const char* name;
  int width;
  int height;
};
inline constexpr MovieSize MOVIE_SIZES[] = {
    {"720p", 1280, 720},
    {"1080p", 1920, 1080},
    {"1440p", 2560, 1440},
    {"4K", 3840, 2160},
    {"8K", 7680, 4320},
};

/** Maximum supported output picture dimensions (8K UHD). */
inline constexpr int MOVIE_MAX_W = 7680;
inline constexpr int MOVIE_MAX_H = 4320;

/**
 * Estimated remaining render time formatted as `"m:ss"` or `"h:mm:ss"`.
 * Returns `""` until at least 5 frames and 1 second have elapsed.
 */
std::string movieEta(int done, int total, double elapsedMs);

/** Tile grid decomposition (`nx x ny` tiles of `tw x th` pixels) for a frame of `width x height`. */
struct MovieParts {
  int nx = 1, ny = 1, tw = 0, th = 0;
};
MovieParts movieParts(int width, int height, int most);

/** Rough peak GPU/encoder memory estimate in megabytes for a movie of `width x height`. */
double movieMemoryMb(int width, int height);

}  // namespace fs
