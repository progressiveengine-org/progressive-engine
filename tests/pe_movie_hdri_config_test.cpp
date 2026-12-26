// SPDX-License-Identifier: AGPL-3.0-only
// LINK: engine physics core platform
/**
 * Standalone Progressive Engine unit tests for Wave 4 additions:
 *  - `core/config.h`: engine-neutral default branding (`ProgressiveEngine` / `pe`)
 *  - `engine/movie.h`: tiled 8K frame layout (`movieParts`), ETA (`movieEta`), memory estimate
 *  - `engine/hdri.h`: Radiance `.hdr` RGBE decoding, Reinhard tone-mapping, and sun direction
 *  - `physics/pe_destructible_world.h`: engine-neutral `ProvingStreet3DSolver`
 */
#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>

#include "core/config.h"
#include "engine/hdri.h"
#include "engine/movie.h"
#include "physics/pe_destructible_world.h"

using namespace fs;

namespace {

Bytes makeFlatRadianceHdr(int w, int h, int sunX, int sunY) {
  const std::string header =
      "#?RADIANCE\n"
      "FORMAT=32-bit_rle_rgbe\n"
      "\n"
      "-Y " + std::to_string(h) + " +X " + std::to_string(w) + "\n";
  Bytes out(header.begin(), header.end());
  out.reserve(out.size() + static_cast<size_t>(w) * static_cast<size_t>(h) * 4);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      if (x == sunX && y == sunY) {
        // Very bright white sun pixel: exponent 140 -> 2^4 = 16x radiance
        out.push_back(240);
        out.push_back(235);
        out.push_back(220);
        out.push_back(140);
      } else {
        // Soft blue sky pixel
        out.push_back(80);
        out.push_back(120);
        out.push_back(200);
        out.push_back(128);
      }
    }
  }
  return out;
}

void testDefaultBranding() {
  assert(std::string(PE_GAME_NAME) == "ProgressiveEngine");
  assert(std::string(PE_APP_TITLE) == "ProgressiveEngine");
  assert(std::string(PE_LOG_TAG) == "pe");
}

void testMovieHelpers() {
  assert(movieEta(4, 100, 9000).empty());
  assert(movieEta(100, 100, 9000).empty());
  assert(movieEta(10, 100, 5000) == "0:45");
  assert(movieEta(100, 9100, 100000) == "2:30:00");

  const MovieParts p8k = movieParts(7680, 4320, 4096);
  assert(p8k.nx == 2 && p8k.ny == 2 && p8k.tw == 3840 && p8k.th == 2160);
  const MovieParts p4k = movieParts(3840, 2160, 4096);
  assert(p4k.nx == 1 && p4k.ny == 1);

  assert(movieMemoryMb(1920, 1080) < 150.0);
  assert(movieMemoryMb(3840, 2160) > 350.0);
}

void testHdriDecoder() {
  const Bytes bad = {'n', 'o', 't', 'h', 'd', 'r'};
  const HdriSky fail = decodeRadianceHdr(bad, "custom.err");
  assert(!fail.ok() && fail.why == "custom.err");

  const Bytes hdr = makeFlatRadianceHdr(16, 8, 4, 1);
  const HdriSky sky = decodeRadianceHdr(hdr);
  assert(sky.ok());
  assert(sky.w == 16 && sky.h == 8);
  assert(sky.rgba->size() == 16u * 8u * 4u);
  // Sun at y=1 of 8 sits well above horizon (sunUp > 0).
  assert(sky.sunUp > 0.5);
  // Sun pixel is brighter than average sky pixel.
  const size_t sunIdx = (1u * 16u + 4u) * 4u;
  const size_t skyIdx = (6u * 16u + 12u) * 4u;
  assert((*sky.rgba)[sunIdx] > (*sky.rgba)[skyIdx]);
  assert((*sky.rgba)[sunIdx + 3] == 255);
}

void testNeutralDestructibleSolver() {
  pe::physics::ProvingStreet3DSolver solver;
  solver.armIntact();
  solver.launch();
  const auto sum = solver.step(0.05);
  assert(std::isfinite(sum.veh_speed_kmh) && sum.launched);
}

}  // namespace

int main() {
  testDefaultBranding();
  testMovieHelpers();
  testHdriDecoder();
  testNeutralDestructibleSolver();
  std::printf("pe_movie_hdri_config_test: all checks passed\n");
  return 0;
}
