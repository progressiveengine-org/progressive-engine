// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file sierra_water_shaders.h
 * @brief Portable GLSL ES 3.00 / WebGL2 shader builders for the Sierra Water
 *        3.0.0 optical, wave, caustic, foam, Kelvin-wake and GGX-reflection pipeline.
 *
 * Used by `glsl_gen.cpp` for `"fs-terrain|fs-season-terrain|fs-water-terrain"` and
 * `"fs-far|fs-season-far|fs-water-far"`, and by standalone shader validation tests.
 */
#pragma once

#include <string>

namespace fs::sierra {

/** Vertex shader source for terrain water patch (`fs-water-terrain`). */
const char* sierraWaterTerrainVertex();

/** Fragment shader source for terrain water patch (`fs-water-terrain`, ES 3.00 compatible). */
const char* sierraWaterTerrainFragment();

/** Vertex shader source for far-horizon water patch (`fs-water-far`). */
const char* sierraWaterFarVertex();

/** Fragment shader source for far-horizon water patch (`fs-water-far`, ES 3.00 compatible). */
const char* sierraWaterFarFragment();

/**
 * Standalone "#version 300 es" fragment shader bodies (prefixed by `#version 300 es` and
 * output/precision declarations) for direct GLSL ES 3.00 compile verification.
 */
const char* sierraWaterTerrainFragmentES300();
const char* sierraWaterFarFragmentES300();

/** Space-separated list of all uniforms declared by the Sierra Water shaders. */
const char* sierraWaterUniformNames();

/**
 * Shared GLSL helper chunk implementing Sierra Water's:
 *  - exact dielectric filmFresnel (IOR 1.333)
 *  - anisotropic GGX directSunGGX + golden-hour solar arc
 *  - multi-scale surface-atlas normal synthesis (26.4 m / 5.82 m + 4-mode swell + capillary)
 *  - dual-layer caustic atlas focusing
 *  - lacy Worley cellular shore foam & rhythmic swash run-up
 *  - 8-slot vehicle wading Kelvin V-wake & ripple stamps
 */
const char* sierraWaterChunkPars();

}  // namespace fs::sierra
