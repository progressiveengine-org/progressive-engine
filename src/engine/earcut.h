// SPDX-License-Identifier: AGPL-3.0-only
// Origin: earcut 3.2.4 (https://github.com/mapbox/earcut, ISC licence – NOTICE.md), src/earcut.js
/**
 * Simple-polygon ear-clipping triangulator (`fs::gen::earcut`, Mapbox Earcut 3.2.4, ISC).
 *
 * Pipeline role & callers (4 source files):
 * - Used by `worldgen/roadmesh.cpp` (junction carriageway polygons), `worldgen/buildings.cpp`
 *   (building roof/footprint caps), and `editor/tools/building_roof.cpp`.
 *
 * Why a dedicated copy separate from `engine/curves.h`:
 * - The offline map pipeline runs npm `earcut@3.2.4` whereas `engine/curves.h` mirrors
 *   Three.js's older `earcut@3.0.2`. Keeping exact 3.2.4 semantics here guarantees editor-
 *   regenerated junction/building meshes produce identical triangulation to baked map tiles.
 * - Supports simple hole-free rings (no hole bridging), automatically activating 15-bit
 *   Morton Z-order spatial hashing when `vertexCount > 80` for O(n log n) ear queries.
 */
#pragma once

#include <cstdint>
#include <vector>

namespace fs::gen {

/** The triangles (three indices each) of the polygon x0, y0, x1, y1, … (`dim` numbers per corner, the first two used). */
std::vector<uint32_t> earcut(const std::vector<double>& data, int dim = 2);

}  // namespace fs::gen
