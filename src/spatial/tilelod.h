// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 2.6 (lane perf, part B – docs/PERF-RESEARCH.md §A, issue #8 item 1): the baked tile layers (`ground`, `mark`,
 * `struct`, `bldg`) with a level of detail, without a second index buffer and without a map made anew.
 *
 * The layers are triangle soups, not grids: leaving out every other row, as the terrain's strides do, would tear
 * holes into roofs and roads.  What is left out far off instead are the triangles that are *thin* there: a
 * triangle's thickness is its smallest height (twice its area over its longest side, in metres) – a railing's bar,
 * a kerb's face, a road marking's dash, a gutter.  At load the triangles of a layer are put in the order thickest
 * first (the vertices and the normals stay as they were: the normals are made before), and each frame a tile draws
 * the first n of them – those thicker than a quarter of a pixel at the nearest point of the tile
 * (`thinFor(distance)`).  Up close (the nearest point within `TILE_LOD_NEAR`) everything is drawn.
 *
 * The count is the geometry's `renderCount` (engine.h: the renderer's limit, which raycasts and the editor's
 * picking do not see – they keep every triangle).  A mask of the editor (tiles_patch.cpp) keeps the order of what
 * it leaves, so the order holds for it too: the count is found again whenever the index is another.
 */
#pragma once

#include "engine/engine.h"

namespace fs {

/** within this distance (m) of a tile's nearest point every triangle is drawn */
inline constexpr double TILE_LOD_NEAR = 400;

/** how thin (m) a triangle may be and still be left out at this distance: a quarter of a pixel of 720 rows at 60° */
inline double thinFor(double distance) { return distance <= TILE_LOD_NEAR ? 0 : distance * 0.0004; }
/** (part C) the same for a mirror: its picture is small on the screen – a fifth of a pixel there is a step of about two metres a kilometre, from the glass on */
inline double thinForMirror(double distance) { return distance * 0.002; }

/** the triangles of the indexed geometry put in the order thickest first; `sx`, `sy`, `sz`: the mesh's scale (its positions are whole numbers) */
void sortThickestFirst(BufferGeometry& g, double sx, double sy, double sz);

/** how many of the index's entries (3 a triangle) belong to triangles at least `thin` thick (the geometry sorted as above) */
int indicesThicker(const BufferGeometry& g, double sx, double sy, double sz, double thin);

/**
 * (for tests: tests/perf_bench_realmap_test.cpp) keep each sorted geometry's index as the map had it, so that a test
 * can draw the layers in their first order and compare – `originalIndex(g)` (null: none kept)
 */
extern bool tileLodKeepOriginal;
AttrPtr originalIndex(const BufferGeometry& g);

/** 2.6 lane perf: the tile layers' level of detail on (false: every triangle at every distance, as up to 2.6.0) */
extern bool tileLayerLod;

}  // namespace fs
