// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The picture from the air laid onto the ground (2.6.x lane editor – docs/EDITOR.md 4.6 "Picture from the air",
 * the design's (b) "draped"): the editor's aerial layer draws its picture north up into a square canvas round a
 * place (ui/editor/aerial.cpp); here that canvas is the texture of a grid that follows the terrain – so the picture
 * lies where the ground is from any view, on a slope and seen at a slant too, not only from straight above.
 *
 * It is a mesh of its own over the tiles (drawn after them, a little lifted and pushed towards the camera by the
 * depth offset) – the tiles' materials are not touched.  Unlit: the photograph's own light, faded by the layer's
 * strength.  Not in the shadow map, no fog (it is close by).
 *
 * (New in 2.6.x: there is no file of the original.)
 */
#pragma once

#include <functional>
#include <memory>
#include <vector>

#include "engine/engine.h"

namespace fs {

class AerialDrape {
 public:
  /** what is hung into the scene (hidden until a picture is laid) */
  const std::shared_ptr<Group> group = make<Group>();

  AerialDrape();
  ~AerialDrape();
  AerialDrape(const AerialDrape&) = delete;
  AerialDrape& operator=(const AerialDrape&) = delete;

  /**
   * The picture `canvas` (north up, its top row the north edge) covers the square of `side` metres round (cx, cz):
   * the grid – `cells` × `cells` – is laid onto the ground there (`height(x, z)`, NaN where the ground is not loaded:
   * that point takes its neighbours' height).  Returns whether every point had ground.
   */
  bool lay(const Canvas& canvas, double cx, double cz, double side, const std::function<double(double x, double z)>& height, int cells = 96);
  /** The canvas was drawn anew (same place). */
  void pictureChanged();
  /** how strong the picture is (0 … 1) */
  void strength(double v);
  void show(bool on);
  bool shown() const { return group->visible; }

  /** (for the tests) the place and size laid last, and the height of the grid's point nearest to (x, z) */
  double cx = 0, cz = 0, side = 0;
  double heightNear(double x, double z) const;
  const std::shared_ptr<Mesh>& mesh() const { return mesh_; }

 private:
  MaterialPtr material_;
  TexturePtr texture_;
  std::shared_ptr<Mesh> mesh_;
  GeometryPtr geometry_;
  int cells_ = 0;
  bool wanted_ = true;
  std::vector<float> heights_;
};

}  // namespace fs
