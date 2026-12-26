// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/render/panorama.ts @ v1.7.7
/**
 * Viewer for 360° panoramas (equirectangular pictures): the picture is put on
 * the inside of a sphere and looked at from its centre.  It is drawn with the
 * game's own renderer into a rectangle of the window, so no second 3D context
 * is needed.
 */
#pragma once

#include <memory>
#include <string>

#include "core/task.h"
#include "engine/engine.h"
#include "engine/renderer.h"
#include "platform/canvas.h"

namespace fs {

class PanoramaView {
 public:
  PanoramaView();
  ~PanoramaView();
  PanoramaView(const PanoramaView&) = delete;
  PanoramaView& operator=(const PanoramaView&) = delete;

  /** viewing direction relative to the middle of the picture, radians: positive = to the right / up */
  double yaw = 0;
  double pitch = 0;
  /** vertical field of view in degrees */
  double fov = 75;

  bool active() const { return texture_ != nullptr; }

  /**
   * Load a panorama.  Pictures larger than `maxWidth` are scaled down first
   * (downloaded street-view panoramas reach 16384 × 8192 pixels, more than
   * many graphics chips take as one texture).  False (the original rejects) if the
   * picture cannot be loaded or may not be used as a texture; true also when something
   * else was chosen meanwhile (nothing is shown then).
   */
  Task<bool> show(std::string src, int maxWidth);

  void dispose();
  /** Stop showing (and forget a load that is still under way). */
  void close();

  /** The pointer dragged the picture by (dx, dy) pixels in a view `viewHeight` pixels high. */
  void drag(double dx, double dy, double viewHeight);
  void zoom(double delta);

  struct Rect {
    double left = 0, top = 0, width = 0, height = 0;
  };
  /**
   * Draw into the rectangle `rect` (CSS pixels, relative to the top left of
   * the canvas); the rest of the canvas is cleared.
   */
  void render(Renderer& renderer, const Rect& rect);

 private:
  std::shared_ptr<Scene> scene_;
  std::shared_ptr<Camera> camera_;
  MaterialPtr material_;
  TexturePtr texture_;
  /** the decoded picture behind the texture (given back to the host with it) */
  Image image_;
  /** the load under way: a newer one (or close) makes it forget its picture */
  std::shared_ptr<int> loadId_ = std::make_shared<int>(0);
};

}  // namespace fs
