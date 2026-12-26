// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/render/panorama.ts @ v1.7.7
#include "reality/panorama.h"

#include <algorithm>
#include <cmath>

#include "engine/geometries.h"

namespace fs {

PanoramaView::PanoramaView() : scene_(std::make_shared<Scene>()), camera_(perspectiveCamera(75, 1, 0.1, 20)), material_(basic({.toneMapped = false})) {
  GeometryPtr geo = sphereGeometry(5, 96, 48);
  geo->scale(-1, 1, 1);  // seen from the inside, not mirrored
  scene_->add(make<Mesh>(geo, material_));
}

PanoramaView::~PanoramaView() {
  (*loadId_)++;
  dispose();
}

Task<bool> PanoramaView::show(std::string src, int maxWidth) {
  const std::shared_ptr<int> ids = loadId_;
  const int id = ++*ids;
  Image img = co_await loadImage(src);
  if (!img) co_return false;
  if (id != *ids) {
    // something else was chosen meanwhile (or the view went away)
    freeImage(img);
    co_return true;
  }
  TexturePtr tex;
  const double scale = std::min(1.0, maxWidth / static_cast<double>(img.width));
  if (scale < 1) {
    Canvas canvas(static_cast<int>(jsRound(img.width * scale)), static_cast<int>(jsRound(img.height * scale)));
    Ctx2D g = canvas.getContext2D();
    if (!g) {
      freeImage(img);
      co_return false;
    }
    g.drawImage(img, 0, 0, canvas.width(), canvas.height());
    freeImage(img);
    tex = canvasTexture(canvas);
  } else {
    tex = std::make_shared<Texture>();
    tex->image = img.handle;
    tex->width = img.width;
    tex->height = img.height;
  }
  tex->srgb = true;
  tex->wrapS = Wrapping::Repeat;  // no seam where the picture closes
  tex->minFilter = Filter::LinearMipmapLinear;
  tex->generateMipmaps = true;
  tex->anisotropy = 4;
  tex->needsUpdate();
  dispose();
  texture_ = tex;
  if (scale >= 1) image_ = img;
  material_->map = tex;
  material_->version++;
  pitch = 0;
  fov = 75;
  co_return true;
}

void PanoramaView::dispose() {
  if (texture_) texture_->dispose();
  texture_ = nullptr;
  if (image_) freeImage(image_);
  image_ = Image();
  if (material_->map) {
    material_->map = nullptr;
    material_->version++;
  }
}

void PanoramaView::close() {
  (*loadId_)++;
  dispose();
}

void PanoramaView::drag(double dx, double dy, double viewHeight) {
  const double perPixel = (fov * DEG) / std::max(1.0, viewHeight);
  yaw -= dx * perPixel;
  pitch = std::max(-85 * DEG, std::min(85 * DEG, pitch + dy * perPixel));
}

void PanoramaView::zoom(double delta) { fov = std::max(20.0, std::min(100.0, fov * std::exp(delta * 0.0012))); }

void PanoramaView::render(Renderer& renderer, const Rect& rect) {
  if (!texture_ || rect.width < 2 || rect.height < 2) return;
  Vector2 size;
  renderer.getSize(size);
  const Color clear = renderer.getClearColor();
  const double alpha = renderer.getClearAlpha();
  renderer.setScissorTest(false);
  renderer.setClearColor(Color(0x0b1118), 1);
  renderer.clear();
  const double y = size.y - rect.top - rect.height;
  renderer.setViewport(static_cast<int>(rect.left), static_cast<int>(y), static_cast<int>(rect.width), static_cast<int>(rect.height));
  renderer.setScissor(static_cast<int>(rect.left), static_cast<int>(y), static_cast<int>(rect.width), static_cast<int>(rect.height));
  renderer.setScissorTest(true);
  Camera& cam = *camera_;
  cam.aspect = rect.width / rect.height;
  cam.fov = fov;
  cam.updateProjectionMatrix();
  // the middle of the picture lies on the -X axis, turning right goes towards -Z
  const double cp = std::cos(pitch);
  cam.position.set(0, 0, 0);
  cam.lookAt(-std::cos(yaw) * cp, std::sin(pitch), -std::sin(yaw) * cp);
  renderer.render(*scene_, cam);
  renderer.setScissorTest(false);
  renderer.setViewport(0, 0, static_cast<int>(size.x), static_cast<int>(size.y));
  renderer.setClearColor(clear, alpha);
}

}  // namespace fs
