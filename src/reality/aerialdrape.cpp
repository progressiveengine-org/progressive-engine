// SPDX-License-Identifier: AGPL-3.0-only
#include "reality/aerialdrape.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace fs {

namespace {

/** how far the picture lies over the ground (m) – with the depth offset it stays over the terrain's own triangles */
constexpr double LIFT = 0.12;

}  // namespace

AerialDrape::AerialDrape() {
  group->name = "aerial picture on the ground";
  group->visible = false;
  material_ = basic({.transparent = true, .opacity = 0.6, .depthWrite = false, .fog = false, .toneMapped = false, .polygonOffset = true, .polygonOffsetFactor = -2, .polygonOffsetUnits = -4, .name = "aerialDrape"});
}

AerialDrape::~AerialDrape() {
  if (geometry_) geometry_->dispose();
  if (texture_) texture_->dispose();
}

bool AerialDrape::lay(const Canvas& canvas, double x, double z, double s, const std::function<double(double, double)>& height, int cells) {
  cells = std::clamp(cells, 2, 256);
  cx = x;
  cz = z;
  side = s;
  cells_ = cells;
  if (!texture_) {
    texture_ = canvasTexture(canvas);
    texture_->srgb = true;
    material_->map = texture_;
    material_->version++;
  } else
    texture_->needsUpdate();
  const int n = cells + 1;
  heights_.assign(static_cast<size_t>(n * n), NAN);
  bool complete = true;
  const double x0 = x - s / 2, z0 = z - s / 2, step = s / cells;
  for (int j = 0; j < n; j++)
    for (int i = 0; i < n; i++) {
      const double h = height ? height(x0 + i * step, z0 + j * step) : 0;
      if (std::isfinite(h)) heights_[static_cast<size_t>(j * n + i)] = static_cast<float>(h);
      else complete = false;
    }
  // (a point without ground takes the nearest one's of its row, else of the grid – the picture never drops to sea level)
  float any = 0;
  for (float h : heights_)
    if (std::isfinite(h)) {
      any = h;
      break;
    }
  for (int j = 0; j < n; j++) {
    float last = NAN;
    for (int i = 0; i < n; i++) {
      float& h = heights_[static_cast<size_t>(j * n + i)];
      if (std::isfinite(h)) last = h;
      else if (std::isfinite(last)) h = last;
    }
    for (int i = n - 1; i >= 0; i--) {
      float& h = heights_[static_cast<size_t>(j * n + i)];
      if (std::isfinite(h)) last = h;
      else h = std::isfinite(last) ? last : any;
    }
  }
  std::vector<float> pos(static_cast<size_t>(n * n * 3));
  std::vector<float> uv(static_cast<size_t>(n * n * 2));
  for (int j = 0; j < n; j++)
    for (int i = 0; i < n; i++) {
      const size_t k = static_cast<size_t>(j * n + i);
      pos[k * 3] = static_cast<float>(x0 + i * step);
      pos[k * 3 + 1] = static_cast<float>(heights_[k] + LIFT);
      pos[k * 3 + 2] = static_cast<float>(z0 + j * step);
      // (north – smaller z – is the canvas's top row; a texture's v counts from its bottom)
      uv[k * 2] = static_cast<float>(static_cast<double>(i) / cells);
      uv[k * 2 + 1] = static_cast<float>(1 - static_cast<double>(j) / cells);
    }
  std::vector<uint32_t> index;
  index.reserve(static_cast<size_t>(cells * cells * 6));
  for (int j = 0; j < cells; j++)
    for (int i = 0; i < cells; i++) {
      const uint32_t a = static_cast<uint32_t>(j * n + i), b = a + 1, c = a + static_cast<uint32_t>(n), d = c + 1;
      // (counter-clockwise seen from above: y up, z south)
      index.insert(index.end(), {a, c, b, b, c, d});
    }
  auto geo = make<BufferGeometry>();
  geo->setAttribute("position", attr(std::move(pos), 3));
  geo->setAttribute("uv", attr(std::move(uv), 2));
  geo->setIndex(index);
  geo->computeBoundingSphere();
  if (mesh_) group->remove(mesh_);
  if (geometry_) geometry_->dispose();
  geometry_ = geo;
  mesh_ = make<Mesh>(geo, material_);
  mesh_->name = "aerialDrape";
  mesh_->renderOrder = 5;
  mesh_->castShadow = false;
  mesh_->receiveShadow = false;
  group->add(mesh_);
  group->visible = wanted_ && material_->opacity > 0;
  return complete;
}

void AerialDrape::pictureChanged() {
  if (texture_) texture_->needsUpdate();
}

void AerialDrape::strength(double v) {
  const double o = std::clamp(v, 0.0, 1.0);
  material_->opacity = o;
  group->visible = wanted_ && mesh_ != nullptr && o > 0;
}

void AerialDrape::show(bool on) {
  wanted_ = on;
  group->visible = on && mesh_ != nullptr && material_->opacity > 0;
}

double AerialDrape::heightNear(double x, double z) const {
  if (cells_ <= 0 || heights_.empty()) return NAN;
  const int n = cells_ + 1;
  const double step = side / cells_;
  const int i = std::clamp(static_cast<int>(std::lround((x - (cx - side / 2)) / step)), 0, n - 1);
  const int j = std::clamp(static_cast<int>(std::lround((z - (cz - side / 2)) / step)), 0, n - 1);
  return heights_[static_cast<size_t>(j * n + i)] + LIFT;
}

}  // namespace fs
