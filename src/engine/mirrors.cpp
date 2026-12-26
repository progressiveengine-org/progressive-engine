// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/render/mirrors.ts @ v1.7.7
#include "engine/mirrors.h"

#include "core/js.h"
#include "engine/geometries.h"

/**
 * @file mirrors.cpp
 * Implementation of planar off-axis mirror rendering (`Mirror` and `mirrorNormal`).
 *
 * Key optical and rendering details:
 *  - Render targets use `PixelType::HalfFloat` without mipmaps or MSAA so the
 *    off-screen reflection retains linear HDR intensities; tone mapping and sRGB
 *    conversion run once when the cockpit quad (or external GLB glass) is drawn
 *    during the main pass with fog disabled (`fog = false`).
 *  - Because the virtual camera stands behind the mirror looking out along `+n`,
 *    its horizontal right vector is `-localRight_` (mirror-inverted relative to
 *    the cabin viewer). Reversing the quad's U coordinate (`1 -> 0` left-to-right)
 *    maps the rendered image onto the pane with true left/right mirror parity.
 *  - Module-local scratch vectors/matrices keep `aim()` and `applyTransform()`
 *    allocation-free on the hot per-frame render path (single-threaded render loop).
 */
namespace fs {

namespace {

/** Scratch math temporaries reused across `aim()`, `place()`, and `applyTransform()` to avoid per-frame allocations. */
Vector3 _n;
Vector3 _up;
Vector3 _right;
Vector3 _c;
Vector3 _eye;
Vector3 _virt;
Vector3 _tmp;
Vector3 _back;
Vector3 _rel;
Matrix4 _m;
Matrix4 _b;
Matrix4 _s;

}  // namespace

/**
 * Construct the mirror's off-screen render target, local tangent basis,
 * textured glass quad, and manual-matrix virtual camera.
 *
 * Orthonormal glass frame derivation (parent-local coordinates):
 *   n          = normalize(spec.normal)
 *   localUp_   = normalize((0, 1, 0) - n.y * n)   // world +Y projected onto plane
 *   localRight_= normalize(localUp_ x n)          // viewer's right when facing glass
 *
 * Quad vertices are baked directly at `spec.centre +/- hw*localRight_ +/- hh*localUp_`
 * so `mesh` starts at the identity transform; subsequent `place()` / `setCustomBase()`
 * calls apply a delta matrix relative to `initialBase_`.
 */
Mirror::Mirror(const MirrorSpec& spec_) : spec(spec_) {
  target = make<RenderTarget>(spec.resolution[0], spec.resolution[1], true);
  target->texture->generateMipmaps = false;
  target->texture->minFilter = Filter::Linear;
  target->texture->magFilter = Filter::Linear;
  target->samples = 0;
  // linear, un-tonemapped picture; half floats avoid banding in the shadows
  target->texture->type = PixelType::HalfFloat;
  // glass frame: "up" is world up projected into the mirror plane
  const Vector3 n = spec.normal.clone().normalize();
  localUp_.set(0, 1, 0).addScaledVector(n, -n.y).normalize();
  // right as seen when looking AT the glass from the cabin: up × n
  localRight_.crossVectors(localUp_, n).normalize();
  const double hw = spec.width / 2;
  const double hh = spec.height / 2;
  GeometryPtr g = make<BufferGeometry>();
  std::vector<float> position;
  const auto p = [&](double sx, double sy) {
    position.push_back(static_cast<float>(spec.centre.x + localRight_.x * hw * sx + localUp_.x * hh * sy));
    position.push_back(static_cast<float>(spec.centre.y + localRight_.y * hw * sx + localUp_.y * hh * sy));
    position.push_back(static_cast<float>(spec.centre.z + localRight_.z * hw * sx + localUp_.z * hh * sy));
  };
  p(-1, -1);
  p(1, -1);
  p(1, 1);
  p(-1, 1);
  g->setAttribute("position", attr(std::move(position), 3));
  // The virtual camera looks at the glass from behind, where the viewer's
  // right-hand edge is on ITS left: u runs right → left for the viewer.
  g->setAttribute("uv", attr(std::vector<float>{1, 0, 0, 0, 0, 1, 1, 1}, 2));
  g->setIndex(std::vector<uint32_t>{0, 1, 2, 0, 2, 3});
  g->computeVertexNormals();
  // tone mapping and sRGB encoding happen here, when the glass is drawn to the screen
  MaterialPtr mat = basic({.map = target->texture, .fog = false});
  mesh = make<Mesh>(g, mat);
  mesh->name = "mirror " + spec.name;
  camera->matrixAutoUpdate = false;
  initialBase_ = Base{spec.centre.clone(), n.clone(), localRight_.clone(), localUp_.clone(), spec.width, spec.height, spec.convex};
}

/**
 * Compute and apply the affine transform mapping the glass geometry baked in
 * `initialBase_` onto the current `spec` pose (and optional `physicalNormal_`).
 *
 * Matrix composition order (column-vector convention, applied right-to-left):
 *   M = T(+spec.centre) * B_new * S(sx, sy, sz) * B_init^{-1} * T(-init.centre)
 * where:
 *   - `T(-init.centre)` brings baked vertices to the initial pane origin;
 *   - `B_init^{-1}` rotates from parent-local space into initial pane `(right, up, normal)` space;
 *   - `S(sx, sy, sz)` scales width (`sx`), height (`sy`), and housing thickness
 *     (`sz = sqrt(max(0.01, sx * sy))`, geometric mean so housing depth scales cleanly);
 *   - `B_new` rotates into the target pane basis (using `physicalNormal_` if set);
 *   - `T(+spec.centre)` translates to the final mirror centre.
 *
 * The resulting matrix is decomposed into TRS components on both `mesh` and every
 * `attached` housing object so scene-graph hierarchy traversal stays standard.
 */
void Mirror::applyTransform() {
  if (!initialBase_) return;
  const Base& init = *initialBase_;
  const Vector3 n = physicalNormal_ ? *physicalNormal_ : spec.normal;
  Vector3 up, right;
  if (physicalNormal_) {
    up.set(0, 1, 0).addScaledVector(n, -n.y);
    if (up.lengthSq() < 1e-6) up.set(0, 1, 0);
    else up.normalize();
    right.crossVectors(up, n).normalize();
  } else {
    up.copy(localUp_);
    right.copy(localRight_);
  }
  const double sx = init.width > 1e-6 ? spec.width / init.width : 1.0;
  const double sy = init.height > 1e-6 ? spec.height / init.height : 1.0;
  const double sz = std::sqrt(std::max(0.01, sx * sy));
  _b.makeBasis(init.right, init.up, init.normal).invert();
  _s.makeScale(sx, sy, sz);
  // Scale in the initial glass's local frame (right, up, normal) before rotating to the new basis
  _m.makeBasis(right, up, n).multiply(_s).multiply(_b);
  _m.multiply(_s.makeTranslation(-init.centre.x, -init.centre.y, -init.centre.z));
  _m.premultiply(_s.makeTranslation(spec.centre.x, spec.centre.y, spec.centre.z));
  const auto move = [](Object3D& o) {
    _m.decompose(o.position, o.quaternion, o.scale);
    o.updateMatrix();
  };
  move(*mesh);
  for (const ObjectPtr& o : attached) move(*o);
}

/**
 * Re-anchor the mirror's rest pose (`base_`) to an externally measured housing
 * (typically a loaded GLB vehicle mirror) and reposition the procedural quad.
 *
 * Clearing `placed_` guarantees the next `place()` call from `HudMirror` does not
 * skip updating after a vehicle/model swap.
 */
void Mirror::setCustomBase(const Vector3& centre, double width, double height, const Vector3& normal, const Vector3* physicalNormal) {
  spec.centre.copy(centre);
  spec.width = width;
  spec.height = height;
  spec.normal.copy(normal).normalize();
  if (physicalNormal && physicalNormal->lengthSq() > 1e-8) {
    physicalNormal_ = physicalNormal->clone().normalize();
  } else {
    physicalNormal_.reset();
  }
  const Vector3& n = spec.normal;
  localUp_.set(0, 1, 0).addScaledVector(n, -n.y).normalize();
  localRight_.crossVectors(localUp_, n).normalize();
  base_ = Base{spec.centre.clone(), n.clone(), localRight_.clone(), localUp_.clone(), spec.width, spec.height, spec.convex};
  placed_.clear();
  applyTransform();
}

/**
 * Reset optical parameters, tangent frame, and scene-graph TRS transforms back
 * to `initialBase_` (the identity-transform procedural construction state).
 */
void Mirror::restoreInitialBase() {
  if (!initialBase_) return;
  const Base& b = *initialBase_;
  spec.centre.copy(b.centre);
  spec.width = b.width;
  spec.height = b.height;
  spec.convex = b.convex;
  spec.normal.copy(b.normal);
  localRight_.copy(b.right);
  localUp_.copy(b.up);
  base_ = b;
  physicalNormal_.reset();
  externalGlass = false;
  placed_.clear();
  mesh->position.set(0, 0, 0);
  mesh->quaternion.set(0, 0, 0, 1);
  mesh->scale.set(1, 1, 1);
  mesh->updateMatrix();
  for (const ObjectPtr& o : attached) {
    o->position.set(0, 0, 0);
    o->quaternion.set(0, 0, 0, 1);
    o->scale.set(1, 1, 1);
    o->updateMatrix();
  }
}

/**
 * Build a rectangular housing box (`width + 2*border`, `height + 2*border`, `depth`)
 * oriented to the mirror's `(localRight_, localUp_, normal)` basis and offset
 * behind the reflective surface by `depth/2 + 2 mm` to prevent coplanar z-fighting.
 */
std::shared_ptr<Mesh> Mirror::makeHousing(double depth, const MaterialPtr& material, double border) {
  const MirrorSpec& s = spec;
  GeometryPtr g = boxGeometry(s.width + border * 2, s.height + border * 2, depth);
  const Vector3 n = s.normal.clone().normalize();
  const Matrix4 basis = Matrix4().makeBasis(localRight_, localUp_, n);
  g->applyMatrix4(basis);
  const Vector3 c = s.centre.clone().addScaledVector(n, -depth / 2 - 0.002);
  g->translate(c.x, c.y, c.z);
  g->deleteAttribute("uv");
  return make<Mesh>(g, material);
}

/**
 * Toggle live mirror rendering. Disabling unbinds `target->texture` and tints the
 * material to dark neutral grey (`0x1c2228`) so disabled mirrors never display a
 * frozen frame from an earlier location.
 */
void Mirror::setEnabled(bool on) {
  enabled = on;
  Material& mat = *mesh->material;
  mat.map = on ? target->texture : nullptr;
  mat.color.set(on ? 0xffffff : 0x1c2228);
  mat.needsUpdate();
}

/**
 * Render the reflected world into `target` if this mirror is active and visible.
 *
 * Pass invariants:
 *  - Skips rendering when `enabled` is false, or when both the procedural `mesh`
 *    is hidden (e.g. interior mirror moved into the HUD) and `externalGlass` is
 *    false (no GLB glass mesh sampling `target->texture`).
 *  - Temporarily hides `mesh` and all `attached` housing objects (restoring their
 *    exact prior visibility flags afterward) so the virtual camera sitting behind
 *    the plane cannot be occluded by the mirror's own back-face or casing.
 *  - Invokes `beforeRender(true)` before `renderer.render(...)` and `beforeRender(false)`
 *    immediately after restoring the previous render target, allowing vehicle
 *    models to toggle GLB mirror bezels/headliners around the pass.
 */
void Mirror::render(Renderer& renderer, Scene& scene, const Matrix4& carMatrix, const Vector3& eyeWorld, double far) {
  // (a glass not shown – the inside mirror taken off into the HUD – needs no picture;
  //  externalGlass stays active even while the fallback procedural quad `mesh` is hidden)
  if (!enabled || (!mesh->visible && !externalGlass)) return;
  if (!aim(carMatrix, eyeWorld, far)) return;
  const RenderTargetPtr prevTarget = renderer.getRenderTarget();
  const bool prevVisible = mesh->visible;
  std::vector<bool> prevAtt(attached.size(), false);
  mesh->visible = false;
  for (size_t i = 0; i < attached.size(); i++) {
    if (attached[i]) {
      prevAtt[i] = attached[i]->visible;
      attached[i]->visible = false;
    }
  }
  if (beforeRender) beforeRender(true);
  renderer.setRenderTarget(target);
  renderer.render(scene, *camera);
  renderer.setRenderTarget(prevTarget);
  if (beforeRender) beforeRender(false);
  for (size_t i = 0; i < attached.size(); i++) {
    if (attached[i]) attached[i]->visible = prevAtt[i];
  }
  mesh->visible = prevVisible;
}

/**
 * Position and orient the reflected virtual camera and build its asymmetric
 * off-axis perspective projection matrix.
 *
 * Derivation in world space:
 *  1. Transform glass centre `C`, unit normal `N`, `up`, and `right` by `carMatrix`.
 *  2. Signed eye-to-plane distance `d = (E - C) . N`. If `d < 0.02` m, the viewer
 *     is behind or too close to the mirror plane to form a valid frustum.
 *  3. Virtual eye `V = E - 2 * d * N` is the exact mirror reflection of `E`
 *     across the glass plane; its perpendicular distance to the plane is also `d`.
 *  4. Camera orientation basis `(camRight, up, back) = (-right, up, -N)`:
 *     OpenGL/Three.js cameras look down `-Z`, so setting `+Z = back = -N` aims
 *     straight through the glass along `+N`. Because `right = up x N`, reversing
 *     both `right` and `N` preserves right-handedness:
 *       `camRight x up = (-right) x up = -(right x up) = -N = back` (det = +1).
 *     Keeping a proper right-handed basis avoids inverted triangle winding and
 *     back-face culling flips during the GPU reflection pass; the horizontal
 *     mirror flip is instead performed once by the reversed UVs on the glass quad.
 *  5. Off-axis frustum at `near = d`:
 *     Let `rel = C - V` (whose component along `+N` is `d`). Projecting `rel`
 *     onto `(camRight, up)` gives the glass centre `(cx, cy)` on the near plane.
 *     Half-extents `(hw, hh) = (width/2, height/2) * convex / zoom`, optionally
 *     widened to match `aspect` (without cropping) and enlarged uniformly if
 *     `hh < minTan * d` (ensuring a minimum vertical half-FOV for distant mirrors).
 *     Passing `(cx - hw, cx + hw, cy + hh, cy - hh, d, far)` to `makePerspective`
 *     pins the frustum's near rectangle tightly to the physical glass boundary.
 */
bool Mirror::aim(const Matrix4& carMatrix, const Vector3& eyeWorld, double far, double zoom, double aspect, double minTan) {
  const MirrorSpec& s = spec;
  _c.copy(s.centre).applyMatrix4(carMatrix);
  _n.copy(s.normal).transformDirection(carMatrix);
  _up.copy(localUp_).transformDirection(carMatrix);
  _right.copy(localRight_).transformDirection(carMatrix);
  _eye.copy(eyeWorld);
  // distance of the eye in front of the glass
  const double d = _tmp.subVectors(_eye, _c).dot(_n);
  if (d < 0.02) return false;   // eye behind the mirror
  // mirror image of the eye
  _virt.copy(_eye).addScaledVector(_n, -2 * d);
  // camera basis: looks along +n (through the glass into the reflected world);
  // its right-hand side is the viewer's left
  const Vector3& camRight = _tmp.copy(_right).negate();
  _back.copy(_n).negate();
  // write the local matrix: the renderer re-derives matrixWorld from it
  camera->matrix.makeBasis(camRight, _up, _back).setPosition(_virt);
  camera->matrixWorld.copy(camera->matrix);
  camera->matrixWorldInverse.copy(camera->matrixWorld).invert();
  // off-axis frustum: the glass rectangle sits in the near plane
  _rel.subVectors(_c, _virt);
  const double cx = _rel.dot(camRight);
  const double cy = _rel.dot(_up);
  double hw = ((s.width / 2) * s.convex) / zoom;
  double hh = ((s.height / 2) * s.convex) / zoom;
  if (aspect > 0) {
    if (hw / hh < aspect) hw = hh * aspect;
    else hh = hw / aspect;
  }
  if (hh < minTan * d) {
    const double k = (minTan * d) / hh;
    hw *= k;
    hh *= k;
  }
  const double near = d;
  camera->projectionMatrix.makePerspective(cx - hw, cx + hw, cy + hh, cy - hh, near, far);
  camera->projectionMatrixInverse.copy(camera->projectionMatrix).invert();
  return true;
}

/**
 * Slide the mirror laterally by `shift` metres along vehicle `+X` and scale its
 * dimensions by `scale`, relative to `base_`, optionally pivoting the glass so
 * it keeps looking in the exact same rearward direction from `eye`.
 *
 * Re-aiming law when `eye` is provided:
 *   1. Compute unit vector from rest centre to eye: `toEye0 = normalize(eye - b.centre)`.
 *   2. Reflect `toEye0` across rest normal `b.normal` to recover the original
 *      reflected sightline: `look = 2 * (b.normal . toEye0) * b.normal - toEye0`.
 *   3. Solve for the new normal at shifted `s.centre` via `mirrorNormal(s.centre, eye, look)`.
 */
void Mirror::place(double shift, double scale, const Vector3* eye) {
  const std::string key = jsStr(shift) + "," + jsStr(scale) + "," + (eye ? jsStr(eye->x) + "," + jsStr(eye->y) + "," + jsStr(eye->z) : std::string());
  if (key == placed_) return;
  placed_ = key;
  MirrorSpec& s = spec;
  if (!base_) base_ = Base{s.centre.clone(), s.normal.clone().normalize(), localRight_.clone(), localUp_.clone(), s.width, s.height, s.convex};
  const Base& b = *base_;
  s.centre.copy(b.centre);
  s.centre.x += shift;
  s.width = b.width * scale;
  s.height = b.height * scale;
  s.normal.copy(b.normal);
  if (eye) {
    // the direction it showed: the eye's line reflected in the glass
    const Vector3& toEye0 = _tmp.subVectors(*eye, b.centre).normalize();
    const Vector3& look = _rel.copy(b.normal).multiplyScalar(2 * b.normal.dot(toEye0)).sub(toEye0);
    s.normal.copy(mirrorNormal(s.centre, *eye, look));
  }
  const Vector3& n = s.normal.normalize();
  localUp_.set(0, 1, 0).addScaledVector(n, -n.y).normalize();
  localRight_.crossVectors(localUp_, n).normalize();
  // the move: about the geometry's original centre, turned from the geometry's initial frame to the new one, scaled, to the new centre
  applyTransform();
}

void Mirror::dispose() {
  target->dispose();
  mesh->geometry->dispose();
}

/**
 * Compute the unit mirror normal that reflects the sightline from `eye` striking
 * `centre` out along `look` (all vectors in the same coordinate frame).
 *
 * Since incidence angle equals reflection angle, the normal is the normalized
 * half-vector `normalize(normalize(eye - centre) + normalize(look))`.
 */
Vector3 mirrorNormal(const Vector3& centre, const Vector3& eye, const Vector3& look) {
  Vector3 toEye = eye.clone().sub(centre).normalize();
  return toEye.add(look.clone().normalize()).normalize();
}

}  // namespace fs
