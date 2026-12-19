// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file object.cpp
 * @brief Scene-graph node hierarchy (`Object3D`, `Rotation`), `InstancedMesh`, `LOD`, and object bounds/culling.
 *
 * Implements the scene-graph runtime declared in `engine/engine.h` and the object-aware
 * methods of `Box3` and `Frustum` declared in `engine/math/shapes.h`:
 * - Origin: three.js r187 `src/core/Object3D.js`, `src/objects/InstancedMesh.js`,
 *   `src/objects/LOD.js`, `src/math/Box3.js` (`setFromObject`/`expandByObject`),
 *   and `src/math/Frustum.js` (`intersectsObject`/`intersectsSprite`).
 *
 * ### Scene-Graph Transform Propagation
 *
 *     Scene (parent == nullptr)
 *      │  1. if (matrixAutoUpdate) matrix = compose(position, quaternion, scale);
 *      │                           matrixWorldNeedsUpdate = true;
 *      │  2. if (matrixWorldNeedsUpdate || force):
 *      │       if (matrixWorldAutoUpdate)
 *      │         matrixWorld = parent ? (parent->matrixWorld * matrix) : matrix;
 *      │       matrixWorldNeedsUpdate = false;
 *      │       force = true;  // dirty parent invalidates entire descendant subtree
 *      └──► recurse into children[i]->updateMatrixWorld(force)
 *
 * ### Key Invariants & Ownership Rules
 * - **Non-cyclic ownership**: `children` holds strong `std::shared_ptr<Object3D>` references;
 *   `parent` is a raw non-owning back-pointer cleared in `~Object3D()`, `remove()`, and `clear()`.
 * - **Re-entrancy safety**: `add()`, `remove()`, `removeFromParent()`, `traverse()`, and
 *   `traverseVisible()` pin a local `ObjectPtr` before mutating parent/child vectors so an
 *   object whose parent held the sole reference cannot self-destruct mid-operation.
 * - **Lazy `Rotation` <-> `Quaternion` sync**: Because `Object3D::quaternion` is a plain
 *   value struct (unlike JS three.js's callback-wired `Quaternion`), `Rotation` caches the
 *   last synchronized quaternion in `seen_`, pulling Euler angles lazily on read/modify and
 *   pushing back to `*q_` on every Euler write.
 * - **`InstancedMesh` dedicated VAO**: Multiple `InstancedMesh` instances often share one
 *   `BufferGeometry` (traffic cars, trees, street props), so each `InstancedMesh` owns its
 *   own `gpuVao` binding shared geometry VBOs plus its private `instanceMatrix` (slots `4..7`)
 *   and optional `instanceColor` (slot `8`) with `divisor = 1`.
 *
 * ### Consumers Across the Codebase
 * - Core scene graph of the entire engine: `src/engine/renderer.cpp` (matrix update, LOD
 *   selection, frustum culling, instanced draws), `src/engine/camera.cpp`, `src/engine/raycast.cpp`,
 *   `src/engine/gltf.cpp`, and every subsystem in `src/render/`, `src/game/`, `src/editor/`, `src/ui/`.
 * - `LOD` consumers: `src/render/tiles.cpp`, `src/render/tiles_patch.cpp`, `src/render/facadedetail.cpp`,
 *   `src/render/terrainedit.cpp`, `src/render/vehicleparts.cpp`.
 */
#include "engine/engine.h"
#include "engine/gpu.h"

namespace fs {

// ---------------------------------------------------------------------------
// Rotation: the Euler angles of an object, one thing with its quaternion
// ---------------------------------------------------------------------------
//
// three.js keeps the two alike with callbacks: a change of the angles sets the quaternion
// (`quaternion.setFromEuler(rotation)`), a change of the quaternion sets the angles
// (`rotation.setFromQuaternion(quaternion)`, in the order the angles have).  Here the
// quaternion is a plain struct, so the angles follow it when they are next asked for:
// `seen_` is the quaternion the angles stand for.  (One difference to three.js remains:
// a quaternion that is written with the very value it has leaves the angles as they are,
// where three.js works them out anew – the same rotation, perhaps by other angles.)

/**
 * @brief Lazily refreshes cached Euler angles `e_` from `*q_` if `*q_` was mutated directly.
 *
 * Compares `*q_` against the last synchronized snapshot `seen_` (`operator!=` exact match).
 * If changed, extracts Euler angles in `e_.order` and updates `seen_`.
 */
void Rotation::pull() const {
  if (*q_ != seen_) {
    e_.setFromQuaternion(*q_, e_.order);
    seen_ = *q_;
  }
}

/** @brief Pushes modified Euler angles `e_` into `*q_` and records the resulting quaternion in `seen_`. */
void Rotation::push() {
  q_->setFromEuler(e_);
  seen_ = *q_;
}

/** @brief Implicit read conversion (`double a = obj->rotation.y`): syncs from quaternion first. */
Rotation::Component::operator double() const {
  r_->pull();
  return i_ == 0 ? r_->e_.x : i_ == 1 ? r_->e_.y : r_->e_.z;
}

/** @brief Single-axis write (`obj->rotation.y = a`): pulls other axes from quaternion, updates axis `i_`, pushes. */
Rotation::Component& Rotation::Component::operator=(double v) {
  r_->pull();
  if (i_ == 0) r_->e_.x = v;
  else if (i_ == 1) r_->e_.y = v;
  else r_->e_.z = v;
  r_->push();
  return *this;
}

/** @brief Sets all three Euler angles in the current `order()`, bypassing `pull()` since every axis is overwritten. */
Rotation& Rotation::set(double x_, double y_, double z_) {
  // (the order stays; the other angles need not be worked out first: all three are given)
  e_.x = x_;
  e_.y = y_;
  e_.z = z_;
  push();
  return *this;
}

/** @brief Sets all three Euler angles and `order` simultaneously, then updates `*q_`. */
Rotation& Rotation::set(double x_, double y_, double z_, Euler::Order order) {
  e_.set(x_, y_, z_, order);
  push();
  return *this;
}

/** @brief Copies Euler angles and order from another `Rotation` and updates `*q_`. */
Rotation& Rotation::copy(const Rotation& o) { return copy(o.euler()); }

/** @brief Copies Euler angles and order from a plain `Euler` value and updates `*q_`. */
Rotation& Rotation::copy(const Euler& e) {
  e_.copy(e);
  push();
  return *this;
}

/**
 * @brief Changes the Euler rotation order (`rotation.order = 'YXZ'`), keeping the numeric angles and recomputing `*q_`.
 *
 * Matches three.js `Euler.reorder` vs `Euler.order = o`: pulling first preserves the current
 * angle triplet `(x, y, z)`, then re-interprets those same angles under the new axis order `o`.
 */
void Rotation::order(Euler::Order o) {
  // `rotation.order = o`: the angles stay, read in another order – the quaternion follows
  pull();
  e_.order = o;
  push();
}

/** @brief Extracts Euler angles from `q` using the current `order()` and syncs `*q_`. */
Rotation& Rotation::setFromQuaternion(const Quaternion& q) {
  e_.setFromQuaternion(q, e_.order);
  push();
  return *this;
}

/** @brief Extracts Euler angles from pure rotation matrix `m` using the current `order()` and syncs `*q_`. */
Rotation& Rotation::setFromRotationMatrix(const Matrix4& m) {
  e_.setFromRotationMatrix(m, e_.order);
  push();
  return *this;
}

/** @brief Returns a plain `Euler` copy synchronized with `*q_`. */
Euler Rotation::euler() const {
  pull();
  return e_;
}

// ---------------------------------------------------------------------------
// Object3D
// ---------------------------------------------------------------------------

/** @brief Constructs a generic `ObjectType::Object3D` node with a unique `id`. */
Object3D::Object3D() : Object3D(ObjectType::Object3D) {}

/** @brief Protected constructor initializing `id` (`gpu::nextId()`) and concrete `ObjectType`. */
Object3D::Object3D(ObjectType t) : id(gpu::nextId()), type(t) {}

/**
 * @brief Detaches surviving children's raw `parent` back-pointers upon destruction.
 *
 * Children held by external `std::shared_ptr`s stay valid without dangling `parent` pointers.
 */
Object3D::~Object3D() {
  // (children that are held elsewhere live on, without a parent)
  for (const ObjectPtr& child : children)
    if (child) child->parent = nullptr;
}

/**
 * @brief Reparents `child` under `*this`, detaching it from any previous parent first.
 *
 * Pins a local `const ObjectPtr object = child` copy before calling `removeFromParent()` so
 * passing a reference directly from the old parent's `children` vector cannot dangle or destroy
 * the child before it is pushed onto `this->children`. Silently ignores null or self (`child == this`).
 */
Object3D& Object3D::add(const ObjectPtr& child) {
  // (a copy: `child` may be the old parent's own reference, which removeFromParent() takes away)
  const ObjectPtr object = child;
  if (!object) return *this;
  if (object.get() == this) return *this;   // an object can't be added as a child of itself
  object->removeFromParent();
  object->parent = this;
  children.push_back(object);
  return *this;
}

/** @brief Removes `child` from `children` (keeping a temporary pin in case `child` aliases `children[i]`). */
Object3D& Object3D::remove(const ObjectPtr& child) {
  const ObjectPtr object = child;
  return remove(object.get());
}

/** @brief Removes raw pointer `child` from `children`, clearing `child->parent` before erasing its `shared_ptr`. */
Object3D& Object3D::remove(Object3D* child) {
  for (size_t index = 0; index < children.size(); index++) {
    if (children[index].get() == child) {
      const ObjectPtr object = children[index];   // (kept until it is out of the list)
      object->parent = nullptr;
      children.erase(children.begin() + static_cast<std::ptrdiff_t>(index));
      break;
    }
  }
  return *this;
}

/**
 * @brief Detaches `*this` from its current `parent`, if any.
 *
 * Locks `weak_from_this()` across `p->remove(this)` so `*this` remains alive until `remove()`
 * finishes even if `parent->children` owned the final `shared_ptr`.
 */
Object3D& Object3D::removeFromParent() {
  Object3D* const p = parent;
  if (p != nullptr) {
    const ObjectPtr self = weak_from_this().lock();   // (the parent's may be the last reference)
    p->remove(this);
  }
  return *this;
}

/** @brief Removes every child in O(N), swapping `children` first so child destructors see an already-empty list. */
Object3D& Object3D::clear() {
  std::vector<ObjectPtr> old;
  old.swap(children);
  for (const ObjectPtr& child : old)
    if (child) child->parent = nullptr;
  return *this;
}

/**
 * @brief Reparents `child` under `*this` while preserving its current world-space pose.
 *
 * Updates both `*this` and `child->parent` world chains, computes
 * `m1 = inverse(this->matrixWorld) * oldParent->matrixWorld`, bakes `m1` into `child`'s
 * local `(position, quaternion, scale)` via `applyMatrix4()`, moves `child` into `children`,
 * and refreshes `child`'s descendant world matrices.
 *
 * @warning Like three.js `Object3D.attach()`, non-uniformly scaled ancestors introduce shear
 *          that cannot be represented by TRS decomposition.
 */
Object3D& Object3D::attach(const ObjectPtr& child) {
  // adds object as a child of this, while maintaining the object's world transform
  // Note: This method does not support scene graphs having non-uniformly-scaled nodes(s)
  const ObjectPtr object = child;
  if (!object) return *this;
  updateWorldMatrix(true, false);
  Matrix4 m1;
  m1.copy(matrixWorld).invert();
  if (object->parent != nullptr) {
    object->parent->updateWorldMatrix(true, false);
    m1.multiply(object->parent->matrixWorld);
  }
  object->applyMatrix4(m1);
  object->removeFromParent();
  object->parent = this;
  children.push_back(object);
  object->updateWorldMatrix(false, true);
  return *this;
}

/** @brief Recomposes local `matrix = T * R * S` from `(position, quaternion, scale)` and sets `matrixWorldNeedsUpdate`. */
void Object3D::updateMatrix() {
  matrix.compose(position, quaternion, scale);
  matrixWorldNeedsUpdate = true;
}

/**
 * @brief Top-down world-matrix propagation across `*this` and all descendants.
 *
 * When `matrixAutoUpdate` is true, recomposes `matrix` first (marking `matrixWorldNeedsUpdate`).
 * Whenever `matrixWorldNeedsUpdate || force` holds, recomputes `matrixWorld` (if
 * `matrixWorldAutoUpdate` is true), clears the dirty flag, and flips `force = true` so every
 * descendant updates even if its own `matrixAutoUpdate` is false (static child under a moving
 * parent). Overridden by `Camera` to keep `matrixWorldInverse` in sync.
 */
void Object3D::updateMatrixWorld(bool force) {
  if (matrixAutoUpdate) updateMatrix();
  if (matrixWorldNeedsUpdate || force) {
    if (matrixWorldAutoUpdate == true) {
      if (parent == nullptr) {
        matrixWorld.copy(matrix);
      } else {
        matrixWorld.multiplyMatrices(parent->matrixWorld, matrix);
      }
    }
    matrixWorldNeedsUpdate = false;
    force = true;
  }
  // make sure descendants are updated if required
  for (size_t i = 0, l = children.size(); i < l && i < children.size(); i++) children[i]->updateMatrixWorld(force);
}

/**
 * @brief Selective world-matrix update supporting upward ancestor walks (`updateParents`) and downward walks (`updateChildren`).
 *
 * Used by query helpers (`getWorldPosition`, `localToWorld`, `lookAt`, `attach`) with
 * `(true, false)` to guarantee an accurate `matrixWorld` for a single node without traversing
 * unrelated scene branches.
 */
void Object3D::updateWorldMatrix(bool updateParents, bool updateChildren, bool force) {
  if (updateParents == true && parent != nullptr) parent->updateWorldMatrix(true, false);
  if (matrixAutoUpdate) updateMatrix();
  if (matrixWorldNeedsUpdate || force) {
    if (matrixWorldAutoUpdate == true) {
      if (parent == nullptr) {
        matrixWorld.copy(matrix);
      } else {
        matrixWorld.multiplyMatrices(parent->matrixWorld, matrix);
      }
    }
    matrixWorldNeedsUpdate = false;
    force = true;
  }
  // make sure descendants are updated
  if (updateChildren == true) {
    for (size_t i = 0, l = children.size(); i < l && i < children.size(); i++) children[i]->updateWorldMatrix(false, true, force);
  }
}

/**
 * @brief Rotates `*this` in world space so its forward axis faces world point `(x, y, z)`.
 *
 * Follows three.js r187 orientation asymmetry:
 * - `Camera` and `Light` call `m1.lookAt(position_, target, up)` so their local **`-Z`** axis
 *   points toward `target`.
 * - All other `Object3D` types call `m1.lookAt(target, position_, up)` so their local **`+Z`**
 *   axis points toward `target`.
 *
 * If the object has a parent, premultiplies `quaternion` by the inverse of `parent`'s world
 * rotation so the resulting local quaternion produces the desired world orientation (assumes
 * no non-uniform parent scale).
 */
void Object3D::lookAt(double x, double y, double z) {
  // This method does not support objects having non-uniformly-scaled parent(s)
  const Vector3 target(x, y, z);
  updateWorldMatrix(true, false);
  Vector3 position_;
  position_.setFromMatrixPosition(matrixWorld);
  Matrix4 m1;
  if (type == ObjectType::Camera || type == ObjectType::Light) {
    m1.lookAt(position_, target, up);
  } else {
    m1.lookAt(target, position_, up);
  }
  quaternion.setFromRotationMatrix(m1);
  if (parent) {
    m1.extractRotation(parent->matrixWorld);
    Quaternion q1;
    q1.setFromRotationMatrix(m1);
    quaternion.premultiply(q1.invert());
  }
}

/** @brief Premultiplies local `matrix` by `m` and decomposes back into `(position, quaternion, scale)`. */
Object3D& Object3D::applyMatrix4(const Matrix4& m) {
  if (matrixAutoUpdate) updateMatrix();
  matrix.premultiply(m);
  matrix.decompose(position, quaternion, scale);
  return *this;
}

/** @brief Premultiplies local `quaternion` by `q` (rotates in parent space). */
Object3D& Object3D::applyQuaternion(const Quaternion& q) {
  quaternion.premultiply(q);
  return *this;
}

/** @brief Post-multiplies `quaternion` by `(axis, angle)` to rotate around a normalized local-space axis. */
Object3D& Object3D::rotateOnAxis(const Vector3& axis, double angle) {
  // rotate object on axis in object space
  // axis is assumed to be normalized
  Quaternion q1;
  q1.setFromAxisAngle(axis, angle);
  quaternion.multiply(q1);
  return *this;
}

/** @brief Pre-multiplies `quaternion` by `(axis, angle)` to rotate around a normalized world/parent-space axis. */
Object3D& Object3D::rotateOnWorldAxis(const Vector3& axis, double angle) {
  // rotate object on axis in world space
  // axis is assumed to be normalized
  // method assumes no rotated parent
  Quaternion q1;
  q1.setFromAxisAngle(axis, angle);
  quaternion.premultiply(q1);
  return *this;
}

/** @brief Rotates `angle` radians around local X, Y, or Z axis respectively. */
Object3D& Object3D::rotateX(double angle) { return rotateOnAxis(Vector3(1, 0, 0), angle); }
Object3D& Object3D::rotateY(double angle) { return rotateOnAxis(Vector3(0, 1, 0), angle); }
Object3D& Object3D::rotateZ(double angle) { return rotateOnAxis(Vector3(0, 0, 1), angle); }

/** @brief Advances `position` by `distance` along normalized local-space `axis` rotated by `quaternion`. */
Object3D& Object3D::translateOnAxis(const Vector3& axis, double distance) {
  // translate object by distance along axis in object space
  // axis is assumed to be normalized
  Vector3 v1;
  v1.copy(axis).applyQuaternion(quaternion);
  position.add(v1.multiplyScalar(distance));
  return *this;
}

/** @brief Translates `d` units along local X, Y, or Z axis respectively. */
Object3D& Object3D::translateX(double d) { return translateOnAxis(Vector3(1, 0, 0), d); }
Object3D& Object3D::translateY(double d) { return translateOnAxis(Vector3(0, 1, 0), d); }
Object3D& Object3D::translateZ(double d) { return translateOnAxis(Vector3(0, 0, 1), d); }

/**
 * @brief Transforms point `v` in-place from `*this`'s local space to world space.
 *
 * Refreshes the ancestor `matrixWorld` chain lazily (`const_cast` only updates cached matrices).
 */
// (three.js brings the world matrix up to date before it is used: the object is not changed in any
//  other way, so these stay callable on a const object as engine.h declares them)
Vector3& Object3D::localToWorld(Vector3& v) const {
  const_cast<Object3D*>(this)->updateWorldMatrix(true, false);
  return v.applyMatrix4(matrixWorld);
}

/** @brief Transforms point `v` in-place from world space into `*this`'s local space via `inverse(matrixWorld)`. */
Vector3& Object3D::worldToLocal(Vector3& v) const {
  const_cast<Object3D*>(this)->updateWorldMatrix(true, false);
  Matrix4 m1;
  return v.applyMatrix4(m1.copy(matrixWorld).invert());
}

/** @brief Refreshes ancestor transforms and writes world translation (column 3 of `matrixWorld`) into `target`. */
Vector3& Object3D::getWorldPosition(Vector3& target) {
  updateWorldMatrix(true, false);
  return target.setFromMatrixPosition(matrixWorld);
}

/** @brief Refreshes ancestor transforms and extracts world rotation via `matrixWorld.decompose()`. */
Quaternion& Object3D::getWorldQuaternion(Quaternion& target) {
  updateWorldMatrix(true, false);
  Vector3 position_, scale_;
  matrixWorld.decompose(position_, target, scale_);
  return target;
}

/** @brief Refreshes ancestor transforms and extracts world scale via `matrixWorld.decompose()`. */
Vector3& Object3D::getWorldScale(Vector3& target) {
  updateWorldMatrix(true, false);
  Vector3 position_;
  Quaternion quaternion_;
  matrixWorld.decompose(position_, quaternion_, target);
  return target;
}

/**
 * @brief Extracts and normalizes the object's local `+Z` axis (column 2, `elements[8..10]`) in world space.
 *
 * Overridden by `Camera::getWorldDirection()` to negate the vector because cameras face `-Z`.
 */
Vector3& Object3D::getWorldDirection(Vector3& target) {
  updateWorldMatrix(true, false);
  const double* e = matrixWorld.elements;
  return target.set(e[8], e[9], e[10]).normalize();
}

/**
 * @brief Pre-order depth-first traversal invoking `fn` on `*this` and every descendant.
 *
 * Pins `const ObjectPtr child = children[i]` and re-checks `i < children.size()` each iteration
 * so callbacks may safely detach or remove children during traversal without UB.
 */
void Object3D::traverse(const std::function<void(Object3D&)>& fn) {
  fn(*this);
  for (size_t i = 0, l = children.size(); i < l && i < children.size(); i++) {
    const ObjectPtr child = children[i];   // (the callback may take it out of the list)
    child->traverse(fn);
  }
}

/** @brief Pre-order depth-first traversal pruning any subtree rooted at a node with `visible == false`. */
void Object3D::traverseVisible(const std::function<void(Object3D&)>& fn) {
  if (visible == false) return;
  fn(*this);
  for (size_t i = 0, l = children.size(); i < l && i < children.size(); i++) {
    const ObjectPtr child = children[i];
    child->traverseVisible(fn);
  }
}

/** @brief Depth-first search returning the first node in `*this`'s subtree whose `name == n`, or `nullptr`. */
Object3D* Object3D::getObjectByName(const std::string& n) {
  if (name == n) return this;
  for (const ObjectPtr& child : children) {
    Object3D* const object = child->getObjectByName(n);
    if (object != nullptr) return object;
  }
  return nullptr;
}

// ---------------------------------------------------------------------------
// InstancedMesh
// ---------------------------------------------------------------------------

/**
 * @brief Allocates an `InstancedMesh` with fixed GPU `capacity`, initializing all instance transforms to identity.
 *
 * Allocates `instanceMatrix` as `capacity * 16` floats (`itemSize = 16`, `divisor = 1`, bound
 * across vertex attribute locations `4..7` by `Renderer::Impl::useInstances()`). `instanceColor`
 * stays null until the first call to `setColorAt()`, avoiding unused color bandwidth and shader
 * variants when instances are untinted.
 */
InstancedMesh::InstancedMesh(GeometryPtr g, MaterialPtr m, int capacity)
    : Mesh(ObjectType::InstancedMesh, std::move(g), std::move(m)), count(capacity), capacity_(capacity) {
  instanceMatrix = attr(std::vector<float>(static_cast<size_t>(capacity) * 16), 16);
  instanceMatrix->divisor = 1;
  const Matrix4 identity;
  for (int i = 0; i < capacity; i++) setMatrixAt(i, identity);
}

/** @brief Writes column-major 4x4 matrix `m` into slot `i` (`[i*16 .. i*16+15]`); caller must invoke `instanceMatrix->needsUpdate()`. */
void InstancedMesh::setMatrixAt(int i, const Matrix4& m) {
  const size_t offset = static_cast<size_t>(i) * 16;
  for (size_t k = 0; k < 16; k++) instanceMatrix->put(offset + k, m.elements[k]);
}

/** @brief Reads column-major 4x4 matrix of instance `i` into `m`. */
void InstancedMesh::getMatrixAt(int i, Matrix4& m) const {
  const size_t offset = static_cast<size_t>(i) * 16;
  for (size_t k = 0; k < 16; k++) m.elements[k] = instanceMatrix->at(offset + k);
}

/**
 * @brief Sets linear-RGB tint `c` for instance `i`, lazily allocating `instanceColor` filled with white `(1,1,1)`.
 *
 * Enabling `instanceColor` triggers the `USE_INSTANCING_COLOR` shader variant on next draw;
 * caller must call `instanceColor->needsUpdate()` after mutating entries.
 */
void InstancedMesh::setColorAt(int i, const Color& c) {
  if (!instanceColor) {
    instanceColor = attr(std::vector<float>(instanceMatrix->count() * 3, 1.0f), 3);
    instanceColor->divisor = 1;
  }
  const size_t offset = static_cast<size_t>(i) * 3;
  instanceColor->put(offset, c.r);
  instanceColor->put(offset + 1, c.g);
  instanceColor->put(offset + 2, c.b);
}

/** @brief Reads linear-RGB tint of instance `i` into `c` (defaults to white `(1,1,1)` if `instanceColor` is null). */
void InstancedMesh::getColorAt(int i, Color& c) const {
  if (!instanceColor) {
    c.setRGB(1, 1, 1);
  } else {
    const size_t offset = static_cast<size_t>(i) * 3;
    c.r = instanceColor->at(offset);
    c.g = instanceColor->at(offset + 1);
    c.b = instanceColor->at(offset + 2);
  }
}

/**
 * @brief Computes the object-space union `boundingSphere` enclosing all active instances `[0, count)`.
 *
 * Transforms `geometry->boundingSphere` by each active instance's local matrix and unions the
 * resulting spheres. Consumed by `Frustum::intersectsObject()`, `Renderer::Impl::inFrustum()`
 * (including `smallCull` in mirror passes), and `raycastInstancedMesh()`.
 */
void InstancedMesh::computeBoundingSphere() {
  if (!boundingSphere) boundingSphere = Sphere();
  if (!geometry) return;
  if (!geometry->boundingSphere) geometry->computeBoundingSphere();
  boundingSphere->makeEmpty();
  Matrix4 instanceLocalMatrix;
  Sphere sphere;
  for (int i = 0; i < count; i++) {
    getMatrixAt(i, instanceLocalMatrix);
    sphere.copy(*geometry->boundingSphere).applyMatrix4(instanceLocalMatrix);
    boundingSphere->union_(sphere);
  }
}

// ---------------------------------------------------------------------------
// LOD
// ---------------------------------------------------------------------------

/**
 * @brief Registers a detail level at threshold `|distance|` (metres) with hysteresis factor and reparents `object`.
 *
 * Inserts into `levels` maintaining ascending `distance` order (invariant assumed by both
 * `LOD::update()` and `raycast.cpp`'s `objectForDistance()`).
 */
LOD& LOD::addLevel(const ObjectPtr& object, double distance, double hysteresis) {
  distance = std::fabs(distance);
  size_t l;
  for (l = 0; l < levels.size(); l++) {
    if (distance < levels[l].distance) break;
  }
  levels.insert(levels.begin() + static_cast<std::ptrdiff_t>(l), Level{object, distance, hysteresis});
  add(object);
  return *this;
}

/**
 * @brief Toggles child level `visible` flags so exactly one detail level is active for `camera`.
 *
 * Invoked automatically during scene projection in `Renderer::Impl::project()` when
 * `autoUpdate` is true. Computes `distance = dist(cameraWorldPos, lodWorldPos) / camera.zoom`
 * (zooming in selects finer detail) and applies hysteresis (`levelDistance *= (1 - hysteresis)`)
 * to any currently visible level `i` to damp rapid switching right on the threshold boundary.
 */
void LOD::update(const Camera& camera) {
  if (levels.size() > 1) {
    Vector3 v1, v2;
    v1.setFromMatrixPosition(camera.matrixWorld);
    v2.setFromMatrixPosition(matrixWorld);
    const double distance = v1.distanceTo(v2) / camera.zoom;
    levels[0].object->visible = true;
    size_t i, l;
    for (i = 1, l = levels.size(); i < l; i++) {
      double levelDistance = levels[i].distance;
      if (levels[i].object->visible) levelDistance -= levelDistance * levels[i].hysteresis;
      if (distance >= levelDistance) {
        levels[i - 1].object->visible = false;
        levels[i].object->visible = true;
      } else {
        break;
      }
    }
    current_ = static_cast<int>(i - 1);
    for (; i < l; i++) levels[i].object->visible = false;
  }
}

// ---------------------------------------------------------------------------
// Box3 and Frustum, asked about an object
// ---------------------------------------------------------------------------

/** @brief Resets this `Box3` to empty and expands it to enclose `object` and its entire subtree in world space. */
Box3& Box3::setFromObject(Object3D& object, bool precise) {
  makeEmpty();
  return expandByObject(object, precise);
}

/**
 * @brief Recursively expands this world-space AABB to enclose `object` and all of its descendants.
 *
 * Handles three object shapes:
 * - **Non-instanced `Mesh` / `Points` / `Line` / `LineSegments`**: when `precise == true`,
 *   transforms every individual vertex in `"position"` by `object.matrixWorld` for an exact
 *   tight AABB; otherwise transforms the geometry's cached local `boundingBox` (8 corners,
 *   conservative under rotation).
 * - **`InstancedMesh`**: always uses the conservative path — unions `geometry->boundingBox`
 *   transformed through every active instance matrix `[0, count)`, then transforms by `matrixWorld`.
 * - **`Sprite`**: encloses the canonical `[-0.5, 0.5]^2` unit quad in XY transformed by `matrixWorld`.
 *
 * @note Calls `object.updateWorldMatrix(false, false)` on each visited node (assuming the root's
 *       parent chain is already up to date, matching three.js `Box3.expandByObject()`).
 */
Box3& Box3::expandByObject(Object3D& object, bool precise) {
  // Computes the world-axis-aligned bounding box of an object (including its children),
  // accounting for both the object's, and children's, world transforms
  object.updateWorldMatrix(false, false);
  // (what has a geometry: a Mesh and what is made of it – InstancedMesh, Points, Line, LineSegments)
  Mesh* const mesh = dynamic_cast<Mesh*>(&object);
  const GeometryPtr geometry = mesh ? mesh->geometry : nullptr;
  if (geometry) {
    const AttrPtr positionAttribute = geometry->getAttribute("position");
    // precise AABB computation based on vertex data requires at least a position attribute.
    // instancing isn't supported so far and uses the normal (conservative) code path.
    if (precise == true && positionAttribute && object.type != ObjectType::InstancedMesh) {
      Vector3 vector;
      for (size_t i = 0, l = positionAttribute->count(); i < l; i++) {
        vector.fromBufferAttribute(*positionAttribute, i);
        vector.applyMatrix4(object.matrixWorld);
        expandByPoint(vector);
      }
    } else {
      Box3 box;
      if (object.type == ObjectType::InstancedMesh) {
        // object-level bounding box: the geometry's box through every instance's matrix
        InstancedMesh& instanced = static_cast<InstancedMesh&>(object);
        if (!geometry->boundingBox) geometry->computeBoundingBox();
        Matrix4 instanceLocalMatrix;
        Box3 box3;
        for (int i = 0; i < instanced.count; i++) {
          instanced.getMatrixAt(i, instanceLocalMatrix);
          box3.copy(*geometry->boundingBox).applyMatrix4(instanceLocalMatrix);
          box.union_(box3);
        }
      } else {
        // geometry-level bounding box
        if (!geometry->boundingBox) geometry->computeBoundingBox();
        box.copy(*geometry->boundingBox);
      }
      box.applyMatrix4(object.matrixWorld);
      union_(box);
    }
  }
  if (object.type == ObjectType::Sprite) {
    // (three.js's sprites share one geometry: a square of side 1 about the origin)
    if (precise == true) {
      const double corners[4][2] = {{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}};
      Vector3 vector;
      for (const auto& corner : corners) expandByPoint(vector.set(corner[0], corner[1], 0).applyMatrix4(object.matrixWorld));
    } else {
      Box3 box(Vector3(-0.5, -0.5, 0), Vector3(0.5, 0.5, 0));
      box.applyMatrix4(object.matrixWorld);
      union_(box);
    }
  }
  for (size_t i = 0, l = object.children.size(); i < l; i++) expandByObject(*object.children[i], precise);
  return *this;
}

/**
 * @brief Tests whether `object`'s world-space bounding sphere intersects this `Frustum`.
 *
 * Uses `InstancedMesh::boundingSphere` (lazily computed over active instances) or
 * `Mesh::geometry->boundingSphere`, transformed by `object.matrixWorld`. Objects without a
 * `BufferGeometry` conservatively return `true` (uncullable).
 */
bool Frustum::intersectsObject(Object3D& object) const {
  Sphere sphere;
  if (object.type == ObjectType::InstancedMesh) {
    InstancedMesh& instanced = static_cast<InstancedMesh&>(object);
    if (!instanced.boundingSphere) instanced.computeBoundingSphere();
    sphere.copy(*instanced.boundingSphere).applyMatrix4(object.matrixWorld);
  } else {
    Mesh* const mesh = dynamic_cast<Mesh*>(&object);
    if (!mesh || !mesh->geometry) return true;   // (nothing to cull it by)
    BufferGeometry& geometry = *mesh->geometry;
    if (!geometry.boundingSphere) geometry.computeBoundingSphere();
    sphere.copy(*geometry.boundingSphere).applyMatrix4(object.matrixWorld);
  }
  return intersectsSphere(sphere);
}

/**
 * @brief Conservative frustum test for a camera-facing `Sprite` accounting for arbitrary `sprite.center` pivot.
 *
 * A unit sprite quad `[-0.5, 0.5]^2` centered at `(0.5, 0.5)` has circumscribed radius
 * `sqrt(0.5^2 + 0.5^2) = sqrt(2)/2 ~= 0.7071067811865476`. Shifting the pivot away from
 * `(0.5, 0.5)` by `offset` expands the worst-case bounding sphere radius to `sqrt(2)/2 + offset`
 * regardless of billboard rotation, then transforms by `sprite.matrixWorld`.
 */
bool Frustum::intersectsSprite(const Sprite& sprite) const {
  Sphere sphere;
  sphere.center.set(0, 0, 0);
  const double offset = Vector2(0.5, 0.5).distanceTo(sprite.center);
  sphere.radius = 0.7071067811865476 + offset;
  sphere.applyMatrix4(sprite.matrixWorld);
  return intersectsSphere(sphere);
}

/**
 * @brief Releases the per-instance VBOs (`instanceMatrix`, `instanceColor`) and dedicated VAO (`gpuVao`).
 *
 * Does NOT dispose the shared `geometry` or `material`, which may remain in use by other meshes.
 * Resets GPU handles to `0` so the buffers and VAO are transparently rebuilt if drawn again.
 */
void InstancedMesh::dispose() {
  for (const AttrPtr& a : {instanceMatrix, instanceColor}) {
    if (!a) continue;
    gpu::release(gpu::Kind::Buffer, a->gpu);
    a->gpu = 0;
    a->gpuVersion = 0;
    a->gpuAllocatedBytes = 0;
    a->gpuAllocatedDynamic = false;
    a->gpuGen = 0;
  }
  // (its vertex array names the instance buffers: it is made again on the next draw)
  gpu::release(gpu::Kind::VertexArray, gpuVao);
  gpuVao = 0;
  gpuLayout = 0;
  gpuAttribKey = 0;
  gpuInstMatBuf = 0;
  gpuInstMatGen = 0;
  gpuInstColBuf = 0;
  gpuInstColGen = 0;
}

/** @brief Defers deletion of this `InstancedMesh`'s private VAO (`gpuVao`) via `gpu::release()`. */
InstancedMesh::~InstancedMesh() { gpu::release(gpu::Kind::VertexArray, gpuVao); }

}  // namespace fs
