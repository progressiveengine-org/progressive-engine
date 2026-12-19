// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file geometry.cpp
 * @brief Implementation of `BufferGeometry` attribute management, baking transforms, bounds, normals, and VAO lifecycle.
 *
 * Mirrors three.js r187 `src/core/BufferGeometry.js` (plus `instanceCount` from
 * `InstancedBufferGeometry.js`).
 *
 * ### Data Layout & GPU Lifecycle
 *
 *     BufferGeometry
 *      ├── attributes[] : ordered vector<(name, shared_ptr<BufferAttribute>)>
 *      ├── index        : optional shared_ptr<BufferAttribute> (U16 if all < 65535, else U32)
 *      ├── groups[]     : multi-material index sub-ranges {start, count, materialIndex}
 *      ├── drawRange    : {start, count} (INT_MAX == "to the end")
 *      ├── renderCount  : render-only draw cap (ignored by Raycaster)
 *      └── gpuVao / gpuLayout / gpuContext (managed lazily by Renderer::Impl::useGeometry)
 *
 * - **Deferred GPU teardown**: `~BufferGeometry()` queues only `gpuVao` onto `fs::gpu::freed()`
 *   (`engine/gpu.h`) because individual `BufferAttribute`s may be shared across geometries and
 *   release their own VBOs in `~BufferAttribute()`. Explicit `dispose()` releases both `gpuVao`
 *   and every attached attribute/index VBO immediately (zeroing `a->gpu`/`a->gpuVersion` so any
 *   other geometry still sharing an attribute cleanly re-uploads it on its next draw).
 *
 * ### Consumers Across the Codebase
 * - **Engine**: `src/engine/renderer.cpp` (VAO/VBO upload & draw), `src/engine/raycast.cpp`
 *   (triangle picking), `src/engine/object.cpp` (`Box3::expandByObject`, `Frustum::intersectsObject`),
 *   `src/engine/geometries.cpp` (primitive generators, `mergeGeometries`, `mergeVertices`),
 *   `src/engine/gltf.cpp` (`buildObject`, `buildHierarchy`).
 * - **Renderers (`src/render/`)**: `tiles.cpp`, `tiles_patch.cpp`, `car.cpp`, `stopmodels.cpp`,
 *   `actors.cpp`, `services.cpp`, `parked.cpp`, `racetrack.cpp`, `offroad.cpp`, `people.cpp`,
 *   `props.cpp`, `grass.cpp`, `weather.cpp`, `wheelfx.cpp` (`toNonIndexed()` is widely used
 *   before `mergeGeometries()` when combining indexed and non-indexed sub-parts).
 */
#include "engine/engine.h"
#include "engine/gpu.h"
#include "engine/internal.h"

namespace fs {

using enginedetail::vertexAt;
using enginedetail::vertexNumber;

/** @brief Assigns a monotonic process-unique `id` via `gpu::nextId()`. */
BufferGeometry::BufferGeometry() : id(gpu::nextId()) {}

/**
 * @brief Defers deletion of this geometry's OpenGL VAO (`gpuVao`) via `gpu::release()`.
 *
 * Does not manually release attribute/index VBOs; each `BufferAttribute` frees its own VBO
 * in `~BufferAttribute()` once its last `std::shared_ptr` reference drops.
 */
BufferGeometry::~BufferGeometry() { gpu::release(gpu::Kind::VertexArray, gpuVao); }

/**
 * @brief Binds or replaces a named vertex attribute (`"position"`, `"normal"`, `"uv"`, `"color"`, or custom).
 *
 * Preserves insertion order (matching JS object property order): replacing an existing key
 * updates the slot in place, while new keys append to `attributes`. `Renderer::Impl::useGeometry()`
 * hashes the attribute list into `gpuLayout` and automatically rebuilds the VAO if bindings change.
 */
BufferGeometry& BufferGeometry::setAttribute(const std::string& name, AttrPtr a) {
  BufferAttribute* raw = a.get();
  if (name == "position") cachedPosition_ = raw;
  else if (name == "normal") cachedNormal_ = raw;
  else if (name == "uv") cachedUv_ = raw;
  else if (name == "color") cachedColor_ = raw;
  invalidateLayout();
  for (auto& entry : attributes) {
    if (entry.first == name) {
      entry.second = std::move(a);
      return *this;
    }
  }
  attributes.emplace_back(name, std::move(a));
  return *this;
}

/** @brief Linear lookup for attribute `name` (typically 2-6 attributes); returns `nullptr` if absent. */
AttrPtr BufferGeometry::getAttribute(const std::string& name) const {
  for (const auto& entry : attributes)
    if (entry.first == name) return entry.second;
  return nullptr;
}

/** @brief Removes attribute `name` if present; no-op if absent. */
BufferGeometry& BufferGeometry::deleteAttribute(const std::string& name) {
  for (auto it = attributes.begin(); it != attributes.end(); ++it) {
    if (it->first == name) {
      attributes.erase(it);
      if (name == "position") cachedPosition_ = nullptr;
      else if (name == "normal") cachedNormal_ = nullptr;
      else if (name == "uv") cachedUv_ = nullptr;
      else if (name == "color") cachedColor_ = nullptr;
      invalidateLayout();
      break;
    }
  }
  return *this;
}

/** @brief Assigns a pre-built index `BufferAttribute` (`GL_ELEMENT_ARRAY_BUFFER`). */
BufferGeometry& BufferGeometry::setIndex(AttrPtr a) {
  index = std::move(a);
  invalidateLayout();
  return *this;
}

/**
 * @brief Builds an index `BufferAttribute` from 32-bit indices, packing into `uint16_t` when safe.
 *
 * Matches three.js `arrayNeedsUint32`: scans backward for any index `>= 65535` (`0xFFFF`).
 * `65535` itself triggers `uint32_t` promotion because OpenGL ES 3.0 / WebGL 2 reserves the
 * maximum value of `GL_UNSIGNED_SHORT` (`0xFFFF`) as the fixed primitive-restart sentinel.
 */
BufferGeometry& BufferGeometry::setIndex(const std::vector<uint32_t>& indices) {
  // arrayNeedsUint32: 65535 itself is kept free (the index that restarts a strip)
  bool needsUint32 = false;
  for (size_t i = indices.size(); i-- > 0;) {
    if (indices[i] >= 65535) {
      needsUint32 = true;
      break;
    }
  }
  if (needsUint32) {
    index = attr(std::vector<uint32_t>(indices), 1);
  } else {
    index = attr(std::vector<uint16_t>(indices.begin(), indices.end()), 1);
  }
  invalidateLayout();
  return *this;
}

/** @brief Clears the index buffer so the geometry renders as non-indexed sequential vertices. */
BufferGeometry& BufferGeometry::clearIndex() {
  index = nullptr;
  invalidateLayout();
  return *this;
}

/** @brief Appends a multi-material sub-range `[start, start + count)` bound to `mesh.materials[materialIndex]`. */
BufferGeometry& BufferGeometry::addGroup(int start, int count, int materialIndex) {
  groups.push_back(Group{start, count, materialIndex});
  return *this;
}

/** @brief Clears all multi-material draw groups. */
BufferGeometry& BufferGeometry::clearGroups() {
  groups.clear();
  return *this;
}

/** @brief Restricts rendering and raycasting to vertex/index range `[start, start + count)` (`INT_MAX` = all). */
BufferGeometry& BufferGeometry::setDrawRange(int start, int count) {
  drawRange.start = start;
  drawRange.count = count;
  return *this;
}

/**
 * @brief Bakes a 4x4 transform matrix directly into vertex positions, normals, and tangents in place.
 *
 * - `"position"`: transformed as 3D points (`applyMatrix4`).
 * - `"normal"`: transformed by `Matrix3::getNormalMatrix(matrix)` (inverse-transpose of upper 3x3)
 *   and re-normalized so non-uniform scales keep normals perpendicular to surfaces.
 * - `"tangent"`: transformed as direction vectors (`transformDirection`, upper 3x3 + normalize).
 * - Marks modified attributes dirty (`needsUpdate()`) and refreshes `boundingBox` /
 *   `boundingSphere` only if they were already computed.
 */
BufferGeometry& BufferGeometry::applyMatrix4(const Matrix4& matrix) {
  const AttrPtr position = getAttribute("position");
  if (position) {
    position->applyMatrix4(matrix);
    position->needsUpdate();
  }
  const AttrPtr normal = getAttribute("normal");
  if (normal) {
    Matrix3 normalMatrix;
    normalMatrix.getNormalMatrix(matrix);
    normal->applyNormalMatrix(normalMatrix);
    normal->needsUpdate();
  }
  const AttrPtr tangent = getAttribute("tangent");
  if (tangent) {
    tangent->transformDirection(matrix);
    tangent->needsUpdate();
  }
  if (boundingBox) computeBoundingBox();
  if (boundingSphere) computeBoundingSphere();
  return *this;
}

/** @brief Bakes a unit quaternion rotation directly into the geometry's vertex buffers. */
BufferGeometry& BufferGeometry::applyQuaternion(const Quaternion& q) {
  Matrix4 m1;
  m1.makeRotationFromQuaternion(q);
  applyMatrix4(m1);
  return *this;
}

/** @brief Bakes a right-handed rotation of `angle` radians around the X axis into vertex buffers. */
BufferGeometry& BufferGeometry::rotateX(double angle) {
  // rotate geometry around world x-axis
  Matrix4 m1;
  m1.makeRotationX(angle);
  applyMatrix4(m1);
  return *this;
}

/** @brief Bakes a right-handed rotation of `angle` radians around the Y axis into vertex buffers. */
BufferGeometry& BufferGeometry::rotateY(double angle) {
  // rotate geometry around world y-axis
  Matrix4 m1;
  m1.makeRotationY(angle);
  applyMatrix4(m1);
  return *this;
}

/** @brief Bakes a right-handed rotation of `angle` radians around the Z axis into vertex buffers. */
BufferGeometry& BufferGeometry::rotateZ(double angle) {
  // rotate geometry around world z-axis
  Matrix4 m1;
  m1.makeRotationZ(angle);
  applyMatrix4(m1);
  return *this;
}

/** @brief Bakes a translation `(x, y, z)` into vertex buffers. */
BufferGeometry& BufferGeometry::translate(double x, double y, double z) {
  // translate geometry
  Matrix4 m1;
  m1.makeTranslation(x, y, z);
  applyMatrix4(m1);
  return *this;
}

/** @brief Bakes a (possibly non-uniform) scale `(x, y, z)` into vertex buffers (normals use inverse-transpose). */
BufferGeometry& BufferGeometry::scale(double x, double y, double z) {
  // scale geometry
  Matrix4 m1;
  m1.makeScale(x, y, z);
  applyMatrix4(m1);
  return *this;
}

/** @brief Computes `boundingBox` and translates vertices so the box center sits at `(0, 0, 0)`. */
BufferGeometry& BufferGeometry::center() {
  computeBoundingBox();
  Vector3 offset;
  boundingBox->getCenter(offset).negate();
  translate(offset.x, offset.y, offset.z);
  return *this;
}

/**
 * @brief Creates or updates the `"position"` attribute from a vector of 3D points.
 *
 * When no `"position"` attribute exists, allocates a new `F32` buffer of `points.size() * 3`
 * floats. When one already exists (e.g., reused dynamic `Line` / `Points` geometries), writes
 * in place up to `min(points.size(), positionAttribute->count())` without reallocating the
 * underlying GPU buffer and marks it dirty with `needsUpdate()`.
 */
BufferGeometry& BufferGeometry::setFromPoints(const std::vector<Vector3>& points) {
  const AttrPtr positionAttribute = getAttribute("position");
  if (!positionAttribute) {
    std::vector<float> position;
    position.reserve(points.size() * 3);
    for (const Vector3& point : points) {
      position.push_back(static_cast<float>(point.x));
      position.push_back(static_cast<float>(point.y));
      position.push_back(static_cast<float>(point.z));
    }
    setAttribute("position", attr(std::move(position), 3));
  } else {
    const size_t l = std::min(points.size(), positionAttribute->count());   // make sure data do not exceed buffer size
    for (size_t i = 0; i < l; i++) {
      const Vector3& point = points[i];
      positionAttribute->setXYZ(i, point.x, point.y, point.z);
    }
    // (more points than the buffer has room for are left out, as in three.js – which warns)
    positionAttribute->needsUpdate();
  }
  return *this;
}

/**
 * @brief Computes the local-space axis-aligned bounding box `boundingBox` from `"position"`.
 *
 * Sets `boundingBox` to empty (`+inf .. -inf`) if the geometry has no `"position"` attribute.
 */
BufferGeometry& BufferGeometry::computeBoundingBox() {
  if (!boundingBox) boundingBox = Box3();
  const AttrPtr position = getAttribute("position");
  if (position) {
    boundingBox->setFromBufferAttribute(*position);
  } else {
    boundingBox->makeEmpty();
  }
  return *this;
}

/**
 * @brief Computes a tight local-space `boundingSphere` centered on the AABB midpoint.
 *
 * Two-pass algorithm matching three.js:
 * 1. Computes the AABB center from `"position"`.
 * 2. Finds the maximum squared Euclidean distance from that center to any vertex, setting
 *    `radius = sqrt(maxRadiusSq)`. Compared to taking the half-diagonal of the AABB, this
 *    yields up to a `sqrt(3)` tighter radius for spherical/cylindrical meshes (improving
 *    frustum culling and raycast sphere rejection in `renderer.cpp` and `raycast.cpp`).
 */
BufferGeometry& BufferGeometry::computeBoundingSphere() {
  if (!boundingSphere) boundingSphere = Sphere();
  const AttrPtr position = getAttribute("position");
  if (position) {
    // first, find the center of the bounding sphere
    Vector3& center = boundingSphere->center;
    Box3 box;
    box.setFromBufferAttribute(*position);
    box.getCenter(center);
    // second, try to find a boundingSphere with a radius smaller than the
    // boundingSphere of the boundingBox: sqrt(3) smaller in the best case
    double maxRadiusSq = 0;
    Vector3 vector;
    for (size_t i = 0, il = position->count(); i < il; i++) {
      vector.fromBufferAttribute(*position, i);
      maxRadiusSq = jsMax(maxRadiusSq, center.distanceToSquared(vector));
    }
    boundingSphere->radius = std::sqrt(maxRadiusSq);
  }
  return *this;
}

/**
 * @brief Computes per-vertex normals from triangle geometry (`"position"` + optional `index`).
 *
 * Allocates a fresh `F32` `"normal"` attribute if missing or mismatched in vertex count, or
 * zeroes the existing buffer in place. For each CCW triangle `(pA, pB, pC)`, computes the
 * unnormalized cross product `(pC - pB) x (pA - pB)`, which points outward by the right-hand
 * rule and has magnitude `2 * triangleArea`:
 * - **Indexed geometries**: accumulates area-weighted face normals onto all three shared
 *   vertices `(vA, vB, vC)`, yielding smooth area-weighted vertex normals across shared edges.
 * - **Non-indexed geometries**: writes each triangle's flat face normal directly to its 3
 *   unshared vertices.
 *
 * Finishes by normalizing all normals to unit length (`normalizeNormals()`) and bumping
 * `normalAttribute->needsUpdate()`.
 */
BufferGeometry& BufferGeometry::computeVertexNormals() {
  const AttrPtr positionAttribute = getAttribute("position");
  if (positionAttribute) {
    AttrPtr normalAttribute = getAttribute("normal");
    if (!normalAttribute || normalAttribute->count() != positionAttribute->count()) {
      normalAttribute = attr(std::vector<float>(positionAttribute->count() * 3), 3);
      setAttribute("normal", normalAttribute);
    } else {
      // reset existing normals to zero
      for (size_t i = 0, il = normalAttribute->count(); i < il; i++) normalAttribute->setXYZ(i, 0, 0, 0);
    }
    Vector3 pA, pB, pC;
    Vector3 nA, nB, nC;
    Vector3 cb, ab;
    // indexed elements
    if (index) {
      for (size_t i = 0, il = index->count(); i < il; i += 3) {
        const size_t vA = vertexAt(*index, i + 0);
        const size_t vB = vertexAt(*index, i + 1);
        const size_t vC = vertexAt(*index, i + 2);
        pA.fromBufferAttribute(*positionAttribute, vA);
        pB.fromBufferAttribute(*positionAttribute, vB);
        pC.fromBufferAttribute(*positionAttribute, vC);
        cb.subVectors(pC, pB);
        ab.subVectors(pA, pB);
        cb.cross(ab);
        nA.fromBufferAttribute(*normalAttribute, vA);
        nB.fromBufferAttribute(*normalAttribute, vB);
        nC.fromBufferAttribute(*normalAttribute, vC);
        nA.add(cb);
        nB.add(cb);
        nC.add(cb);
        normalAttribute->setXYZ(vA, nA.x, nA.y, nA.z);
        normalAttribute->setXYZ(vB, nB.x, nB.y, nB.z);
        normalAttribute->setXYZ(vC, nC.x, nC.y, nC.z);
      }
    } else {
      // non-indexed elements (unconnected triangle soup)
      for (size_t i = 0, il = positionAttribute->count(); i < il; i += 3) {
        pA.fromBufferAttribute(*positionAttribute, i + 0);
        pB.fromBufferAttribute(*positionAttribute, i + 1);
        pC.fromBufferAttribute(*positionAttribute, i + 2);
        cb.subVectors(pC, pB);
        ab.subVectors(pA, pB);
        cb.cross(ab);
        normalAttribute->setXYZ(i + 0, cb.x, cb.y, cb.z);
        normalAttribute->setXYZ(i + 1, cb.x, cb.y, cb.z);
        normalAttribute->setXYZ(i + 2, cb.x, cb.y, cb.z);
      }
    }
    normalizeNormals();
    normalAttribute->needsUpdate();
  }
  return *this;
}

/** @brief Normalizes every vector in the `"normal"` attribute to unit length in place. */
BufferGeometry& BufferGeometry::normalizeNormals() {
  const AttrPtr normals = getAttribute("normal");
  if (!normals) return *this;
  Vector3 vector;
  for (size_t i = 0, il = normals->count(); i < il; i++) {
    vector.fromBufferAttribute(*normals, i);
    vector.normalize();
    normals->setXYZ(i, vector.x, vector.y, vector.z);
  }
  return *this;
}

namespace {

/**
 * @brief Gathers attribute elements in index-buffer order, preserving exact element type `T`.
 *
 * Out-of-bounds or invalid indices (decoded via `enginedetail::vertexNumber()`) fill with
 * quiet NaN for floating-point buffers or `0` for integer buffers, replicating JavaScript
 * typed-array reads of `undefined`.
 */
template <class T>
std::vector<T> picked(const std::vector<T>& array, int itemSize, const BufferAttribute& indices) {
  const size_t n = indices.length();
  std::vector<T> array2(n * static_cast<size_t>(itemSize));
  size_t index2 = 0;
  // (an index beyond the attribute's end reads `undefined` in JavaScript: NaN in an array of floats, 0 in one of whole numbers)
  const T none = std::numeric_limits<T>::has_quiet_NaN ? std::numeric_limits<T>::quiet_NaN() : T();
  for (size_t i = 0; i < n; i++) {
    size_t index = vertexNumber(indices.at(i)) * static_cast<size_t>(itemSize);
    for (int j = 0; j < itemSize; j++, index++) array2[index2++] = index < array.size() ? array[index] : none;
  }
  return array2;
}

/** @brief Dispatches `picked<T>()` over all 7 `AttrType` variants while preserving `itemSize` and `normalized`. */
AttrPtr convertBufferAttribute(const BufferAttribute& attribute, const BufferAttribute& indices) {
  const int itemSize = attribute.itemSize;
  const bool normalized = attribute.normalized;
  switch (attribute.type) {
    case AttrType::F32: return attr(picked(attribute.f32, itemSize, indices), itemSize, normalized);
    case AttrType::U8: return attr(picked(attribute.u8, itemSize, indices), itemSize, normalized);
    case AttrType::I8: return attr(picked(attribute.i8, itemSize, indices), itemSize, normalized);
    case AttrType::U16: return attr(picked(attribute.u16, itemSize, indices), itemSize, normalized);
    case AttrType::I16: return attr(picked(attribute.i16, itemSize, indices), itemSize, normalized);
    case AttrType::U32: return attr(picked(attribute.u32, itemSize, indices), itemSize, normalized);
    case AttrType::I32: return attr(picked(attribute.i32, itemSize, indices), itemSize, normalized);
  }
  return nullptr;
}

}  // namespace

/**
 * @brief Returns a non-indexed copy of this geometry with every attribute expanded along `index`.
 *
 * Widely used across `src/render/` (`car.cpp`, `stopmodels.cpp`, `actors.cpp`, `services.cpp`,
 * `props.cpp`, `parked.cpp`, etc.) to normalize indexed procedural primitives into flat
 * triangle soups before `mergeGeometries()` or flat-shaded normal computation.
 *
 * Edge case: if this geometry is already non-indexed (`!index`), returns `shared_from_this()`
 * when managed by a `std::shared_ptr` (matching three.js returning `this`), or falls back
 * to `clone()` if called on a stack/unowned instance. Preserves multi-material `groups`.
 */
std::shared_ptr<BufferGeometry> BufferGeometry::toNonIndexed() const {
  if (!index) {
    // (three.js warns: the geometry is already non-indexed – and answers the geometry itself)
    if (auto self = std::const_pointer_cast<BufferGeometry>(weak_from_this().lock())) return self;
    return clone();
  }
  auto geometry2 = std::make_shared<BufferGeometry>();
  for (const auto& entry : attributes) {
    geometry2->setAttribute(entry.first, convertBufferAttribute(*entry.second, *index));
  }
  for (const Group& group : groups) geometry2->addGroup(group.start, group.count, group.materialIndex);
  return geometry2;
}

/** @brief Deep-clones this geometry (fresh `BufferAttribute` copies, index, groups, bounds, drawRange, instanceCount). */
std::shared_ptr<BufferGeometry> BufferGeometry::clone() const {
  auto g = std::make_shared<BufferGeometry>();
  g->copy(*this);
  return g;
}

/**
 * @brief Replaces this geometry's CPU state with a deep copy of `source` (without copying GPU VAO handles).
 *
 * Clears existing attributes, index, groups, and cached bounds before cloning every
 * attribute and index buffer from `source`.
 */
BufferGeometry& BufferGeometry::copy(const BufferGeometry& source) {
  // reset
  index = nullptr;
  attributes.clear();
  cachedPosition_ = nullptr;
  cachedNormal_ = nullptr;
  cachedUv_ = nullptr;
  cachedColor_ = nullptr;
  invalidateLayout();
  groups.clear();
  boundingBox.reset();
  boundingSphere.reset();
  // name
  name = source.name;
  // index
  if (source.index) setIndex(source.index->clone());
  // attributes
  for (const auto& entry : source.attributes) setAttribute(entry.first, entry.second->clone());
  // groups
  for (const Group& group : source.groups) addGroup(group.start, group.count, group.materialIndex);
  // bounding box
  if (source.boundingBox) boundingBox = source.boundingBox->clone();
  // bounding sphere
  if (source.boundingSphere) boundingSphere = source.boundingSphere->clone();
  // draw range
  drawRange.start = source.drawRange.start;
  drawRange.count = source.drawRange.count;
  // InstancedBufferGeometry
  instanceCount = source.instanceCount;
  return *this;
}

/**
 * @brief Schedules immediate GPU release of this geometry's VAO and all attached attribute/index VBOs.
 *
 * Enqueues handles into `fs::gpu::freed()` (`engine/gpu.h`) for safe deletion on the next
 * render frame and resets `gpuVao`, `gpuLayout`, `a->gpu`, and `a->gpuVersion` to `0`. If
 * another live geometry still holds a `shared_ptr` to one of the attributes, zeroing
 * `a->gpu` ensures `Renderer::Impl::useGeometry()` transparently re-uploads it on demand.
 */
void BufferGeometry::dispose() {
  gpu::release(gpu::Kind::VertexArray, gpuVao);
  gpuVao = 0;
  gpuLayout = 0;
  gpuAttribKey = 0;
  invalidateLayout();
  const auto release = [](const AttrPtr& a) {
    if (!a) return;
    gpu::release(gpu::Kind::Buffer, a->gpu);
    a->gpu = 0;
    a->gpuVersion = 0;
    a->gpuAllocatedBytes = 0;
    a->gpuAllocatedDynamic = false;
    a->gpuGen = 0;
  };
  release(index);
  for (const auto& entry : attributes) release(entry.second);
}

}  // namespace fs
