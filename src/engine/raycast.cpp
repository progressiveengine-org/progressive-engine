// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file raycast.cpp
 * @brief World-space ray casting and hierarchical mesh/instanced/LOD picking.
 *
 * Implements `Raycaster` (`engine/engine.h`) and per-object intersection routines
 * mirroring three.js r187 `src/core/Raycaster.js` and `src/objects/{Mesh,InstancedMesh,LOD}.js`.
 *
 * ### Intersection Pipeline
 *
 *     Screen NDC (x, y) + Camera ──► Raycaster::setFromCamera() ──► World Ray(origin, dir)
 *                                                                         │
 *                                     ┌───────────────────────────────────┘
 *                                     ▼
 *                       intersect() [layer 0 mask, optional child recursion]
 *                                     │
 *            ┌────────────────────────┼────────────────────────┐
 *            ▼                        ▼                        ▼
 *           LOD                 InstancedMesh                 Mesh
 *      Pick active level       World union-sphere      1. World boundingSphere reject
 *      by distance from        coarse reject, then        (recast to near, bounded by far-near)
 *      ray.origin (with        per-instance matrix     2. Transform ray -> local space via M^-1
 *      hysteresis)             * mesh.matrixWorld      3. Optional local boundingBox slab reject
 *                                     │                4. Per-triangle watertight test honoring
 *                                     └──────────────►    drawRange, groups, and Material::side
 *                                                      5. Transform hit -> world, filter [near, far]
 *                                     │
 *                                     ▼
 *                       ascSort() [std::stable_sort by ascending world distance]
 *
 * ### Consumers Across the Codebase
 * - **Interactive UI picking (`src/ui/`)**: `screentap.cpp` (in-cab navigation display taps),
 *   `worldtap.cpp` (tapping world geometry in drive/walk modes), `mapreport.cpp` (map-issue
 *   picking and line-of-sight occlusion rays).
 * - **World Editor (`src/ui/editor/`, `src/game/`)**: `shell.cpp`, `building.cpp`, `library.cpp`,
 *   `game_editor.cpp` (object selection, building-face picking, and ground placement).
 * - **Gameplay (`src/game/`)**: `spawncar.cpp` (road/surface picking for spawning cars),
 *   `takeover.cpp` (clicking AI traffic or parked vehicles to take over control).
 *
 * ### Key Invariants & Subtle Behaviors
 * - **Layer filtering**: Only objects with layer 0 enabled (`(object.layers & 1u) != 0`) are
 *   tested, matching three.js's default `Raycaster.layers`.
 * - **Visibility**: Following three.js r187, `intersect()` does NOT skip `visible == false`
 *   objects; callers pass explicit targets or filter invisible branches themselves.
 * - **`drawRange` vs `renderCount`**: `raycastMesh()` respects `geometry.drawRange` and
 *   `geometry.groups` but intentionally ignores `geometry.renderCount` (a render-only draw cap),
 *   so raycasts always see the full geometric mesh.
 * - **World-space distances**: Triangle intersection runs in mesh-local space, then transforms
 *   hits back into world space before testing `[near, far]` and sorting, preventing non-uniform
 *   world scales from distorting hit distances.
 * - **Unsupported primitives**: `Sprite`, `Points`, `Line`, and `LineSegments` are skipped.
 */
#include "engine/engine.h"
#include "engine/internal.h"

namespace fs {

namespace {

/**
 * @brief Tests a single local-space triangle `(a, b, c)` against the local-space ray and records a world-space hit.
 *
 * Mirrors `checkIntersection` + `checkGeometryIntersection` from three.js `Mesh.js`:
 * - Uses Woop/Benthin/Wald's watertight `Ray::intersectTriangle()` (`engine/math/shapes.h`).
 * - Honors `material.side`:
 *   - `Side::Front`: tests `(vA, vB, vC)` with `backfaceCulling = true`.
 *   - `Side::Back`: swaps winding to `(vC, vB, vA)` with `backfaceCulling = true` so only
 *     back-facing triangles register hits.
 *   - `Side::Double`: tests `(vA, vB, vC)` with `backfaceCulling = false`.
 * - Transforms the local hit point into world space via `matrixWorld` so `distance` is
 *   measured in world metres from `raycaster.ray.origin` and filtered strictly against
 *   `[raycaster.near, raycaster.far]`.
 * - Populates `intersection.normal` with the unit geometric face normal of `(vA, vB, vC)` in
 *   the mesh's **local** coordinate frame (matching three.js `face.normal`).
 *
 * @return True if the triangle was hit within `[near, far]` and `intersection` was written.
 */
bool checkGeometryIntersection(Object3D& object, const Matrix4& matrixWorld, const Material& material, const Raycaster& raycaster, const Ray& ray,
                               const BufferAttribute& position, size_t a, size_t b, size_t c, Intersection& intersection) {
  Vector3 vA, vB, vC, point;
  vA.fromBufferAttribute(position, a);
  vB.fromBufferAttribute(position, b);
  vC.fromBufferAttribute(position, c);
  const Vector3* intersect;
  if (material.side == Side::Back) {
    intersect = ray.intersectTriangle(vC, vB, vA, true, point);
  } else {
    intersect = ray.intersectTriangle(vA, vB, vC, (material.side == Side::Front), point);
  }
  if (intersect == nullptr) return false;
  Vector3 intersectionPointWorld;
  intersectionPointWorld.copy(point);
  intersectionPointWorld.applyMatrix4(matrixWorld);
  const double distance = raycaster.ray.origin.distanceTo(intersectionPointWorld);
  if (distance < raycaster.near || distance > raycaster.far) return false;
  intersection.distance = distance;
  intersection.point = intersectionPointWorld;
  intersection.object = &object;
  intersection.a = static_cast<int>(a);
  intersection.b = static_cast<int>(b);
  intersection.c = static_cast<int>(c);
  Triangle::getNormal(vA, vB, vC, intersection.normal);
  intersection.instanceId = -1;
  return true;
}

/**
 * @brief Intersects a single `Mesh` (or one instance of an `InstancedMesh`) against `raycaster`.
 *
 * Performs a 3-stage hierarchical reject before per-triangle testing:
 * 1. **World bounding sphere**: Lazily computes `geometry.boundingSphere`, transforms it by
 *    `matrixWorld` (scaling radius by `matrixWorld.getMaxScaleOnAxis()`), recasts a copy of
 *    the ray forward by `raycaster.near`, and rejects early if the ray neither starts inside
 *    the sphere nor enters it within `range = far - near`.
 * 2. **Local-space transform + optional local AABB**: Inverts `matrixWorld` once and transforms
 *    `raycaster.ray` into mesh-local space; if `geometry.boundingBox` is already populated,
 *    rejects immediately via `ray.intersectsBox()`.
 * 3. **Triangle scan**: Iterates indexed or non-indexed vertices over `[drawRange.start, drawEnd)`
 *    (intersected with each `BufferGeometry::Group` when `mesh.materials` is a multi-material
 *    array), resolving out-of-range indices safely through `enginedetail::vertexAt()`.
 *
 * @param object      Object pointer recorded in `Intersection::object` (the owning `Mesh` or `InstancedMesh`).
 * @param mesh        Mesh providing `geometry` and `material`/`materials`.
 * @param matrixWorld Effective world matrix (`mesh.matrixWorld` for plain meshes, or
 *                    `mesh.matrixWorld * instanceLocalMatrix` for an instance).
 */
void raycastMesh(Object3D& object, Mesh& mesh, const Matrix4& matrixWorld, const Raycaster& raycaster, std::vector<Intersection>& intersects) {
  if (!mesh.geometry) return;
  BufferGeometry& geometry = *mesh.geometry;
  const bool materialArray = !mesh.materials.empty();
  if (!materialArray && !mesh.material) return;

  // test with bounding sphere in world space
  if (!geometry.boundingSphere) geometry.computeBoundingSphere();
  Sphere sphere;
  sphere.copy(*geometry.boundingSphere);
  sphere.applyMatrix4(matrixWorld);

  // check distance from ray origin to bounding sphere
  Ray ray;
  ray.copy(raycaster.ray).recast(raycaster.near);
  if (sphere.containsPoint(ray.origin) == false) {
    Vector3 sphereHitAt;
    if (ray.intersectSphere(sphere, sphereHitAt) == nullptr) return;
    const double range = raycaster.far - raycaster.near;
    if (ray.origin.distanceToSquared(sphereHitAt) > range * range) return;
  }

  // convert ray to local space of mesh
  Matrix4 inverseMatrix;
  inverseMatrix.copy(matrixWorld).invert();
  ray.copy(raycaster.ray).applyMatrix4(inverseMatrix);

  // test with bounding box in local space
  if (geometry.boundingBox) {
    if (ray.intersectsBox(*geometry.boundingBox) == false) return;
  }

  // test for intersections with geometry (_computeIntersections)
  const AttrPtr index = geometry.index;
  const AttrPtr position = geometry.getAttribute("position");
  if (!position) return;
  const std::vector<BufferGeometry::Group>& groups = geometry.groups;
  const double drawStart = geometry.drawRange.start;
  // (drawRange.count is "to the end" when it is INT_MAX: three.js's Infinity)
  const double drawEnd = geometry.drawRange.count == INT_MAX ? JS_INF : drawStart + geometry.drawRange.count;
  Intersection intersection;
  const double vertexCount = static_cast<double>(index ? index->count() : position->count());
  const auto corner = [&](size_t i) { return index ? enginedetail::vertexAt(*index, i) : i; };
  if (materialArray) {
    for (const BufferGeometry::Group& group : groups) {
      if (group.materialIndex < 0 || static_cast<size_t>(group.materialIndex) >= mesh.materials.size()) continue;
      const MaterialPtr& groupMaterial = mesh.materials[static_cast<size_t>(group.materialIndex)];
      if (!groupMaterial) continue;
      const double start = jsMax(0, jsMax(group.start, drawStart));
      const double end = jsMin(vertexCount, jsMin(static_cast<double>(group.start) + group.count, drawEnd));
      for (double j = start; j < end; j += 3) {
        const size_t i = static_cast<size_t>(j);
        if (checkGeometryIntersection(object, matrixWorld, *groupMaterial, raycaster, ray, *position, corner(i), corner(i + 1), corner(i + 2), intersection)) {
          intersects.push_back(intersection);
        }
      }
    }
  } else {
    const double start = jsMax(0, drawStart);
    const double end = jsMin(vertexCount, drawEnd);
    for (double j = start; j < end; j += 3) {
      const size_t i = static_cast<size_t>(j);
      if (checkGeometryIntersection(object, matrixWorld, *mesh.material, raycaster, ray, *position, corner(i), corner(i + 1), corner(i + 2), intersection)) {
        intersects.push_back(intersection);
      }
    }
  }
}

/**
 * @brief Intersects all active instances `[0, mesh.count)` of an `InstancedMesh`.
 *
 * Lazily computes `mesh.boundingSphere` (the union of all instance bounding spheres in
 * object space) and performs a coarse world-space ray-sphere reject first. For surviving
 * meshes, loops over every active `instanceId < mesh.count`, composes
 * `instanceWorldMatrix = mesh.matrixWorld * instanceLocalMatrix`, delegates triangle tests
 * to `raycastMesh()`, and stamps `intersect.instanceId` and `intersect.object = &mesh` on
 * each emitted hit.
 */
void raycastInstancedMesh(InstancedMesh& mesh, const Raycaster& raycaster, std::vector<Intersection>& intersects) {
  const Matrix4& matrixWorld = mesh.matrixWorld;
  const int raycastTimes = mesh.count;
  if (!mesh.material && mesh.materials.empty()) return;
  if (!mesh.geometry) return;

  // test with bounding sphere first
  if (!mesh.boundingSphere) mesh.computeBoundingSphere();
  Sphere sphere;
  sphere.copy(*mesh.boundingSphere);
  sphere.applyMatrix4(matrixWorld);
  if (raycaster.ray.intersectsSphere(sphere) == false) return;

  // now test each instance
  Matrix4 instanceLocalMatrix, instanceWorldMatrix;
  std::vector<Intersection> instanceIntersects;
  for (int instanceId = 0; instanceId < raycastTimes; instanceId++) {
    // calculate the world matrix for each instance
    mesh.getMatrixAt(instanceId, instanceLocalMatrix);
    instanceWorldMatrix.multiplyMatrices(matrixWorld, instanceLocalMatrix);
    // the mesh represents this single instance
    raycastMesh(mesh, mesh, instanceWorldMatrix, raycaster, instanceIntersects);
    // process the result of raycast
    for (Intersection& intersect : instanceIntersects) {
      intersect.instanceId = instanceId;
      intersect.object = &mesh;
      intersects.push_back(intersect);
    }
    instanceIntersects.clear();
  }
}

/** @brief Dispatches a single object to its type-specific raycast routine (`Mesh`, `InstancedMesh`, `LOD`). */
void raycastObject(Object3D& object, const Raycaster& raycaster, std::vector<Intersection>& intersects);

/**
 * @brief Selects the active `LOD` child object for `distance`, matching three.js `LOD.getObjectForDistance()`.
 *
 * Assumes `lod.levels` is sorted in ascending order of `distance` (enforced by `LOD::addLevel()`).
 * Mirrors the hysteresis rule in `LOD::update()`: if level `i` is currently visible, its
 * switch-in threshold is reduced by `levelDistance * hysteresis` so picking stays consistent
 * with whichever detail level is currently displayed on screen.
 *
 * @return Non-owning pointer to the selected level's `Object3D`, or `nullptr` if `levels` is empty.
 */
Object3D* objectForDistance(const LOD& lod, double distance) {
  const std::vector<LOD::Level>& levels = lod.levels;
  if (levels.size() > 0) {
    size_t i, l;
    for (i = 1, l = levels.size(); i < l; i++) {
      double levelDistance = levels[i].distance;
      if (levels[i].object->visible) levelDistance -= levelDistance * levels[i].hysteresis;
      if (distance < levelDistance) break;
    }
    return levels[i - 1].object.get();
  }
  return nullptr;
}

/**
 * @brief Type-switched raycast entry point for a single scene-graph node.
 *
 * Handles `ObjectType::Mesh`, `ObjectType::InstancedMesh`, and `ObjectType::LOD` (which
 * measures Euclidean distance from `raycaster.ray.origin` to the LOD node's world position
 * and raycasts only the selected detail level). Non-mesh types (`Group`, `Scene`, `Camera`,
 * `Light`, `Sprite`, `Points`, `Line`, `LineSegments`) produce no direct hits.
 */
void raycastObject(Object3D& object, const Raycaster& raycaster, std::vector<Intersection>& intersects) {
  switch (object.type) {
    case ObjectType::Mesh: {
      Mesh& mesh = static_cast<Mesh&>(object);
      raycastMesh(mesh, mesh, mesh.matrixWorld, raycaster, intersects);
      break;
    }
    case ObjectType::InstancedMesh:
      raycastInstancedMesh(static_cast<InstancedMesh&>(object), raycaster, intersects);
      break;
    case ObjectType::LOD: {
      LOD& lod = static_cast<LOD&>(object);
      if (lod.levels.size() > 0) {
        Vector3 v1;
        v1.setFromMatrixPosition(lod.matrixWorld);
        const double distance = raycaster.ray.origin.distanceTo(v1);
        Object3D* const level = objectForDistance(lod, distance);
        if (level) raycastObject(*level, raycaster, intersects);
      }
      break;
    }
    default:
      break;
  }
}

/**
 * @brief Tests `object` (if layer 0 is set) and optionally recurses depth-first over all `object.children`.
 *
 * Note that recursion descends into children regardless of the parent's layer bit (so a
 * `Group` or `Scene` does not block child traversal), matching three.js `Raycaster.intersectObject()`.
 */
void intersect(Object3D& object, const Raycaster& raycaster, std::vector<Intersection>& intersects, bool recursive) {
  if ((object.layers & 1u) != 0) raycastObject(object, raycaster, intersects);
  if (recursive == true) {
    for (size_t i = 0, l = object.children.size(); i < l; i++) intersect(*object.children[i], raycaster, intersects, true);
  }
}

/** @brief Sorts collected intersections in ascending order of world-space `distance`, preserving tie order. */
void ascSort(std::vector<Intersection>& intersects) {
  std::stable_sort(intersects.begin(), intersects.end(), [](const Intersection& a, const Intersection& b) { return a.distance < b.distance; });
}

}  // namespace

/**
 * @brief Initializes `ray` in world space from 2D Normalized Device Coordinates `coords` in `[-1, +1]^2`.
 *
 * - **Perspective camera**: Sets `ray.origin` to the camera's world position, unprojects
 *   `(coords.x, coords.y, 0.5)` (an arbitrary mid-frustum depth in WebGL NDC `[-1, +1]`)
 *   back into world space, and normalizes `(unprojected - origin)` as `ray.direction`.
 * - **Orthographic camera**: Unprojects `(coords.x, coords.y, projectionMatrix.elements[14])`
 *   to obtain `ray.origin` directly on the camera's local `z = 0` plane! This works because
 *   in `Matrix4::makeOrthographic()`, `z_ndc = e[10] * z_cam + e[14]`, so plugging in
 *   `z_ndc = e[14]` solves to `z_cam = 0`. Sets `ray.direction` to the camera's world forward
 *   axis `(0, 0, -1)` transformed by `camera.matrixWorld`.
 *
 * @pre `camera.matrixWorld`, `camera.projectionMatrix`, and `camera.projectionMatrixInverse`
 *      must be up to date before calling.
 */
void Raycaster::setFromCamera(const Vector2& coords, const Camera& camera) {
  if (camera.isPerspective) {
    ray.origin.setFromMatrixPosition(camera.matrixWorld);
    ray.direction.set(coords.x, coords.y, 0.5).unproject(camera).sub(ray.origin).normalize();
  } else {
    ray.origin.set(coords.x, coords.y, camera.projectionMatrix.elements[14]).unproject(camera);   // set origin in plane of camera
    ray.direction.set(0, 0, -1).transformDirection(camera.matrixWorld);
  }
}

/**
 * @brief Collects all intersections between `ray` and `object` (plus descendants when `recursive`), sorted nearest-first.
 *
 * @pre Scene-graph `matrixWorld` transforms on `object` (and descendants) must be up to date.
 */
std::vector<Intersection> Raycaster::intersectObject(Object3D& object, bool recursive) const {
  std::vector<Intersection> intersects;
  intersect(object, *this, intersects, recursive);
  ascSort(intersects);
  return intersects;
}

/**
 * @brief Collects all intersections across a list of root `objects` (skipping nulls), merged and sorted nearest-first.
 */
std::vector<Intersection> Raycaster::intersectObjects(const std::vector<ObjectPtr>& objects, bool recursive) const {
  std::vector<Intersection> intersects;
  for (const ObjectPtr& object : objects)
    if (object) intersect(*object, *this, intersects, recursive);
  ascSort(intersects);
  return intersects;
}

}  // namespace fs
