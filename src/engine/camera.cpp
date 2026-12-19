// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file camera.cpp
 * @brief Camera projection/view matrix math, NDC projection helpers, light factories, and shadow-camera matrices.
 *
 * Implements the three.js r187 camera and light APIs declared in `engine/engine.h` and
 * `engine/lights.h`:
 * - Origin: `src/cameras/{Camera,PerspectiveCamera,OrthographicCamera}.js`,
 *   `src/lights/{AmbientLight,HemisphereLight,DirectionalLight,PointLight,SpotLight}.js`,
 *   `src/lights/{LightShadow,SpotLightShadow}.js`, and `Vector3.{project,unproject}`.
 *
 * ### Coordinate & Matrix Conventions
 * - **World space**: Right-handed Y-up (+X east, +Y up, +Z south).
 * - **Camera forward axis**: Cameras look along their **local `-Z`** axis (`Camera::getWorldDirection`
 *   negates `Object3D::getWorldDirection`, which extracts `+Z` from column 2 of `matrixWorld`).
 * - **Matrix storage**: Column-major `Matrix4` (`elements[12..14]` holds translation).
 * - **Clip / NDC volume**: OpenGL / WebGL 2 canonical cube `[-1, +1]^3` (`z = -1` at `near`,
 *   `z = +1` at `far`), produced by `Matrix4::makePerspective()` and `Matrix4::makeOrthographic()`.
 * - **Shadow space**: `light.shadow.matrix = Bias * P_shadow * V_shadow` maps world points into
 *   `[0, 1]^3` (`uv` texel coordinates + reference depth for `GL_COMPARE_REF_TO_TEXTURE`).
 *
 * ### Consumers Across the Codebase
 * - **Cameras**: `src/game/app.h` (main 60-deg perspective camera), `src/render/mirrors.h`
 *   (rear-view mirror cameras), `src/render/mirrorzoom.h` (unit orthographic blit camera),
 *   `src/render/drivetrainview.h` (drivetrain inset camera), `src/render/panorama.cpp`
 *   (reality panorama camera), `src/render/treemodels.cpp` (orthographic billboard capture).
 * - **Projection (`project`/`unproject`)**: `src/engine/raycast.cpp`, `src/editor/tools/treemodel.cpp`,
 *   `src/ui/mirrorzoom.cpp`, `src/ui/signaltimers.cpp`, `src/ui/worldtap.cpp`,
 *   `src/render/theory.cpp`, `src/app/main_sdl.cpp`.
 * - **Lights**: `src/render/sky.h` (sun `directionalLight` + sky/ground `hemisphereLight`),
 *   `src/render/headlights.cpp` (dipped/main/right-asymmetric `spotLight`s + streetlight `pointLight`s),
 *   `src/render/drivetrainview.cpp` (studio key/rim/hemisphere lights).
 * - **Shadow matrices**: `updateShadowMatrices()` provides three.js `LightShadow.updateMatrices()`
 *   parity; note that `Renderer::Impl::drawShadow()` in `src/engine/renderer.cpp` computes the
 *   500 m floating-origin-shifted shadow matrix inline using the identical `Bias * P * V` formula
 *   so far-from-origin world coordinates retain 32-bit float precision on the GPU.
 */
#include "engine/engine.h"
#include "engine/lights.h"

namespace fs {

// ---------------------------------------------------------------------------
// Camera
// ---------------------------------------------------------------------------

namespace {

/**
 * @brief Recomputes `camera.matrixWorldInverse` (the view matrix) from `camera.matrixWorld`, stripping any scale.
 *
 * Fast-paths to a direct `matrixWorld.invert()` when the decomposed scale is `(1, 1, 1)`
 * (the common case). When a camera or one of its scene-graph ancestors carries a non-unit
 * scale, recomposing `(position, quaternion, (1, 1, 1))` before inversion prevents scale
 * distortion from leaking into camera-space lighting, fog depth, and view-frustum planes
 * (matching three.js r187 `Camera.updateMatrixWorld()`).
 */
void updateMatrixWorldInverse(Camera& camera) {
  Vector3 position, scale;
  Quaternion quaternion;
  camera.matrixWorld.decompose(position, quaternion, scale);
  if (scale.x == 1 && scale.y == 1 && scale.z == 1) {
    camera.matrixWorldInverse.copy(camera.matrixWorld).invert();
  } else {
    camera.matrixWorldInverse.compose(position, quaternion, scale.set(1, 1, 1)).invert();
  }
}

}  // namespace

/** @brief Updates `matrixWorld` through the subtree and immediately refreshes `matrixWorldInverse`. */
void Camera::updateMatrixWorld(bool force) {
  Object3D::updateMatrixWorld(force);
  updateMatrixWorldInverse(*this);
}

/** @brief Updates `matrixWorld` (with optional parent/child traversal) and refreshes `matrixWorldInverse`. */
void Camera::updateWorldMatrix(bool updateParents, bool updateChildren, bool force) {
  Object3D::updateWorldMatrix(updateParents, updateChildren, force);
  updateMatrixWorldInverse(*this);
}

/**
 * @brief Computes the camera's normalized forward viewing direction in world space (`-Z` local axis).
 *
 * Overrides `Object3D::getWorldDirection()`, which returns the local `+Z` axis (column 2 of
 * `matrixWorld`), by negating it because OpenGL / three.js cameras look down local `-Z`.
 */
Vector3& Camera::getWorldDirection(Vector3& target) { return Object3D::getWorldDirection(target).negate(); }

/**
 * @brief Rebuilds `projectionMatrix` and `projectionMatrixInverse` from camera parameters.
 *
 * - **Perspective (`isPerspective == true`)**:
 *   Computes half-height on the near plane as `top = near * tan(fov_deg * pi / 360) / zoom`,
 *   derives symmetric `width = aspect * 2 * top`, and if `view.enabled` shifts/crops the
 *   frustum to the off-axis sub-rectangle `[offsetX, offsetX + width] x [offsetY, offsetY + height]`
 *   within `(fullWidth, fullHeight)` (with `+Y` downward in screen pixels, so `top` decreases
 *   by `offsetY`). Calls `Matrix4::makePerspective()` targeting WebGL NDC depth `[-1, +1]`.
 * - **Orthographic (`isPerspective == false`)**:
 *   Scales half-extents `(right - left) / (2 * zoom)` and `(top - bottom) / (2 * zoom)`
 *   around the box center `(cx, cy)`, applies optional `view` sub-window cropping, and calls
 *   `Matrix4::makeOrthographic()` targeting NDC depth `[-1, +1]`.
 *
 * Always synchronizes `projectionMatrixInverse` immediately afterward so `unproject()` and
 * `Raycaster::setFromCamera()` remain consistent without requiring a separate call.
 */
void Camera::updateProjectionMatrix() {
  if (isPerspective) {
    // PerspectiveCamera
    const double near_ = near;
    double top_ = near_ * std::tan(MathUtils::DEG2RAD * 0.5 * fov) / zoom;
    double height = 2 * top_;
    double width = aspect * height;
    double left_ = -0.5 * width;
    if (view.enabled) {
      const double fullWidth = view.fullWidth, fullHeight = view.fullHeight;
      left_ += view.offsetX * width / fullWidth;
      top_ -= view.offsetY * height / fullHeight;
      width *= view.width / fullWidth;
      height *= view.height / fullHeight;
    }
    projectionMatrix.makePerspective(left_, left_ + width, top_, top_ - height, near_, far);
  } else {
    // OrthographicCamera
    const double dx = (right - left) / (2 * zoom);
    const double dy = (top - bottom) / (2 * zoom);
    const double cx = (right + left) / 2;
    const double cy = (top + bottom) / 2;
    double left_ = cx - dx;
    double right_ = cx + dx;
    double top_ = cy + dy;
    double bottom_ = cy - dy;
    if (view.enabled) {
      const double scaleW = (right - left) / view.fullWidth / zoom;
      const double scaleH = (top - bottom) / view.fullHeight / zoom;
      left_ += scaleW * view.offsetX;
      right_ = left_ + scaleW * view.width;
      top_ -= scaleH * view.offsetY;
      bottom_ = top_ - scaleH * view.height;
    }
    projectionMatrix.makeOrthographic(left_, right_, top_, bottom_, near, far);
  }
  projectionMatrixInverse.copy(projectionMatrix).invert();
}

/**
 * @brief Configures an off-axis sub-frustum window within a larger virtual viewport and rebuilds projection.
 *
 * Used for tiled screenshots or asymmetric multi-display frustums. For perspective cameras,
 * updates `aspect = fullWidth / fullHeight` to match the full virtual frame before cropping
 * to pixel sub-rectangle `(x, y, width, height)` (top-left origin).
 */
void Camera::setViewOffset(double fullWidth, double fullHeight, double x, double y, double width, double height) {
  if (isPerspective) aspect = fullWidth / fullHeight;
  view.enabled = true;
  view.fullWidth = fullWidth;
  view.fullHeight = fullHeight;
  view.offsetX = x;
  view.offsetY = y;
  view.width = width;
  view.height = height;
  updateProjectionMatrix();
}

/** @brief Disables any active `setViewOffset()` sub-frustum crop and restores the full symmetric projection. */
void Camera::clearViewOffset() {
  view.enabled = false;
  updateProjectionMatrix();
}

/**
 * @brief Creates a `PerspectiveCamera` with vertical `fov` (degrees), `aspect`, `near`, `far`, and `zoom = 1`.
 *
 * Immediately calls `updateProjectionMatrix()` so `projectionMatrix` and
 * `projectionMatrixInverse` are valid prior to the first render pass.
 */
std::shared_ptr<Camera> perspectiveCamera(double fov, double aspect, double near, double far) {
  auto camera = std::make_shared<Camera>();
  camera->isPerspective = true;
  camera->fov = fov;
  camera->zoom = 1;
  camera->near = near;
  camera->far = far;
  camera->aspect = aspect;
  camera->updateProjectionMatrix();
  return camera;
}

/**
 * @brief Creates an `OrthographicCamera` spanning `[left, right] x [bottom, top] x [near, far]` with `zoom = 1`.
 *
 * Immediately calls `updateProjectionMatrix()` so both projection matrices are ready for use.
 */
std::shared_ptr<Camera> orthographicCamera(double left, double right, double top, double bottom, double near, double far) {
  auto camera = std::make_shared<Camera>();
  camera->isPerspective = false;
  camera->zoom = 1;
  camera->left = left;
  camera->right = right;
  camera->top = top;
  camera->bottom = bottom;
  camera->near = near;
  camera->far = far;
  camera->updateProjectionMatrix();
  return camera;
}

/**
 * @brief Projects world-space vector `v` in-place into camera Normalized Device Coordinates `[-1, +1]^3`.
 *
 * Applies `projectionMatrix * matrixWorldInverse * v` (with perspective divide inside
 * `Vector3::applyMatrix4()`). Requires `camera.matrixWorldInverse` and `projectionMatrix`
 * to be up to date.
 */
Vector3& project(Vector3& v, const Camera& camera) { return v.applyMatrix4(camera.matrixWorldInverse).applyMatrix4(camera.projectionMatrix); }

/**
 * @brief Unprojects NDC vector `v` (`[-1, +1]^3`) in-place back into world space.
 *
 * Applies `matrixWorld * projectionMatrixInverse * v`. Requires `camera.matrixWorld` and
 * `projectionMatrixInverse` to be up to date.
 */
Vector3& unproject(Vector3& v, const Camera& camera) { return v.applyMatrix4(camera.projectionMatrixInverse).applyMatrix4(camera.matrixWorld); }

// ---------------------------------------------------------------------------
// Lights
// ---------------------------------------------------------------------------

/** @brief Constructs a `Light` scene node of kind `t` (position `(0,0,0)`, white color, intensity `1`). */
Light::Light(LightType t) : Object3D(ObjectType::Light), lightType(t) {}

/** @brief Creates a scene-wide uniform `AmbientLight` (no direction, no attenuation, no shadow camera). */
LightPtr ambientLight(const Color& color, double intensity) {
  auto light = std::make_shared<Light>(LightType::Ambient);
  light->color = color;
  light->intensity = intensity;
  return light;
}

/**
 * @brief Creates a two-pole `HemisphereLight` blending `sky` (+Y) and `ground` (-Y).
 *
 * Places the light at `Object3D.DEFAULT_UP` `(0, 1, 0)` and updates its local matrix so
 * its world direction defaults to straight up (+Y) matching three.js `HemisphereLight`.
 */
LightPtr hemisphereLight(const Color& sky, const Color& ground, double intensity) {
  auto light = std::make_shared<Light>(LightType::Hemisphere);
  light->color = sky;
  light->intensity = intensity;
  light->position.copy(Vector3(0, 1, 0));   // Object3D.DEFAULT_UP
  light->updateMatrix();
  light->groundColor = ground;
  return light;
}

/**
 * @brief Creates an infinitely distant `DirectionalLight` with default target at origin and ortho shadow camera.
 *
 * Defaults `position` to `(0, 1, 0)` (shining straight down toward `target` at `(0, 0, 0)`),
 * allocates an unparented `target` `Object3D`, and initializes `shadow.camera` to an
 * orthographic box `[-5, 5] x [-5, 5] x [0.5, 500]` (callers such as `render/sky.cpp`
 * widen this frustum to cover the driving area around the player).
 */
LightPtr directionalLight(const Color& color, double intensity) {
  auto light = std::make_shared<Light>(LightType::Directional);
  light->color = color;
  light->intensity = intensity;
  light->position.copy(Vector3(0, 1, 0));   // Object3D.DEFAULT_UP
  light->updateMatrix();
  light->target = std::make_shared<Object3D>();
  light->shadow.camera = orthographicCamera(-5, 5, 5, -5, 0.5, 500);
  return light;
}

/**
 * @brief Creates an omnidirectional `PointLight` with inverse-power attenuation (`distance`, `decay`).
 *
 * `distance == 0` disables finite cutoff; `decay == 2` gives physically based inverse-square
 * falloff (headlights/streetlights in `render/headlights.cpp` tune `decay` around `1.5`).
 * Initializes a 90-degree perspective `shadow.camera` for three.js API parity.
 */
LightPtr pointLight(const Color& color, double intensity, double distance, double decay) {
  auto light = std::make_shared<Light>(LightType::Point);
  light->color = color;
  light->intensity = intensity;
  light->distance = distance;
  light->decay = decay;
  light->shadow.camera = perspectiveCamera(90, 1, 0.5, 500);
  return light;
}

/**
 * @brief Creates a cone-attenuated `SpotLight` aimed from `position` toward `target`.
 *
 * `angle` is the cone half-angle in radians (default `pi / 3`), `penumbra` in `[0, 1]`
 * softens the outer cone edge, and `distance`/`decay` control radial falloff. Defaults
 * `position` to `(0, 1, 0)` with an origin `target` and a 50-degree perspective shadow camera.
 */
LightPtr spotLight(const Color& color, double intensity, double distance, double angle, double penumbra, double decay) {
  auto light = std::make_shared<Light>(LightType::Spot);
  light->color = color;
  light->intensity = intensity;
  light->position.copy(Vector3(0, 1, 0));   // Object3D.DEFAULT_UP
  light->updateMatrix();
  light->target = std::make_shared<Object3D>();
  light->distance = distance;
  light->angle = angle;
  light->penumbra = penumbra;
  light->decay = decay;
  light->shadow.camera = perspectiveCamera(50, 1, 0.5, 500);
  return light;
}

/**
 * @brief Updates a directional or spot light's shadow camera pose, shadow projection matrix, and optional frustum.
 *
 * Mirrors three.js `LightShadow.updateMatrices()` + `SpotLightShadow.updateMatrices()`:
 * 1. Early-returns for point lights (which would need a 6-face cubemap) or lights without a shadow camera.
 * 2. For `LightType::Spot`, syncs `shadowCamera.fov = 2 * angle` (converted to degrees),
 *    `aspect = mapSize.x / mapSize.y`, and `far = light.distance` (when finite and non-zero),
 *    rebuilding `shadowCamera.projectionMatrix` only when one of those values changed.
 * 3. Places `shadowCamera` at `light`'s world position, orients it toward `light.target`'s
 *    world position (or `(0, 0, 0)` if `target` is null), and updates its world/view matrices.
 * 4. Forms `projScreenMatrix = P_shadow * V_shadow`, optionally extracts its 6 culling planes
 *    into `*frustum`, and stores `light.shadow.matrix = Bias * projScreenMatrix` where `Bias`
 *    maps NDC `[-1, +1]^3` into shadow-map texture/depth coordinates `[0, 1]^3`.
 *
 * @pre `light.matrixWorld` and (if non-null) `light.target->matrixWorld` must already be up to date.
 */
// LightShadow.updateMatrices (and SpotLightShadow's, with its focus and aspect of 1)
void updateShadowMatrices(Light& light, Frustum* frustum) {
  if (!light.shadow.camera || light.lightType == LightType::Point) return;
  Camera& shadowCamera = *light.shadow.camera;
  if (light.lightType == LightType::Spot) {
    const double fov = MathUtils::RAD2DEG * 2 * light.angle;
    const double aspect = light.shadow.mapSize.x / light.shadow.mapSize.y;
    const double far = (light.distance != 0 && light.distance == light.distance) ? light.distance : shadowCamera.far;   // light.distance || camera.far
    if (fov != shadowCamera.fov || aspect != shadowCamera.aspect || far != shadowCamera.far) {
      shadowCamera.fov = fov;
      shadowCamera.aspect = aspect;
      shadowCamera.far = far;
      shadowCamera.updateProjectionMatrix();
    }
  }
  Vector3 lightPositionWorld, lookTarget;
  lightPositionWorld.setFromMatrixPosition(light.matrixWorld);
  shadowCamera.position.copy(lightPositionWorld);
  if (light.target) lookTarget.setFromMatrixPosition(light.target->matrixWorld);
  shadowCamera.lookAt(lookTarget);
  shadowCamera.updateMatrixWorld();
  // _updateMatrix
  Matrix4 projScreenMatrix;
  projScreenMatrix.multiplyMatrices(shadowCamera.projectionMatrix, shadowCamera.matrixWorldInverse);
  if (frustum) frustum->setFromProjectionMatrix(projScreenMatrix);
  light.shadow.matrix.set(0.5, 0.0, 0.0, 0.5,
                          0.0, 0.5, 0.0, 0.5,
                          0.0, 0.0, 0.5, 0.5,
                          0.0, 0.0, 0.0, 1.0);
  light.shadow.matrix.multiply(projScreenMatrix);
}

}  // namespace fs
