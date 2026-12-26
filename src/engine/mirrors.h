// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file mirrors.h
 * Working cockpit, side, and instructor mirrors via planar off-axis projection.
 *
 * Architectural role and pipeline integration:
 *  - Vehicle builders (`render/car.h`, `render/truck.h`, `render/semitruck.cpp`,
 *    `render/bike.h`, `render/fleet.h`, `render/plane.h`) construct one `Mirror`
 *    per reflective pane and mount `mesh` plus its optional housing (`makeHousing`,
 *    tracked in `attached`) into the vehicle hierarchy (root chassis or steerable
 *    motorcycle handlebar so mirrors pivot and lean with their parent).
 *  - Each cockpit frame in `Game` (`src/game/game_frame.cpp`), before the main
 *    pass, mirrors are rendered into off-screen half-float render targets. The
 *    `settings.mirrors` mode controls update cadence:
 *      - `"off"`: `setEnabled(false)` replaces the reflection map with dark grey.
 *      - `"alternate"` (or `"full"` under `highOrLower` quality): round-robin
 *        scheduling via `mirrorTurn++ % activeMirrors.size()` renders at most
 *        one mirror pass per frame after a 4-frame startup warm-up (`frames < 4`),
 *        and alternates odd/even frames with `HudMirror` (`deferToHudMirror`).
 *      - `"full"` (above high): updates all active mirrors every frame.
 *    During mirror passes, `game_frame.cpp` reuses the main scene world matrices
 *    (`renderer.skipMatrixUpdate = true`) and shadow map, while `mirrorDetailCut`
 *    hides grass, facade details, and full-LOD tree crowns and enables angular
 *    culling (`renderer.smallCull = 0.004`).
 *  - `MirrorZoom` (`render/mirrorzoom.h`) and `HudMirror` (`ui/hudmirror.h`)
 *    reuse `Mirror::aim()` to project the same reflected virtual eye into larger
 *    2D overlay panels or to slide/scale the interior mirror along the windscreen
 *    rail via `place()`.
 *
 * Optical model:
 *  Each mirror renders from the driver's eye reflected across the glass plane
 *  (`virt = eye - 2 * ((eye - centre) . normal) * normal`) through an asymmetric
 *  off-axis perspective frustum whose near plane sits directly on the glass at
 *  distance `near = d`. Moving the driver's head therefore produces true parallax,
 *  and 100% of render-target pixels correspond to the visible glass rectangle.
 *
 * Origin: src/render/mirrors.ts @ v1.7.7
 */
#pragma once

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "engine/engine.h"
#include "engine/renderer.h"

namespace fs {

/**
 * Static and runtime optical/geometric specification of a single mirror glass
 * pane, expressed in its parent attachment's local coordinates (typically car
 * space, or handlebar space for motorcycles).
 */
struct MirrorSpec {
  /** Logical identifier (e.g. "left", "right", "inside") used by HUD/MirrorLook. */
  std::string name;
  /** Centre of the glass rectangle in parent-local coordinates (metres). */
  Vector3 centre;
  /** Physical width of the reflective pane along `localRight_` (metres). */
  double width = 0;
  /** Physical height of the reflective pane along `localUp_` (metres). */
  double height = 0;
  /** Unit surface normal in parent-local coordinates, pointing toward the cabin/viewer. */
  Vector3 normal;
  /**
   * Convexity widening factor (> 1.0 expands the off-axis frustum half-extents
   * proportionally to emulate a curved wide-angle side mirror; 1.0 = flat glass).
   */
  double convex = 1;
  /** Off-screen render target dimensions `{width, height}` in pixels. */
  std::array<int, 2> resolution = {0, 0};
};

/**
 * Self-contained planar reflection pass and cockpit glass pane.
 *
 * Owns:
 *  - a linear `HalfFloat` `RenderTarget` (no mipmaps, no MSAA) so HDR luminance
 *    survives without shadow banding until main-pass tone mapping/sRGB encoding;
 *  - a quad `Mesh` textured with horizontally flipped UVs (`u: 1 -> 0`) so the
 *    virtual camera's reversed horizontal axis displays as a true mirror image;
 *  - a manual-matrix perspective `Camera` (`matrixAutoUpdate = false`) updated
 *    per frame by `aim()`.
 */
class Mirror {
 public:
  /** (the mirror's own: `place` moves the centre, the size and the normal in it) */
  MirrorSpec spec;
  std::shared_ptr<Mesh> mesh;
  RenderTargetPtr target;
  const std::shared_ptr<Camera> camera = perspectiveCamera();
  bool enabled = true;
  /** True when the live reflection texture is bound directly onto an external GLB mirror glass mesh instead of `mesh`. */
  bool externalGlass = false;
  /** what moves with the glass when it is put elsewhere (place): its housing */
  std::vector<ObjectPtr> attached;
  /** 2.7.2: optional hook invoked with true before rendering this mirror's virtual camera and false right after (e.g. to hide GLB mirror housing/headliner occluders) */
  std::function<void(bool)> beforeRender;

  explicit Mirror(const MirrorSpec& spec);
  Mirror(const Mirror&) = delete;
  Mirror& operator=(const Mirror&) = delete;

  /**
   * Build a box-shaped mirror housing positioned immediately behind the glass
   * in parent-local coordinates (`centre - normal * (depth / 2 + 0.002)`).
   *
   * The 2 mm recess prevents coplanar z-fighting between the front face of the
   * housing and the glass quad. Callers typically push the returned mesh into
   * `attached` so `place()` transforms it alongside the glass and `render()`
   * hides it during the virtual camera pass.
   */
  std::shared_ptr<Mesh> makeHousing(double depth, const MaterialPtr& material, double border = 0.012);

  /**
   * Enable or disable live reflection updates. When turned off, the glass quad
   * detaches `target->texture` and shows flat dark neutral grey (`0x1c2228`)
   * instead of a frozen stale reflection.
   */
  void setEnabled(bool on);

  /**
   * Execute one off-screen reflection pass for this mirror into `target`.
   *
   * @param renderer   Active WebGL/OpenGL renderer; its previous render target
   *                   is saved and restored around the pass.
   * @param scene      World scene graph (world matrices should already be up to date).
   * @param carMatrix  World matrix of the mirror's parent attachment (`mesh->parent`,
   *                   or vehicle root when unparented).
   * @param eyeWorld   Driver's (or instructor's) eye position in world space.
   * @param far        Far clip distance (m), typically capped shorter than the
   *                   main camera in `game_frame.cpp` to save fill rate.
   *
   * Self-occlusion handling: `mesh` and every object in `attached` are hidden
   * for the duration of the pass, and `beforeRender(true/false)` brackets the
   * draw so GLB vehicles can hide their own mirror housings/headliners.
   */
  void render(Renderer& renderer, Scene& scene, const Matrix4& carMatrix, const Vector3& eyeWorld, double far);

  /**
   * Compute the reflected virtual camera pose and off-axis projection matrix
   * matching what the glass shows from `eyeWorld`.
   *
   * Geometry summary:
   *  - Perpendicular eye-to-plane distance `d = (eyeWorld - C_world) . N_world`.
   *    Returns `false` if `d < 0.02` m (viewer is behind or coplanar with glass).
   *  - Virtual eye `V = eyeWorld - 2 * d * N_world` sits symmetrically behind
   *    the plane; the camera looks forward along `+N_world` (`-Z` in camera
   *    space, so basis Z = `-N_world`) with `camRight = -right_world`.
   *  - Placing the projection near plane at `near = d` maps the glass corners
   *    offset by `(cx, cy) = ((C_world - V) . camRight, (C_world - V) . up)`
   *    onto the exact frustum bounds `[cx - hw, cx + hw] x [cy - hh, cy + hh]`.
   *
   * @param zoom    > 1 narrows the frustum to magnify the view (used by `MirrorZoom`).
   * @param aspect  Target width/height ratio (0 keeps the physical glass ratio);
   *                expands the narrower axis so nothing inside the glass is cropped.
   * @param minTan  Minimum vertical half-angle tangent (`hh >= minTan * d`) so
   *                distant passenger-side mirrors remain usable when zoomed.
   * @return `true` if the eye is in front of the glass and `camera` was updated.
   */
  bool aim(const Matrix4& carMatrix, const Vector3& eyeWorld, double far, double zoom = 1, double aspect = 0, double minTan = 0);

  /**
   * Reposition and rescale the mirror glass (and its `attached` housing) relative
   * to its rest pose (`base_`), used by `HudMirror` for the interior windscreen rail.
   *
   * @param shift  Lateral offset along the vehicle's `+X` axis (metres).
   * @param scale  Uniform width/height multiplier applied to the rest dimensions.
   * @param eye    Optional driver eye position in vehicle-local coordinates. When
   *               provided, computes the original reflected sightline at `base_`
   *               and re-orients `spec.normal` via `mirrorNormal()` so the shifted
   *               mirror still shows the exact same rearward direction.
   *
   * Memoizes the serialized `(shift, scale, eye)` key in `placed_` to skip
   * redundant matrix decompositions on steady frames.
   */
  void place(double shift, double scale, const Vector3* eye);

  /**
   * Re-seat the mirror glass cleanly onto a custom rest pose (e.g. matching an
   * imported experimental GLB housing in `car.cpp` / `truck.cpp` / `semitruck.cpp`).
   *
   * When `physicalNormal` is provided, the rendered quad and `attached` housing
   * align to `physicalNormal` while optical reflection rays in `aim()` continue
   * using `normal` — allowing tilted GLB mirror meshes to retain a usable rear view.
   */
  void setCustomBase(const Vector3& centre, double width, double height, const Vector3& normal, const Vector3* physicalNormal = nullptr);

  /**
   * Restore the mirror glass, `attached` housing transforms, and optical spec
   * back to the original procedural construction pose (`initialBase_`) and clear
   * `externalGlass` / `physicalNormal_`.
   */
  void restoreInitialBase();

  /** Release the off-screen render target and procedural glass quad geometry. */
  void dispose();

 private:
  /**
   * Rebuild the rigid + non-uniform scale transform mapping vertex coordinates
   * baked in `initialBase_` into the current `spec` (and optional `physicalNormal_`)
   * pose, then decompose it onto `mesh` and every object in `attached`.
   */
  void applyTransform();
  /** Unit tangent axis pointing to the viewer's right in parent-local space (`localUp_ x normal`). */
  Vector3 localRight_;
  /** Unit tangent axis obtained by Gram-Schmidt projecting world +Y into the mirror plane. */
  Vector3 localUp_;
  /** Snapshot of glass pose and dimensions used as reference for `place()` and `restoreInitialBase()`. */
  struct Base {
    Vector3 centre;
    Vector3 normal;
    Vector3 right;
    Vector3 up;
    double width = 0;
    double height = 0;
    double convex = 1;
  };
  /** Immutable construction-time pose baked into `mesh`'s vertex buffer. */
  std::optional<Base> initialBase_;
  /** Active rest pose (initially equal to `initialBase_`, updated by `setCustomBase()`). */
  std::optional<Base> base_;
  /** Optional physical mesh normal decoupled from optical `spec.normal` for GLB housings. */
  std::optional<Vector3> physicalNormal_;
  /** Cache key of the last `place()` arguments to avoid per-frame no-op updates. */
  std::string placed_;
};

/**
 * Compute the unit glass normal that reflects a ray from `eye` through `centre`
 * along the desired viewing direction `look` (all in parent-local coordinates).
 *
 * By the law of reflection, the required surface normal is the angle bisector
 * of the incoming viewer vector `normalize(eye - centre)` and the outgoing
 * target vector `normalize(look)`.
 */
Vector3 mirrorNormal(const Vector3& centre, const Vector3& eye, const Vector3& look);

}  // namespace fs
