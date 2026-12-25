// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Unit tests for Procedural 3D VFX Pools (`BeamArcPool` and `ShockwaveRingPool`).
 */
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>

#include "engine/engine.h"
#include "engine/procedural_vfx.h"

using namespace fs;

namespace {

int failures = 0;

#define CHECK(cond, ...)                                 \
  do {                                                   \
    if (!(cond)) {                                       \
      std::printf("FAIL (%s:%d): ", __FILE__, __LINE__); \
      std::printf(__VA_ARGS__);                          \
      std::printf("\n");                                 \
      ++failures;                                        \
    }                                                    \
  } while (0)

bool approx(double a, double b, double eps = 1e-4) {
  return std::fabs(a - b) <= eps;
}

std::size_t countLights(const std::shared_ptr<Scene>& scene) {
  std::size_t lights = 0u;
  if (!scene) return 0u;
  scene->traverse([&](Object3D& obj) {
    if (obj.type == ObjectType::Light) {
      ++lights;
    }
  });
  return lights;
}

void testBeamArcPool() {
  auto scene = make<Scene>();
  vfx::BeamArcPool pool;
  CHECK(!pool.isInitialized(), "pool starts uninitialized");

  pool.init(scene, 32);
  CHECK(pool.isInitialized(), "pool initialized");
  CHECK(pool.maxSegments() == 32u, "maxSegments matches init argument");
  CHECK(scene->children.size() == 1u, "init adds single LineSegments to scene");

  auto lines = std::dynamic_pointer_cast<LineSegments>(scene->children[0]);
  CHECK(lines != nullptr, "scene child is LineSegments");
  CHECK(!lines->visible, "LineSegments starts hidden");
  CHECK(!lines->frustumCulled, "LineSegments has frustumCulled == false");
  CHECK(lines->geometry != nullptr, "LineSegments has geometry");
  CHECK(lines->material != nullptr, "LineSegments has material");
  CHECK(lines->material->vertexColors, "material has vertexColors enabled");
  CHECK(lines->material->transparent, "material is transparent");
  CHECK(approx(lines->material->opacity, 0.92, 1e-6), "material opacity is 0.92 (got %.4f)",
        lines->material->opacity);
  CHECK(lines->material->blending == Blending::Additive, "material uses additive blending");
  CHECK(!lines->material->depthWrite, "material has depthWrite == false");

  const AttrPtr pos_attr = lines->geometry->getAttribute("position");
  const AttrPtr col_attr = lines->geometry->getAttribute("color");
  CHECK(pos_attr != nullptr && pos_attr->f32.size() == 32u * 6u,
        "position attribute pre-allocated to 2 * max_segments vertices");
  CHECK(col_attr != nullptr && col_attr->f32.size() == 32u * 6u,
        "color attribute pre-allocated to 2 * max_segments vertices");

  // Empty frame hides the LineSegments.
  pool.beginFrame();
  CHECK(pool.activeSegmentCount() == 0u, "beginFrame resets activeSegmentCount");
  pool.commit();
  CHECK(!lines->visible, "commit on empty frame keeps LineSegments hidden");
  CHECK(lines->geometry->drawRange.count == 0, "commit on empty frame sets drawRange to 0");

  // Smooth tether beam (jitter_m == 0.0).
  vfx::BeamArcDesc smooth{};
  smooth.start = Vector3(1.0, 2.0, 3.0);
  smooth.end = Vector3(5.0, 6.0, 7.0);
  smooth.color_hex = 0x40c4ffu;
  smooth.jitter_m = 0.0;
  smooth.segments = 4;
  smooth.seed = 7u;

  pool.beginFrame();
  pool.pushArc(smooth);
  CHECK(pool.activeSegmentCount() == 4u, "smooth beam emits 4 active segments");
  pool.commit();
  CHECK(lines->visible, "non-empty commit shows LineSegments");
  CHECK(lines->geometry->drawRange.count == 8, "drawRange covers 8 vertices for 4 segments");

  // Endpoints must match start and end exactly; interior vertices must lie on line.
  CHECK(approx(pos_attr->getX(0), 1.0, 1e-5) && approx(pos_attr->getY(0), 2.0, 1e-5) &&
            approx(pos_attr->getZ(0), 3.0, 1e-5),
        "first vertex equals start");
  CHECK(approx(pos_attr->getX(7), 5.0, 1e-5) && approx(pos_attr->getY(7), 6.0, 1e-5) &&
            approx(pos_attr->getZ(7), 7.0, 1e-5),
        "last vertex equals end");
  for (int i = 1; i < 4; ++i) {
    const double t = static_cast<double>(i) / 4.0;
    const double ex = 1.0 + 4.0 * t;
    const double ey = 2.0 + 4.0 * t;
    const double ez = 3.0 + 4.0 * t;
    CHECK(approx(pos_attr->getX(static_cast<std::size_t>(i * 2)), ex, 1e-5) &&
              approx(pos_attr->getY(static_cast<std::size_t>(i * 2)), ey, 1e-5) &&
              approx(pos_attr->getZ(static_cast<std::size_t>(i * 2)), ez, 1e-5),
          "smooth beam interior vertex %d lies exactly on line", i);
  }
  const Color expected_color(smooth.color_hex);
  CHECK(approx(col_attr->getX(0), expected_color.r, 1e-4) &&
            approx(col_attr->getY(0), expected_color.g, 1e-4) &&
            approx(col_attr->getZ(0), expected_color.b, 1e-4),
        "vertex color matches unpacked color_hex");

  // Jagged lightning beam (jitter_m > 0.0): deterministic and non-zero perpendicular offset.
  vfx::BeamArcDesc jagged = smooth;
  jagged.jitter_m = 0.35;
  jagged.segments = 8;
  jagged.seed = 42u;

  pool.beginFrame();
  pool.pushArc(jagged);
  pool.commit();
  CHECK(pool.activeSegmentCount() == 8u, "jagged arc emits 8 active segments");

  // Endpoints remain pinned.
  CHECK(approx(pos_attr->getX(0), 1.0, 1e-5) && approx(pos_attr->getY(0),2.0, 1e-5) &&
            approx(pos_attr->getZ(0), 3.0, 1e-5),
        "jagged arc start endpoint pinned");
  CHECK(approx(pos_attr->getX(15), 5.0, 1e-5) && approx(pos_attr->getY(15), 6.0, 1e-5) &&
            approx(pos_attr->getZ(15), 7.0, 1e-5),
        "jagged arc end endpoint pinned");

  // Measure maximum perpendicular deviation of interior vertices.
  const Vector3 dir(1.0, 1.0, 1.0);
  double max_perp = 0.0;
  for (int i = 1; i < 8; ++i) {
    const double t = static_cast<double>(i) / 8.0;
    const double vx = pos_attr->getX(static_cast<std::size_t>(i * 2)) - (1.0 + 4.0 * t);
    const double vy = pos_attr->getY(static_cast<std::size_t>(i * 2)) - (2.0 + 4.0 * t);
    const double vz = pos_attr->getZ(static_cast<std::size_t>(i * 2)) - (3.0 + 4.0 * t);
    // Projection along dir (normalized): dot(v, dir) / sqrt(3)
    const double along = (vx + vy + vz) / std::sqrt(3.0);
    const double px = vx - dir.x * along;
    const double py = vy - dir.y * along;
    const double pz = vz - dir.z * along;
    const double perp = std::sqrt(px * px + py * py + pz * pz);
    if (perp > max_perp) max_perp = perp;
  }
  CHECK(max_perp > 1e-3, "jagged arc has non-zero perpendicular jitter (max=%.5f)", max_perp);
  CHECK(max_perp <= jagged.jitter_m * std::sqrt(2.0) + 1e-4,
        "jagged arc jitter bounded by envelope (max=%.5f, bound=%.5f)", max_perp,
        jagged.jitter_m * std::sqrt(2.0));

  // Determinism: same seed reproduces identical positions.
  std::vector<float> snapshot_first(pos_attr->f32.begin(), pos_attr->f32.begin() + 48);
  pool.beginFrame();
  pool.pushArc(jagged);
  pool.commit();
  bool identical = true;
  for (std::size_t i = 0; i < snapshot_first.size(); ++i) {
    if (snapshot_first[i] != pos_attr->f32[i]) {
      identical = false;
      break;
    }
  }
  CHECK(identical, "jagged arc with same seed is deterministic");

  // Different seed changes interior vertices.
  vfx::BeamArcDesc jagged2 = jagged;
  jagged2.seed = 99u;
  pool.beginFrame();
  pool.pushArc(jagged2);
  pool.commit();
  bool differs = false;
  for (std::size_t i = 0; i < snapshot_first.size(); ++i) {
    if (snapshot_first[i] != pos_attr->f32[i]) {
      differs = true;
      break;
    }
  }
  CHECK(differs, "jagged arc with different seed produces different geometry");

  // Segment clamping: segments = 0 -> 1, segments = 999 -> 24.
  vfx::BeamArcDesc min_seg = smooth;
  min_seg.segments = 0;
  pool.beginFrame();
  pool.pushArc(min_seg);
  CHECK(pool.activeSegmentCount() == 1u, "segments=0 clamps to 1");

  vfx::BeamArcDesc max_seg = smooth;
  max_seg.segments = 999;
  pool.beginFrame();
  pool.pushArc(max_seg);
  CHECK(pool.activeSegmentCount() == 24u, "segments=999 clamps to 24");

  // Capacity clamping: pushing beyond max_segments skips excess arcs cleanly.
  pool.beginFrame();
  for (int i = 0; i < 10; ++i) {
    vfx::BeamArcDesc big = smooth;
    big.segments = 10;
    pool.pushArc(big);
  }
  CHECK(pool.activeSegmentCount() == 32u,
        "capacity clamped to maxSegments (got %zu)", pool.activeSegmentCount());
  pool.commit();
  CHECK(lines->geometry->drawRange.count == 64, "drawRange clamped to maxSegments * 2");

  // No dynamic lights ever created.
  CHECK(countLights(scene) == 0u, "BeamArcPool creates zero Lights");
}

void testShockwaveRingPool() {
  auto scene = make<Scene>();
  vfx::ShockwaveRingPool pool;
  CHECK(!pool.isInitialized(), "ring pool starts uninitialized");

  pool.init(scene, 3);
  CHECK(pool.isInitialized(), "ring pool initialized");
  CHECK(pool.capacity() == 3u, "capacity matches init max_rings");
  CHECK(pool.activeCount() == 0u, "starts with zero active rings");
  CHECK(scene->children.size() == 1u, "init adds single Group root to scene");
  CHECK(scene->children[0]->children.size() == 3u, "root group holds 3 pre-allocated ring meshes");

  auto meshes = scene->children[0]->children;
  auto m0 = std::dynamic_pointer_cast<Mesh>(meshes[0]);
  auto m1 = std::dynamic_pointer_cast<Mesh>(meshes[1]);
  auto m2 = std::dynamic_pointer_cast<Mesh>(meshes[2]);
  CHECK(m0 && m1 && m2, "all ring slots are Mesh instances");
  CHECK(m0->geometry != nullptr, "ring mesh has geometry");
  CHECK(m0->geometry == m1->geometry && m0->geometry == m2->geometry,
        "all ring slots share one ring BufferGeometry");
  CHECK(m0->material != nullptr && m1->material != nullptr && m2->material != nullptr,
        "each ring slot has its own material");
  CHECK(m0->material != m1->material && m1->material != m2->material,
        "ring materials are not shared between slots");

  // Verify a shared ring geometry topology: 32 radial segments, XZ plane, radii 0.85..1.0.
  const AttrPtr pos = m0->geometry->getAttribute("position");
  CHECK(pos != nullptr && pos->count() == 66u, "ring has 66 vertices (33 * 2)");
  const AttrPtr idx = m0->geometry->index;
  CHECK(idx != nullptr && idx->count() == 192u, "ring has 192 triangle indices (32 * 6)");
  double min_r = 1e9;
  double max_r = 0.0;
  bool planar_xz = true;
  for (std::size_t i = 0; i < pos->count(); ++i) {
    const double x = pos->getX(i);
    const double y = pos->getY(i);
    const double z = pos->getZ(i);
    if (!approx(y, 0.0, 1e-6)) planar_xz = false;
    const double r = std::sqrt(x * x + z * z);
    if (r < min_r) min_r = r;
    if (r > max_r) max_r = r;
  }
  CHECK(planar_xz, "ring lies flat in XZ plane");
  CHECK(approx(min_r, 0.85, 1e-5), "ring inner radius is 0.85 (got %.4f)", min_r);
  CHECK(approx(max_r, 1.0, 1e-5), "ring outer radius is 1.0 (got %.4f)", max_r);

  // Verify slot 0 material properties.
  CHECK(m0->material->transparent, "ring material is transparent");
  CHECK(m0->material->blending == Blending::Additive, "ring material uses additive blending");
  CHECK(m0->material->side == Side::Double, "ring material is double-sided");
  CHECK(!m0->material->depthWrite, "ring material has depthWrite == false");
  CHECK(approx(m0->material->opacity, 0.0, 1e-6), "ring material starts with opacity 0");
  CHECK(!m0->visible && !m1->visible && !m2->visible, "all meshes start hidden");

  // Spawn a shockwave ring.
  vfx::ShockwaveRingDesc desc{};
  desc.center = Vector3(10.0, 0.25, -4.0);
  desc.start_radius_m = 1.0;
  desc.end_radius_m = 11.0;
  desc.thickness_m = 0.5;
  desc.duration_s = 1.0;
  desc.color_hex = 0xf59e0b;

  pool.spawn(desc);
  CHECK(pool.activeCount() == 1u, "spawn activates one ring");
  CHECK(m0->visible, "spawned mesh becomes visible");
  CHECK(approx(m0->position.x, 10.0, 1e-6) && approx(m0->position.y, 0.25, 1e-6) &&
            approx(m0->position.z, -4.0, 1e-6),
        "spawned mesh positioned at desc.center");
  CHECK(approx(m0->scale.x, 1.0, 1e-6) && approx(m0->scale.y, 1.0, 1e-6) &&
            approx(m0->scale.z, 1.0, 1e-6),
        "spawned mesh scaled to start_radius_m");
  CHECK(approx(m0->material->opacity, 0.85, 1e-6), "spawned mesh opacity starts at 0.85");
  CHECK(m0->material->color.getHex() == desc.color_hex, "spawned mesh color matches color_hex");

  // Step through mid-life (t = 0.5).
  pool.step(0.5);
  CHECK(pool.activeCount() == 1u, "ring remains active at t = 0.5");
  CHECK(approx(m0->scale.x, 6.0, 1e-4) && approx(m0->scale.y, 1.0, 1e-4) &&
            approx(m0->scale.z, 6.0, 1e-4),
        "ring radius interpolates linearly to 6.0 at t=0.5 (got %.4f)", m0->scale.x);
  CHECK(approx(m0->material->opacity, 0.85 * 0.25, 1e-4),
        "ring opacity fades quadratically to 0.85 * 0.25 (got %.4f)", m0->material->opacity);
  CHECK(m0->visible, "ring remains visible at t = 0.5");

  // Negative / non-finite dt must not advance age.
  pool.step(-0.5);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  pool.step(nan);
  CHECK(approx(m0->scale.x, 6.0, 1e-4), "negative/NaN dt does not advance ring");

  // Finish life (t = 1.0) -> expiry & hide.
  pool.step(0.5);
  CHECK(pool.activeCount() == 0u, "ring deactivates at t >= 1.0");
  CHECK(!m0->visible, "expired ring mesh hidden");
  CHECK(approx(m0->material->opacity, 0.0, 1e-6), "expired ring material opacity reset to 0");

  // Wraparound: spawning 5 rings on capacity 3 round-robins slots 0,1,2,0,1.
  pool.clear();
  for (int i = 0; i < 5; ++i) {
    vfx::ShockwaveRingDesc d = desc;
    d.center = Vector3(static_cast<double>(i), 0.0, 0.0);
    d.duration_s = 1.0;
    pool.spawn(d);
  }
  CHECK(pool.activeCount() == 3u, "activeCount capped at capacity 3 after wraparound");
  CHECK(scene->children[0]->children.size() == 3u, "slot count remains 3 after wraparound");
  // 5th spawn (i = 4) wraps to slot 1 (index 1).
  CHECK(approx(m1->position.x, 4.0, 1e-6),
        "5th spawn wrapped round-robin onto slot 1 (x=%.1f)", m1->position.x);
  // 4th spawn (i = 3) wrapped to slot 0.
  CHECK(approx(m0->position.x, 3.0, 1e-6),
        "4th spawn wrapped round-robin onto slot 0 (x=%.1f)", m0->position.x);
  // 3rd spawn (i = 2) stayed on slot 2.
  CHECK(approx(m2->position.x, 2.0, 1e-6),
        "3rd spawn placed on slot 2 (x=%.1f)", m2->position.x);

  // clear() deactivates and hides every slot.
  pool.clear();
  CHECK(pool.activeCount() == 0u, "clear deactivates all rings");
  CHECK(!m0->visible && !m1->visible && !m2->visible, "clear hides all ring meshes");

  // Zero dynamic lights ever created.
  CHECK(countLights(scene) == 0u, "ShockwaveRingPool creates zero Lights");
}

}  // namespace

int main() {
  testBeamArcPool();
  testShockwaveRingPool();
  if (failures == 0) {
    std::printf("procedural_vfx: all checks passed\n");
    return 0;
  }
  std::printf("procedural_vfx: %d check(s) failed\n", failures);
  return 1;
}
