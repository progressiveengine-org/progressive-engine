// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic 3D wireframe debug line drawer (`pe_engine`) graduated from
 * DriveSim's debug wireframe architecture for shared use across driving
 * simulators, shooters, body/material physics, and NavMesh inspection.
 *
 * Zero overhead when disabled (`root->visible = false`, 0 draw calls).
 */
#pragma once

#include <cstddef>
#include <memory>
#include <vector>

#include "engine/engine.h"

namespace fs {

/**
 * Reusable immediate-mode 3D line/wireframe batcher emitting both depth-tested
 * world lines and optional X-ray overlay lines (`depthTest = false`).
 */
class DebugDrawer {
 public:
  DebugDrawer();

  /** Attaches the root wireframe group to `scene` (safe no-op if null). */
  void attachToScene(const std::shared_ptr<Scene>& scene);

  void setEnabled(bool enabled) noexcept;
  [[nodiscard]] bool isEnabled() const noexcept { return enabled_; }

  /** Clears queued line segments for the current frame. */
  void beginFrame();

  void addLine(const Vector3& a,
               const Vector3& b,
               const Color& color,
               bool xray = false);

  void addCross(const Vector3& center,
                double half_size,
                const Color& color,
                bool xray = false);

  void addBox(const Vector3& min_pt,
              const Vector3& max_pt,
              const Color& color,
              bool xray = false);

  void addSphere(const Vector3& center,
                 double radius,
                 const Color& color,
                 int segments = 16,
                 bool xray = false);

  void addCapsule(const Vector3& a,
                  const Vector3& b,
                  double radius,
                  const Color& color,
                  int segments = 12,
                  bool xray = false);

  /** Renders a connected waypoint polyline with vertical markers (e.g. NavMesh path). */
  void addPath(const std::vector<Vector3>& waypoints,
               const Color& color,
               double y_offset = 0.12,
               bool xray = false);

  /** Uploads accumulated line segments into `BufferGeometry` attributes. */
  void flush();

  [[nodiscard]] std::size_t solidSegmentCount() const noexcept { return solid_pos_.size() / 6u; }
  [[nodiscard]] std::size_t xraySegmentCount() const noexcept { return xray_pos_.size() / 6u; }
  [[nodiscard]] const std::shared_ptr<Group>& rootGroup() const noexcept { return root_; }

 private:
  bool enabled_ = true;
  std::shared_ptr<Group> root_;
  std::shared_ptr<LineSegments> solid_lines_;
  std::shared_ptr<LineSegments> xray_lines_;
  std::vector<float> solid_pos_;
  std::vector<float> solid_col_;
  std::vector<float> xray_pos_;
  std::vector<float> xray_col_;
};

}  // namespace fs
