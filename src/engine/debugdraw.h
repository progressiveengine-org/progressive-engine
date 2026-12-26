// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 3D physics, hitbox and scene debug wireframe drawer for DriveSim / Progressive Engine.
 *
 * Owns a `Group` containing dynamic `LineSegments` batches (depth-tested solid wireframe
 * plus optional X-ray overlay with `depthTest = false`) rebuilt cleanly from POD snapshot
 * structs (`DebugDrawData`), decoupling the renderer layer from `Game` internals.
 *
 * Zero overhead when `DebugDrawFlags::master` is false (or all layers are off): the root
 * group is marked `visible = false`, producing 0 draw calls.
 */
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

#include "engine/engine.h"

namespace fs {

/** One vehicle wheel contact marker for 3D debug visualization. */
struct DebugWheel {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double radius = 0.32;
  bool grounded = true;
};

/** One JBeam structural node (vehicle-local coordinates relative to vehicle world transform). */
struct DebugJBeamNode {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

/** One JBeam structural beam connecting two nodes; state: 0 = intact, 1 = buckled, 2 = broken. */
struct DebugJBeamBeam {
  uint16_t a = 0;
  uint16_t b = 0;
  uint8_t state = 0;
};

/** Oriented bounding box for traffic vehicles (or generic dynamic props). */
struct DebugVehicleBox {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
  double length = 4.4;
  double width = 1.8;
  double height = 1.45;
  double vx = 0.0;
  double vy = 0.0;
  double vz = 0.0;
};

/** Vertical cylinder + heading arrow for nearby pedestrians. */
struct DebugPedCylinder {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
  double radius = 0.32;
  double height = 1.75;
};

/** 3D collider primitive matching `SceneryCollider`: kind 0 = wall segment, kind 1 = disc/pole. */
struct DebugColliderPrim {
  uint8_t kind = 0;
  double x1 = 0.0;
  double y0 = 0.0;
  double z1 = 0.0;
  double x2 = 0.0;
  double z2 = 0.0;
  double radius = 0.1;
  double y1 = 2.6;
};

/** Polyline (road lane centerline, track bound, racing line, etc.). */
struct DebugPolyline {
  std::vector<Vector3> points;
  bool closed = false;
};

/** Complete POD snapshot of everything `DebugDraw` renders each frame. */
struct DebugDrawData {
  bool hasVehicle = false;
  double vehicleX = 0.0, vehicleY = 0.0, vehicleZ = 0.0;
  double vehicleYaw = 0.0, vehiclePitch = 0.0, vehicleRoll = 0.0;
  double vehicleLength = 4.5;
  double vehicleWidth = 1.82;
  double vehicleHeight = 1.48;

  std::array<DebugWheel, 4> wheels{};
  bool hasWheels = false;

  std::vector<DebugJBeamNode> jbeamNodes;
  std::vector<DebugJBeamBeam> jbeamBeams;

  std::vector<DebugVehicleBox> traffic;
  std::vector<DebugPedCylinder> pedestrians;
  std::vector<DebugColliderPrim> colliders;
  std::vector<DebugPolyline> roadLines;

  bool hasSun = false;
  Vector3 sunOrigin{0.0, 4.0, 0.0};
  Vector3 sunDir{0.4, 0.7, 0.3};
};

/** Per-layer toggles and master switch for `DebugDraw`. */
struct DebugDrawFlags {
  bool master = false;
  bool vehicleObb = true;
  bool jBeam = true;
  bool traffic = true;
  bool pedestrians = true;
  bool scenery = true;
  bool roadLines = true;
  bool sunLight = true;
  /** X-Ray mode: overlay wireframes through walls (`depthTest = false`). */
  bool xray = false;

  bool anyLayerEnabled() const {
    return master && (vehicleObb || jBeam || traffic || pedestrians || scenery || roadLines || sunLight);
  }
};

/** Owns the 3D debug wireframe group and its dynamic LineSegments batches. */
class DebugDraw {
 public:
  DebugDraw();
  ~DebugDraw();
  DebugDraw(const DebugDraw&) = delete;
  DebugDraw& operator=(const DebugDraw&) = delete;

  /** Root group to add to a Scene. Hidden automatically when no layer is active. */
  const std::shared_ptr<Group>& group() const { return group_; }

  /** Rebuild wireframe geometry from `data` and apply `flags`. Zero work when inactive. */
  void update(const DebugDrawData& data, const DebugDrawFlags& flags);

  /** Hide everything and clear geometry buffers. */
  void clear();

  /** True if the debug group is currently visible (at least one layer active and has vertices). */
  bool visible() const { return group_ && group_->visible; }

  /** Number of vertices currently uploaded into the debug LineSegments buffer. */
  size_t vertexCount() const { return solidPositions_.size() / 3; }

  /** Number of line segments currently built (vertexCount / 2). */
  size_t segmentCount() const { return vertexCount() / 2; }

  /** Number of vertices built for an individual layer in the last `update()` call. */
  struct LayerCounts {
    size_t vehicleObb = 0;
    size_t wheels = 0;
    size_t jBeam = 0;
    size_t traffic = 0;
    size_t pedestrians = 0;
    size_t scenery = 0;
    size_t roadLines = 0;
    size_t sunLight = 0;
    size_t totalSegments() const { return (vehicleObb + wheels + jBeam + traffic + pedestrians + scenery + roadLines + sunLight) / 2; }
  };
  const LayerCounts& layerCounts() const { return counts_; }

  /**
   * Pure geometry builder: fills interleaved position (`x, y, z` per vertex) and RGB color
   * (`r, g, b` per vertex) arrays for all enabled layers.
   */
  static void buildBuffers(const DebugDrawData& data, const DebugDrawFlags& flags, std::vector<float>& positions,
                           std::vector<float>& colors, LayerCounts* outCounts = nullptr);

 private:
  std::shared_ptr<Group> group_;
  std::shared_ptr<LineSegments> solidLines_;
  std::shared_ptr<LineSegments> xrayLines_;
  std::shared_ptr<BufferGeometry> solidGeometry_;
  std::shared_ptr<BufferGeometry> xrayGeometry_;
  std::shared_ptr<BufferAttribute> solidPosAttr_;
  std::shared_ptr<BufferAttribute> solidColAttr_;
  std::vector<float> solidPositions_;
  std::vector<float> solidColors_;
  LayerCounts counts_{};
};

}  // namespace fs
