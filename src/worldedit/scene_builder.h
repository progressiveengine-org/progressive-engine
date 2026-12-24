// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file scene_builder.h
 * @brief Generic 3D World & Structure Scene Builder built on `EditSession`, `SnapSettings`,
 *        `fs::spatial::Bvh3D`, and DriveSim's migrated group-transform & dimension tools.
 *
 * Reusable across Material Simulator (architecture, bridges, armor stacks, test rigs),
 * DriveSim (custom props/buildings/assets), Body Simulator, and custom Progressive Engine apps.
 */
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "engine/engine.h"
#include "spatial/bvh3d.h"
#include "worldedit/camera.h"
#include "worldedit/patch_doc.h"
#include "worldedit/session.h"
#include "worldedit/snap.h"

namespace fs::worldedit {

/** A 3D editable scene element tracked through `EditSession` patches. */
struct SceneElement {
  std::string id;
  /** Semantic category: `"brick"`, `"slab"`, `"column"`, `"beam"`, `"pile"`, `"armor_plate"`, `"ceramic"`, `"glass"`, `"building"`, `"prop"`. */
  std::string kind = "brick";
  std::string name;
  /** Material identifier bound by host physics/rendering (e.g. `"concrete_c30_37"`, `"steel_s355"`, `"scots_pine_c24"`, `"rha_steel"`). */
  std::string materialId = "concrete_c30_37";

  /** World-space center position (m). */
  double x = 0.0;
  double y = 0.5;
  double z = 0.0;

  /** Full bounding dimensions along local X, Y, Z axes (m). */
  double sx = 1.0;
  double sy = 1.0;
  double sz = 1.0;

  /** Orientation angles in degrees (Y-up heading yaw, pitch, roll). */
  double yawDeg = 0.0;
  double pitchDeg = 0.0;
  double rollDeg = 0.0;

  /** Optional named group (selecting one member can select the whole group). */
  std::string groupName;
  /** Optional display tint (0xRRGGBB). */
  std::uint32_t colorHex = 0x94a3b8u;
  bool locked = false;
  /** Optional host-specific payload (thickness, load, story, tags, etc.). */
  fs::Json props;
};

/** Live engineering measurement segment from an element to ground or nearest neighbor (from DriveSim `tools/dimension.h`). */
struct DimensionLine {
  /** `"ground"` or `"neighbor"`. */
  std::string kind;
  double x1 = 0.0;
  double y1 = 0.0;
  double z1 = 0.0;
  double x2 = 0.0;
  double y2 = 0.0;
  double z2 = 0.0;
  double metres = 0.0;
  std::string targetLabel;
};

struct PickResult {
  bool hit = false;
  std::string elementId;
  double distance = 0.0;
  fs::Vector3 point{};
  fs::Vector3 normal{0.0, 1.0, 0.0};
};

class SceneBuilder {
 public:
  explicit SceneBuilder(
      std::string region = "pe_scene",
      std::string generated = "pe-worldedit-1");

  /** Direct access to editor camera, snapping configuration, and patch undo/redo session. */
  [[nodiscard]] EditCamera& camera() noexcept { return camera_; }
  [[nodiscard]] const EditCamera& camera() const noexcept { return camera_; }
  [[nodiscard]] SnapSettings& snap() noexcept { return snap_; }
  [[nodiscard]] const SnapSettings& snap() const noexcept { return snap_; }
  [[nodiscard]] EditSession& session() noexcept { return session_; }
  [[nodiscard]] const EditSession& session() const noexcept { return session_; }

  /** Current live elements reconstructed deterministically from `session_`. */
  [[nodiscard]] const std::vector<SceneElement>& elements() const noexcept { return elements_; }
  [[nodiscard]] const SceneElement* findElement(std::string_view id) const;

  /** Clears the scene and starts a fresh session. */
  void clear();

  /** Adds a new element (applying `snap_` when `applySnap` is true) and records an undoable `EditStep`. Returns assigned ID. */
  std::string addElement(SceneElement spec, bool applySnap = true);

  /** Removes one or more elements by ID in a single undoable step. */
  bool removeElements(const std::vector<std::string>& ids);

  /** Updates arbitrary properties on a single element in one undoable step. */
  bool updateElement(const std::string& id, const SceneElement& updated, const std::string& label = "ed.step.set");

  // --- Group & Bulk Transform Operations (migrated from DriveSim `editor/tools/group.h`) ---

  /** Geometric centroid `(x, y, z)` of the specified element IDs. */
  [[nodiscard]] std::array<double, 3> middleOf(const std::vector<std::string>& ids) const;

  /** Translates all specified unlocked elements by `(dx, dy, dz)` in one undoable step. */
  bool offsetElements(const std::vector<std::string>& ids, double dx, double dy, double dz);

  /** Rotates all specified elements around their shared centroid by `degrees` around +Y (anticlockwise from above). */
  bool turnElements(const std::vector<std::string>& ids, double degrees);

  /** Scales positions relative to shared centroid and scales element sizes by `factor` (> 0). */
  bool scaleElements(const std::vector<std::string>& ids, double factor);

  /** Assigns (or clears with `""`) a shared group name on all specified elements. */
  bool nameGroup(const std::vector<std::string>& ids, const std::string& groupName);

  /** Lists all element IDs belonging to `groupName`. */
  [[nodiscard]] std::vector<std::string> groupMembers(const std::string& groupName) const;

  /** Expands a single element ID to its entire group if it belongs to one. */
  [[nodiscard]] std::vector<std::string> selectWithGroup(const std::string& id) const;

  // --- Live Dimension Lines (migrated from DriveSim `editor/tools/dimension.h`) ---

  /** Computes clearances from element `id` to the ground (`y = 0`) and nearest neighbors within `reachMetres`. */
  [[nodiscard]] std::vector<DimensionLine> measureDimensions(
      const std::string& id,
      double reachMetres = 15.0) const;

  // --- Undo / Redo & Patch I/O ---

  bool undo();
  bool redo();
  [[nodiscard]] bool canUndo() const noexcept { return session_.canUndo(); }
  [[nodiscard]] bool canRedo() const noexcept { return session_.canRedo(); }

  /** Exports all active edits as a DriveSim-compatible `*.fspatch.json` string. */
  [[nodiscard]] std::string exportPatchJson(bool compacted = true, const std::string& game = "ProgressiveEngine") const;

  /** Imports a `*.fspatch.json` document into the session and replays all operations cleanly. */
  bool importPatchJson(std::string_view jsonText, std::string* err = nullptr);

  // --- Spatial BVH Picking (`pe_spatial::Bvh3D`) ---

  /** Rebuilds the internal 3D triangle BVH when elements have changed. */
  void ensureBvh() const;

  /** Ray-picks the nearest visible element along unit ray `(origin, dir)` up to `maxDist`. */
  [[nodiscard]] PickResult pickElement(
      const fs::Vector3& origin,
      const fs::Vector3& dir,
      double maxDist = 2000.0) const;

 private:
  void replaySession();
  [[nodiscard]] std::vector<double> existingCornersXZ() const;

  EditCamera camera_{};
  SnapSettings snap_{};
  EditSession session_;
  std::vector<SceneElement> elements_;

  mutable bool bvhDirty_ = true;
  mutable fs::spatial::Bvh3D bvh_{};
  mutable std::vector<std::string> bvhObjectIds_;
};

}  // namespace fs::worldedit
