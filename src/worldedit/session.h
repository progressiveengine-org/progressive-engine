// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file session.h
 * @brief Cursor-based patch undo/redo session with step folding and JSON persistence,
 *        migrated from DriveSim (`src/editor/session.h`) into Progressive Engine (`pe_worldedit`).
 */
#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "worldedit/patch_doc.h"

namespace fs::worldedit {

inline constexpr std::size_t kSessionMaxSteps = 2000;

/** Atomic user action bundling one or more `EditOp`s undone/redone together. */
struct EditStep {
  /** Localization key or action verb (e.g. `"ed.step.add"`, `"ed.step.move"`). */
  std::string label;
  /** Human-readable target summary. */
  std::string what;
  std::vector<EditOp> ops;
};

class EditSession {
 public:
  std::string id;
  std::string title;
  std::string region;
  std::string generated;
  std::string patched;
  std::vector<EditStep> steps;
  /** Number of active steps in force (`0..steps.size()`). */
  std::size_t cursor = 0;
  fs::Json sources;

  explicit EditSession(
      std::string region = "sandbox",
      std::string generated = "pe-worldedit-1",
      std::string patched = "");

  /** Commits a new step, discarding any previously undone redo branch. */
  void push(EditStep step);

  [[nodiscard]] bool canUndo() const noexcept { return cursor > 0; }
  [[nodiscard]] bool canRedo() const noexcept { return cursor < steps.size(); }
  [[nodiscard]] bool empty() const noexcept { return cursor == 0; }

  /** Moves cursor backward/forward by one step, returning the affected step or nullptr. */
  const EditStep* undo();
  const EditStep* redo();

  /** Records or updates a reference source attribution entry. */
  void addSource(const std::string& sourceId, const std::string& name, const std::string& licence, int derive = -1);

  /** Adopts an imported `EditPatchDoc` as the current working session. */
  void adopt(const EditPatchDoc& doc);

  /** Allocates a unique entity ID within this session (`"1"`, `"2"`, ...). */
  [[nodiscard]] std::string newThingId();

  /** Builds a canonical patch reference for an entity created by this session. */
  [[nodiscard]] EditRef madeRef(const std::string& kind, const std::string& thingId) const;

  /** Flattens all currently active operations (`steps[0..cursor)`). */
  [[nodiscard]] std::vector<EditOp> ops() const;

  /** Exports active operations into a complete `EditPatchDoc` (optionally compacted). */
  [[nodiscard]] std::shared_ptr<EditPatchDoc> doc(bool compacted, const std::string& game = "ProgressiveEngine") const;

  /** Serializes/deserializes the full undo/redo session state as JSON text. */
  [[nodiscard]] std::string toText() const;
  [[nodiscard]] bool fromText(const std::string& text);

 private:
  int counter_ = 0;
};

}  // namespace fs::worldedit
