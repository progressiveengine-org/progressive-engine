// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file patch_doc.h
 * @brief Semantic world/scene patch format (`*.fspatch.json` v1 compatible),
 *        migrated from DriveSim (`src/patch/format.h`) into Progressive Engine (`pe_worldedit`).
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "platform/json.h"

namespace fs::worldedit {

inline constexpr int kPatchFormatVersion = 1;
inline constexpr std::size_t kMaxPatchOps = 50000;

/** Reference to a world or scene entity (compatible with DriveSim's three-key `patch::Ref`). */
struct EditRef {
  /** Entity kind: `"element"`, `"brick"`, `"slab"`, `"armor_plate"`, `"sign"`, `"object"`, `"building"`, etc. */
  std::string k;
  /** Optional numeric index in a static base dataset (`-1` if absent). */
  int n = -1;
  /** Optional upstream source identifiers (e.g. OSM IDs). */
  std::vector<std::int64_t> osm;
  /** Geometric anchor coordinates `[x, z]` or `[x, y, z]` in world metres. */
  std::vector<double> at;
  /** Optional metadata fingerprint fields. */
  double len = 0.0;
  int cls = -1;
  std::string name;
  std::string tile;
  std::string code;
  /** Entity created by a patch: `"<patch_id>:<op_id>"`. */
  std::string p;

  [[nodiscard]] bool empty() const noexcept { return k.empty(); }
  [[nodiscard]] bool sameTarget(const EditRef& o) const noexcept;
};

/** Single semantic operation recorded in an `EditPatchDoc` and undo/redo `EditSession`. */
struct EditOp {
  /** Operation verb: `"add"`, `"set"`, `"del"`, `"hide"`, `"geom"`, `"area"`, `"rule"`, `"group"`, `"custom"`. */
  std::string op;
  /** Unique operation ID within its patch (used by later operations referring to created entities). */
  std::string id;
  /** Target entity reference. */
  EditRef t;
  /** Entity kind for `"add"` or rule/content name. */
  std::string k;
  /** New property values (`Json` object). */
  fs::Json v;
  /** Previous property values observed before the edit (`Json` object, used for auditing/diffing). */
  fs::Json was;
  /** Flat vertex coordinates `[x, z, ...]` or `[x, y, z, ...]` for `"geom"` / `"area"`. */
  std::vector<double> p;
  /** Optional rule object for `"area"` / `"rule"`. */
  fs::Json rule;
  std::string note;
  std::string src;
  /** Unknown fields preserved verbatim across round-trips. */
  fs::Json more;
};

/** Base world/scene identifier metadata. */
struct EditBase {
  std::string region;
  std::string generated;
  std::string patched;
};

/** Complete JSON-serializable semantic patch document. */
struct EditPatchDoc {
  int format = kPatchFormatVersion;
  std::string id;
  std::string title;
  std::string game;
  std::string created;
  EditBase base;
  fs::Json sources;
  std::vector<EditOp> ops;
  fs::Json more;
};

/** Generates a collision-resistant random hexadecimal patch identifier. */
[[nodiscard]] std::string newPatchId();

/** Compacts a sequence of operations (folds repeated `set` ops, cancels `add`+`del` pairs). */
[[nodiscard]] std::vector<EditOp> compactOps(const std::vector<EditOp>& ops);

/** Serializes/deserializes `EditRef`, `EditOp`, and `EditPatchDoc` to/from `fs::Json` and JSON text. */
[[nodiscard]] fs::Json refToJson(const EditRef& ref);
[[nodiscard]] EditRef refFromJson(const fs::Json& j);

[[nodiscard]] fs::Json opToJson(const EditOp& op);
[[nodiscard]] EditOp opFromJson(const fs::Json& j);

[[nodiscard]] fs::Json patchDocToJson(const EditPatchDoc& doc);
[[nodiscard]] bool patchDocFromJson(const fs::Json& j, EditPatchDoc& out, std::string* err = nullptr);

[[nodiscard]] std::string patchDocToText(const EditPatchDoc& doc);
[[nodiscard]] bool patchDocFromText(std::string_view text, EditPatchDoc& out, std::string* err = nullptr);

}  // namespace fs::worldedit
