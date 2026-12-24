// SPDX-License-Identifier: AGPL-3.0-only
#include "worldedit/session.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace fs::worldedit {

EditSession::EditSession(std::string region_, std::string generated_, std::string patched_)
    : id(newPatchId()),
      region(std::move(region_)),
      generated(std::move(generated_)),
      patched(std::move(patched_)) {}

void EditSession::push(EditStep step) {
  if (step.ops.empty()) return;
  steps.resize(cursor);
  steps.push_back(std::move(step));
  cursor = steps.size();

  if (steps.size() > kSessionMaxSteps) {
    const std::size_t fold = steps.size() - kSessionMaxSteps + 1;
    EditStep first;
    first.label = "ed.step.earlier";
    for (std::size_t i = 0; i < fold; ++i) {
      first.ops.insert(first.ops.end(), steps[i].ops.begin(), steps[i].ops.end());
    }
    steps.erase(steps.begin(), steps.begin() + static_cast<std::ptrdiff_t>(fold));
    steps.insert(steps.begin(), std::move(first));
    cursor = steps.size();
  }
}

const EditStep* EditSession::undo() {
  if (!canUndo()) return nullptr;
  --cursor;
  return &steps[cursor];
}

const EditStep* EditSession::redo() {
  if (!canRedo()) return nullptr;
  ++cursor;
  return &steps[cursor - 1];
}

void EditSession::addSource(
    const std::string& sourceId,
    const std::string& name,
    const std::string& licence,
    int derive) {
  if (sourceId.empty()) return;
  fs::Json entry = fs::Json::makeObject();
  entry.set("id", fs::Json(sourceId));
  entry.set("name", fs::Json(name));
  if (!licence.empty()) entry.set("licence", fs::Json(licence));
  if (derive >= 0) entry.set("derive", fs::Json(derive > 0));
  if (!sources.isArray()) sources = fs::Json::makeArray();
  for (auto& existing : sources.array) {
    if (existing.at("id").asStr() == sourceId) {
      existing = std::move(entry);
      return;
    }
  }
  sources.push(std::move(entry));
}

void EditSession::adopt(const EditPatchDoc& patchDoc) {
  id = patchDoc.id.empty() ? newPatchId() : patchDoc.id;
  title = patchDoc.title;
  sources = patchDoc.sources;
  steps.clear();

  counter_ = 0;
  for (const auto& op : patchDoc.ops) {
    if (!op.id.empty()) {
      const int parsed = std::atoi(op.id.c_str());
      if (parsed > counter_) counter_ = parsed;
    }
  }

  if (!patchDoc.ops.empty()) {
    EditStep all;
    all.label = "ed.step.earlier";
    all.ops = patchDoc.ops;
    steps.push_back(std::move(all));
  }
  cursor = steps.size();
}

std::string EditSession::newThingId() {
  ++counter_;
  return std::to_string(counter_);
}

EditRef EditSession::madeRef(const std::string& kind, const std::string& thingId) const {
  EditRef r;
  r.k = kind;
  r.p = id + ":" + thingId;
  return r;
}

std::vector<EditOp> EditSession::ops() const {
  std::vector<EditOp> out;
  const std::size_t n = std::min(cursor, steps.size());
  for (std::size_t i = 0; i < n; ++i) {
    out.insert(out.end(), steps[i].ops.begin(), steps[i].ops.end());
  }
  return out;
}

std::shared_ptr<EditPatchDoc> EditSession::doc(bool compacted, const std::string& game) const {
  auto d = std::make_shared<EditPatchDoc>();
  d->format = kPatchFormatVersion;
  d->id = id;
  d->title = title;
  d->game = game;
  d->base.region = region;
  d->base.generated = generated;
  d->base.patched = patched;
  d->sources = sources;
  const auto active = ops();
  d->ops = compacted ? compactOps(active) : active;
  return d;
}

std::string EditSession::toText() const {
  fs::Json j = fs::Json::makeObject();
  j.set("id", fs::Json(id));
  j.set("title", fs::Json(title));
  j.set("region", fs::Json(region));
  j.set("generated", fs::Json(generated));
  j.set("patched", fs::Json(patched));
  j.set("cursor", fs::Json(static_cast<double>(cursor)));
  j.set("counter", fs::Json(counter_));
  if (!sources.isNull()) j.set("sources", sources);

  fs::Json stepsArr = fs::Json::makeArray();
  for (const auto& s : steps) {
    fs::Json sj = fs::Json::makeObject();
    sj.set("label", fs::Json(s.label));
    if (!s.what.empty()) sj.set("what", fs::Json(s.what));
    fs::Json opsArr = fs::Json::makeArray();
    for (const auto& op : s.ops) opsArr.push(opToJson(op));
    sj.set("ops", std::move(opsArr));
    stepsArr.push(std::move(sj));
  }
  j.set("steps", std::move(stepsArr));
  return j.stringify();
}

bool EditSession::fromText(const std::string& text) {
  fs::Json j;
  if (!fs::Json::parse(text, j) || !j.isObject()) return false;
  if (!region.empty() && j.has("region") && j.at("region").asStr() != region) return false;
  if (!generated.empty() && j.has("generated") && j.at("generated").asStr() != generated) return false;

  id = j.at("id").asStr();
  if (id.empty()) id = newPatchId();
  title = j.at("title").asStr();
  sources = j.at("sources");
  counter_ = static_cast<int>(j.at("counter").asNum());
  if (!(counter_ >= 0)) counter_ = 0;

  steps.clear();
  if (j.has("steps") && j.at("steps").isArray()) {
    for (const auto& sj : j.at("steps").array) {
      EditStep st;
      st.label = sj.at("label").asStr();
      st.what = sj.at("what").asStr();
      if (sj.has("ops") && sj.at("ops").isArray()) {
        for (const auto& oj : sj.at("ops").array) {
          st.ops.push_back(opFromJson(oj));
        }
      }
      steps.push_back(std::move(st));
    }
  }
  const double c = j.at("cursor").asNum();
  cursor = (std::isfinite(c) && c >= 0.0)
      ? std::min(steps.size(), static_cast<std::size_t>(c))
      : steps.size();
  return true;
}

}  // namespace fs::worldedit
