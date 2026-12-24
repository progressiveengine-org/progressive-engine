// SPDX-License-Identifier: AGPL-3.0-only
#include "worldedit/patch_doc.h"

#include <cmath>
#include <cstdio>
#include <random>

namespace fs::worldedit {

namespace {

double round4(double v) {
  return std::isfinite(v) ? std::round(v * 10000.0) / 10000.0 : 0.0;
}

fs::Json numbersToJson(const std::vector<double>& v) {
  fs::Json arr = fs::Json::makeArray();
  for (double d : v) arr.push(fs::Json(round4(d)));
  return arr;
}

std::vector<double> numbersFromJson(const fs::Json& j) {
  std::vector<double> out;
  if (!j.isArray()) return out;
  for (const auto& e : j.array) {
    if (e.isNumber()) {
      out.push_back(e.number);
    } else if (e.isArray()) {
      for (const auto& f : e.array) {
        if (f.isNumber()) out.push_back(f.number);
      }
    }
  }
  return out;
}

bool isKnownKey(std::string_view key, std::initializer_list<const char*> names) {
  for (const char* n : names) {
    if (key == n) return true;
  }
  return false;
}

fs::Json unknownMembers(const fs::Json& j, std::initializer_list<const char*> known) {
  fs::Json out;
  if (!j.isObject()) return out;
  for (const auto& [k, v] : j.object) {
    if (!isKnownKey(k, known)) out.set(k, v);
  }
  return out;
}

void mergeMembers(fs::Json& dst, const fs::Json& src) {
  if (!src.isObject()) return;
  for (const auto& [k, v] : src.object) {
    dst.set(k, v);
  }
}

}  // namespace

bool EditRef::sameTarget(const EditRef& o) const noexcept {
  if (k != o.k) return false;
  if (!p.empty() || !o.p.empty()) return p == o.p;
  if (n >= 0 || o.n >= 0) return n == o.n && tile == o.tile;
  if (!name.empty() || !o.name.empty()) return name == o.name && tile == o.tile;
  return at == o.at;
}

std::string newPatchId() {
  static std::mt19937_64 rng([] {
    std::random_device rd;
    return (static_cast<std::uint64_t>(rd()) << 32) ^ static_cast<std::uint64_t>(rd());
  }());
  const std::uint64_t a = rng();
  char buf[24];
  std::snprintf(buf, sizeof(buf), "p%012llx", static_cast<unsigned long long>(a & 0x0000ffffffffffffULL));
  return buf;
}

fs::Json refToJson(const EditRef& ref) {
  fs::Json j = fs::Json::makeObject();
  if (!ref.k.empty()) j.set("k", fs::Json(ref.k));
  if (ref.n >= 0) j.set("n", fs::Json(ref.n));
  if (!ref.osm.empty()) {
    fs::Json a = fs::Json::makeArray();
    for (std::int64_t id : ref.osm) a.push(fs::Json(static_cast<double>(id)));
    j.set("osm", std::move(a));
  }
  if (!ref.at.empty()) j.set("at", numbersToJson(ref.at));
  if (ref.len != 0.0) j.set("len", fs::Json(round4(ref.len)));
  if (ref.cls >= 0) j.set("cls", fs::Json(ref.cls));
  if (!ref.name.empty()) j.set("name", fs::Json(ref.name));
  if (!ref.tile.empty()) j.set("tile", fs::Json(ref.tile));
  if (!ref.code.empty()) j.set("code", fs::Json(ref.code));
  if (!ref.p.empty()) j.set("p", fs::Json(ref.p));
  return j;
}

EditRef refFromJson(const fs::Json& j) {
  EditRef r;
  if (!j.isObject()) return r;
  r.k = j.at("k").asStr();
  if (j.has("n") && j.at("n").isNumber()) r.n = static_cast<int>(j.at("n").number);
  if (j.has("osm") && j.at("osm").isArray()) {
    for (const auto& e : j.at("osm").array) {
      if (e.isNumber()) r.osm.push_back(static_cast<std::int64_t>(e.number));
    }
  }
  if (j.has("at")) r.at = numbersFromJson(j.at("at"));
  if (j.has("len") && j.at("len").isNumber()) r.len = j.at("len").number;
  if (j.has("cls") && j.at("cls").isNumber()) r.cls = static_cast<int>(j.at("cls").number);
  r.name = j.at("name").asStr();
  r.tile = j.at("tile").asStr();
  r.code = j.at("code").asStr();
  r.p = j.at("p").asStr();
  return r;
}

fs::Json opToJson(const EditOp& op) {
  fs::Json j = fs::Json::makeObject();
  j.set("op", fs::Json(op.op));
  if (!op.id.empty()) j.set("id", fs::Json(op.id));
  if (!op.t.empty()) j.set("t", refToJson(op.t));
  if (!op.k.empty()) j.set("k", fs::Json(op.k));
  if (!op.v.isNull()) j.set("v", op.v);
  if (!op.was.isNull()) j.set("was", op.was);
  if (!op.p.empty()) j.set("p", numbersToJson(op.p));
  if (!op.rule.isNull()) j.set("rule", op.rule);
  if (!op.note.empty()) j.set("note", fs::Json(op.note));
  if (!op.src.empty()) j.set("src", fs::Json(op.src));
  mergeMembers(j, op.more);
  return j;
}

EditOp opFromJson(const fs::Json& j) {
  EditOp o;
  if (!j.isObject()) return o;
  o.op = j.at("op").asStr();
  o.id = j.at("id").asStr();
  if (j.has("t")) o.t = refFromJson(j.at("t"));
  o.k = j.at("k").asStr();
  o.v = j.at("v");
  o.was = j.at("was");
  if (j.has("p")) o.p = numbersFromJson(j.at("p"));
  o.rule = j.at("rule");
  o.note = j.at("note").asStr();
  o.src = j.at("src").asStr();
  o.more = unknownMembers(j, {"op", "id", "t", "k", "v", "was", "p", "rule", "note", "src"});
  return o;
}

std::vector<EditOp> compactOps(const std::vector<EditOp>& ops) {
  std::vector<EditOp> out;
  out.reserve(ops.size());

  for (const auto& op : ops) {
    if (op.op == "set" && !op.t.empty()) {
      bool folded = false;
      for (auto it = out.rbegin(); it != out.rend(); ++it) {
        if (it->op == "add" && !op.t.p.empty()) {
          // Match "<patch>:<id>" suffix or exact id
          const bool idMatch = (op.t.p == it->id) ||
              (op.t.p.size() > it->id.size() &&
               op.t.p[op.t.p.size() - it->id.size() - 1] == ':' &&
               op.t.p.ends_with(it->id));
          if (idMatch && (op.t.k.empty() || op.t.k == it->k)) {
            mergeMembers(it->v, op.v);
            folded = true;
            break;
          }
        }
        if (it->op == "set" && it->t.sameTarget(op.t)) {
          mergeMembers(it->v, op.v);
          folded = true;
          break;
        }
      }
      if (folded) continue;
    }

    if (op.op == "del" && !op.t.p.empty()) {
      // Cancel an earlier `add` from the same patch if deleted before save.
      bool cancelled = false;
      for (std::size_t i = 0; i < out.size(); ++i) {
        if (out[i].op == "add") {
          const bool idMatch = (op.t.p == out[i].id) ||
              (op.t.p.size() > out[i].id.size() &&
               op.t.p[op.t.p.size() - out[i].id.size() - 1] == ':' &&
               op.t.p.ends_with(out[i].id));
          if (idMatch) {
            out.erase(out.begin() + static_cast<std::ptrdiff_t>(i));
            cancelled = true;
            break;
          }
        }
      }
      if (cancelled) continue;
    }

    out.push_back(op);
  }
  return out;
}

fs::Json patchDocToJson(const EditPatchDoc& doc) {
  fs::Json j = fs::Json::makeObject();
  j.set("format", fs::Json(doc.format));
  if (!doc.id.empty()) j.set("id", fs::Json(doc.id));
  if (!doc.title.empty()) j.set("title", fs::Json(doc.title));
  if (!doc.game.empty()) j.set("game", fs::Json(doc.game));
  if (!doc.created.empty()) j.set("created", fs::Json(doc.created));

  fs::Json base = fs::Json::makeObject();
  if (!doc.base.region.empty()) base.set("region", fs::Json(doc.base.region));
  if (!doc.base.generated.empty()) base.set("generated", fs::Json(doc.base.generated));
  if (!doc.base.patched.empty()) base.set("patched", fs::Json(doc.base.patched));
  j.set("base", std::move(base));

  if (!doc.sources.isNull()) j.set("sources", doc.sources);

  fs::Json opsArr = fs::Json::makeArray();
  for (const auto& op : doc.ops) opsArr.push(opToJson(op));
  j.set("ops", std::move(opsArr));
  mergeMembers(j, doc.more);
  return j;
}

bool patchDocFromJson(const fs::Json& j, EditPatchDoc& out, std::string* err) {
  if (!j.isObject()) {
    if (err) *err = "patch document must be a JSON object";
    return false;
  }
  const int fmt = j.has("format") ? static_cast<int>(j.at("format").asNum()) : kPatchFormatVersion;
  if (fmt < 1 || fmt > kPatchFormatVersion) {
    if (err) *err = "unsupported patch format version";
    return false;
  }
  EditPatchDoc parsed;
  parsed.format = fmt;
  parsed.id = j.at("id").asStr();
  parsed.title = j.at("title").asStr();
  parsed.game = j.at("game").asStr();
  parsed.created = j.at("created").asStr();
  if (j.has("base") && j.at("base").isObject()) {
    const auto& b = j.at("base");
    parsed.base.region = b.at("region").asStr();
    parsed.base.generated = b.at("generated").asStr();
    parsed.base.patched = b.at("patched").asStr();
  }
  parsed.sources = j.at("sources");
  if (j.has("ops") && j.at("ops").isArray()) {
    if (j.at("ops").array.size() > kMaxPatchOps) {
      if (err) *err = "patch exceeds maximum operation count";
      return false;
    }
    parsed.ops.reserve(j.at("ops").array.size());
    for (const auto& entry : j.at("ops").array) {
      parsed.ops.push_back(opFromJson(entry));
    }
  }
  parsed.more = unknownMembers(j, {"format", "id", "title", "game", "created", "base", "sources", "ops"});
  out = std::move(parsed);
  return true;
}

std::string patchDocToText(const EditPatchDoc& doc) {
  return patchDocToJson(doc).stringify();
}

bool patchDocFromText(std::string_view text, EditPatchDoc& out, std::string* err) {
  fs::Json j;
  if (!fs::Json::parse(text, j)) {
    if (err) *err = "invalid JSON syntax in patch document";
    return false;
  }
  return patchDocFromJson(j, out, err);
}

}  // namespace fs::worldedit
