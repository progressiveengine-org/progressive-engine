// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/world/mappack.ts @ v1.7.7
/**
 * Implementation of persistent offline map packs (`world/mappack.h`):
 * - `MapPack::piece()` / `MapPack::file()`: 3-entry LRU cache over 8 MiB `plat::blobs()`
 *   pieces supporting arbitrary cross-piece reads (`[o, o + n)`).
 * - `packSources()` / `missingPart()`: normalizes browser duplicate suffixes (`" (1)"`),
 *   groups numbered split archives (`.tar.00`, `.tar.01`, ...) validating contiguous 0-based
 *   sequences, and orders `map.tar*` < other archives < loose override files.
 * - `importMapPack()`: checks storage quota, streams 4 MiB slices through optional
 *   `GunzipStream` + `TarIndexer`, flushes 8 MiB blobs, verifies `map.json` exists, and rolls
 *   back all written blobs via `removeMapPack()` on any error or user cancellation.
 */
#include "spatial/mappack.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <regex>

#include "core/date.h"
#include "core/js.h"
#include "platform/gunzip.h"
#include "platform/json.h"
#include "core/tarindex.h"

namespace fs {

namespace {

/** where a pack lies in the store: maps/<id>/info, maps/<id>/index, maps/<id>/p<n> */
const std::string ROOT = "maps/";
std::string infoKey(const std::string& id) { return ROOT + id + "/info"; }
std::string indexKey(const std::string& id) { return ROOT + id + "/index"; }
std::string pieceKey(const std::string& id, int n) { return ROOT + id + "/p" + std::to_string(n); }
/** how much of a picked file is read at a time */
constexpr double SLICE = 4 << 20;

std::string toJsonText(const PackInfo& p) {
  Json o = Json::makeObject();
  o.set("id", p.id);
  o.set("name", p.name);
  o.set("size", p.size);
  o.set("files", p.files);
  o.set("stored", p.stored);
  o.set("pieces", p.pieces);
  if (p.map) o.set("map", *p.map);
  return o.stringify();
}

std::optional<PackInfo> infoOf(const Bytes& b) {
  Json j;
  if (!Json::parse(std::string_view(reinterpret_cast<const char*>(b.data()), b.size()), j) || !j.isObject() || !j.at("id").isString()) return std::nullopt;
  PackInfo p;
  p.id = j.at("id").str;
  p.name = j.at("name").asStr();
  p.size = j.at("size").asNum();
  p.files = j.at("files").asNum();
  p.stored = j.at("stored").asStr();
  p.pieces = static_cast<int>(j.at("pieces").asNum());
  if (j.at("map").isString()) p.map = j.at("map").str;
  return p;
}

/** new Date().toISOString() */
std::string isoNow() {
  const DateFields f = utcFields(plat::dateMs());
  char buf[40];
  std::snprintf(buf, sizeof buf, "%04d-%02d-%02dT%02d:%02d:%02d.%03dZ", f.year, f.month + 1, f.date, f.hours, f.minutes, f.seconds, f.milliseconds);
  return buf;
}

/** text.slice(0, n) on UTF-8 */
std::string sliceText(const std::string& s, size_t n) {
  if (s.size() <= n) return s;
  size_t end = n;
  while (end > 0 && (static_cast<unsigned char>(s[end]) & 0xC0) == 0x80) end--;
  return s.substr(0, end);
}

/** The name a browser gave a download that was there already ("map.tar.01 (1)", "timetable (2).json.gz") put right. */
std::string cleanName(const std::string& name) {
  static const std::regex inner(R"( \(\d+\)(?=\.|$))");
  static const std::regex last(R"( \(\d+\)$)");
  return std::regex_replace(std::regex_replace(name, inner, "", std::regex_constants::format_first_only), last, "", std::regex_constants::format_first_only);
}

std::string baseNameOf(const std::string& name) {
  const size_t slash = name.find_last_of("\\/");
  return slash == std::string::npos ? name : name.substr(slash + 1);
}

struct Active {
  std::string base;
  std::shared_ptr<MapPack> pack;
};
Active& active() {
  static Active a;
  return a;
}

}  // namespace

Task<std::vector<PackInfo>> listMapPacks() {
  std::vector<PackInfo> all;
  const std::vector<std::string> keys = co_await plat::blobs().keys(ROOT);
  for (const std::string& key : keys) {
    if (!endsWith(key, "/info")) continue;
    std::optional<Bytes> b = co_await plat::blobs().get(key);
    if (!b) continue;
    if (std::optional<PackInfo> p = infoOf(*b)) all.push_back(std::move(*p));
  }
  std::stable_sort(all.begin(), all.end(), [](const PackInfo& a, const PackInfo& b) { return b.stored < a.stored; });
  co_return all;
}

Task<void> removeMapPack(std::string id) {
  // (the info first: a pack half removed is no pack)
  co_await plat::blobs().remove(infoKey(id));
  co_await plat::blobs().remove(indexKey(id));
  const std::vector<std::string> keys = co_await plat::blobs().keys(ROOT + id + "/");
  for (const std::string& key : keys) co_await plat::blobs().remove(key);
}

Task<std::optional<plat::StorageRoom>> storageEstimate() { return plat::storageEstimate(); }

// ------------------------------------------------------------------ reading

MapPack::MapPack(PackInfo info_, std::map<std::string, std::pair<double, double>> index) : info(std::move(info_)), index_(std::move(index)) {}

/**
 * Fetch 8 MiB piece `n` from the 3-slot MRU/LRU list `recent_` (promoting hits via `splice`),
 * or read it from `plat::blobs()` and evict the tail when more than 3 pieces are cached.
 */
Task<std::shared_ptr<const Bytes>> MapPack::piece(int n) {
  for (auto it = recent_.begin(); it != recent_.end(); ++it) {
    if (it->first != n) continue;
    recent_.splice(recent_.begin(), recent_, it);
    co_return recent_.front().second;
  }
  std::optional<Bytes> b = co_await plat::blobs().get(pieceKey(info.id, n));
  if (!b) co_return nullptr;
  auto p = std::make_shared<const Bytes>(std::move(*b));
  // (three pieces kept: a tile and its neighbours mostly lie in one)
  recent_.emplace_front(n, p);
  while (recent_.size() > 3) recent_.pop_back();
  co_return p;
}

/**
 * Read file `path` out of concatenated 8 MiB pieces spanning `[o, o + n)`.
 * Yields one turn (`co_await plat::sleep(0)`) up front so callers relying on async resolution
 * semantics behave identically whether the piece hits the RAM LRU cache or IndexedDB.
 */
Task<std::optional<Bytes>> MapPack::file(std::string path) {
  // (the answer comes with a later turn of the host's loop, as the browser's store answers – whoever asked goes on first;
  //  the map's loader counts on that – world/mapfiles.h)
  co_await plat::sleep(0);
  auto it = index_.find(path);
  if (it == index_.end()) co_return std::nullopt;
  const double o = it->second.first, n = it->second.second;
  Bytes out;
  out.reserve(static_cast<size_t>(n));
  double at = o;
  while (at < o + n) {
    const int k = static_cast<int>(std::floor(at / PACK_PIECE));
    std::shared_ptr<const Bytes> p = co_await piece(k);
    if (!p) co_return std::nullopt;
    const double from = at - k * PACK_PIECE;
    const double to = std::min(static_cast<double>(p->size()), o + n - k * PACK_PIECE);
    if (to <= from) co_return std::nullopt;
    out.insert(out.end(), p->begin() + static_cast<long>(from), p->begin() + static_cast<long>(to));
    at = k * PACK_PIECE + to;
  }
  co_return out;
}

Task<std::shared_ptr<MapPack>> openMapPack(std::string id) {
  if (id.empty()) co_return nullptr;
  std::optional<Bytes> ib = co_await plat::blobs().get(infoKey(id));
  if (!ib) co_return nullptr;
  std::optional<PackInfo> info = infoOf(*ib);
  std::optional<Bytes> xb = co_await plat::blobs().get(indexKey(id));
  if (!info || !xb) co_return nullptr;
  Json j;
  if (!Json::parse(std::string_view(reinterpret_cast<const char*>(xb->data()), xb->size()), j) || !j.isObject()) co_return nullptr;
  std::map<std::string, std::pair<double, double>> index;
  for (const auto& [k, v] : j.object)
    if (v.isArray() && v.array.size() == 2) index[k] = {v.array[0].asNum(), v.array[1].asNum()};
  int pieces = 0;
  const std::vector<std::string> pieceKeys = co_await plat::blobs().keys(ROOT + id + "/p");
  for (const std::string& key : pieceKeys) pieces += key.find('/', ROOT.size() + id.size() + 1) == std::string::npos ? 1 : 0;
  if (pieces != info->pieces) {
    plat::warn("[map pack] " + id + ": pieces are missing");
    co_return nullptr;
  }
  co_return std::make_shared<MapPack>(std::move(*info), std::move(index));
}

std::shared_ptr<MapPack> activeMapPack() { return active().pack; }
const std::string& activeMapPackBase() { return active().base; }

Task<bool> useMapPack(std::string id, std::string base) {
  std::shared_ptr<MapPack> pack = co_await openMapPack(id);
  active() = pack ? Active{base, pack} : Active{};
  if (!id.empty() && !pack) plat::warn("[map pack] " + id + " is not there: the map comes from the site");
  co_return pack != nullptr;
}

Task<plat::Response> mapFetch(plat::Request request) {
  Active a = active();
  if (a.pack && startsWith(request.url, a.base)) {
    std::string rest = request.url.substr(a.base.size());
    if (const size_t q = rest.find_first_of("?#"); q != std::string::npos) rest = rest.substr(0, q);
    std::optional<Bytes> b = co_await a.pack->file(decodeURIComponent(rest));
    plat::Response r;
    r.status = b ? 200 : 404;
    if (b) r.body = std::move(*b);
    co_return r;
  }
  co_return co_await plat::fetch(std::move(request));
}

// ------------------------------------------------------------------ storing

std::vector<PackSource> packSources(const std::vector<plat::ChosenFile>& files) {
  // (the parts of each split archive, in the order its name first came)
  std::vector<std::pair<std::string, std::vector<std::pair<double, plat::ChosenFile>>>> parts;
  std::vector<PackSource> tars, loose;
  static const std::regex partRe(R"(^(.*\.tar)\.(\d+)$)");
  static const std::regex tarRe(R"(\.(tar|tar\.gz|tgz)$)", std::regex::icase);
  static const std::regex plainTar(R"(\.tar$)", std::regex::icase);
  for (const plat::ChosenFile& f : files) {
    const std::string name = cleanName(f.name);
    std::smatch m;
    if (std::regex_match(name, m, partRe)) {
      auto it = std::find_if(parts.begin(), parts.end(), [&m](const auto& p) { return p.first == m[1].str(); });
      if (it == parts.end()) {
        parts.push_back({m[1].str(), {}});
        it = parts.end() - 1;
      }
      it->second.push_back({jsNumber(m[2].str()), f});
    } else if (std::regex_search(name, tarRe)) {
      tars.push_back({"tar", {f}, "", !std::regex_search(name, plainTar)});
    } else {
      loose.push_back({"file", {f}, baseNameOf(name), false});
    }
  }
  std::vector<PackSource> whole;
  for (auto& [archive, list] : parts) {
    std::stable_sort(list.begin(), list.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    PackSource s{"tar", {}, "", false};
    for (auto& p : list) s.files.push_back(p.second);
    whole.push_back(std::move(s));
  }
  whole.insert(whole.end(), tars.begin(), tars.end());
  static const std::regex mapFirst(R"(^map\.tar)");
  const auto first = [](const PackSource& s) { return std::regex_search(cleanName(s.files[0].name), mapFirst) ? 0 : 1; };
  // the map first (map.tar or its parts), other archives after it, loose files last: what comes later wins
  std::stable_sort(whole.begin(), whole.end(), [&first](const PackSource& a, const PackSource& b) {
    if (first(a) != first(b)) return first(a) < first(b);
    return a.files[0].name < b.files[0].name;
  });
  whole.insert(whole.end(), loose.begin(), loose.end());
  return whole;
}

std::optional<std::string> missingPart(const std::vector<PackSource>& sources) {
  static const std::regex numRe(R"(\.tar\.(\d+)$)");
  static const std::regex digits(R"(\d+$)");
  for (const PackSource& s : sources) {
    std::vector<double> nums;
    bool all = true;
    for (const plat::ChosenFile& f : s.files) {
      std::smatch m;
      const std::string n = cleanName(f.name);
      if (std::regex_search(n, m, numRe)) nums.push_back(jsNumber(m[1].str()));
      else all = false;
    }
    if (s.kind != "tar" || !all) continue;
    // (the name of the part that is missing: the number it would have)
    const auto name = [&s](int n) {
      const std::string c = cleanName(s.files[0].name);
      std::smatch m;
      if (!std::regex_search(c, m, digits)) return c;
      return c.substr(0, static_cast<size_t>(m.position(0))) + padStart(std::to_string(n), static_cast<size_t>(m.length(0)), '0');
    };
    if (nums[0] != 0) return name(0);
    for (size_t i = 0; i < nums.size(); i++)
      if (nums[i] != static_cast<double>(i)) return name(static_cast<int>(i));
  }
  return std::nullopt;
}

/**
 * Streaming importer for user-selected map pack files:
 * - Rejects selections without a tar archive (`mapPack.err.noTar`), with missing split parts
 *   (`mapPack.err.part`), or exceeding available quota (`mapPack.err.space`).
 * - Streams 4 MiB slices, inflates `.tar.gz`/`.tgz` via `GunzipStream`, indexes via `TarIndexer`,
 *   flushes exact 8 MiB blobs, extracts map display title from `map.json`, commits `index` then
 *   `info`, and cleans up all blobs via `removeMapPack(id)` on failure or cancellation.
 */
Task<PackInfo> importMapPack(std::vector<plat::ChosenFile> files, std::function<void(double read, double total)> progress, std::shared_ptr<bool> cancelled) {
  const std::vector<PackSource> sources = packSources(files);
  if (std::none_of(sources.begin(), sources.end(), [](const PackSource& s) { return s.kind == "tar"; })) throw MapPackError("mapPack.err.noTar");
  if (std::optional<std::string> gap = missingPart(sources)) throw MapPackError("mapPack.err.part", *gap);
  double total = 0;
  for (const plat::ChosenFile& f : files) total += f.size;
  const std::optional<plat::StorageRoom> room = co_await storageEstimate();
  if (room && room->quota - room->usage < total) throw MapPackError("mapPack.err.space");
  // (ask for the storage to be kept: otherwise a browser short of space may clear it)
  plat::persistStorage();
  const std::string id = "m" + toRadix(static_cast<int64_t>(plat::dateMs()), 36);
  std::map<std::string, std::pair<double, double>> index;
  double pos = 0;
  double read = 0;
  int piece = 0;
  Bytes held;
  std::exception_ptr failed;
  std::optional<PackInfo> result;
  // what is held is put away in pieces of exactly PACK_PIECE bytes (`last`: the rest too)
  const auto flush = [&id, &piece, &held](bool last) -> Task<void> {
    const size_t P = static_cast<size_t>(PACK_PIECE);
    size_t at = 0;
    while (held.size() - at >= P || (last && held.size() > at)) {
      const size_t n = std::min(P, held.size() - at);
      Bytes b(held.begin() + static_cast<long>(at), held.begin() + static_cast<long>(at + n));
      const bool put = co_await plat::blobs().put(pieceKey(id, piece), std::move(b));
      if (!put) throw MapPackError("mapPack.err.space");
      piece++;
      at += n;
    }
    held.erase(held.begin(), held.begin() + static_cast<long>(at));
  };
  const auto keep = [&held, &pos](const Bytes& chunk) {
    held.insert(held.end(), chunk.begin(), chunk.end());
    pos += static_cast<double>(chunk.size());
  };
  try {
    for (const PackSource& s : sources) {
      if (s.kind == "file") {
        const plat::ChosenFile& f = s.files[0];
        const double at = pos;
        for (double off = 0; off < f.size; off += SLICE) {
          if (cancelled && *cancelled) throw MapPackError("mapPack.err.cancelled");
          std::optional<Bytes> c = co_await plat::readChosen(f.url, off, SLICE);
          if (!c) throw MapPackError("mapPack.err.other", f.name);
          read += static_cast<double>(c->size());
          if (progress) progress(read, total);
          keep(*c);
          if (held.size() >= PACK_PIECE) co_await flush(false);
        }
        index[s.path] = {at, f.size};
        continue;
      }
      TarIndexer ix([&index](const TarIndexEntry& e) { index[e.path] = {e.offset, e.size}; }, pos);
      std::string tarError;
      for (const plat::ChosenFile& f : s.files) {
        GunzipStream gz;
        for (double off = 0; off < f.size; off += SLICE) {
          if (cancelled && *cancelled) throw MapPackError("mapPack.err.cancelled");
          std::optional<Bytes> c = co_await plat::readChosen(f.url, off, SLICE);
          if (!c) throw MapPackError("mapPack.err.other", f.name);
          read += static_cast<double>(c->size());
          if (progress) progress(read, total);
          Bytes chunk;
          if (s.gzip) {
            if (!gz.push(c->data(), c->size(), chunk)) {
              tarError = "not gzip";
              break;
            }
          } else chunk = std::move(*c);
          try {
            ix.push(chunk);
          } catch (const TarError& e) {
            tarError = e.what();
            break;
          }
          keep(chunk);
          if (held.size() >= PACK_PIECE) co_await flush(false);
        }
        if (!tarError.empty()) break;
        if (s.gzip && !gz.finish()) tarError = "the gzip stream breaks off";
        if (!tarError.empty()) break;
      }
      if (tarError.empty()) {
        try {
          ix.finish();
        } catch (const TarError& e) {
          tarError = e.what();
        }
      }
      if (!tarError.empty()) throw MapPackError("mapPack.err.notTar", s.files[0].name + ": " + tarError);
    }
    co_await flush(true);
    if (!index.count("map.json")) throw MapPackError("mapPack.err.notMap");
    PackInfo info;
    info.id = id;
    info.size = pos;
    info.files = static_cast<double>(index.size());
    info.stored = isoNow();
    info.pieces = piece;
    // the map's name and build, from its index
    if (index.at("map.json").second < (4 << 20)) {
      MapPack pack(info, index);
      if (std::optional<Bytes> mj = co_await pack.file("map.json")) {
        Json j;
        if (Json::parse(std::string_view(reinterpret_cast<const char*>(mj->data()), mj->size()), j) && j.at("meta").isObject() && j.at("meta").at("name").isString() &&
            !j.at("meta").at("name").str.empty()) {
          const Json& meta = j.at("meta");
          info.map = meta.at("name").str + (meta.at("generated").isString() && !meta.at("generated").str.empty() ? " (" + meta.at("generated").str.substr(0, 10) + ")" : "");
        }
      }
    }
    std::vector<std::string> names;
    for (const PackSource& s : sources) {
      std::string n = cleanName(s.files[0].name);
      if (endsWith(n, ".00")) n = n.substr(0, n.size() - 3);
      names.push_back(n + (s.files.size() > 1 ? " (" + std::to_string(s.files.size()) + ")" : ""));
    }
    info.name = sliceText(join(names, ", "), 120);
    Json ix = Json::makeObject();
    for (const auto& [path, at] : index) {
      Json e = Json::makeArray();
      e.push(at.first);
      e.push(at.second);
      ix.set(path, std::move(e));
    }
    const std::string ixText = ix.stringify();
    const std::string infoText = toJsonText(info);
    // (the index first, the info last: a pack is there once its info is)
    const bool indexPut = co_await plat::blobs().put(indexKey(id), Bytes(ixText.begin(), ixText.end()));
    bool infoPut = false;
    if (indexPut) infoPut = co_await plat::blobs().put(infoKey(id), Bytes(infoText.begin(), infoText.end()));
    if (!infoPut) throw MapPackError("mapPack.err.space");
    result = info;
  } catch (...) {
    failed = std::current_exception();
  }
  if (failed) {
    held.clear();
    co_await removeMapPack(id);
    try {
      std::rethrow_exception(failed);
    } catch (const MapPackError&) {
      throw;
    } catch (const std::exception& e) {
      throw MapPackError("mapPack.err.other", e.what());
    }
  }
  co_return *result;
}

Task<PackInfo> importMapPackFromTarBytes(std::string displayName, const Bytes& tarBytes,
                                         std::function<void(double read, double total)> progress,
                                         std::shared_ptr<bool> cancelled) {
  if (tarBytes.empty()) throw MapPackError("mapPack.err.noTar");
  const double total = static_cast<double>(tarBytes.size());
  const std::optional<plat::StorageRoom> room = co_await storageEstimate();
  if (room && room->quota > 0 && room->quota - room->usage < total) throw MapPackError("mapPack.err.space");
  plat::persistStorage();
  static uint64_t seq = 0;
  const std::string id = "m" + toRadix(static_cast<int64_t>(plat::dateMs()), 36) + "a" + std::to_string(++seq);
  std::map<std::string, std::pair<double, double>> index;
  int piece = 0;
  std::exception_ptr failed;
  std::optional<PackInfo> result;
  try {
    TarIndexer ix([&index](const TarIndexEntry& e) { index[e.path] = {e.offset, e.size}; }, 0.0);
    const size_t P = static_cast<size_t>(PACK_PIECE);
    for (size_t off = 0; off < tarBytes.size(); off += P) {
      if (cancelled && *cancelled) throw MapPackError("mapPack.err.cancelled");
      const size_t n = std::min(P, tarBytes.size() - off);
      Bytes chunk(tarBytes.begin() + static_cast<ptrdiff_t>(off),
                  tarBytes.begin() + static_cast<ptrdiff_t>(off + n));
      try {
        ix.push(chunk);
      } catch (const TarError& e) {
        throw MapPackError("mapPack.err.notTar", e.what());
      }
      const bool put = co_await plat::blobs().put(pieceKey(id, piece), std::move(chunk));
      if (!put) throw MapPackError("mapPack.err.space");
      piece++;
      if (progress) progress(static_cast<double>(off + n), total);
    }
    try {
      ix.finish();
    } catch (const TarError& e) {
      throw MapPackError("mapPack.err.notTar", e.what());
    }
    if (!index.count("map.json")) throw MapPackError("mapPack.err.notMap");

    PackInfo info;
    info.id = id;
    info.size = total;
    info.files = static_cast<double>(index.size());
    info.stored = isoNow();
    info.pieces = piece;
    info.name = sliceText(displayName.empty() ? std::string("offline-area.tar") : displayName, 120);
    if (index.at("map.json").second < (4 << 20)) {
      MapPack pack(info, index);
      if (std::optional<Bytes> mj = co_await pack.file("map.json")) {
        Json j;
        if (Json::parse(std::string_view(reinterpret_cast<const char*>(mj->data()), mj->size()), j) &&
            j.at("meta").isObject() && j.at("meta").at("name").isString() && !j.at("meta").at("name").str.empty()) {
          const Json& meta = j.at("meta");
          info.map = meta.at("name").str +
                     (meta.at("generated").isString() && !meta.at("generated").str.empty()
                          ? " (" + meta.at("generated").str.substr(0, 10) + ")"
                          : "");
        }
      }
    }
    Json ixJson = Json::makeObject();
    for (const auto& [path, at] : index) {
      Json e = Json::makeArray();
      e.push(at.first);
      e.push(at.second);
      ixJson.set(path, std::move(e));
    }
    const std::string ixText = ixJson.stringify();
    const std::string infoText = toJsonText(info);
    const bool indexPut = co_await plat::blobs().put(indexKey(id), Bytes(ixText.begin(), ixText.end()));
    bool infoPut = false;
    if (indexPut) infoPut = co_await plat::blobs().put(infoKey(id), Bytes(infoText.begin(), infoText.end()));
    if (!infoPut) throw MapPackError("mapPack.err.space");
    result = info;
  } catch (...) {
    failed = std::current_exception();
  }
  if (failed) {
    co_await removeMapPack(id);
    try {
      std::rethrow_exception(failed);
    } catch (const MapPackError&) {
      throw;
    } catch (const std::exception& e) {
      throw MapPackError("mapPack.err.other", e.what());
    }
  }
  co_return *result;
}

Task<Bytes> readMapPackRawTar(std::string id) {
  if (id.empty()) co_return Bytes{};
  std::optional<Bytes> rawInfo = co_await plat::blobs().get(infoKey(id));
  if (!rawInfo) co_return Bytes{};
  std::optional<PackInfo> info = infoOf(*rawInfo);
  if (!info || info->pieces <= 0) co_return Bytes{};
  Bytes out;
  if (info->size > 0 && info->size < 512.0 * 1024.0 * 1024.0) {
    out.reserve(static_cast<size_t>(info->size));
  }
  for (int i = 0; i < info->pieces; ++i) {
    std::optional<Bytes> p = co_await plat::blobs().get(pieceKey(id, i));
    if (!p) co_return Bytes{};
    out.insert(out.end(), p->begin(), p->end());
  }
  co_return out;
}

}  // namespace fs
