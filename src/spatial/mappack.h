// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/world/mappack.ts @ v1.7.7
/**
 * Local offline map-pack storage and virtual HTTP interceptor (`MapPack`, `importMapPack`,
 * `mapFetch`, `useMapPack`).
 *
 * Pipeline role & callers (4 source files + 2 tests):
 * - Controlled from the Map Packs UI (`ui/mappacks.cpp`) and wired into `game/app.cpp` and
 *   developer-mode `world/partcache.cpp` (`method == "pack"`).
 * - Allows players to import gigabyte release archives (`map.tar`, split `map.tar.00..NN`,
 *   `tiles-patch.tar`, `.tar.gz`, and loose override files like `timetable.json.gz`) into
 *   persistent device blob storage (`plat::blobs()`, IndexedDB in browsers) without CORS.
 *
 * Storage layout & streaming invariants:
 * - Concatenated archive bytes are sliced into fixed `PACK_PIECE = 8 MiB` blobs stored at
 *   `maps/<id>/p0`, `maps/<id>/p1`, ... so any byte offset `o` maps arithmetically to piece
 *   `floor(o / PACK_PIECE)` without holding the archive in RAM.
 * - `TarIndexer` (`world/tarindex.h`) builds the `path -> [offset, size]` directory
 *   (`maps/<id>/index`) in `4 MiB` streaming slices (inflating `.tar.gz` via `GunzipStream`).
 * - Precedence: `map.tar*` first, other tar archives next, loose files last (later entries
 *   overwrite earlier paths in `index`).
 * - Commit/delete atomicity: `importMapPack()` writes `index` before `info`; `removeMapPack()`
 *   deletes `info` first so half-written or half-deleted packs are never listed or opened.
 * - `MapPack` retains a 3-piece (24 MiB) LRU cache (`recent_`) so neighboring 500 m tiles
 *   stored contiguously in the tar are served from RAM.
 */
#pragma once

#include <functional>
#include <list>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "core/task.h"
#include "platform/plat.h"

namespace fs {

/** what is known of a stored map */
struct PackInfo {
  std::string id;
  /** the names of the files it was made of (shortened) */
  std::string name;
  /** bytes stored */
  double size = 0;
  /** files of the map in it */
  double files = 0;
  /** when it was stored (ISO) */
  std::string stored;
  /** the map's own name and build (map.json meta), if it says */
  std::optional<std::string> map;
  int pieces = 0;
};

/** why a map could not be stored: an i18n key of the reason (mapPack.err.*), and what was said besides */
class MapPackError : public std::runtime_error {
 public:
  const std::string key;
  explicit MapPackError(const std::string& key_, const std::string& detail = "") : std::runtime_error(detail.empty() ? key_ : detail), key(key_) {}
};

/** the size of a stored piece */
constexpr double PACK_PIECE = 8 << 20;

/** The maps stored in this device, the newest first. */
Task<std::vector<PackInfo>> listMapPacks();
/** Remove a stored map (and give its space back). */
Task<void> removeMapPack(std::string id);
/** How much this site keeps in the device, and may keep (bytes) – none if the device does not say. */
Task<std::optional<plat::StorageRoom>> storageEstimate();

/** A stored map, opened: its files by path. */
class MapPack {
 public:
  const PackInfo info;
  MapPack(PackInfo info, std::map<std::string, std::pair<double, double>> index);

  bool has(const std::string& path) const { return index_.count(path) > 0; }
  /** a file of the map (still as stored: gzip stays gzip), or none */
  Task<std::optional<Bytes>> file(std::string path);

 private:
  std::map<std::string, std::pair<double, double>> index_;
  /** the pieces read last (a tile is a few kilobytes of one: the piece is kept for the next) */
  std::list<std::pair<int, std::shared_ptr<const Bytes>>> recent_;
  Task<std::shared_ptr<const Bytes>> piece(int n);
};

/** Open a stored map – none if there is no such one (any more). */
Task<std::shared_ptr<MapPack>> openMapPack(std::string id);

/** The stored map the game reads now, if it reads one. */
std::shared_ptr<MapPack> activeMapPack();
/**
 * Read the map under `base` (the address of the site's map folder) from the
 * stored map `id` from now on – or from the network ('' or a map that is not
 * there any more: then false).
 */
Task<bool> useMapPack(std::string id, std::string base);
/** The address of the map folder the active pack answers for ('' none). */
const std::string& activeMapPackBase();
/**
 * fetch – but a file of the map from the stored map while one is in use (200 with its bytes,
 * 404 when the pack has not got it); every other address from the network.
 */
Task<plat::Response> mapFetch(plat::Request request);

// ------------------------------------------------------------------ storing

/** How the picked files are taken: archives (a split one as its parts in order) and loose files. */
struct PackSource {
  /** 'tar' | 'file' */
  std::string kind;
  std::vector<plat::ChosenFile> files;
  /** a loose file: its path in the map */
  std::string path;
  bool gzip = false;
};

/** Sort the picked files into what is to be read, in order. */
std::vector<PackSource> packSources(const std::vector<plat::ChosenFile>& files);
/** Do the parts of a split archive follow each other without a gap (00, 01, 02, …)?  The name of the one missing. */
std::optional<std::string> missingPart(const std::vector<PackSource>& sources);

/**
 * Store a map from the picked files.  `progress(read, total)` in bytes of the
 * files; `cancelled` is looked at between pieces.  Throws a MapPackError (with the
 * key of its reason) when it cannot.
 */
Task<PackInfo> importMapPack(std::vector<plat::ChosenFile> files, std::function<void(double read, double total)> progress,
                             std::shared_ptr<bool> cancelled = nullptr);

/**
 * 3.1.2: Store an uncompressed POSIX `.tar` buffer directly as an on-device offline MapPack
 * (used by Offline Map Areas to save downloaded areas directly to device storage without file pickers).
 */
Task<PackInfo> importMapPackFromTarBytes(std::string displayName, const Bytes& tarBytes,
                                         std::function<void(double read, double total)> progress = nullptr,
                                         std::shared_ptr<bool> cancelled = nullptr);

/**
 * 3.1.2: Read back the raw concatenated `.tar` bytes of a stored MapPack from device blobs
 * for instant offline `.tar` export (returns empty Bytes if missing).
 */
Task<Bytes> readMapPackRawTar(std::string id);

}  // namespace fs
