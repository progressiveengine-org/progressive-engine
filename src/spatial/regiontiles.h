// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The tiles of a regional map, fetched one at a time.
 *
 * A region's tiles are kept in the original repository in "parts": tar files of
 * 20–100 MB with one gzipped tile per entry (map-assets/N.tar).  The 1.7.7 game
 * downloads a whole part before it can show a region.  Here only the tiles that
 * are needed are fetched, each with an HTTP range request for just its bytes:
 * `parts/N.json` on the game's own site (written by tools/build-part-index.mjs)
 * says where each tile lies in its part.
 *
 * (New in 2.0: there is no file of the original that this translates.)
 */
#pragma once

#include <cstddef>
#include <functional>
#include <list>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "core/task.h"
#include "platform/plat.h"

namespace fs {

class RegionTiles {
 public:
  using TransportFn = std::function<Task<plat::Response>(plat::Request)>;
  using OfflineFallbackFn = std::function<Task<std::optional<Bytes>>(std::string tileKey)>;

  /**
   * `partsBase`: where the indexes are (the site's "parts/"); `assetsBase`: where
   * the parts are (MAP_ASSETS_URL of world/regions.h).
   */
  RegionTiles(std::string partsBase, std::string assetsBase);

  /** Optional custom HTTP transport hook (defaults to plat::fetch when unset). */
  TransportFn transport;
  /** Optional offline tile fallback hook invoked when HTTP fetch fails (status 0 / 5xx) and LRU misses. */
  OfflineFallbackFn offlineFallback;
  /** Strict streaming RAM budget for LRU tile cache (default 256 MiB <= 300 MB). */
  size_t maxCacheBytes = 256u * 1024u * 1024u;

  /** Read the indexes of these parts (a region's `tiles`).  False: none of them could be read. */
  Task<bool> open(std::vector<std::string> partFiles);
  /** Is there a tile with this key ("412_398")? */
  bool has(const std::string& key) const { return where_.count(key) > 0; }
  /** Exact stored byte size of tile `key` from the part index (nullopt if absent). */
  std::optional<size_t> tileSizeBytes(const std::string& key) const {
    const auto it = where_.find(key);
    if (it == where_.end() || !(it->second.size > 0.0)) return std::nullopt;
    return static_cast<size_t>(it->second.size);
  }
  size_t count() const { return where_.size(); }
  /**
   * The tile's bytes as they are stored (gzipped) – status 404 when there is no
   * such tile, 0 when the network failed (unless served from LRU cache or offlineFallback).
   */
  Task<plat::Response> fetch(std::string key);
  /** how many bytes have been fetched so far (the loading screens show it) */
  double bytesFetched = 0;

  /** Bounded LRU tile cache telemetry and management. */
  size_t cacheHits = 0;
  size_t cacheMisses = 0;
  size_t evictedTiles = 0;
  size_t offlineFallbacks = 0;
  size_t cachedTileCount() const { return cacheMap_.size(); }
  size_t cachedTileBytes() const { return cachedBytes_; }
  bool hasCachedTile(const std::string& key) const { return cacheMap_.count(key) > 0; }
  void pruneCache();
  void clearCache();

 private:
  struct Where {
    int part = 0;
    double offset = 0, size = 0;
  };
  struct CachedTile {
    std::string key;
    Bytes data;
  };
  Task<plat::Response> doFetch(plat::Request req);
  void cacheInsert(const std::string& key, const Bytes& data);

  std::string partsBase_, assetsBase_;
  std::vector<std::string> files_;
  std::unordered_map<std::string, Where> where_;
  std::list<CachedTile> cacheLru_;
  std::unordered_map<std::string, std::list<CachedTile>::iterator> cacheMap_;
  size_t cachedBytes_ = 0;
};

}  // namespace fs
