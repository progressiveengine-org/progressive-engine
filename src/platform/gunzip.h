// SPDX-License-Identifier: AGPL-3.0-only
/**
 * gzip, inflated: the map's documents arrive compressed (`world.json` as the
 * browser fetches it, `addresses.json.gz` on disk) and are read here, so the
 * game itself never cares how they travelled.
 */
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace fs {

/** Inflate a gzip stream.  False when it is not one (or is broken). */
bool gunzip(const std::vector<uint8_t>& in, std::string& out);

/**
 * 2.4 (map packs): gzip inflated as it streams past – `new DecompressionStream('gzip')` of the original:
 * piece by piece in, what comes of each out, nothing more held than zlib's window.  Several gzip members
 * one after the other are read as one stream (as gunzip does).
 */
class GunzipStream {
 public:
  GunzipStream();
  ~GunzipStream();
  GunzipStream(const GunzipStream&) = delete;
  GunzipStream& operator=(const GunzipStream&) = delete;
  /** the next piece; false when the bytes are no gzip (or are broken) – `out` gets what they inflate to */
  bool push(const uint8_t* in, size_t n, std::vector<uint8_t>& out);
  /** the stream is over: false when it broke off in the middle */
  bool finish() const { return !started_ || ended_; }

 private:
  void* zs_;
  bool started_ = false;
  bool ended_ = false;
  bool failed_ = false;
};

}  // namespace fs
