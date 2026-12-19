// SPDX-License-Identifier: AGPL-3.0-only
/** gzip, inflated (zlib's own inflate, window bits 16 + gzip header). */
#include "platform/gunzip.h"

#include <zlib.h>

namespace fs {

bool gunzip(const std::vector<uint8_t>& in, std::string& out) {
  if (in.size() < 3 || in[0] != 0x1f || in[1] != 0x8b) return false;
  z_stream zs{};
  if (inflateInit2(&zs, 16 + MAX_WBITS) != Z_OK) return false;
  zs.next_in = const_cast<Bytef*>(in.data());
  zs.avail_in = static_cast<uInt>(in.size());
  std::vector<uint8_t> buf(1 << 16);
  int rc;
  do {
    zs.next_out = buf.data();
    zs.avail_out = static_cast<uInt>(buf.size());
    rc = inflate(&zs, Z_NO_FLUSH);
    if (rc != Z_OK && rc != Z_STREAM_END) {
      inflateEnd(&zs);
      return false;
    }
    out.append(reinterpret_cast<char*>(buf.data()), buf.size() - zs.avail_out);
  } while (rc != Z_STREAM_END);
  inflateEnd(&zs);
  return true;
}

GunzipStream::GunzipStream() : zs_(new z_stream{}) {
  if (inflateInit2(static_cast<z_stream*>(zs_), 16 + MAX_WBITS) != Z_OK) failed_ = true;
}

GunzipStream::~GunzipStream() {
  inflateEnd(static_cast<z_stream*>(zs_));
  delete static_cast<z_stream*>(zs_);
}

bool GunzipStream::push(const uint8_t* in, size_t n, std::vector<uint8_t>& out) {
  if (failed_) return false;
  z_stream& zs = *static_cast<z_stream*>(zs_);
  zs.next_in = const_cast<Bytef*>(in);
  zs.avail_in = static_cast<uInt>(n);
  uint8_t buf[1 << 15];
  while (zs.avail_in > 0) {
    if (ended_) {
      // (another gzip member follows; zeros after the end are padding)
      if (*zs.next_in == 0) {
        zs.next_in++;
        zs.avail_in--;
        continue;
      }
      if (inflateReset(&zs) != Z_OK) return !(failed_ = true);
      ended_ = false;
    }
    started_ = true;
    zs.next_out = buf;
    zs.avail_out = sizeof buf;
    const int rc = inflate(&zs, Z_NO_FLUSH);
    if (rc != Z_OK && rc != Z_STREAM_END && rc != Z_BUF_ERROR) return !(failed_ = true);
    out.insert(out.end(), buf, buf + (sizeof buf - zs.avail_out));
    if (rc == Z_STREAM_END) ended_ = true;
    else if (rc == Z_BUF_ERROR && zs.avail_out != 0) break;
  }
  // (what inflate could not take yet stays in its window – avail_in is 0 here unless it needs more output)
  while (!ended_ && zs.avail_in == 0) {
    zs.next_out = buf;
    zs.avail_out = sizeof buf;
    const int rc = inflate(&zs, Z_NO_FLUSH);
    const size_t got = sizeof buf - zs.avail_out;
    out.insert(out.end(), buf, buf + got);
    if (rc == Z_STREAM_END) ended_ = true;
    if (got == 0 || (rc != Z_OK && rc != Z_STREAM_END)) break;
  }
  return true;
}

}  // namespace fs
