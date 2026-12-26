// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/net/images.ts @ v1.7.7
#include "core/config.h"
#include "net/images.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <random>

#include "core/js.h"
#include "platform/canvas.h"

namespace fs::net {

const std::vector<std::string> IMAGE_TYPES = {"image/jpeg", "image/png", "image/webp"};

namespace {

double fin(const Json& v, double d = JS_NAN) { return v.isNumber() && std::isfinite(v.number) ? v.number : d; }

std::string strOf(const Json& v) {
  if (v.isString()) return v.str;
  if (v.isNumber()) return jsStr(v.number);
  return "";
}

const char* const B64 = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

std::string base64(const Bytes& b) {
  std::string out;
  out.reserve((b.size() + 2) / 3 * 4);
  size_t i = 0;
  for (; i + 2 < b.size(); i += 3) {
    const uint32_t v = (uint32_t(b[i]) << 16) | (uint32_t(b[i + 1]) << 8) | b[i + 2];
    out += B64[(v >> 18) & 63];
    out += B64[(v >> 12) & 63];
    out += B64[(v >> 6) & 63];
    out += B64[v & 63];
  }
  if (i < b.size()) {
    const uint32_t v = (uint32_t(b[i]) << 16) | (i + 1 < b.size() ? uint32_t(b[i + 1]) << 8 : 0);
    out += B64[(v >> 18) & 63];
    out += B64[(v >> 12) & 63];
    out += i + 1 < b.size() ? B64[(v >> 6) & 63] : '=';
    out += '=';
  }
  return out;
}

Bytes base64Decode(const std::string& s) {
  Bytes out;
  uint32_t v = 0;
  int n = 0;
  for (const char ch : s) {
    const char* p = ch ? std::strchr(B64, ch) : nullptr;
    if (!p) continue;
    v = (v << 6) | static_cast<uint32_t>(p - B64);
    if (++n == 4) {
      out.push_back(static_cast<uint8_t>(v >> 16));
      out.push_back(static_cast<uint8_t>(v >> 8));
      out.push_back(static_cast<uint8_t>(v));
      v = 0;
      n = 0;
    }
  }
  if (n == 3) {
    out.push_back(static_cast<uint8_t>(v >> 10));
    out.push_back(static_cast<uint8_t>(v >> 2));
  } else if (n == 2) {
    out.push_back(static_cast<uint8_t>(v >> 4));
  }
  return out;
}

/** the first `n` characters of a text (not cut inside one of UTF-8's sequences) */
std::string clip(const std::string& s, size_t n) {
  size_t chars = 0;
  for (size_t i = 0; i < s.size(); i++) {
    if ((static_cast<unsigned char>(s[i]) & 0xc0) == 0x80) continue;
    if (chars++ == n) return s.substr(0, i);
  }
  return s;
}

void append(Bytes& b, const std::string& s) { b.insert(b.end(), s.begin(), s.end()); }

}  // namespace

std::optional<ServerImage> parseImage(const Json& j) {
  const Json& o = j.isObject() && j.has("image") ? j.at("image") : j;
  if (!o.isObject() || !o.has("id") || o.at("id").isNull()) return std::nullopt;
  const double lat = fin(o.at("lat"));
  const double lon = fin(o.at("lon"));
  if (!std::isfinite(lat) || !std::isfinite(lon)) return std::nullopt;
  ServerImage i;
  i.id = strOf(o.at("id"));
  i.lat = lat;
  i.lon = lon;
  i.heading = fin(o.at("heading"));
  i.pitch = fin(o.at("pitch"), 0);
  i.kind = o.at("kind").isString() && o.at("kind").str == "pano360" ? "pano360" : "photo";
  i.taken = o.at("taken").isString() ? o.at("taken").str : "";
  i.title = o.at("title").isString() ? clip(o.at("title").str, 120) : "";
  i.visibility = o.at("visibility").isString() && o.at("visibility").str == "public" ? "public" : "private";
  const Json& owner = o.at("owner");
  if (owner.isObject()) {
    i.owner = strOf(owner.at("id"));
    i.ownerName = strOf(owner.at("name"));
  } else {
    i.owner = !owner.isNull() ? strOf(owner) : strOf(o.at("account"));
    i.ownerName = strOf(o.at("ownerName"));
  }
  i.created = o.at("created").isString() ? o.at("created").str : "";
  i.width = fin(o.at("width"), 0);
  i.height = fin(o.at("height"), 0);
  // (`thumb !== null`: absent counts as there, as in the original)
  i.hasThumb = !o.has("thumb") || !o.at("thumb").isNull();
  return i;
}

bool twoToOne(double w, double h) { return w > 0 && h > 0 && std::abs(w - 2 * h) <= 2; }

ImageMeta fileMeta(const Bytes& head) {
  if (head.size() <= 512 * 1024) return readImageMeta(head);
  return readImageMeta(Bytes(head.begin(), head.begin() + 512 * 1024));
}

ImageKind kindOf(const ImageMeta& meta) { return looksLikePanorama(meta) && twoToOne(meta.width, meta.height) ? "pano360" : "photo"; }

std::string checkUpload(const std::string& type, double size, const UploadMeta& meta, double maxBytes, double width, double height) {
  if (std::find(IMAGE_TYPES.begin(), IMAGE_TYPES.end(), type) == IMAGE_TYPES.end()) return "net.imgBadType";
  if (maxBytes > 0 && size > maxBytes) return "net.imgTooBig";
  if (!(std::abs(meta.lat) <= 90 && std::abs(meta.lon) <= 180)) return "net.imgNoPlace";
  if (meta.kind == "pano360" && width > 0 && !twoToOne(width, height)) return "net.imgNot21";
  return "";
}

Task<Thumb> makeThumb(std::string url, int max) {
  Thumb out;
  Image bmp = co_await loadImage(url);
  if (!bmp || bmp.width <= 0 || bmp.height <= 0) {
    if (bmp) freeImage(bmp);
    co_return out;
  }
  out.width = bmp.width;
  out.height = bmp.height;
  const double k = std::min(1.0, max / static_cast<double>(std::max(bmp.width, bmp.height)));
  Canvas c(std::max(1, static_cast<int>(jsRound(bmp.width * k))), std::max(1, static_cast<int>(jsRound(bmp.height * k))));
  Ctx2D g = c.getContext2D();
  if (!g) {
    freeImage(bmp);
    co_return out;
  }
  g.drawImage(bmp, 0, 0, c.width(), c.height());
  freeImage(bmp);
  const std::string data = c.toDataURL("image/jpeg", 0.8);
  if (data.rfind("data:image/jpeg", 0) == 0) out.thumb = dataUrlBytes(data);
  co_return out;
}

Bytes multipartBody(const std::string& boundary, const std::vector<FormPart>& parts) {
  Bytes b;
  for (const FormPart& p : parts) {
    append(b, "--" + boundary + "\r\n");
    append(b, "Content-Disposition: form-data; name=\"" + p.name + "\"");
    if (!p.filename.empty()) {
      std::string f;
      for (const char ch : p.filename) f += ch == '"' || ch == '\r' || ch == '\n' ? '_' : ch;
      append(b, "; filename=\"" + f + "\"");
    }
    append(b, "\r\n");
    if (!p.type.empty()) append(b, "Content-Type: " + p.type + "\r\n");
    append(b, "\r\n");
    b.insert(b.end(), p.data.begin(), p.data.end());
    append(b, "\r\n");
  }
  append(b, "--" + boundary + "--\r\n");
  return b;
}

Task<std::optional<ServerImage>> uploadImage(ServerClient& c, Bytes file, std::string name, std::string type, UploadMeta meta, Bytes thumb) {
  Json m = Json::makeObject();
  m.set("lat", meta.lat);
  m.set("lon", meta.lon);
  m.set("kind", meta.kind);
  m.set("visibility", meta.visibility);
  if (std::isfinite(meta.heading)) m.set("heading", jsRound(meta.heading * 10) / 10);
  if (std::isfinite(meta.pitch)) m.set("pitch", meta.pitch);
  if (!meta.taken.empty()) m.set("taken", meta.taken);
  if (!meta.title.empty()) m.set("title", clip(meta.title, 120));
  std::vector<FormPart> parts;
  const std::string text = m.stringify();
  parts.push_back({"meta", "", "", Bytes(text.begin(), text.end())});
  parts.push_back({"file", name.empty() ? "image" : name, type, std::move(file)});
  if (!thumb.empty()) parts.push_back({"thumb", "thumb.jpg", "image/jpeg", std::move(thumb)});
  // (a boundary that the bytes are most unlikely to hold)
  std::string boundary = std::string("----") + PE_LOG_TAG;
  std::random_device rd;
  for (int i = 0; i < 24; i++) boundary += "0123456789abcdefghijklmnopqrstuvwxyz"[rd() % 36];
  RequestOptions o;
  o.raw = multipartBody(boundary, parts);
  o.rawType = "multipart/form-data; boundary=" + boundary;
  o.timeout = 180000;
  // (503: the server is busy with other uploads – again after a pause, twice)
  for (int n = 0;; n++) {
    try {
      const Json r = co_await c.request("POST", "/images", Json(), o);
      co_return parseImage(r);
    } catch (const ServerError& e) {
      if (e.status != 503 || n >= 2) throw;
    }
    co_await plat::sleep(backoff(n + 1));
  }
}

Task<std::vector<ServerImage>> listImages(ServerClient& c, std::array<double, 4> bbox, std::string kind) {
  std::string q = "bbox=";
  for (size_t i = 0; i < 4; i++) q += (i ? "," : "") + toFixed(bbox[i], 5);
  if (!kind.empty()) q += "&kind=" + kind;
  RequestOptions o;
  o.retries = 1;
  const Json r = co_await c.request("GET", "/images?" + q, Json(), o);
  const Json& list = r.isArray() ? r : r.at("images");
  std::vector<ServerImage> out;
  if (list.isArray())
    for (const Json& j : list.array)
      if (std::optional<ServerImage> i = parseImage(j)) out.push_back(std::move(*i));
  co_return out;
}

Task<void> deleteImage(ServerClient& c, std::string id) { co_await c.request("DELETE", "/images/" + encodeURIComponent(id)); }

Task<void> patchImage(ServerClient& c, std::string id, Json p) { co_await c.request("PATCH", "/images/" + encodeURIComponent(id), std::move(p)); }

std::string sniffImageType(const Bytes& b) {
  if (b.size() >= 3 && b[0] == 0xff && b[1] == 0xd8 && b[2] == 0xff) return "image/jpeg";
  if (b.size() >= 8 && b[0] == 0x89 && b[1] == 'P' && b[2] == 'N' && b[3] == 'G') return "image/png";
  if (b.size() >= 12 && b[0] == 'R' && b[1] == 'I' && b[2] == 'F' && b[3] == 'F' && b[8] == 'W' && b[9] == 'E' && b[10] == 'B' && b[11] == 'P') return "image/webp";
  return "";
}

std::string dataUrl(const std::string& type, const Bytes& b) { return "data:" + (type.empty() ? std::string("application/octet-stream") : type) + ";base64," + base64(b); }

Bytes dataUrlBytes(const std::string& url) {
  const size_t comma = url.find(',');
  if (url.rfind("data:", 0) != 0 || comma == std::string::npos || url.substr(0, comma).find(";base64") == std::string::npos) return {};
  return base64Decode(url.substr(comma + 1));
}

// ------------------------------------------------------------------ ImageUrls

Task<std::string> ImageUrls::url(const ServerImage& img, std::string want) {
  const std::string part = want == "thumb" && !img.hasThumb ? "file" : want;
  const std::string path = "/images/" + encodeURIComponent(img.id) + "/" + part;
  if (img.visibility == "public") co_return c_.href(path);
  const std::string key = img.id + "/" + part;
  std::shared_ptr<Task<std::string>> p;
  if (auto it = blobs_.find(key); it != blobs_.end()) p = it->second;
  else {
    auto fetchOne = [](ServerClient* c, std::string path) -> Task<std::string> {
      RequestOptions o;
      o.blob = true;
      o.retries = 1;
      o.timeout = 120000;
      const Json r = co_await c->request("GET", path, Json(), o);
      const Bytes b(r.str.begin(), r.str.end());
      co_return dataUrl(sniffImageType(b), b);
    };
    p = std::make_shared<Task<std::string>>(fetchOne(&c_, path));
    blobs_[key] = p;
  }
  try {
    co_return co_await *p;
  } catch (...) {
    // (a failed one is asked again next time)
    if (auto it = blobs_.find(key); it != blobs_.end() && it->second == p) blobs_.erase(it);
    throw;
  }
}

void ImageUrls::forget(const std::string& id) {
  blobs_.erase(id + "/file");
  blobs_.erase(id + "/thumb");
}

// ------------------------------------------------------------------ ImageCache

const ServerImage* ImageCache::get(const std::string& id) const {
  auto it = byId_.find(id);
  return it == byId_.end() ? nullptr : &it->second;
}

void ImageCache::add(const ServerImage& img) {
  byId_[img.id] = img;
  onChange();
}

void ImageCache::remove(const std::string& id) {
  byId_.erase(id);
  onChange();
}

void ImageCache::clear() {
  cells_.clear();
  byId_.clear();
  onChange();
}

void ImageCache::want(double west, double south, double east, double north, double now) {
  if (!c_.has("images")) return;
  if (!std::isfinite(now)) now = plat::nowMs();
  const double C = CELL;
  const long x0 = static_cast<long>(std::floor(west / C));
  const long x1 = static_cast<long>(std::floor(east / C));
  const long y0 = static_cast<long>(std::floor(south / C));
  const long y1 = static_cast<long>(std::floor(north / C));
  if ((x1 - x0 + 1) * (y1 - y0 + 1) > 9) return;
  for (long x = x0; x <= x1; x++) {
    for (long y = y0; y <= y1; y++) {
      const std::string key = std::to_string(x) + "|" + std::to_string(y);
      auto it = cells_.find(key);
      if (it != cells_.end() && now - it->second < 180000) continue;
      if (busy_ >= 2) return;
      cells_[key] = now;
      busy_++;
      fetchCell(key, {x * C, y * C, (x + 1) * C, (y + 1) * C}).detach();
    }
  }
}

Task<void> ImageCache::fetchCell(std::string key, std::array<double, 4> box) {
  const std::shared_ptr<bool> alive = alive_;
  std::vector<ServerImage> list;
  bool ok = true;
  try {
    list = co_await listImages(c_, box);
  } catch (const std::exception&) {
    ok = false;
  }
  if (!*alive) co_return;
  busy_--;
  if (!ok) {
    cells_.erase(key);
    co_return;
  }
  for (const ServerImage& i : list) byId_[i.id] = i;
  if (!list.empty()) onChange();
}

std::vector<ServerImage> ImageCache::near(double lat, double lon, double r) const {
  std::vector<ServerImage> out;
  const double k = std::cos(lat * M_PI / 180);
  for (const auto& [id, i] : byId_) {
    const double d = std::hypot((i.lat - lat) * 111320, (i.lon - lon) * 111320 * k);
    if (d <= r) out.push_back(i);
  }
  return out;
}

}  // namespace fs::net
