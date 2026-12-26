// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/net/images.ts @ v1.7.7
/**
 * The players' photos and 360° panoramas on the server (the server's PROTOCOL.md,
 * "Images"): uploading one from the device – where it was taken from its
 * own EXIF GPS position (read here, on the device: reality/imagemeta.h),
 * else from the game or a place picked on the map –, with a small preview
 * made here; and those near a place, for the big map's layer and the
 * reality view.  The server strips the metadata from what it stores.
 *
 * (the port's) A file is its bytes, its name and its type (plat::ChosenFile); the multipart body of
 * the upload is written here (the original hands a FormData to fetch).  A private picture's bytes
 * become a data: address (the original's blob: one) – what the page and the native host both show.
 */
#pragma once

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "core/task.h"
#include "net/client.h"
#include "platform/json.h"
#include "platform/plat.h"
#include "reality/imagemeta.h"

namespace fs::net {

/** 'photo' | 'pano360' */
using ImageKind = std::string;

/** An image as the server lists it. */
struct ServerImage {
  std::string id;
  double lat = 0;
  double lon = 0;
  /** compass degrees, NaN unknown */
  double heading = JS_NAN;
  double pitch = 0;
  ImageKind kind = "photo";
  /** ISO, '' unknown */
  std::string taken;
  std::string title;
  /** 'private' | 'public' */
  std::string visibility = "private";
  /** the uploader's account id and name */
  std::string owner;
  std::string ownerName;
  std::string created;
  double width = 0;
  double height = 0;
  /** a preview was uploaded with it (else the file itself serves as one) */
  bool hasThumb = false;
};

struct UploadMeta {
  double lat = JS_NAN;
  double lon = JS_NAN;
  /** NaN: not sent */
  double heading = JS_NAN;
  double pitch = JS_NAN;
  ImageKind kind = "photo";
  std::string taken;
  std::string title;
  std::string visibility = "private";
};

extern const std::vector<std::string> IMAGE_TYPES;

/** An image of the server's answer ({image: …} or the image itself) – none when it is not one. */
std::optional<ServerImage> parseImage(const Json& j);

/** Is the picture a 2:1 panorama, as the server asks of a pano360 (a pixel of tolerance)? */
bool twoToOne(double w, double h);

/** What the file says of itself (position, direction, time, panorama?), from its first 512 kB. */
ImageMeta fileMeta(const Bytes& head);

/** The kind a file is to be uploaded as: a panorama when its metadata says so, or it is 2:1 and wide. */
ImageKind kindOf(const ImageMeta& meta);

/** The checks before an upload: '' if fine, else the key of the text saying what is wrong. */
std::string checkUpload(const std::string& type, double size, const UploadMeta& meta, double maxBytes, double width, double height);

/** A small JPEG preview (longest side `max` px) of the picture at `url` – and the picture's size. */
struct Thumb {
  Bytes thumb;
  int width = 0;
  int height = 0;
};
Task<Thumb> makeThumb(std::string url, int max = 320);

/** The body of a multipart/form-data request (`boundary` without its dashes). */
struct FormPart {
  std::string name;
  /** '' : a plain field */
  std::string filename;
  std::string type;
  Bytes data;
};
Bytes multipartBody(const std::string& boundary, const std::vector<FormPart>& parts);

/** Upload: the file, its meta – and the preview as a part `thumb` (a server that makes its own ignores it). */
Task<std::optional<ServerImage>> uploadImage(ServerClient& c, Bytes file, std::string name, std::string type, UploadMeta meta, Bytes thumb);
/** `bbox`: west, south, east, north */
Task<std::vector<ServerImage>> listImages(ServerClient& c, std::array<double, 4> bbox, std::string kind = "");
Task<void> deleteImage(ServerClient& c, std::string id);
/** {title?, visibility?, heading?} */
Task<void> patchImage(ServerClient& c, std::string id, Json p);

/** The MIME type of picture bytes by their first bytes ('' unknown). */
std::string sniffImageType(const Bytes& b);
/** a data: address of the bytes – and back (empty: not a base64 data: address) */
std::string dataUrl(const std::string& type, const Bytes& b);
Bytes dataUrlBytes(const std::string& url);

/**
 * The pictures' bytes as addresses an <img> can show: a public one straight
 * from the server; a private one fetched with the token (an <img> cannot send
 * it) and kept as a data: address while the game runs.
 */
class ImageUrls {
 public:
  explicit ImageUrls(ServerClient& c) : c_(c) {}
  /** `want`: 'file' | 'thumb' – throws ServerError when a private one cannot be fetched */
  Task<std::string> url(const ServerImage& img, std::string want);
  void forget(const std::string& id);

 private:
  ServerClient& c_;
  std::map<std::string, std::shared_ptr<Task<std::string>>> blobs_;
};

/**
 * The pictures round a place, fetched by squares of `CELL` degrees (once per
 * a few minutes each) – for the map layer and the reality view.
 */
class ImageCache {
 public:
  static constexpr double CELL = 0.05;
  /** called when new pictures came */
  std::function<void()> onChange = [] {};

  explicit ImageCache(ServerClient& c) : c_(c) {}
  ~ImageCache() { *alive_ = false; }
  ImageCache(const ImageCache&) = delete;
  ImageCache& operator=(const ImageCache&) = delete;

  const std::map<std::string, ServerImage>& all() const { return byId_; }
  const ServerImage* get(const std::string& id) const;
  void add(const ServerImage& img);
  void remove(const std::string& id);
  void clear();
  /** Make sure the area is fetched (at most 9 squares per call, 2 requests at a time).  `now`: ms (NaN: plat::nowMs) */
  void want(double west, double south, double east, double north, double now = JS_NAN);
  /** Those within `r` metres of a place. */
  std::vector<ServerImage> near(double lat, double lon, double r) const;
  /** requests under way (for the tests) */
  int busy() const { return busy_; }

 private:
  ServerClient& c_;
  std::map<std::string, double> cells_;
  std::map<std::string, ServerImage> byId_;
  int busy_ = 0;
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);
  Task<void> fetchCell(std::string key, std::array<double, 4> box);
};

}  // namespace fs::net
