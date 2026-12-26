// SPDX-License-Identifier: AGPL-3.0-only
// LINK: net reality geo engine i18n core platform
/**
 * Standalone unit tests for Progressive Engine `pe_net` image upload/cache (`net/images.h`)
 * and WebSocket relay multiplayer session / snapshot interpolation (`net/multiplayer.h`).
 */
#include <cassert>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "net/client.h"
#include "net/images.h"
#include "net/multiplayer.h"
#include "platform/json.h"

using namespace fs;
using namespace fs::net;

namespace {

bool near(double a, double b, double eps = 1e-6) { return std::fabs(a - b) <= eps; }

class FakeSocket : public SocketLike {
 public:
  int state = 1;
  std::vector<std::string> sent;
  bool closed = false;
  int readyState() const override { return state; }
  void send(const std::string& data) override { sent.push_back(data); }
  void close(int, const std::string&) override {
    closed = true;
    state = 3;
  }
};

void testImagesHelpers() {
  assert(twoToOne(4000, 2000));
  assert(twoToOne(4001, 2000));
  assert(!twoToOne(1920, 1080));

  const Bytes jpegBytes = {0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10};
  const Bytes pngBytes = {0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A};
  assert(sniffImageType(jpegBytes) == "image/jpeg");
  assert(sniffImageType(pngBytes) == "image/png");

  const std::string url = dataUrl("image/png", pngBytes);
  assert(url.rfind("data:image/png;base64,", 0) == 0);
  const Bytes roundtrip = dataUrlBytes(url);
  assert(roundtrip == pngBytes);

  UploadMeta meta;
  meta.lat = 51.25;
  meta.lon = 9.41;
  meta.kind = "photo";
  assert(checkUpload("image/jpeg", 1024, meta, 1000000, 800, 600).empty());
  assert(!checkUpload("text/plain", 1024, meta, 1000000, 800, 600).empty());
  assert(!checkUpload("image/jpeg", 2000000, meta, 1000000, 800, 600).empty());

  const Bytes body = multipartBody("BOUND123", {
                                                   FormPart{"meta", "", "application/json", Bytes{'{', '}'}},
                                                   FormPart{"file", "a.jpg", "image/jpeg", jpegBytes},
                                               });
  const std::string bodyStr(body.begin(), body.end());
  assert(bodyStr.find("--BOUND123\r\n") != std::string::npos);
  assert(bodyStr.find("name=\"meta\"") != std::string::npos);
  assert(bodyStr.find("filename=\"a.jpg\"") != std::string::npos);
  assert(bodyStr.find("--BOUND123--\r\n") != std::string::npos);

  Json parsed;
  assert(Json::parse(R"({"id":"img1","lat":51.25,"lon":9.41,"kind":"photo","visibility":"public","owner":"u1","ownerName":"Max"})", parsed));
  const auto img = parseImage(parsed);
  assert(img.has_value());
  assert(img->id == "img1" && near(img->lat, 51.25) && near(img->lon, 9.41) && img->visibility == "public");

  ServerClient client;
  client.setServer("https://example.test");
  ImageCache cache(client);
  cache.add(*img);
  assert(cache.get("img1") != nullptr);
  assert(cache.near(51.25, 9.41, 100.0).size() == 1u);
  assert(cache.near(52.50, 13.40, 100.0).empty());
  cache.remove("img1");
  assert(cache.get("img1") == nullptr);
}

void testMultiplayerHelpersAndSession() {
  assert(near(lerpAngle(0.0, 1.0, 0.5), 0.5));
  const double wrapped = lerpAngle(3.0, -3.0, 0.5);
  assert(std::fabs(std::fabs(wrapped) - 3.141592653589793) < 1e-4);

  const auto code1 = sessionCode("abcdef");
  assert(code1.has_value() && *code1 == "ABCDEF");
  assert(!sessionCode("ab-cd-ef").has_value());
  const auto code2 = sessionCode("https://example.test/?join=xyz123");
  assert(code2.has_value() && *code2 == "XYZ123");
  const std::string ws = socketUrl("https://srv.test", "ABCDEF", "tok", "Alice");
  assert(ws.rfind("wss://srv.test/", 0) == 0);
  assert(ws.find("ABCDEF") != std::string::npos);

  Snapshot s0;
  s0.time = 1000;
  s0.x = 10;
  s0.y = 1;
  s0.z = -5;
  s0.yaw = 0.2;
  s0.speed = 12;
  s0.lights = LIGHT_LOW;
  const Json sj = snapshotJson(s0);
  const auto cleaned = cleanSnapshot(sj);
  assert(cleaned.has_value());
  assert(near(cleaned->x, 10.0) && near(cleaned->z, -5.0) && cleaned->lights == LIGHT_LOW);

  // RemoteTrack clock-offset learning and interpolation.
  RemoteTrack track;
  Snapshot a = s0;
  a.time = 5000;
  a.x = 0;
  Snapshot b = s0;
  b.time = 5100;
  b.x = 10;
  track.add(a, 1000);
  track.add(b, 1100);
  Snapshot sampled;
  assert(track.sample(1150, sampled));
  assert(near(sampled.x, 5.0, 1e-3));

  // MultiplayerSession lifecycle with a fake WebSocket.
  std::shared_ptr<FakeSocket> sock;
  double fakeNow = 1000.0;
  std::string helloMap;
  int playerChanges = 0;
  int chatLines = 0;

  SessionOptions opts;
  opts.url = "wss://srv.test/ws";
  opts.code = "ABCDEF";
  opts.socket = [&](const std::string&) {
    sock = std::make_shared<FakeSocket>();
    return sock;
  };
  opts.now = [&] { return fakeNow; };
  opts.later = [](std::function<void()>, double) {};
  opts.events.hello = [&](const std::string& m, const std::string&) { helloMap = m; };
  opts.events.players = [&] { playerChanges++; };
  opts.events.line = [&](const ChatLine&) { chatLines++; };

  MultiplayerSession sess(opts);
  assert(sock != nullptr);
  if (sock->onopen) sock->onopen();

  Json hello;
  assert(Json::parse(R"({"t":"hello","you":"p1","host":"p1","map":"baunatal","players":[{"id":"p1","name":"Alice"},{"id":"p2","name":"Bob"}]})", hello));
  sess.handle(hello);
  assert(sess.open());
  assert(sess.amHost());
  assert(helloMap == "baunatal");
  assert(sess.players.size() == 1u);
  assert(sess.players.count("p2") == 1u);
  assert(playerChanges >= 1);

  assert(sess.chatSend("Hello!"));
  assert(!sock->sent.empty());

  Json chatMsg;
  assert(Json::parse(R"({"t":"chat","id":"p2","text":"Hi Alice"})", chatMsg));
  sess.handle(chatMsg);
  assert(chatLines >= 1);

  sess.tick(&s0);
  fakeNow += 200.0;
  sess.tick(&s0);
  assert(sock->sent.size() >= 2u);

  sess.leave();
  assert(sock->closed);
}

}  // namespace

int main() {
  testImagesHelpers();
  testMultiplayerHelpersAndSession();
  std::printf("net_session_images_test: all checks passed\n");
  return 0;
}
