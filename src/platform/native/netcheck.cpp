// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 2.4 (lane w): networkCheck (platform/native/netstream.h) – does this build reach a server over
 * HTTPS and wss://?  The apps run it when asked (fahrsim-sdl --net-check; on Android the property
 * debug.drivesim.netcheck), CI does so on every platform (desktop.yml, android.yml).
 */
#include <chrono>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <thread>

#include "platform/json.h"
#include "core/config.h"
#include "platform/native/native.h"
#include "platform/native/netstream.h"
#include "platform/websocket.h"

namespace fs::plat::native {

namespace {

void say(const std::string& text) {
  std::printf("%s-sdl: net-check: %s\n", PE_LOG_TAG, text.c_str());
  std::fflush(stdout);
}

/** run the host's loop until `done` (or `ms` have passed) */
template <class F>
bool loopUntil(F done, int ms) {
  const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
  while (!done()) {
    if (std::chrono::steady_clock::now() > until) return false;
    if (pump() == 0) std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return true;
}

}  // namespace

bool networkCheck(const std::string& server) {
  const auto t0 = std::chrono::steady_clock::now();
  auto ms = [&t0] {
    return static_cast<long>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count());
  };
  // HTTPS: the server's info
  bool https = false;
  // (a network not quite there yet – the emulator's DNS just after it booted: tried again, three times in all)
  for (int attempt = 0; attempt < 3 && !https; attempt++) {
    if (attempt > 0) {
      say("again in 10 s");
      std::this_thread::sleep_for(std::chrono::seconds(10));
    }
    Request q;
    q.url = server + "/api/v1/info";
    q.cache = "no-store";
    Task<Response> asked = fetch(std::move(q));
    if (!loopUntil([&] { return asked.done(); }, 60000)) say("https: no answer within a minute (" + server + "/api/v1/info)");
    else {
      const Response r = asked.get();
      const std::string body(r.body.begin(), r.body.end());
      std::string name;
      double api = 0;
      Json v;
      if (Json::parse(body, v)) {
        name = v.at("name").asStr();
        api = v.at("api").asNum();
        if (api != api) api = 0;
      }
      https = r.status == 200 && api >= 1;
      say(std::string("https: ") + (https ? "ok" : "FAILED") + " – status " + std::to_string(r.status) + ", " + std::to_string(r.body.size()) +
          " bytes, server \"" + name + "\", api " + std::to_string(static_cast<int>(api)) + " (" + std::to_string(ms()) + " ms)");
    }
  }
  // WebSocket: a guest at a session that is (almost certainly) not there
  bool ws = false;
  // (a network not quite there yet – the emulator's DNS just after it booted: tried again, three times in all)
  for (int attempt = 0; attempt < 3 && !ws; attempt++) {
    if (attempt > 0) {
      say("again in 10 s");
      std::this_thread::sleep_for(std::chrono::seconds(10));
    }
    std::string base = server;
    if (base.compare(0, 8, "https://") == 0) base = "wss://" + base.substr(8);
    else if (base.compare(0, 7, "http://") == 0) base = "ws://" + base.substr(7);
    std::string code;
    std::mt19937 rnd{std::random_device{}()};
    for (int i = 0; i < 6; i++) code += static_cast<char>('A' + rnd() % 26);
    const std::string url = base + "/api/v1/ws?session=" + code + "&name=net-check";
    say(std::string("wss available: ") + (secureWebSocketsAvailable() ? "yes" : "no") + "; opening " + url);
    struct Seen {
      bool open = false, closed = false, error = false;
      int messages = 0, code = 0;
      std::string first, reason;
    };
    auto seen = std::make_shared<Seen>();
    const auto t1 = std::chrono::steady_clock::now();
    std::shared_ptr<WebSocket> s = openWebSocket(url);
    s->onopen = [seen] { seen->open = true; };
    s->onmessage = [seen, s](const std::string& text) {
      if (seen->messages++ == 0) seen->first = text.substr(0, 200);
      // (the session was there after all, and let a guest in: leave again)
      if (text.find("\"hello\"") != std::string::npos) s->close(1000, "net-check");
    };
    s->onerror = [seen] { seen->error = true; };
    s->onclose = [seen](int code, const std::string& reason) {
      seen->closed = true;
      seen->code = code;
      seen->reason = reason;
    };
    if (!loopUntil([&] { return seen->closed; }, 45000)) {
      say("wss: not closed within 45 s – closing");
      s->close(1000, "net-check");
      loopUntil([&] { return seen->closed; }, 10000);
    }
    s->onmessage = nullptr;   // (it held the socket)
    const long took = static_cast<long>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t1).count());
    ws = seen->open && seen->messages > 0 && seen->closed && seen->code != 1006;
    say(std::string("wss: ") + (ws ? "ok" : "FAILED") + " – opened: " + (seen->open ? "yes" : "no") + ", messages: " + std::to_string(seen->messages) +
        (seen->first.empty() ? "" : " (first: " + seen->first + ")") + ", closed: " + std::to_string(seen->code) +
        (seen->reason.empty() ? "" : " \"" + seen->reason + "\"") + (seen->error ? ", error" : "") + " (" + std::to_string(took) + " ms)");
  }
  say(https && ws ? "passed" : "FAILED");
  return https && ws;
}

}  // namespace fs::plat::native
