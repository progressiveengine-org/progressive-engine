// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/net/multiplayer.ts @ v1.7.7
#include "net/multiplayer.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <numbers>

#include "core/js.h"
#include "i18n/unicode.h"
#include "net/client.h"
#include "platform/plat.h"
#include "platform/websocket.h"

namespace fs::net {

namespace {

/** how long a vehicle is carried on along its last motion when nothing new comes (ms) */
const double EXTRAPOLATE = 250;
/** how many snapshots are kept per player */
const size_t KEEP = 24;

double wrap(double a) {
  const double TAU = std::numbers::pi * 2;
  double d = std::fmod(a, TAU);
  if (d > std::numbers::pi) d -= TAU;
  if (d < -std::numbers::pi) d += TAU;
  return d;
}

std::string upTo(const std::string& s, size_t n) {
  if (i18n::utf16Length(s) <= n) return s;
  std::u16string u = i18n::toUtf16(s);
  u.resize(n);
  if (!u.empty() && u.back() >= 0xd800 && u.back() <= 0xdbff) u.pop_back();
  return i18n::fromUtf16(u);
}

/** String(v) of an id as it came (a number or a text) */
std::string idText(const Json& v) {
  if (v.isString()) return v.str;
  if (v.isNumber()) return jsStr(v.number);
  if (v.isNull()) return "undefined";
  if (v.isBool()) return v.boolean ? "true" : "false";
  return v.stringify();
}

const char* const KNOWN[] = {"time", "kind", "paint", "x", "y", "z", "yaw", "pitch", "roll", "speed", "steer", "lights", "signal", "brake", "horn", "walker"};

bool paintOk(const std::string& p) {
  if (p.size() != 7 || p[0] != '#') return false;
  for (size_t i = 1; i < 7; i++)
    if (!std::isxdigit(static_cast<unsigned char>(p[i]))) return false;
  return true;
}

}  // namespace

double lerpAngle(double a, double b, double f) { return a + wrap(b - a) * f; }

std::optional<Snapshot> cleanSnapshot(const Json& o) {
  if (!o.isObject()) return std::nullopt;
  const auto n = [&](const char* k, double d = 0) {
    const Json& v = o.at(k);
    return v.isNumber() && std::isfinite(v.number) ? v.number : d;
  };
  const Json& x = o.at("x");
  const Json& z = o.at("z");
  if (!x.isNumber() || !z.isNumber() || !std::isfinite(x.number) || !std::isfinite(z.number)) return std::nullopt;
  Snapshot s;
  const double sig = n("signal");
  s.time = n("time");
  s.kind = o.at("kind").isString() ? upTo(o.at("kind").str, 32) : "car";
  s.paint = o.at("paint").isString() && paintOk(o.at("paint").str) ? o.at("paint").str : "";
  s.x = x.number;
  s.y = n("y");
  s.z = z.number;
  s.yaw = n("yaw");
  s.pitch = n("pitch");
  s.roll = n("roll");
  s.speed = n("speed");
  s.steer = std::max(-1.0, std::min(1.0, n("steer")));
  s.lights = jsInt32(n("lights"));
  s.signal = sig < 0 ? -1 : sig > 0 ? 1 : 0;
  s.brake = o.at("brake").isBool() && o.at("brake").boolean;
  s.horn = o.at("horn").isBool() && o.at("horn").boolean;
  const Json& w = o.at("walker");
  if (w.isObject() || w.isArray()) {
    s.walker = true;
    s.walkKnown = w.at("walk").isNumber();
    s.walk = s.walkKnown ? w.at("walk").number : 0;
    s.moving = w.at("moving").isBool() ? w.at("moving").boolean : !w.at("moving").isNull() && w.at("moving").asNum() != 0;
  }
  s.more = Json::makeObject();
  for (const auto& [k, v] : o.object) {
    bool known = false;
    for (const char* kk : KNOWN) known = known || k == kk;
    if (!known) s.more.set(k, v);
  }
  return s;
}

Json snapshotJson(const Snapshot& s) {
  Json j = Json::makeObject();
  j.set("time", s.time);
  j.set("kind", s.kind);
  if (!s.paint.empty()) j.set("paint", s.paint);
  j.set("x", s.x);
  j.set("y", s.y);
  j.set("z", s.z);
  j.set("yaw", s.yaw);
  j.set("pitch", s.pitch);
  j.set("roll", s.roll);
  j.set("speed", s.speed);
  j.set("steer", s.steer);
  j.set("lights", s.lights);
  j.set("signal", s.signal);
  j.set("brake", s.brake);
  j.set("horn", s.horn);
  if (s.walker) {
    Json w = Json::makeObject();
    if (s.walkKnown) w.set("walk", s.walk);
    w.set("moving", s.moving);
    j.set("walker", w);
  }
  if (s.more.isObject())
    for (const auto& [k, v] : s.more.object) j.set(k, v);
  return j;
}

// ---------------------------------------------------------------------------------------------

void RemoteTrack::add(const Snapshot& s, double now) {
  // (out of order or twice: the older one is not wanted)
  if (!list_.empty() && s.time <= list_.back().time) {
    // (the sender's clock jumped back – a reload: start anew)
    if (list_.back().time - s.time > 5000) {
      list_.clear();
      offset_ = 1e300;
    } else return;
  }
  list_.push_back(s);
  if (list_.size() > KEEP) list_.erase(list_.begin(), list_.begin() + static_cast<long>(list_.size() - KEEP));
  // (the offset may grow a little over time – the clocks drift: let it creep up)
  const double o = now - s.time;
  offset_ = o < offset_ ? o : offset_ + std::min(o - offset_, 0.02 * std::max(0.0, now - lastSeen));
  lastSeen = now;
}

bool RemoteTrack::sample(double now, Snapshot& out) const {
  const std::vector<Snapshot>& list = list_;
  if (list.empty()) return false;
  const double t = now - offset_ - DELAY;
  size_t i = list.size() - 1;
  while (i > 0 && list[i - 1].time > t) i--;
  // i: the first snapshot at or after t (or the oldest)
  const Snapshot& b = list[i];
  const Snapshot* a = i > 0 ? &list[i - 1] : nullptr;
  out = b;
  if (a && t <= b.time) {
    const double f = b.time > a->time ? std::max(0.0, std::min(1.0, (t - a->time) / (b.time - a->time))) : 1;
    out.x = a->x + (b.x - a->x) * f;
    out.y = a->y + (b.y - a->y) * f;
    out.z = a->z + (b.z - a->z) * f;
    out.yaw = lerpAngle(a->yaw, b.yaw, f);
    out.pitch = lerpAngle(a->pitch, b.pitch, f);
    out.roll = lerpAngle(a->roll, b.roll, f);
    out.speed = a->speed + (b.speed - a->speed) * f;
    out.steer = a->steer + (b.steer - a->steer) * f;
    out.time = a->time + (b.time - a->time) * f;
  } else if (t > b.time) {
    // ahead of the newest: carried on along its motion for a moment (from the last two), then held
    const double dt = std::min(EXTRAPOLATE, t - b.time);
    const Snapshot* p = i > 0 ? &list[i - 1] : nullptr;
    if (p && b.time > p->time) {
      const double k = dt / (b.time - p->time);
      out.x = b.x + (b.x - p->x) * k;
      out.y = b.y + (b.y - p->y) * k;
      out.z = b.z + (b.z - p->z) * k;
      out.yaw = b.yaw + wrap(b.yaw - p->yaw) * k;
    }
    out.time = b.time + dt;
  }
  return true;
}

// ---------------------------------------------------------------------------------------------

namespace {

class PlatformSocket : public SocketLike {
 public:
  std::shared_ptr<plat::WebSocket> ws;
  int readyState() const override { return ws->readyState(); }
  void send(const std::string& data) override { ws->send(data); }
  void close(int code, const std::string& reason) override { ws->close(code, reason); }
};

}  // namespace

std::shared_ptr<SocketLike> platformSocket(const std::string& url) {
  auto s = std::make_shared<PlatformSocket>();
  s->ws = plat::openWebSocket(url);
  // (the events handed on to whatever the session set – looked up when they come)
  std::weak_ptr<PlatformSocket> w = s;
  s->ws->onopen = [w] {
    if (auto s = w.lock(); s && s->onopen) s->onopen();
  };
  s->ws->onmessage = [w](const std::string& m) {
    if (auto s = w.lock(); s && s->onmessage) s->onmessage(m);
  };
  s->ws->onclose = [w](int code, const std::string& reason) {
    if (auto s = w.lock(); s && s->onclose) s->onclose(code, reason);
  };
  s->ws->onerror = [w] {
    if (auto s = w.lock(); s && s->onerror) s->onerror();
  };
  return s;
}

std::string socketUrl(const std::string& server, const std::string& code, const std::string& token, const std::string& name) {
  std::string base = startsWith(server, "http") ? "ws" + server.substr(4) : server;
  std::string u = base + "/api/v1/ws?session=" + encodeURIComponent(code);
  if (!token.empty()) u += "&token=" + encodeURIComponent(token);
  else if (!name.empty()) u += "&name=" + encodeURIComponent(name);
  return u;
}

std::optional<SessionInfo> parseSession(const Json& j) {
  const Json& s = j.isObject() && j.has("session") ? j.at("session") : j;
  if (!s.isObject() || !s.at("code").isString()) return std::nullopt;
  SessionInfo i;
  i.code = toUpperAscii(s.at("code").str);
  i.id = s.at("id").isNull() ? s.at("code").str : idText(s.at("id"));
  i.title = s.at("title").isString() ? s.at("title").str : "";
  if (s.at("players").isNumber()) i.players = s.at("players").number;
  if (s.at("maxPlayers").isNumber()) i.maxPlayers = s.at("maxPlayers").number;
  const Json& w = s.at("world");
  i.map = w.at("map").isString() ? w.at("map").str : "";
  i.x = w.at("x").isNumber() ? w.at("x").number : 0;
  i.z = w.at("z").isNumber() ? w.at("z").number : 0;
  i.host = s.at("host").isString() ? s.at("host").str : "";
  i.isPublic = s.at("public").isBool() && s.at("public").boolean;
  return i;
}

MultiplayerSession::MultiplayerSession(SessionOptions o) : code(o.code), o_(std::move(o)) {
  if (!o_.now) o_.now = [] { return plat::nowMs(); };
  if (!o_.later) o_.later = [](std::function<void()> fn, double ms) { plat::setTimeout(std::move(fn), ms); };
  if (!o_.socket) o_.socket = platformSocket;
  connect();
}

MultiplayerSession::~MultiplayerSession() {
  *alive_ = false;
  // (gone without leave(): the connection closed all the same, and nothing of it calls back)
  if (socket_) {
    socket_->onopen = nullptr;
    socket_->onmessage = nullptr;
    socket_->onclose = nullptr;
    socket_->onerror = nullptr;
    if (socket_->readyState() <= 1) socket_->close(1000, "left");
  }
}

void MultiplayerSession::connect() {
  if (done_) return;
  std::shared_ptr<SocketLike> s;
  try {
    s = o_.socket(o_.url);
  } catch (const std::exception&) {
  }
  if (!s) {
    lost();
    return;
  }
  socket_ = s;
  SocketLike* raw = s.get();
  s->onopen = [this] { failures_ = 0; };
  s->onmessage = [this, raw](const std::string& data) {
    // (an old connection's last words – "replaced" after a reconnect – are not this session's end)
    if (socket_.get() != raw) return;
    if (data.size() > 65536) return;
    Json msg;
    if (!Json::parse(data, msg)) return;
    handle(msg);
  };
  s->onclose = [this, raw](int code, const std::string& reason) {
    if (socket_.get() != raw) return;
    // (kept until this handler is done: it belongs to the socket)
    retired_ = std::move(socket_);
    you = "";
    if (done_) return;
    // (refused for good: 4xxx codes of the server, or a policy close)
    if (code == 1008 || (code >= 4000 && code < 4500)) {
      std::string low = toLowerAscii(reason);
      finish(code == 4003 || low.find("kick") != std::string::npos ? "kicked" : "refused");
      return;
    }
    lost();
  };
  s->onerror = [] {};
}

void MultiplayerSession::lost() {
  if (done_) return;
  // (the connection broke: again after a pause, a few times)
  if (failures_ >= 6) {
    finish("lost");
    return;
  }
  const double wait = backoff(failures_++);
  const int id = ++timer_;
  std::weak_ptr<bool> alive = alive_;
  o_.later(
      [this, id, alive] {
        if (!alive.lock() || timer_ != id) return;
        connect();
      },
      wait);
}

void MultiplayerSession::finish(const std::string& reason) {
  if (done_) return;
  done_ = true;
  timer_++;
  std::shared_ptr<SocketLike> s = std::move(socket_);
  // (kept: this may run inside one of its own handlers)
  retired_ = s;
  if (s && s->readyState() <= 1) s->close(1000, reason);
  players.clear();
  order_.clear();
  // (the callbacks may drop this session: nothing of it is touched after them)
  std::weak_ptr<bool> alive = alive_;
  SessionEvents ev = o_.events;
  if (ev.players) ev.players();
  if (!alive.lock()) return;
  if (ev.ended) ev.ended(reason);
}

std::string MultiplayerSession::nameOf(const std::string& id) const {
  auto it = players.find(id);
  return it == players.end() ? "?" : it->second.name;
}

Player* MultiplayerSession::addPlayer(const Json& p) {
  if (!p.isObject() || p.at("id").isNull()) return nullptr;
  const std::string id = idText(p.at("id"));
  auto it = players.find(id);
  if (it == players.end()) {
    Player pl;
    pl.id = id;
    pl.name = p.at("name").isString() && !p.at("name").str.empty() ? upTo(p.at("name").str, 40) : "#" + id;
    pl.host = id == host;
    it = players.emplace(id, std::move(pl)).first;
    order_.push_back(id);
  }
  if (std::optional<Snapshot> s = cleanSnapshot(p.at("s"))) it->second.track.add(*s, o_.now());
  return &it->second;
}

void MultiplayerSession::dropPlayer(const std::string& id) {
  players.erase(id);
  order_.erase(std::remove(order_.begin(), order_.end(), id), order_.end());
}

std::vector<const Player*> MultiplayerSession::playerList() const {
  std::vector<const Player*> out;
  for (const std::string& id : order_) {
    auto it = players.find(id);
    if (it != players.end()) out.push_back(&it->second);
  }
  return out;
}

void MultiplayerSession::say(const std::string& id, const std::string& text, bool system) {
  ChatLine l{id, system ? "" : nameOf(id), text, o_.now(), system};
  chat.push_back(l);
  if (chat.size() > 100) chat.erase(chat.begin(), chat.begin() + static_cast<long>(chat.size() - 100));
  if (o_.events.line) o_.events.line(l);
}

void MultiplayerSession::handle(const Json& m) {
  const std::string t = m.at("t").isString() ? m.at("t").str : "";
  const SessionEvents& ev = o_.events;
  if (t == "hello") {
    const Json& y = m.at("you");
    you = y.isObject() ? idText(y.at("id")) : y.isNull() ? "" : idText(y);
    host = m.at("host").isNull() ? "" : idText(m.at("host"));
    map = m.at("map").isString() ? m.at("map").str : "";
    players.clear();
    order_.clear();
    for (const Json& p : m.at("players").array)
      if (idText(p.at("id")) != you) addPlayer(p);
    for (auto& [id, p] : players) p.host = p.id == host;
    if (ev.hello) ev.hello(map, host);
    if (ev.players) ev.players();
  } else if (t == "join") {
    Player* p = addPlayer(m.at("player"));
    if (p && p->id != you) {
      say(p->id, "join", true);
      if (ev.players) ev.players();
    } else if (p) dropPlayer(p->id);
  } else if (t == "leave") {
    const std::string id = idText(m.at("id"));
    if (players.count(id)) {
      say(id, "leave", true);
      dropPlayer(id);
      if (ev.players) ev.players();
    }
  } else if (t == "state") {
    const std::string id = idText(m.at("id"));
    if (id == you) return;
    std::optional<Snapshot> s = cleanSnapshot(m.at("s"));
    if (!s) return;
    auto it = players.find(id);
    Player* p = it != players.end() ? &it->second : nullptr;
    if (!p) {
      Json j = Json::makeObject();
      j.set("id", m.at("id"));
      p = addPlayer(j);
    }
    if (p) p->track.add(*s, o_.now());
  } else if (t == "chat") {
    // (to everybody, the sender too: our own line comes back this way)
    const std::string text = m.at("text").isString() ? upTo(m.at("text").str, 300) : "";
    const std::string id = idText(m.at("id"));
    const bool named = m.at("name").isString() && !m.at("name").str.empty();
    if (named && players.count(id)) players[id].name = upTo(m.at("name").str, 40);
    if (!text.empty()) {
      ChatLine l{id, named ? upTo(m.at("name").str, 40) : nameOf(id), text, o_.now(), false};
      chat.push_back(l);
      if (chat.size() > 100) chat.erase(chat.begin(), chat.begin() + static_cast<long>(chat.size() - 100));
      if (ev.line) ev.line(l);
    }
  } else if (t == "error") {
    if (ev.error) ev.error(m.at("code").isString() ? m.at("code").str : "error");
  } else if (t == "event") {
    if (m.at("kind").isString() && ev.event) ev.event(idText(m.at("id")), m.at("kind").str, m.at("data"));
  } else if (t == "host") {
    host = idText(m.at("id"));
    for (auto& [id, p] : players) p.host = p.id == host;
    say(host, "host", true);
    if (ev.players) ev.players();
  } else if (t == "bye") {
    // (the server's word: not_found, bad_token, unauthorized, guests_not_allowed, kicked, full, host_left, replaced, ended, expired, timeout, flood, server_stopping)
    const std::string r = m.at("reason").isString() ? m.at("reason").str : "closed";
    finish(toLowerAscii(r).find("kick") != std::string::npos ? "kicked" : r);
  }
  // (anything else: a newer server's message, not known here)
}

bool MultiplayerSession::send(const Json& msg) {
  if (!open()) return false;
  try {
    socket_->send(msg.stringify());
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

void MultiplayerSession::tick(const Snapshot* s) {
  if (!open()) return;
  const double now = o_.now();
  if (!s) {
    if (now - lastSent_ > 20000) {
      lastSent_ = now;
      Json m = Json::makeObject();
      m.set("t", "ping");
      send(m);
    }
    return;
  }
  // (on the beat of SEND_HZ, whatever the frames' rate: the next one is due a period after the last was due)
  const double period = 1000 / SEND_HZ;
  if (now - lastSent_ < period) return;
  lastSent_ = std::max(lastSent_ + period, now - period);
  Json m = Json::makeObject();
  m.set("t", "state");
  m.set("s", snapshotJson(*s));
  send(m);
}

bool MultiplayerSession::chatSend(const std::string& text) {
  std::string c = text;
  for (char& ch : c)
    if (static_cast<unsigned char>(ch) < 0x20) ch = ' ';
  const std::string t = upTo(trim(c), 300);
  if (t.empty()) return false;
  // (shown when the server sends it back to everybody, us too)
  Json m = Json::makeObject();
  m.set("t", "chat");
  m.set("text", t);
  return send(m);
}

bool MultiplayerSession::kick(const std::string& id) {
  if (!amHost()) return false;
  Json m = Json::makeObject();
  m.set("t", "kick");
  m.set("id", id);
  return send(m);
}

bool MultiplayerSession::event(const std::string& kind, const Json& data) {
  Json m = Json::makeObject();
  m.set("t", "event");
  m.set("kind", kind);
  m.set("data", data);
  return send(m);
}

void MultiplayerSession::leave() { finish("left"); }

// ------------------------------------------------------------------ the session API

Task<SessionInfo> createSession(ServerClient& c, NewSession s) {
  Json body = Json::makeObject();
  Json world = Json::makeObject();
  world.set("map", s.map);
  world.set("x", jsRound(s.x));
  world.set("z", jsRound(s.z));
  body.set("world", world);
  body.set("public", s.isPublic);
  if (!s.title.empty()) body.set("title", upTo(s.title, 60));
  if (s.maxPlayers > 0) body.set("maxPlayers", s.maxPlayers);
  if (s.keep) body.set("keep", true);
  if (s.guests) body.set("guests", true);
  std::optional<SessionInfo> r = parseSession(co_await c.request("POST", "/sessions", body));
  if (!r) throw ServerError(0, "bad_answer", "No session");
  co_return *r;
}

Task<std::vector<SessionInfo>> listSessions(ServerClient& c) {
  RequestOptions o;
  o.retries = 1;
  const Json r = co_await c.request("GET", "/sessions", Json(), o);
  const Json& list = r.isArray() ? r : r.at("sessions");
  std::vector<SessionInfo> out;
  for (const Json& s : list.array)
    if (std::optional<SessionInfo> p = parseSession(s)) out.push_back(*p);
  co_return out;
}

Task<std::optional<SessionInfo>> getSession(ServerClient& c, std::string code) {
  co_return parseSession(co_await c.request("GET", "/sessions/" + encodeURIComponent(toUpperAscii(code))));
}

std::optional<std::string> sessionCode(const std::string& typed) {
  const std::string t = trim(typed);
  std::string c = t;
  // (/[?&]join=([A-Za-z0-9]{4,12})/)
  for (size_t at = 0; (at = t.find("join=", at)) != std::string::npos; at += 5) {
    if (at == 0 || (t[at - 1] != '?' && t[at - 1] != '&')) continue;
    size_t e = at + 5;
    while (e < t.size() && std::isalnum(static_cast<unsigned char>(t[e]))) e++;
    if (e - (at + 5) >= 4) {
      c = t.substr(at + 5, std::min<size_t>(12, e - (at + 5)));
      break;
    }
  }
  c = toUpperAscii(c);
  if (c.size() < 4 || c.size() > 12) return std::nullopt;
  for (char ch : c)
    if (!std::isalnum(static_cast<unsigned char>(ch))) return std::nullopt;
  return c;
}

}  // namespace fs::net
