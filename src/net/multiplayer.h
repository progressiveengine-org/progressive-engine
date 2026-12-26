// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/net/multiplayer.ts @ v1.7.7
/**
 * Playing together (server/PROTOCOL.md, "Multiplayer"): a session one
 * player hosts and others join by its code, a WebSocket through which each
 * sends where their vehicle is 12 times a second and gets everybody else's,
 * a chat, and the host's right to send somebody away.
 *
 * The server only relays; nothing is simulated together.  Each player's
 * traffic, lights and weather stay their own – only the players' vehicles
 * are shared, drawn where their snapshots say, ~100 ms in the past so that
 * there are always two snapshots to go between (RemoteTrack: like the
 * smoothly drawn cars one watches).
 *
 * No DOM and no renderer here: the WebSocket and the clock are handed in
 * (tests bring fakes; the game platform/websocket.h).
 */
#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "core/task.h"
#include "platform/json.h"

namespace fs::net {

class ServerClient;

/** Where a player's vehicle is and what it shows – sent ≤ 15 times a second. */
struct Snapshot {
  /** the sender's clock, ms */
  double time = 0;
  /** the vehicle kind (game/vehicles.h VehicleKind; 'pedestrian' on foot) */
  std::string kind = "car";
  /** its colour, '#rrggbb' ('' none) */
  std::string paint;
  double x = 0;
  double y = 0;
  double z = 0;
  /** 0 = facing north, positive = to the left (radians) */
  double yaw = 0;
  double pitch = 0;
  double roll = 0;
  /** m/s */
  double speed = 0;
  /** the front wheels' angle (radians) */
  double steer = 0;
  /** LIGHT_* bits */
  int lights = 0;
  int signal = 0;
  bool brake = false;
  bool horn = false;
  /** on foot: how far walked (the stride's phase; NaN unknown) and whether moving */
  bool walker = false;
  double walk = 0;
  bool walkKnown = false;
  bool moving = false;
  /** the fields this game does not know (a newer game's): passed along as they came */
  Json more;
};

inline constexpr int LIGHT_LOW = 1;
inline constexpr int LIGHT_HIGH = 2;
inline constexpr int LIGHT_HAZARD = 4;
inline constexpr int LIGHT_REVERSE = 8;

/** how far in the past the others are drawn (ms) */
inline constexpr double DELAY = 100;
/** how often the own state goes out (Hz) */
inline constexpr double SEND_HZ = 12;

/** An angle part of the way from a to b, the short way round. */
double lerpAngle(double a, double b, double f);

/** A snapshot from the wire made safe: every number finite, the known fields of the right type – or nothing. */
std::optional<Snapshot> cleanSnapshot(const Json& s);
/** … and to the wire */
Json snapshotJson(const Snapshot& s);

/**
 * One other player's snapshots, and where to draw them now.  The sender's
 * clock is not ours: the difference is learned from the snapshots (the
 * smallest seen – the one that came quickest), and they are drawn DELAY ms
 * behind the newest one there could be.
 */
class RemoteTrack {
 public:
  /** when (our clock) the last snapshot came */
  double lastSeen = 0;
  void add(const Snapshot& s, double now);
  const Snapshot* latest() const { return list_.empty() ? nullptr : &list_.back(); }
  /** Where it is to be drawn at our time `now` – into `out` (the newer snapshot's other fields with it). False: nothing yet. */
  bool sample(double now, Snapshot& out) const;

 private:
  std::vector<Snapshot> list_;
  /** our clock minus theirs, the least seen (ms) */
  double offset_ = 1e300;
};

// ------------------------------------------------------------------ the session

struct Player {
  std::string id;
  std::string name;
  bool host = false;
  RemoteTrack track;
};

struct ChatLine {
  std::string id;
  std::string name;
  std::string text;
  /** our clock (ms) */
  double at = 0;
  /** a line of the game itself (joined, left …), not somebody's */
  bool system = false;
};

struct SessionInfo {
  std::string id;
  std::string code;
  std::string title;
  std::optional<double> players;
  std::optional<double> maxPlayers;
  std::string map;
  double x = 0;
  double z = 0;
  std::string host;
  bool isPublic = false;
};

/** What the session tells the game. */
struct SessionEvents {
  /** joined, left, became host, chat … (to show as a line) */
  std::function<void(const ChatLine&)> line;
  /** the list of players changed */
  std::function<void()> players;
  /** the session ended for us: 'left' (we did), 'kicked', 'closed', 'refused', 'lost' (gave up reconnecting) */
  std::function<void(const std::string& reason)> ended;
  /** a world event of another player (unknown kinds are ignored) */
  std::function<void(const std::string& id, const std::string& kind, const Json& data)> event;
  /** the hello: the session's map (to compare with ours) */
  std::function<void(const std::string& map, const std::string& host)> hello;
  /** the server refused a message ('rate_limited' chat, 'not_host' kick …) */
  std::function<void(const std::string& code)> error;
};

/** the WebSocket as far as it is used (platform/websocket.h's, or a test's fake) */
class SocketLike {
 public:
  virtual ~SocketLike() = default;
  virtual int readyState() const = 0;
  virtual void send(const std::string& data) = 0;
  virtual void close(int code, const std::string& reason) = 0;
  std::function<void()> onopen;
  std::function<void(int code, const std::string& reason)> onclose;
  std::function<void(const std::string& data)> onmessage;
  std::function<void()> onerror;
};
using SocketFactory = std::function<std::shared_ptr<SocketLike>(const std::string& url)>;

/** The platform's WebSocket as a SocketLike (the game's factory). */
std::shared_ptr<SocketLike> platformSocket(const std::string& url);

/** The WebSocket address of a session (http → ws, https → wss). */
std::string socketUrl(const std::string& server, const std::string& code, const std::string& token, const std::string& name = "");

std::optional<SessionInfo> parseSession(const Json& j);

struct SessionOptions {
  std::string url;
  std::string code;
  SocketFactory socket;
  SessionEvents events;
  std::function<double()> now;
  /** setTimeout (tests: their own) */
  std::function<void(std::function<void()>, double ms)> later;
};

class MultiplayerSession {
 public:
  const std::string code;
  std::map<std::string, Player> players;
  std::vector<ChatLine> chat;
  /** our id in the session ('' until the hello) */
  std::string you;
  std::string host;
  std::string map;

  explicit MultiplayerSession(SessionOptions o);
  ~MultiplayerSession();
  MultiplayerSession(const MultiplayerSession&) = delete;
  MultiplayerSession& operator=(const MultiplayerSession&) = delete;

  /** open: messages go through */
  bool open() const { return socket_ && socket_->readyState() == 1 && !you.empty(); }
  bool amHost() const { return !you.empty() && you == host; }

  /** A message of the server. */
  void handle(const Json& m);
  /**
   * The own state – sent at most SEND_HZ times a second (call every frame).
   * Without one (in the menu, on the map) a ping now and then: a silent
   * client is dropped by the server after a minute.
   */
  void tick(const Snapshot* s);
  bool chatSend(const std::string& text);
  bool kick(const std::string& id);
  bool event(const std::string& kind, const Json& data);
  /** Leave the session. */
  void leave();
  /** players not heard of for long (their connection hangs): not drawn */
  bool stale(const Player& p, double now) const { return now - p.track.lastSeen > 10000; }
  bool stale(const Player& p) const { return stale(p, o_.now()); }
  /** the players in the order they came (the panel's list) */
  std::vector<const Player*> playerList() const;

 private:
  SessionOptions o_;
  std::shared_ptr<SocketLike> socket_;
  std::shared_ptr<SocketLike> retired_;
  double lastSent_ = 0;
  int failures_ = 0;
  int timer_ = 0;
  bool done_ = false;
  std::vector<std::string> order_;
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);

  void connect();
  void lost();
  void finish(const std::string& reason);
  std::string nameOf(const std::string& id) const;
  Player* addPlayer(const Json& p);
  void dropPlayer(const std::string& id);
  void say(const std::string& id, const std::string& text, bool system);
  bool send(const Json& msg);
};

// ------------------------------------------------------------------ the session API

struct NewSession {
  std::string title;
  std::string map;
  double x = 0;
  double z = 0;
  bool isPublic = false;
  double maxPlayers = 0;
  bool keep = false;
  /** may guests (no account) join */
  bool guests = false;
};

Task<SessionInfo> createSession(ServerClient& c, NewSession s);
Task<std::vector<SessionInfo>> listSessions(ServerClient& c);
Task<std::optional<SessionInfo>> getSession(ServerClient& c, std::string code);

/** A code as typed (or a whole link with ?join=): the letters, or nothing. */
std::optional<std::string> sessionCode(const std::string& typed);

}  // namespace fs::net
