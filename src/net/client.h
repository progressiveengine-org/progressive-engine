// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/net/client.ts @ v1.7.7
/**
 * The game's side of the Fahrsim Baunatal server (server/PROTOCOL.md, v1):
 * which server – the player's setting, or `?server=<url>` –, the access token
 * that signs in (stored per server; `?tk=<token>` stores it and is taken out
 * of the address bar), what the server can do (GET /api/v1/info – features
 * are discovered, never assumed), and the requests themselves: JSON, the
 * token in the Authorization header, errors as ServerError, network trouble
 * retried with a growing pause.
 *
 * The game never needs a server: without one, or while it cannot be reached,
 * everything goes on as before (offline-first); this only adds.
 *
 * (the port's) The server address is the one setting the map reports and the editor's patches use
 * (Settings.server, game/mapreports.h mapReportServer: '' is the official server, "none" none).
 * fetch, the storage and the clock are handed in, so the tests run it with fakes.
 */
#pragma once

#include <exception>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "core/task.h"
#include "platform/json.h"
#include "platform/plat.h"

namespace fs::net {

/** The protocol's path prefix. */
inline constexpr const char* API = "/api/v1";

/** What a server says of itself (GET /api/v1/info). */
struct ServerInfo {
  std::string name;
  /** the server's own version */
  std::string server;
  double api = 1;
  std::vector<std::string> capabilities;
  /** limits.imageBytes, limits.sessionPlayers … (what is not a number is left out) */
  std::map<std::string, double> limits;
  std::string motd;
  /** server 1.0.0 and later: may anybody make an account, may guests play together, where its source is (AGPL § 13) */
  std::optional<bool> registration;
  std::optional<bool> guests;
  std::string source;
  double limit(const std::string& k) const {
    auto it = limits.find(k);
    return it == limits.end() ? 0 : it->second;
  }
};

/** One of the account's tokens, as the server names it (never the token itself). */
struct TokenInfo {
  std::string prefix;
  std::string created;
  std::string lastUsed;
};

/** The account signed in (GET /api/v1/me). */
struct Me {
  std::string id;
  std::string name;
  bool admin = false;
  std::string created;
  /** the tokens of the account, if the server lists them (by their first 6 characters) */
  std::optional<std::vector<TokenInfo>> tokens;
};

/** A failed request: the HTTP status (0: no answer at all) and the server's error code ('offline', 'timeout' from here). */
class ServerError : public std::exception {
 public:
  int status = 0;
  std::string code;
  std::string message;
  /** the whole answer, for errors that carry data (409 conflict: the server's copy) */
  Json body;
  ServerError(int status_, std::string code_, std::string message_, Json body_ = Json()) : status(status_), code(std::move(code_)), message(std::move(message_)), body(std::move(body_)) {}
  const char* what() const noexcept override { return message.c_str(); }
  /** not the server's "no", but no answer: worth trying again later */
  bool transient() const { return status == 0 || status == 408 || status == 429 || status >= 500; }
};

/** A check of the panels' own that failed: its text is already the player's (net/client.ts: a plain Error). */
class PlainError : public std::exception {
 public:
  std::string text;
  explicit PlainError(std::string t) : text(std::move(t)) {}
  const char* what() const noexcept override { return text.c_str(); }
};

/** A token as the protocol allows it: at least 8 letters, digits, '-', '_' or '.'. */
bool validToken(const std::string& t);

/**
 * A server address as typed: trimmed, `https://` added when no scheme is
 * given (`http://` for localhost and plain IP addresses), no query, no
 * fragment, no trailing slash.  '' stays '' (no server); nullopt: not usable.
 */
std::optional<std::string> normaliseServerUrl(const std::string& raw);

/** What the address carries (`?server=…`, `?tk=…`, `?join=…`) – and the query without the token (nullopt: nothing to take out). */
struct UrlParams {
  std::optional<std::string> server;
  std::optional<std::string> token;
  /** the query to put into the address bar instead ("" or "?a=b") */
  std::optional<std::string> cleaned;
  std::optional<std::string> join;
};
/** `search`: location.search ("?server=…&tk=…") */
UrlParams urlParams(const std::string& search);

/** The pause before the n-th retry (n from 0): 1 s, 2 s, 4 s … at most 60 s, a little scattered (`rnd` 0…1). */
double backoff(int n, double rnd = 0.5);

/** The first 6 characters of a token – how the server names it. */
inline std::string tokenPrefix(const std::string& t) { return t.substr(0, 6); }

/** A name as the server is to get it: one line, at most 40 characters. */
std::string cleanName(const std::string& s);

std::optional<ServerInfo> parseInfo(const Json& j);
std::optional<Me> parseMe(const Json& j);

/** 'none' | 'connecting' | 'online' | 'offline' */
using Status = std::string;

struct RequestOptions {
  /** send the token (default: yes, when there is one) */
  bool auth = true;
  /** retries on no answer / 5xx (GET and PUT: safe to repeat); default 0 */
  int retries = 0;
  /** ms before giving up (default 15 s; uploads longer) */
  double timeout = 15000;
  /** a body sent as it is (multipart: the upload), with its Content-Type */
  std::optional<Bytes> raw;
  std::string rawType;
  /** the answer as bytes instead of JSON (Json::str holds them) */
  bool blob = false;
};

struct ClientOptions {
  std::function<Task<plat::Response>(plat::Request)> fetch;
  /** where the tokens are kept (null: plat::localStorage()) */
  plat::Storage* store = nullptr;
  /** waits ms (tests: at once) */
  std::function<Task<void>(double ms)> sleep;
  std::function<double()> random;
  /** setTimeout (tests: their own timers) */
  std::function<void(std::function<void()>, double ms)> later;
};

struct AdminAccount {
  std::string id;
  std::string name;
  bool admin = false;
  std::string created;
  std::optional<double> tokens;
  bool disabled = false;
};

struct AdminSettings {
  bool registration = false;
  /** may guests (no account) join sessions at all */
  bool guests = false;
  std::string motd;
  std::vector<std::string> origins;
};

struct AdminSession {
  std::string code;
  std::string title;
  double players = 0;
  std::string host;
  std::vector<std::string> playerList;
};

class ServerClient {
 public:
  /** the server's address ('' none) */
  std::string url;
  std::string token;
  std::optional<ServerInfo> info;
  std::optional<Me> me;
  Status status = "none";
  /** why the last attempt failed (an error code: 'offline', 'unauthorized', …) */
  std::string lastError;

  explicit ServerClient(ClientOptions opts = {});
  ~ServerClient();
  ServerClient(const ServerClient&) = delete;
  ServerClient& operator=(const ServerClient&) = delete;

  /** called whenever status, info or the account change; returns what takes it back */
  std::function<void()> onChange(std::function<void()> f);

  /** Another server ('' none): its stored token comes with it; nothing is asked yet (connect). */
  void setServer(const std::string& url);
  /** Sign in with a token ('' signs out) – kept for this server on the device. */
  void setToken(const std::string& token);
  /** Is the server there and does it offer this? (Nothing is offered without a server, or while it cannot be reached.) */
  bool has(const std::string& cap) const;
  /** signed in (the server knows the token) */
  bool signedIn() const { return me.has_value(); }

  /**
   * Ask the server what it is and who the token belongs to.  True: online.
   * On no answer the status is 'offline' and another attempt is planned
   * (1 s, 2 s, 4 s … 60 s); a refused token signs out of nothing – it is kept,
   * the account panel says it is not valid.
   */
  Task<bool> connect();
  /** The network is back (the browser's 'online' event): try at once. */
  void wake();
  /** Forget everything of this server for this visit (stop retrying). */
  void stop();

  /** An absolute address under the API ('/images/7/file' → https://server/api/v1/images/7/file). */
  std::string href(const std::string& path) const { return url + API + path; }

  /**
   * A request to the API: the answer's JSON (or the bytes with `blob`, in Json::str).  Throws a
   * ServerError – status 0 and code 'offline' / 'timeout' when there was no answer.
   * (`body` null: none sent)
   */
  Task<Json> request(std::string method, std::string path, Json body = Json(), RequestOptions opts = {});

  // accounts
  Task<Me> registerAccount(std::string name);
  Task<Me> signIn(std::string token);
  void signOut();
  Task<void> rename(std::string name);
  Task<std::string> newToken();
  Task<void> revokeToken(std::string prefix);
  /** The account's tokens (server 1.0.0: GET /me/tokens) – nullopt: the server does not list them. */
  Task<std::optional<std::vector<TokenInfo>>> myTokens();
  Task<void> deleteMe();

  // admin
  Task<std::vector<AdminAccount>> adminAccounts();
  struct Created {
    std::optional<AdminAccount> account;
    std::string token;
  };
  Task<Created> adminCreate(std::string name, std::string token, bool admin);
  /** {name?, admin?, disabled?} */
  Task<void> adminPatch(std::string id, Json patch);
  Task<void> adminDelete(std::string id);
  Task<std::string> adminToken(std::string id, std::string token);
  Task<std::vector<TokenInfo>> adminTokens(std::string id);
  Task<void> adminRevoke(std::string id, std::string prefix);
  Task<std::vector<AdminSession>> adminSessions();
  Task<void> adminEndSession(std::string code);
  Task<AdminSettings> adminSettings();
  Task<void> adminSetSettings(AdminSettings p);

 private:
  ClientOptions o_;
  std::map<int, std::function<void()>> listeners_;
  int nextListener_ = 0;
  /** reconnecting: how many attempts failed in a row, and the timer of the next (its number: 0 none) */
  int failures_ = 0;
  int timer_ = 0;
  int timers_ = 0;
  std::optional<Task<bool>> connecting_;
  /** (alive: a timer or an answer that comes after the client is gone does nothing) */
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);

  void changed();
  std::map<std::string, std::string> tokens() const;
  plat::Storage& store() const;
  void cancelRetry();
  void retryLater();
  Task<bool> connectJob(std::string url);
  Task<Json> once(std::string method, std::string path, Json body, RequestOptions opts);
};

std::optional<AdminAccount> parseAdminAccount(const Json& j);

}  // namespace fs::net
