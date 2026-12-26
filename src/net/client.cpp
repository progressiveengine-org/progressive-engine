// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/net/client.ts @ v1.7.7
#include "net/client.h"

#include <algorithm>
#include <cctype>
#include <cmath>

#include "core/js.h"
#include "i18n/unicode.h"

namespace fs::net {

namespace {

/** where the tokens are kept: { "<server url>": "<token>" } – never in the settings (they are synced) */
const char* const TOKENS_KEY = "fahrsim.server.tokens";

/** the first n UTF-16 units of a text (String.slice(0, n)), no half character */
std::string upTo(const std::string& s, size_t n) {
  if (i18n::utf16Length(s) <= n) return s;
  std::u16string u = i18n::toUtf16(s);
  u.resize(n);
  if (!u.empty() && u.back() >= 0xd800 && u.back() <= 0xdbff) u.pop_back();
  return i18n::fromUtf16(u);
}

std::string str(const Json& j) { return j.isString() ? j.str : ""; }

std::optional<std::vector<TokenInfo>> parseTokens(const Json& r) {
  const Json& list = r.isArray() ? r : r.at("tokens");
  if (!list.isArray()) return std::nullopt;
  std::vector<TokenInfo> out;
  for (const Json& t : list.array) {
    if (!t.isObject() || !t.at("prefix").isString()) continue;
    out.push_back(TokenInfo{t.at("prefix").str, str(t.at("created")), str(t.at("lastUsed"))});
  }
  return out;
}

/** the parts of a query ("?a=b&c=d") */
std::vector<std::pair<std::string, std::string>> queryParts(const std::string& search) {
  std::vector<std::pair<std::string, std::string>> out;
  const std::string s = !search.empty() && search[0] == '?' ? search.substr(1) : search;
  size_t at = 0;
  while (at <= s.size()) {
    size_t amp = s.find('&', at);
    if (amp == std::string::npos) amp = s.size();
    const std::string part = s.substr(at, amp - at);
    if (!part.empty()) {
      const size_t eq = part.find('=');
      const auto plain = [](std::string t) { return decodeURIComponent(replaceAll(std::move(t), "+", " ")); };
      if (eq == std::string::npos) out.emplace_back(plain(part), "");
      else out.emplace_back(plain(part.substr(0, eq)), plain(part.substr(eq + 1)));
    }
    at = amp + 1;
  }
  return out;
}

bool alnum(const std::string& s) {
  for (char c : s)
    if (!std::isalnum(static_cast<unsigned char>(c))) return false;
  return true;
}

}  // namespace

bool validToken(const std::string& t) {
  if (t.size() > 200 || t.size() < 8) return false;
  for (char c : t)
    if (!std::isalnum(static_cast<unsigned char>(c)) && c != '.' && c != '_' && c != '-') return false;
  return true;
}

std::optional<std::string> normaliseServerUrl(const std::string& raw) {
  std::string s = trim(raw);
  if (s.empty()) return std::string();
  // a scheme? (/^[a-z][a-z0-9+.-]*:\/\//i)
  const size_t sep = s.find("://");
  bool scheme = sep != std::string::npos && sep > 0 && std::isalpha(static_cast<unsigned char>(s[0]));
  for (size_t i = 0; scheme && i < sep; i++) {
    const char c = s[i];
    if (!std::isalnum(static_cast<unsigned char>(c)) && c != '+' && c != '.' && c != '-') scheme = false;
  }
  if (!scheme) {
    // (/^(localhost|127\.|\[::1\]|\d+\.\d+\.\d+\.\d+)/i)
    const std::string low = toLowerAscii(s);
    bool ip = false;
    {
      size_t i = 0;
      int groups = 0;
      for (; groups < 4; groups++) {
        const size_t from = i;
        while (i < low.size() && std::isdigit(static_cast<unsigned char>(low[i]))) i++;
        if (i == from) break;
        if (groups < 3) {
          if (i >= low.size() || low[i] != '.') break;
          i++;
        }
      }
      ip = groups == 4;
    }
    const bool local = startsWith(low, "localhost") || startsWith(low, "127.") || startsWith(low, "[::1]") || ip;
    s = (local ? "http://" : "https://") + s;
  }
  const size_t at = s.find("://");
  const std::string proto = toLowerAscii(s.substr(0, at));
  if (proto != "http" && proto != "https") return std::nullopt;
  std::string rest = s.substr(at + 3);
  const size_t qf = rest.find_first_of("?#");
  if (qf != std::string::npos) rest = rest.substr(0, qf);
  const size_t slash = rest.find('/');
  std::string host = rest.substr(0, slash);
  std::string path = slash == std::string::npos ? "" : rest.substr(slash);
  if (host.empty() || host.find('@') != std::string::npos || host.find(' ') != std::string::npos) return std::nullopt;
  host = toLowerAscii(host);
  // (the URL parser leaves out the scheme's own port)
  if ((proto == "http" && endsWith(host, ":80")) || (proto == "https" && endsWith(host, ":443"))) host.resize(host.rfind(':'));
  while (!path.empty() && path.back() == '/') path.pop_back();
  if (endsWith(path, API)) path.resize(path.size() - std::string(API).size());
  return proto + "://" + host + path;
}

UrlParams urlParams(const std::string& search) {
  UrlParams p;
  std::vector<std::pair<std::string, std::string>> parts = queryParts(search);
  std::optional<std::string> server, tk, join;
  for (const auto& [k, v] : parts) {
    if (k == "server" && !server) server = v;
    if (k == "tk" && !tk) tk = v;
    if (k == "join" && !join) join = v;
  }
  if (tk) {
    std::string q;
    for (const auto& [k, v] : parts) {
      if (k == "tk") continue;
      q += (q.empty() ? "?" : "&") + encodeURIComponent(k) + "=" + encodeURIComponent(v);
    }
    p.cleaned = q;
  }
  if (server) {
    std::optional<std::string> n = normaliseServerUrl(*server);
    p.server = n ? *n : std::optional<std::string>();
  }
  if (tk && validToken(*tk)) p.token = tk;
  if (join && join->size() >= 4 && join->size() <= 12 && alnum(*join)) p.join = toUpperAscii(*join);
  return p;
}

double backoff(int n, double rnd) {
  const double base = std::min(60000.0, 1000.0 * std::pow(2.0, std::max(0, std::min(16, n))));
  return jsRound(base * (0.8 + 0.4 * rnd));
}

std::string cleanName(const std::string& s) {
  std::string out;
  bool space = false;
  for (char c : s) {
    const unsigned char u = static_cast<unsigned char>(c);
    const bool ws = u < 0x20 || u == 0x7f || c == ' ';
    if (ws) space = true;
    else {
      if (space && !out.empty()) out += ' ';
      space = false;
      out += c;
    }
  }
  return upTo(out, 40);
}

std::optional<ServerInfo> parseInfo(const Json& j) {
  if (!j.isObject() || !j.at("capabilities").isArray()) return std::nullopt;
  ServerInfo i;
  i.name = str(j.at("name"));
  i.server = str(j.at("server"));
  i.api = j.at("api").isNumber() ? j.at("api").number : 1;
  for (const Json& c : j.at("capabilities").array)
    if (c.isString()) i.capabilities.push_back(c.str);
  if (j.at("limits").isObject())
    for (const auto& [k, v] : j.at("limits").object)
      if (v.isNumber()) i.limits[k] = v.number;
  i.motd = str(j.at("motd"));
  if (j.at("registration").isBool()) i.registration = j.at("registration").boolean;
  if (j.at("guests").isBool()) i.guests = j.at("guests").boolean;
  i.source = str(j.at("source"));
  return i;
}

std::optional<Me> parseMe(const Json& j) {
  if (!j.isObject() || j.at("id").isNull()) return std::nullopt;
  Me m;
  const Json& id = j.at("id");
  m.id = id.isString() ? id.str : id.isNumber() ? jsStr(id.number) : id.stringify();
  m.name = str(j.at("name"));
  m.admin = j.at("admin").isBool() && j.at("admin").boolean;
  m.created = str(j.at("created"));
  if (j.at("tokens").isArray()) m.tokens = parseTokens(j.at("tokens"));
  return m;
}

std::optional<AdminAccount> parseAdminAccount(const Json& j) {
  const std::optional<Me> m = parseMe(j);
  if (!m) return std::nullopt;
  AdminAccount a{m->id, m->name, m->admin, m->created, std::nullopt, false};
  const Json& n = j.at("tokens");
  if (n.isNumber()) a.tokens = n.number;
  else if (n.isArray()) a.tokens = static_cast<double>(n.array.size());
  a.disabled = j.at("disabled").isBool() && j.at("disabled").boolean;
  return a;
}

// ---------------------------------------------------------------------------------------------

ServerClient::ServerClient(ClientOptions opts) : o_(std::move(opts)) {
  if (!o_.fetch) o_.fetch = [](plat::Request r) { return plat::fetch(std::move(r)); };
  if (!o_.sleep) o_.sleep = [](double ms) { return plat::sleep(ms); };
  if (!o_.random) o_.random = [] {
    static uint32_t s = static_cast<uint32_t>(plat::dateMs());
    s = s * 1664525u + 1013904223u;
    return (s >> 8) / 16777216.0;
  };
  if (!o_.later) o_.later = [](std::function<void()> fn, double ms) { plat::setTimeout(std::move(fn), ms); };
}

ServerClient::~ServerClient() { *alive_ = false; }

std::function<void()> ServerClient::onChange(std::function<void()> f) {
  const int id = ++nextListener_;
  listeners_[id] = std::move(f);
  std::weak_ptr<bool> alive = alive_;
  return [this, id, alive] {
    if (alive.lock()) listeners_.erase(id);
  };
}

void ServerClient::changed() {
  // (a copy: a listener may take itself out)
  std::vector<std::function<void()>> all;
  for (auto& [id, f] : listeners_) all.push_back(f);
  for (auto& f : all) {
    try {
      f();
    } catch (const std::exception& e) {
      plat::error(e.what());
    }
  }
}

plat::Storage& ServerClient::store() const { return o_.store ? *o_.store : plat::localStorage(); }

std::map<std::string, std::string> ServerClient::tokens() const {
  std::map<std::string, std::string> out;
  const std::optional<std::string> raw = store().getItem(TOKENS_KEY);
  Json j;
  if (!raw || !Json::parse(*raw, j) || !j.isObject()) return out;
  for (const auto& [k, v] : j.object)
    if (v.isString()) out[k] = v.str;
  return out;
}

void ServerClient::setServer(const std::string& u0) {
  const std::string u = normaliseServerUrl(u0).value_or("");
  if (u == url) return;
  url = u;
  std::map<std::string, std::string> all = u.empty() ? std::map<std::string, std::string>() : tokens();
  auto it = all.find(u);
  token = it != all.end() && validToken(it->second) ? it->second : "";
  info.reset();
  me.reset();
  failures_ = 0;
  status = u.empty() ? "none" : "connecting";
  cancelRetry();
  changed();
}

void ServerClient::setToken(const std::string& t0) {
  const std::string t = trim(t0);
  if (!t.empty() && !validToken(t)) throw ServerError(0, "bad_token", "Not a token");
  token = t;
  me.reset();
  if (!url.empty()) {
    // (the stored object as it is – keys of other servers kept in their order)
    Json all = Json::makeObject();
    const std::optional<std::string> raw = store().getItem(TOKENS_KEY);
    Json j;
    if (raw && Json::parse(*raw, j) && j.isObject()) all = std::move(j);
    if (!t.empty()) all.set(url, t);
    else all.object.erase(url);
    // (no storage: signed in for this visit only)
    store().setItem(TOKENS_KEY, all.stringify());
  }
  changed();
}

bool ServerClient::has(const std::string& cap) const {
  return status == "online" && info && std::find(info->capabilities.begin(), info->capabilities.end(), cap) != info->capabilities.end();
}

void ServerClient::cancelRetry() { timer_ = 0; }

Task<bool> ServerClient::connect() {
  if (url.empty()) {
    status = "none";
    co_return false;
  }
  if (connecting_ && !connecting_->done()) co_return co_await *connecting_;
  cancelRetry();
  if (status != "online") status = "connecting";
  changed();
  connecting_ = connectJob(url);
  co_return co_await *connecting_;
}

Task<bool> ServerClient::connectJob(std::string asked) {
  std::shared_ptr<bool> alive = alive_;
  std::optional<ServerError> failed;
  try {
    RequestOptions o;
    o.auth = false;
    o.timeout = 8000;
    const Json raw = co_await request("GET", "/info", Json(), o);
    if (!*alive) co_return false;
    if (asked != url) co_return false;
    std::optional<ServerInfo> got = parseInfo(raw);
    if (!got) throw ServerError(0, "not_a_server", "This is not a Fahrsim Baunatal server");
    info = std::move(got);
    me.reset();
    const auto& caps = info->capabilities;
    if (!token.empty() && std::find(caps.begin(), caps.end(), "accounts") != caps.end()) {
      std::optional<ServerError> meFailed;
      try {
        me = parseMe(co_await request("GET", "/me"));
        lastError = "";
      } catch (const ServerError& e) {
        meFailed = e;
      }
      if (!*alive) co_return false;
      if (meFailed) {
        if (meFailed->transient()) throw *meFailed;
        lastError = meFailed->code;
        // (a token the server does not know – revoked, or the account deleted: forgotten, as the protocol asks)
        if (lastError == "bad_token") setToken("");
      }
    } else lastError = "";
    status = "online";
    failures_ = 0;
    changed();
    co_return true;
  } catch (const ServerError& e) {
    failed = e;
  } catch (const std::exception&) {
    failed = ServerError(0, "error", "");
  }
  if (!*alive || asked != url) co_return false;
  status = "offline";
  lastError = failed->code;
  // (not a server at all: no point in asking again and again)
  if (lastError != "not_a_server") retryLater();
  changed();
  co_return false;
}

void ServerClient::retryLater() {
  cancelRetry();
  const double wait = backoff(failures_++, o_.random());
  const int id = timer_ = ++timers_;
  std::weak_ptr<bool> alive = alive_;
  o_.later(
      [this, id, alive] {
        if (!alive.lock() || timer_ != id) return;
        timer_ = 0;
        connect().detach();
      },
      wait);
}

void ServerClient::wake() {
  if (!url.empty() && status == "offline") {
    failures_ = 0;
    connect().detach();
  }
}

void ServerClient::stop() { cancelRetry(); }

Task<Json> ServerClient::request(std::string method, std::string path, Json body, RequestOptions opts) {
  if (url.empty()) throw ServerError(0, "no_server", "No server set");
  const int retries = opts.retries;
  for (int attempt = 0;; attempt++) {
    std::optional<ServerError> failed;
    try {
      co_return co_await once(method, path, body, opts);
    } catch (const ServerError& e) {
      failed = e;
    }
    const bool again = failed->transient() && attempt < retries && (method == "GET" || method == "PUT" || method == "DELETE");
    if (!again) throw *failed;
    co_await o_.sleep(backoff(attempt, o_.random()));
  }
}

Task<Json> ServerClient::once(std::string method, std::string path, Json body, RequestOptions opts) {
  plat::Request req;
  req.url = href(path);
  req.method = method;
  req.headers.push_back({"Accept", "application/json"});
  if (opts.auth && !token.empty()) req.headers.push_back({"Authorization", "Bearer " + token});
  if (opts.raw) {
    req.headers.push_back({"Content-Type", opts.rawType});
    req.body = *opts.raw;
  } else if (!body.isNull()) {
    req.headers.push_back({"Content-Type", "application/json"});
    const std::string text = body.stringify();
    req.body.assign(text.begin(), text.end());
  }
  req.cache = "no-store";
  const plat::Response res = co_await plat::within(o_.fetch(std::move(req)), opts.timeout);
  if (res.status == 0) throw ServerError(0, "offline", "The server cannot be reached");
  if (res.ok() && opts.blob) {
    Json b;
    b.kind = Json::Kind::String;
    b.str.assign(res.body.begin(), res.body.end());
    co_return b;
  }
  Json json;
  const std::string text = res.text();
  if (!text.empty() && !Json::parse(text, json)) json = Json();
  if (!res.ok()) {
    const Json& err = json.at("error");
    const std::string code = err.isString() ? err.str
                             : res.status == 401 ? "unauthorized"
                             : res.status == 403 ? "forbidden"
                             : res.status == 404 ? "not_found"
                                                 : "http_" + std::to_string(res.status);
    const Json& msg = json.at("message");
    throw ServerError(res.status, code, msg.isString() ? msg.str : "HTTP " + std::to_string(res.status), json);
  }
  co_return json;
}

// ---------------------------------------------------------------- accounts

Task<Me> ServerClient::registerAccount(std::string name) {
  Json b = Json::makeObject();
  b.set("name", cleanName(name));
  RequestOptions o;
  o.auth = false;
  const Json r = co_await request("POST", "/accounts", b, o);
  const Json& t = r.at("token");
  if (!t.isString() || !validToken(t.str)) throw ServerError(0, "bad_answer", "The server sent no token");
  setToken(t.str);
  me = parseMe(r.at("account"));
  if (!me) me = parseMe(co_await request("GET", "/me"));
  changed();
  if (!me) throw ServerError(0, "bad_answer", "No account");
  co_return *me;
}

Task<Me> ServerClient::signIn(std::string token0) {
  const std::string t = trim(token0);
  if (!validToken(t)) throw ServerError(0, "bad_token", "Not a token");
  const std::string was = token;
  token = t;
  std::optional<ServerError> failed;
  try {
    std::optional<Me> got = parseMe(co_await request("GET", "/me"));
    if (!got) throw ServerError(0, "bad_answer", "No account");
    setToken(t);
    me = std::move(got);
    changed();
    co_return *me;
  } catch (const ServerError& e) {
    failed = e;
  }
  token = was;
  throw *failed;
}

void ServerClient::signOut() {
  setToken("");
  me.reset();
  changed();
}

Task<void> ServerClient::rename(std::string name) {
  Json b = Json::makeObject();
  b.set("name", cleanName(name));
  co_await request("PATCH", "/me", b);
  if (me) me->name = cleanName(name);
  changed();
}

Task<std::string> ServerClient::newToken() {
  const Json r = co_await request("POST", "/me/tokens", Json::makeObject());
  const std::string t = r.isString() ? r.str : str(r.at("token"));
  if (!validToken(t)) throw ServerError(0, "bad_answer", "The server sent no token");
  co_return t;
}

Task<void> ServerClient::revokeToken(std::string prefix) { co_await request("DELETE", "/me/tokens/" + encodeURIComponent(prefix.substr(0, 6))); }

Task<std::optional<std::vector<TokenInfo>>> ServerClient::myTokens() {
  std::optional<ServerError> failed;
  try {
    co_return parseTokens(co_await request("GET", "/me/tokens"));
  } catch (const ServerError& e) {
    failed = e;
  }
  if (failed->status == 404 || failed->status == 405) co_return std::nullopt;
  throw *failed;
}

Task<void> ServerClient::deleteMe() {
  co_await request("DELETE", "/me");
  signOut();
}

// ---------------------------------------------------------------- admin

Task<std::vector<AdminAccount>> ServerClient::adminAccounts() {
  const Json r = co_await request("GET", "/admin/accounts");
  const Json& list = r.isArray() ? r : r.at("accounts");
  std::vector<AdminAccount> out;
  for (const Json& a : list.array)
    if (std::optional<AdminAccount> p = parseAdminAccount(a)) out.push_back(*p);
  co_return out;
}

Task<ServerClient::Created> ServerClient::adminCreate(std::string name, std::string token0, bool admin) {
  Json body = Json::makeObject();
  body.set("name", cleanName(name));
  body.set("admin", admin);
  if (!token0.empty()) {
    if (!validToken(token0)) throw ServerError(0, "bad_token", "Not a token");
    body.set("token", token0);
  }
  const Json r = co_await request("POST", "/admin/accounts", body);
  co_return Created{parseAdminAccount(r.at("account")), str(r.at("token"))};
}

Task<void> ServerClient::adminPatch(std::string id, Json patch) { co_await request("PATCH", "/admin/accounts/" + encodeURIComponent(id), patch); }

Task<void> ServerClient::adminDelete(std::string id) { co_await request("DELETE", "/admin/accounts/" + encodeURIComponent(id)); }

Task<std::string> ServerClient::adminToken(std::string id, std::string token0) {
  if (!token0.empty() && !validToken(token0)) throw ServerError(0, "bad_token", "Not a token");
  Json body = Json::makeObject();
  if (!token0.empty()) body.set("token", token0);
  const Json r = co_await request("POST", "/admin/accounts/" + encodeURIComponent(id) + "/tokens", body);
  co_return r.isString() ? r.str : str(r.at("token"));
}

Task<std::vector<TokenInfo>> ServerClient::adminTokens(std::string id) {
  co_return parseTokens(co_await request("GET", "/admin/accounts/" + encodeURIComponent(id) + "/tokens")).value_or(std::vector<TokenInfo>());
}

Task<void> ServerClient::adminRevoke(std::string id, std::string prefix) {
  co_await request("DELETE", "/admin/accounts/" + encodeURIComponent(id) + "/tokens/" + encodeURIComponent(prefix.substr(0, 6)));
}

Task<std::vector<AdminSession>> ServerClient::adminSessions() {
  const Json r = co_await request("GET", "/admin/sessions");
  const Json& list = r.isArray() ? r : r.at("sessions");
  std::vector<AdminSession> out;
  for (const Json& s : list.array) {
    if (!s.isObject() || !s.at("code").isString()) continue;
    AdminSession a;
    a.code = s.at("code").str;
    a.title = str(s.at("title"));
    a.players = s.at("players").isNumber() ? s.at("players").number : 0;
    a.host = str(s.at("host"));
    if (s.at("playerList").isArray())
      for (const Json& p : s.at("playerList").array) a.playerList.push_back(p.isObject() ? p.at("name").asStr() : p.isString() ? p.str : p.stringify());
    out.push_back(std::move(a));
  }
  co_return out;
}

Task<void> ServerClient::adminEndSession(std::string code) { co_await request("DELETE", "/admin/sessions/" + encodeURIComponent(code)); }

Task<AdminSettings> ServerClient::adminSettings() {
  const Json r = co_await request("GET", "/admin/settings");
  AdminSettings s;
  s.registration = r.at("registration").isBool() && r.at("registration").boolean;
  s.guests = r.at("guests").isBool() && r.at("guests").boolean;
  s.motd = str(r.at("motd"));
  for (const Json& o : r.at("origins").array)
    if (o.isString()) s.origins.push_back(o.str);
  co_return s;
}

Task<void> ServerClient::adminSetSettings(AdminSettings p) {
  Json b = Json::makeObject();
  b.set("registration", p.registration);
  b.set("guests", p.guests);
  b.set("motd", p.motd);
  Json o = Json::makeArray();
  for (const std::string& x : p.origins) o.push(x);
  b.set("origins", o);
  co_await request("PATCH", "/admin/settings", b);
  if (info) info->motd = p.motd;
}

}  // namespace fs::net
