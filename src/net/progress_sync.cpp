// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/net/sync.ts @ v1.7.7
#include "net/progress_sync.h"

#include <cmath>
#include <exception>

#include "net/client.h"

namespace fs::net {

namespace {

const Json& objOf(const Json& v) {
  static const Json empty = Json::makeObject();
  return v.isObject() ? v : empty;
}
std::string str(const Json& v) { return v.isString() ? v.str : ""; }
double num(const Json& v) { return v.isNumber() && std::isfinite(v.number) ? v.number : 0; }

Json readJson(plat::Storage& store, const std::string& key) {
  const std::optional<std::string> raw = store.getItem(key);
  Json j;
  if (!raw || raw->empty() || !Json::parse(*raw, j)) return Json();
  return j;
}

void writeJson(plat::Storage& store, const std::string& key, const Json& v) { store.setItem(key, v.stringify()); }

const char* const DEFAULT_STAMPS_KEY = "fahrsim.sync.stamps";
/** documents above this are not sent (the protocol's limit is 1 MB) */
const size_t MAX_BYTES = 900000;

/** Two JSON values alike (the same text)? */
bool same(const Json& a, const Json& b) { return a.stringify() == b.stringify(); }

DefaultSyncKindsFn gDefaultKindsFn = nullptr;

}  // namespace

void setDefaultSyncKinds(DefaultSyncKindsFn fn) { gDefaultKindsFn = fn; }

const std::vector<KindDef>& defaultSyncKinds() {
  if (gDefaultKindsFn) return gDefaultKindsFn();
  static const std::vector<KindDef> empty;
  return empty;
}

std::vector<Json> mergeLists(const Json* base, const std::vector<Json>& local, const std::vector<Json>& remote, const std::function<std::string(const Json&)>& key) {
  std::set<std::string> b, lk, rk;
  if (base)
    for (const Json& t : base->array) b.insert(key(t));
  for (const Json& t : local) lk.insert(key(t));
  for (const Json& t : remote) rk.insert(key(t));
  std::vector<Json> out;
  std::set<std::string> seen;
  for (const Json& t : local) {
    const std::string k = key(t);
    if (seen.count(k)) continue;
    // (in the base and gone from the server: taken out on another device)
    if (b.count(k) && !rk.count(k)) continue;
    seen.insert(k);
    out.push_back(t);
  }
  for (const Json& t : remote) {
    const std::string k = key(t);
    if (seen.count(k)) continue;
    if (b.count(k) && !lk.count(k)) continue;
    seen.insert(k);
    out.push_back(t);
  }
  return out;
}

void stampLocal(plat::Storage& s, const std::string& kind, double t, const std::string& stampsKey) {
  Json all = objOf(readJson(s, stampsKey));
  all.set(kind, t);
  writeJson(s, stampsKey, all);
}

void stampLocal(plat::Storage& s, const std::string& kind, double t) { stampLocal(s, kind, t, DEFAULT_STAMPS_KEY); }

ProgressSync::ProgressSync(SyncOptions o)
    : client_(o.client),
      store_(o.store ? o.store : &plat::localStorage()),
      kinds_(o.kinds ? o.kinds : &defaultSyncKinds()),
      now_(o.now),
      stateKey_(o.stateKey.empty() ? "fahrsim.sync.v1" : std::move(o.stateKey)),
      stampsKey_(o.stampsKey.empty() ? DEFAULT_STAMPS_KEY : std::move(o.stampsKey)) {
  if (!now_) now_ = [] { return plat::dateMs(); };
  pulled = o.pulled ? o.pulled : [](const std::string&, const Json&) {};
  for (const KindDef& k : *kinds_) seen_[k.kind] = k.read(*store_).stringify();
}

ProgressSync::~ProgressSync() { *alive_ = false; }

bool ProgressSync::possible() const { return client_->has("progress") && client_->signedIn(); }

std::string ProgressSync::who() const { return client_->url + "#" + (client_->me ? client_->me->id : ""); }

ProgressSync::SyncState ProgressSync::loadState() {
  SyncState st;
  st.who = who();
  const Json v = readJson(*store_, stateKey_);
  // (another server or account: nothing agreed yet – the first round is a union)
  if (!v.isObject() || str(v.at("who")) != st.who || !v.at("kinds").isObject()) return st;
  for (const auto& [k, ks] : v.at("kinds").object) st.kinds[k] = KindState{num(ks.at("rev")), ks.at("base")};
  return st;
}

void ProgressSync::saveState(const SyncState& st) {
  Json j = Json::makeObject();
  j.set("who", st.who);
  Json ks = Json::makeObject();
  // (in the order of the kinds, as the original's object would have them)
  for (const KindDef& k : *kinds_) {
    auto it = st.kinds.find(k.kind);
    if (it == st.kinds.end()) continue;
    Json one = Json::makeObject();
    one.set("rev", it->second.rev);
    one.set("base", it->second.base);
    ks.set(k.kind, one);
  }
  j.set("kinds", ks);
  // (no storage: the next round merges as a union)
  writeJson(*store_, stateKey_, j);
}

bool ProgressSync::look() {
  bool any = false;
  for (const KindDef& k : *kinds_) {
    const std::string now = k.read(*store_).stringify();
    if (now == seen_[k.kind]) continue;
    seen_[k.kind] = now;
    // (newest-wins kinds: the moment of the change is their stamp)
    if (k.stampOnLocalChange || k.kind == "settings" || k.kind == "maplayers") {
      stampLocal(*store_, k.kind, now_(), stampsKey_);
      seen_[k.kind] = k.read(*store_).stringify();
    }
    dirty_.insert(k.kind);
    any = true;
  }
  if (any) changedAt_ = now_();
  return any;
}

bool ProgressSync::due(double quiet) const { return !dirty_.empty() && now_() - changedAt_ >= quiet; }

Task<void> ProgressSync::sync(bool onlyDirty) {
  if (running_ && !running_->done()) {
    again_ = true;
    return *running_;
  }
  running_ = job(onlyDirty);
  return *running_;
}

Task<void> ProgressSync::job(bool onlyDirty) {
  std::shared_ptr<bool> alive = alive_;
  do {
    again_ = false;
    co_await round(onlyDirty);
    if (!*alive) co_return;
  } while (again_);
}

Task<void> ProgressSync::round(bool onlyDirty) {
  if (!possible()) co_return;
  std::shared_ptr<bool> alive = alive_;
  SyncState st = loadState();
  Json index = Json::makeObject();
  std::optional<std::string> failedIndex;
  try {
    RequestOptions o;
    o.retries = 1;
    index = co_await client_->request("GET", "/progress", Json(), o);
  } catch (const ServerError& e) {
    failedIndex = e.code;
  } catch (const std::exception&) {
    failedIndex = "error";
  }
  if (!*alive) co_return;
  if (failedIndex) {
    lastError = *failedIndex;
    co_return;
  }
  const std::set<std::string> dirty = dirty_;
  dirty_.clear();
  std::string failed;
  for (const KindDef& k : *kinds_) {
    const Json& ix = index.at(k.kind).at("rev");
    const double remoteRev = ix.isNumber() ? ix.number : 0;
    auto ks = st.kinds.find(k.kind);
    const bool unchangedThere = ks != st.kinds.end() && ks->second.rev == remoteRev;
    if (onlyDirty && !dirty.count(k.kind) && unchangedThere) continue;
    std::optional<std::string> err;
    try {
      co_await syncKind(k, st, remoteRev, unchangedThere);
    } catch (const ServerError& e) {
      err = e.code;
    } catch (const std::exception&) {
      err = "error";
    }
    if (!*alive) co_return;
    if (err) {
      failed = *err;
      // (tried again with the next round)
      if (dirty.count(k.kind)) dirty_.insert(k.kind);
    }
  }
  saveState(st);
  lastError = failed;
  if (failed.empty()) lastSync = now_();
}

Task<void> ProgressSync::syncKind(const KindDef& k, SyncState& st, double remoteRev, bool unchangedThere) {
  const Json local0 = k.read(*store_);
  auto ksIt = st.kinds.find(k.kind);
  const bool known = ksIt != st.kinds.end();
  double rev = remoteRev;
  Json remote;
  if (unchangedThere) {
    // nobody else changed it: the base is the server's copy
    remote = ksIt->second.base;
    if (same(local0, ksIt->second.base)) co_return;
  } else if (remoteRev > 0) {
    RequestOptions o;
    o.retries = 1;
    const Json r = co_await client_->request("GET", "/progress/" + k.kind, Json(), o);
    rev = r.at("rev").isNumber() ? r.at("rev").number : remoteRev;
    remote = r.at("data");
  }
  // (the copy both last agreed on – none before the first round with this account: a union)
  const Json base = known ? st.kinds[k.kind].base : Json();
  Json local = local0;
  for (int tries = 0; tries < 4; tries++) {
    const Json merged = local.isNull() && remote.isNull() ? Json() : local.isNull() ? remote : remote.isNull() ? k.merge(base, local, local) : k.merge(base, local, remote);
    if (merged.isNull()) co_return;
    if (!same(merged, local)) {
      k.write(*store_, merged);
      // (what is in storage now is not a change of the user's)
      seen_[k.kind] = k.read(*store_).stringify();
      pulled(k.kind, merged);
      local = merged;
    }
    if (same(merged, remote)) {
      st.kinds[k.kind] = KindState{rev, merged};
      co_return;
    }
    if (merged.stringify().size() > MAX_BYTES) co_return;
    std::optional<ServerError> conflict;
    try {
      Json body = Json::makeObject();
      body.set("rev", rev);
      body.set("data", merged);
      const Json r = co_await client_->request("PUT", "/progress/" + k.kind, body);
      st.kinds[k.kind] = KindState{r.at("rev").isNumber() ? r.at("rev").number : rev + 1, merged};
      co_return;
    } catch (const ServerError& e) {
      if (e.status != 409) throw;
      conflict = e;
    }
    // somebody was quicker: their copy (sent along, or fetched), merged in once more
    const Json& b = conflict->body;
    const Json& cur = b.has("current") ? b.at("current") : b;
    if (cur.at("rev").isNumber() && cur.has("data")) {
      rev = cur.at("rev").number;
      remote = cur.at("data");
    } else {
      const Json r = co_await client_->request("GET", "/progress/" + k.kind);
      rev = r.at("rev").isNumber() ? r.at("rev").number : rev;
      remote = r.at("data");
    }
  }
  throw ServerError(409, "conflict", "Kept changing on the server");
}

}  // namespace fs::net
