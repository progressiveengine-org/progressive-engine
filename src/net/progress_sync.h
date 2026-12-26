// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/net/sync.ts @ v1.7.7
/**
 * Generic offline-first 3-way-merge JSON document cloud sync engine (`pe_net`).
 *
 * Host applications register their document kinds (`KindDef`: read/write/merge)
 * either directly in `SyncOptions::kinds` or globally via `setDefaultSyncKinds()`.
 * Handles debounced local dirty detection (`look()` / `due()`), optimistic concurrency
 * (`rev` + HTTP 409 conflict re-merge retries), and per-account sync-base persistence.
 */
#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "core/task.h"
#include "platform/json.h"
#include "platform/plat.h"

namespace fs::net {

class ServerClient;

/** One kind of synced document: where it lives in local storage and how two copies are merged. */
struct KindDef {
  std::string kind;
  /** the document as it is in storage now (null: nothing stored) */
  std::function<Json(plat::Storage& store)> read;
  /** put a merged document into storage */
  std::function<void(plat::Storage& store, const Json& data)> write;
  /** merge the local and remote copies, given the copy both last agreed on (null: never synced) */
  std::function<Json(const Json& base, const Json& local, const Json& remote)> merge;
  /** true for newest-wins kinds that record a local modification timestamp when `look()` sees a change */
  bool stampOnLocalChange = false;
};

/**
 * A three-way merge of two lists of items with keys: what one side added is
 * added, what one side took out (it is in the base but not there any more)
 * is taken out; the order is the local one, then what came from the other
 * side. Without a base (`base` not an array) it is the union.
 */
std::vector<Json> mergeLists(const Json* base, const std::vector<Json>& local, const std::vector<Json>& remote, const std::function<std::string(const Json&)>& key);

/** Record the local modification timestamp (ms) for a newest-wins synced kind. */
void stampLocal(plat::Storage& s, const std::string& kind, double t);
void stampLocal(plat::Storage& s, const std::string& kind, double t, const std::string& stampsKey);

/** Register a host-application default provider for `SyncOptions::kinds == nullptr`. */
using DefaultSyncKindsFn = const std::vector<KindDef>& (*)();
void setDefaultSyncKinds(DefaultSyncKindsFn fn);
const std::vector<KindDef>& defaultSyncKinds();

struct SyncOptions {
  ServerClient* client = nullptr;
  plat::Storage* store = nullptr;
  /** null: defaultSyncKinds() */
  const std::vector<KindDef>* kinds = nullptr;
  std::function<double()> now;
  /** a kind was changed from the server */
  std::function<void(const std::string& kind, const Json& data)> pulled;
  /** localStorage keys for revision state and newest-wins stamps */
  std::string stateKey = "fahrsim.sync.v1";
  std::string stampsKey = "fahrsim.sync.stamps";
};

class ProgressSync {
 public:
  /** a kind was changed from the server */
  std::function<void(const std::string& kind, const Json& data)> pulled;
  /** the last round: when it ended, and whether it worked */
  double lastSync = 0;
  std::string lastError;

  explicit ProgressSync(SyncOptions o);
  ~ProgressSync();

  /** can it sync now (a server with progress, signed in)? */
  bool possible() const;
  /**
   * Look whether anything changed in storage (call every few seconds).
   * True: something did – a push is due once `quiet` ms passed without more.
   */
  bool look();
  /** Something changed and nothing more for `quiet` ms: time to push. */
  bool due(double quiet = 5000) const;
  /** Pull and push all kinds (or those changed only); rounds asked for while one runs are run after it. */
  Task<void> sync(bool onlyDirty = false);

 private:
  struct KindState {
    double rev = 0;
    Json base;
  };
  struct SyncState {
    std::string who;
    std::map<std::string, KindState> kinds;
  };
  ServerClient* client_;
  plat::Storage* store_;
  const std::vector<KindDef>* kinds_;
  std::function<double()> now_;
  std::string stateKey_;
  std::string stampsKey_;
  /** what each kind was in storage when last looked at (its JSON) */
  std::map<std::string, std::string> seen_;
  /** changed here since the last push */
  std::set<std::string> dirty_;
  /** when the last change was seen (ms; for the pause before pushing) */
  double changedAt_ = 0;
  std::optional<Task<void>> running_;
  bool again_ = false;
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);

  std::string who() const;
  SyncState loadState();
  void saveState(const SyncState& st);
  Task<void> job(bool onlyDirty);
  Task<void> round(bool onlyDirty);
  Task<void> syncKind(const KindDef& k, SyncState& st, double remoteRev, bool unchangedThere);
};

}  // namespace fs::net
