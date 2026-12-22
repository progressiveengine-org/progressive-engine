// SPDX-License-Identifier: AGPL-3.0-only
/**
 * platform/geolocation.h, frame.h and observers.h on this machine: a position a test has
 * set, pictures a test asks for, observers a test notifies (maps_native.h).
 */
#include "platform/native/maps_native.h"

#include <map>
#include <utility>
#include <vector>

#include "platform/frame.h"
#include "platform/observers.h"
#include "platform/plat.h"

namespace fs::plat {

namespace {

struct GeoWatch {
  std::function<void(const GeoPosition&)> ok;
  std::function<void(const GeoError&)> fail;
};

struct GeoState {
  bool there = false;
  bool customProvider = false;
  std::optional<GeoCoords> coords;
  int error = 2;
  std::string permState;
  std::string permAfterRequest = "granted";
  int permRequests = 0;
  Geolocation api;
  int nextWatch = 1;
  std::map<int, GeoWatch> watches;
};
GeoState& geo() {
  static GeoState g;
  return g;
}

struct Frames {
  int next = 1;
  std::vector<std::pair<int, std::function<void(double)>>> waiting;
};
Frames& frames() {
  static Frames f;
  return f;
}

struct Observer {
  int kind = 0;
  std::function<void()> fn;
  /** element → the attributes watched (empty: all) */
  std::vector<std::pair<int, std::vector<std::string>>> targets;
};
std::map<int, Observer>& observers() {
  static std::map<int, Observer> o;
  return o;
}
int nextObserver = 1;
std::map<int, int>& offsetParents() {
  static std::map<int, int> m;
  return m;
}

void notify(int kind, int element, const std::string& attribute) {
  // (a callback may disconnect its observer: the list is copied first)
  std::vector<std::function<void()>> due;
  for (const auto& [h, o] : observers()) {
    if (o.kind != kind) continue;
    for (const auto& [el, filter] : o.targets) {
      if (el != element) continue;
      bool wanted = kind == 0 || filter.empty();
      for (const std::string& a : filter)
        if (a == attribute) wanted = true;
      if (wanted) {
        due.push_back(o.fn);
        break;
      }
    }
  }
  for (auto& fn : due) fn();
}

}  // namespace

const Geolocation* geolocation() {
  GeoState& g = geo();
  if (!g.there) return nullptr;
  if (!g.customProvider && !g.api.getCurrentPosition) {
    g.api.getCurrentPosition = [](std::function<void(const GeoPosition&)> ok, std::function<void(const GeoError&)> fail, const GeoOptions&) {
      // (later, as the browser answers: never inside the call)
      const bool has = geo().coords.has_value();
      const GeoCoords c = has ? *geo().coords : GeoCoords{};
      const int err = geo().error;
      soon([has, c, err, ok, fail] {
        if (has) ok(GeoPosition{c});
        else fail(GeoError{err});
      });
    };
    g.api.watchPosition = [](std::function<void(const GeoPosition&)> ok, std::function<void(const GeoError&)> fail, const GeoOptions&) -> int {
      GeoState& st = geo();
      const int id = st.nextWatch++;
      st.watches[id] = GeoWatch{ok, fail};
      if (st.coords) {
        const GeoCoords c = *st.coords;
        soon([id, c] {
          auto it = geo().watches.find(id);
          if (it != geo().watches.end() && it->second.ok) it->second.ok(GeoPosition{c});
        });
      } else {
        const int err = st.error;
        soon([id, err] {
          auto it = geo().watches.find(id);
          if (it != geo().watches.end() && it->second.fail) it->second.fail(GeoError{err});
        });
      }
      return id;
    };
    g.api.clearWatch = [](int id) { geo().watches.erase(id); };
    g.api.queryPermission = [](std::function<void(const std::string&)> done) {
      if (!done) return;
      const GeoState& st = geo();
      std::string state = st.permState;
      if (state.empty()) state = st.coords ? "granted" : (st.error == 1 ? "denied" : "prompt");
      soon([done = std::move(done), state] { done(state); });
    };
    g.api.requestPermission = [](std::function<void(const std::string&)> done) {
      GeoState& st = geo();
      st.permRequests++;
      const std::string next = st.permAfterRequest.empty() ? "granted" : st.permAfterRequest;
      st.permState = next;
      if (next == "granted" && st.error == 1) st.error = 0;
      if (!done) return;
      soon([done = std::move(done), next] { done(next); });
    };
  }
  return g.api.getCurrentPosition ? &g.api : nullptr;
}

int requestAnimationFrame(std::function<void(double now)> fn) {
  Frames& f = frames();
  int id = f.next++;
  f.waiting.emplace_back(id, std::move(fn));
  return id;
}

void cancelAnimationFrame(int id) {
  auto& w = frames().waiting;
  for (size_t i = 0; i < w.size(); i++)
    if (w[i].first == id) {
      w.erase(w.begin() + static_cast<long>(i));
      return;
    }
}

namespace observerBackend {

int create(int kind, std::function<void()> fn) {
  int h = nextObserver++;
  Observer o;
  o.kind = kind;
  o.fn = std::move(fn);
  observers()[h] = std::move(o);
  return h;
}

void observe(int observer, int element, const std::vector<std::string>& attributeFilter) {
  auto it = observers().find(observer);
  if (it == observers().end() || !element) return;
  for (auto& t : it->second.targets)
    if (t.first == element) {
      t.second = attributeFilter;
      return;
    }
  it->second.targets.emplace_back(element, attributeFilter);
}

void disconnect(int observer) { observers().erase(observer); }

int offsetParent(int element) {
  auto it = offsetParents().find(element);
  if (it != offsetParents().end()) return it->second;
  return dom::backend::parent(element);
}

}  // namespace observerBackend

namespace native {

void setGeolocation(const GeoCoords& coords) {
  GeoState& g = geo();
  g.there = true;
  g.customProvider = false;
  g.api = Geolocation{};
  g.coords = coords;
  if (g.permState.empty() || g.permState == "denied") g.permState = "granted";
}
void setGeolocationError(int code) {
  GeoState& g = geo();
  g.there = true;
  g.customProvider = false;
  g.api = Geolocation{};
  g.coords.reset();
  g.error = code;
  if (code == 1) g.permState = "denied";
}
void setGeolocationPermission(const std::string& state, const std::string& afterRequest) {
  GeoState& g = geo();
  g.there = true;
  g.customProvider = false;
  g.api = Geolocation{};
  g.permState = state;
  g.permAfterRequest = afterRequest;
}
int geoPermissionRequests() { return geo().permRequests; }
void setGeolocationProvider(Geolocation provider) {
  GeoState& g = geo();
  g.there = static_cast<bool>(provider.getCurrentPosition);
  g.customProvider = g.there;
  g.coords.reset();
  g.api = std::move(provider);
}
void emitWatchPosition(const GeoCoords& coords) {
  GeoState& g = geo();
  g.coords = coords;
  std::vector<std::function<void(const GeoPosition&)>> cbs;
  for (const auto& [id, w] : g.watches)
    if (w.ok) cbs.push_back(w.ok);
  for (auto& cb : cbs) cb(GeoPosition{coords});
}
void clearGeolocation() {
  GeoState& g = geo();
  g.there = false;
  g.customProvider = false;
  g.api = Geolocation{};
  g.coords.reset();
  g.permState.clear();
  g.permAfterRequest = "granted";
  g.permRequests = 0;
  g.watches.clear();
}

int runFrames() {
  std::vector<std::pair<int, std::function<void(double)>>> due;
  due.swap(frames().waiting);
  for (auto& [id, fn] : due) fn(nowMs());
  return static_cast<int>(due.size());
}
int framesWaiting() { return static_cast<int>(frames().waiting.size()); }

/** (forgetPage, plat_native.cpp) the animation frames and observers of an old page: kept aside, never run */
void forgetFramesAndObservers(std::vector<std::function<void()>>& into) {
  for (auto& w : frames().waiting) into.push_back([fn = std::move(w.second)] {});
  frames().waiting.clear();
  for (auto& [h, o] : observers()) into.push_back(std::move(o.fn));
  observers().clear();
}

void notifyResize(const dom::El& e) { notify(0, e.handle(), ""); }
void notifyMutation(const dom::El& e, const std::string& attribute) { notify(1, e.handle(), attribute); }
int observersActive() {
  int n = 0;
  for (const auto& [h, o] : observers())
    if (!o.targets.empty()) n++;
  return n;
}
void setOffsetParent(const dom::El& e, const dom::El& parent) { offsetParents()[e.handle()] = parent.handle(); }

}  // namespace native

}  // namespace fs::plat
