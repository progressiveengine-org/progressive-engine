// SPDX-License-Identifier: AGPL-3.0-only
/**
 * plat.h on this machine: files from mounted folders, stores in memory, a clock
 * that can be driven by hand, and a queue in place of the browser's event loop.
 */
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <map>
#include <mutex>
#include <regex>
#include <stdexcept>
#include <thread>
// (v22/apps: also on Windows – the temporary file and the shell's quoting below)
#include <atomic>
#include <filesystem>
#include <random>
#if defined(_WIN32)
#define popen _popen
#define pclose _pclose
#endif

#include "core/js.h"
#include "platform/native/native.h"
#include "platform/native/netstream.h"
#include "core/config.h"
#include "platform/plat.h"

namespace fs::plat {

namespace {

struct Timer {
  double at;
  long seq;
  std::function<void()> fn;
};

struct Host {
  std::vector<std::pair<std::string, std::string>> mounts;
  std::string search;
  bool manual = false;
  double manualNow = 0;
  double manualDate = 1767268800000.0;
  std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
  std::deque<std::function<void()>> ready;
  std::vector<Timer> timers;
  long seq = 0;
  std::vector<std::string> langs = {"de-DE", "de", "en"};
  bool coarse = false;
  int width = 1280, height = 720;
  double pixelRatio = 1;
  /** addresses nothing is mounted for are fetched from the real network (tools; never in tests) */
  bool network = false;
  native::FileReader reader;
};

Host& host() {
  static Host h;
  return h;
}

class MemoryStorage : public Storage {
 public:
  std::optional<std::string> getItem(const std::string& key) override {
    auto it = items_.find(key);
    if (it == items_.end()) return std::nullopt;
    return it->second;
  }
  bool setItem(const std::string& key, const std::string& value) override {
    auto it = items_.find(key);
    if (it != items_.end() && it->second == value) return true;
    items_[key] = value;
    changed();
    return true;
  }
  void removeItem(const std::string& key) override {
    if (items_.erase(key)) changed();
  }

  /** kept in a file (keepLocalStorage): "<key bytes> <value bytes>\n<key><value>" one after the other */
  void keep(const std::string& file) {
    file_ = file;
    std::ifstream f(file, std::ios::binary);
    std::string all((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    size_t at = 0;
    while (at < all.size()) {
      const size_t nl = all.find('\n', at);
      if (nl == std::string::npos) break;
      unsigned long k = 0, v = 0;
      if (std::sscanf(all.c_str() + at, "%lu %lu", &k, &v) != 2 || nl + 1 + k + v > all.size()) break;
      items_[all.substr(nl + 1, k)] = all.substr(nl + 1 + k, v);
      at = nl + 1 + k + v;
    }
    dirty_ = false;
  }
  /** write the file now (when there is one and something changed) */
  void flush() {
    if (file_.empty() || !dirty_) return;
    dirty_ = false;
    lastWrite_ = nowMs();
    const std::string tmp = file_ + ".new";
    {
      std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
      if (!f) return;
      for (const auto& [k, v] : items_) f << k.size() << ' ' << v.size() << '\n' << k << v;
      if (!f) return;
    }
    std::rename(tmp.c_str(), file_.c_str());
  }
  /** written a moment after a change (not at every one: a setting may change every frame) */
  void flushSoon() {
    if (dirty_ && nowMs() - lastWrite_ > 2000) flush();
  }

 private:
  std::map<std::string, std::string> items_;
  std::string file_;
  bool dirty_ = false;
  double lastWrite_ = -1e9;
  void changed() {
    if (!file_.empty()) dirty_ = true;
  }
};

MemoryStorage& local() {
  static auto* s = new MemoryStorage();
  return *s;
}

/** The network's threads: what fetch asked for is fetched there, and its answer handed back to pump(). */
struct Net {
  std::mutex m;
  std::condition_variable wake;
  std::deque<std::pair<Request, std::function<void(Response)>>> jobs;
  std::deque<std::function<void()>> answered;
  int busy = 0;
  int threads = 0;
  native::NetworkFetch fetch;
  /** the page the requests are of (forgetPage() begins a new one: answers of the old one are dropped) */
  long page = 0;
};

/** what an old page left waiting (forgetPage): kept, never run and never destroyed */
std::vector<std::function<void()>>& forgotten() {
  static auto* v = new std::vector<std::function<void()>>();
  return *v;
}

Net& net() {
  static auto* n = new Net();   // (never destroyed: its threads outlive whatever exit destroys)
  return *n;
}

bool fileSystemRead(const std::string& path, Bytes& out) {
  std::ifstream f(path, std::ios::binary);
  if (!f) return false;
  f.seekg(0, std::ios::end);
  std::streamoff n = f.tellg();
  if (n < 0) return false;
  f.seekg(0);
  out.resize(static_cast<size_t>(n));
  if (n > 0) f.read(reinterpret_cast<char*>(out.data()), n);
  return static_cast<bool>(f) || n == 0;
}

}  // namespace

double nowMs() {
  Host& h = host();
  if (h.manual) return h.manualNow;
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - h.t0).count();
}

double dateMs() {
  Host& h = host();
  if (h.manual) return h.manualDate + h.manualNow;
  return std::chrono::duration<double, std::milli>(std::chrono::system_clock::now().time_since_epoch()).count();
}

double timezoneOffsetMin(double ms) {
  // Central European time by the rule of the EU (the game's maps are there; a test must not
  // depend on the machine's zone): summer time from the last Sunday of March 01:00 UTC to
  // the last Sunday of October 01:00 UTC.
  auto daysFromCivil = [](long y, unsigned m, unsigned d) -> long {
    y -= m <= 2;
    long era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = static_cast<unsigned>(y - era * 400);
    unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + static_cast<long>(doe) - 719468;
  };
  long days = static_cast<long>(std::floor(ms / 86400000.0));
  // the year of that day
  long z = days + 719468;
  long era = (z >= 0 ? z : z - 146096) / 146097;
  unsigned doe = static_cast<unsigned>(z - era * 146097);
  unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  long y = static_cast<long>(yoe) + era * 400;
  unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  unsigned mp = (5 * doy + 2) / 153;
  unsigned m = mp < 10 ? mp + 3 : mp - 9;
  if (m <= 2) y++;
  auto lastSunday = [&](unsigned month) -> double {
    long last = daysFromCivil(y, month, 31);
    long wd = ((last % 7) + 11) % 7;   // 0 = Sunday (1970-01-01 was a Thursday)
    return (static_cast<double>(last - wd) * 86400000.0) + 3600000.0;
  };
  bool summer = ms >= lastSunday(3) && ms < lastSunday(10);
  return summer ? -120 : -60;
}

void setTimeout(std::function<void()> fn, double ms) {
  Host& h = host();
  h.timers.push_back(Timer{nowMs() + (ms > 0 ? ms : 0), h.seq++, std::move(fn)});
}

Task<void> sleep(double ms) {
  Resolver<void> r;
  setTimeout([r] { r.resolve(); }, ms);
  return r.task();
}

void soon(std::function<void()> fn) { host().ready.push_back(std::move(fn)); }

void log(const std::string& text) { std::fprintf(stdout, "%s\n", text.c_str()); }
void warn(const std::string& text) { std::fprintf(stderr, "warn: %s\n", text.c_str()); }
void error(const std::string& text) { std::fprintf(stderr, "error: %s\n", text.c_str()); }

/** "bytes=a-b" of a Range header (false: there is none, or not of that plain shape) */
static bool rangeOf(const Request& request, double& a, double& b) {
  for (const auto& h : request.headers) {
    if (h.first != "Range" && h.first != "range") continue;
    unsigned long long x = 0, y = 0;
    if (std::sscanf(h.second.c_str(), "bytes=%llu-%llu", &x, &y) == 2 && y >= x) {
      a = static_cast<double>(x);
      b = static_cast<double>(y);
      return true;
    }
  }
  return false;
}

/** The real network, for the tools that look at the published maps: through the `curl` program. */
[[maybe_unused]] static Response curlFetch(const Request& request) {
  Response res;
  // (a file of its own in the temporary folder: curl writes the body there)
  static std::atomic<unsigned> count{0};
  std::error_code ec;
  const std::string tmp = (std::filesystem::temp_directory_path(ec) /
                           (std::string(PE_LOG_TAG) + "-fetch-" + std::to_string(std::random_device{}()) + "-" + std::to_string(count++)))
                              .string();
#if defined(_WIN32)
  // (Windows' own curl.exe through cmd.exe: double quotes; a %…% that names no variable stays as it is there)
  const char q = '"';
  std::string cmd = "curl -s -L --max-time 120 -o \"" + tmp + "\" -w \"%{http_code} %{content_type}\"";
  const char* quiet = " 2>NUL";
#else
  const char q = '\'';
  std::string cmd = "curl -s -L --max-time 120 -o '" + tmp + "' -w '%{http_code} %{content_type}'";
  const char* quiet = " 2>/dev/null";
#endif
  if (request.method != "GET") cmd += " -X " + request.method;
  // (2.4, lane m: a body – the server's JSON requests – from a file of its own beside the answer's)
  const std::string sent = tmp + ".body";
  if (!request.body.empty()) {
    FILE* f = std::fopen(sent.c_str(), "wb");
    if (!f) return res;
    const bool ok = std::fwrite(request.body.data(), 1, request.body.size(), f) == request.body.size();
    std::fclose(f);
    if (!ok) {
      std::remove(sent.c_str());
      return res;
    }
    cmd += std::string(" --data-binary ") + q + "@" + sent + q;
  }
  for (const auto& h : request.headers) {
    // (only what a header may hold: nothing that could end the quoting)
    std::string v = h.first + ": " + h.second;
    bool plain = true;
    for (char c : v)
      if (c == '\'' || c == '"' || c == '%' || c == '\\' || c == '\n' || c == '\r') plain = false;
    if (plain) cmd += std::string(" -H ") + q + v + q;
  }
  std::string url = request.url;
  for (char c : url)
    if (c == '\'' || c == '"' || c == '\\' || c == ' ' || c == '\n') return res;
  cmd += std::string(" ") + q + url + q + quiet;
  if (FILE* p = popen(cmd.c_str(), "r")) {
    char buf[256] = {0};
    if (std::fgets(buf, sizeof buf, p)) {
      res.status = std::atoi(buf);
      const char* sp = std::strchr(buf, ' ');
      if (sp) res.contentType = sp + 1;
    }
    pclose(p);
  }
  if (res.status > 0) fileSystemRead(tmp, res.body);
  std::remove(tmp.c_str());
  if (!request.body.empty()) std::remove(sent.c_str());
  return res;
}

/** hand a request to the network's threads (at most four of them); `done` runs in pump() with the answer */
static void askNetwork(Request request, std::function<void(Response)> done) {
  Net& n = net();
  request.progress = nullptr;   // (what it holds belongs to this thread: told in `done` instead)
  std::lock_guard<std::mutex> lock(n.m);
  const long page = n.page;
  n.jobs.emplace_back(std::move(request), [page, done = std::move(done)](Response res) mutable {
    // (an answer to an old page – forgetPage() since – is not given to it; see there)
    if (page != net().page) {
      forgotten().push_back([done = std::move(done), res = std::move(res)]() mutable {});
      return;
    }
    done(std::move(res));
  });
  n.busy++;
  if (n.threads < 4 && n.threads < n.busy) {
    n.threads++;
    std::thread([&n] {
      for (;;) {
        std::pair<Request, std::function<void(Response)>> job;
        {
          std::unique_lock<std::mutex> lock(n.m);
          n.wake.wait(lock, [&n] { return !n.jobs.empty(); });
          job = std::move(n.jobs.front());
          n.jobs.pop_front();
        }
        native::NetworkFetch fn;
        {
          std::lock_guard<std::mutex> lock(n.m);
          fn = n.fetch;
        }
#if defined(_WIN32)
        // (2.4, lane w: Windows asks WinHTTP – net_windows.cpp)
        Response res = fn ? fn(job.first) : native::winhttpFetch(job.first);
#else
        Response res = fn ? fn(job.first) : curlFetch(job.first);
#endif
        std::lock_guard<std::mutex> lock(n.m);
        n.answered.push_back([done = std::move(job.second), res = std::move(res)]() mutable { done(std::move(res)); });
      }
    }).detach();
  }
  n.wake.notify_one();
}

Task<Response> fetch(Request request) {
  Resolver<Response> r;
  Host& h = host();
  // the folder the address is mounted on (the longest prefix)
  const std::pair<std::string, std::string>* best = nullptr;
  for (const auto& m : h.mounts)
    if (request.url.compare(0, m.first.size(), m.first) == 0 && (!best || m.first.size() > best->first.size())) best = &m;
  Response res;
  if (best && request.method == "GET") {
    std::string rest = request.url.substr(best->first.size());
    size_t q = rest.find_first_of("?#");
    if (q != std::string::npos) rest = rest.substr(0, q);
    std::string path = best->second;
    if (!path.empty() && path.back() != '/' && !rest.empty() && rest.front() != '/') path += '/';
    path += rest;
    if (path.compare(0, 7, "http://") == 0 || path.compare(0, 8, "https://") == 0) {
      // (a folder on the network: the address beside it, its query and all)
      if (!h.network) res.status = 0;
      else {
        Request there = request;
        there.url = best->second;
        const std::string after = request.url.substr(best->first.size());
        if (!there.url.empty() && there.url.back() != '/' && !after.empty() && after.front() != '/') there.url += '/';
        there.url += after;
        Resolver<Response> r2 = r;
        auto progress = request.progress;
        askNetwork(std::move(there), [r2, progress](Response got) mutable {
          if (got.ok() && !got.body.empty()) native::bytesDownloaded += static_cast<double>(got.body.size());
          if (progress && got.ok()) progress(static_cast<double>(got.body.size()), static_cast<double>(got.body.size()));
          r2.resolve(std::move(got));
        });
        return r.task();
      }
    } else if (native::readFile(path, res.body)) {
      res.status = 200;
      double a = 0, b = 0;
      if (rangeOf(request, a, b) && a < static_cast<double>(res.body.size())) {
        size_t end = std::min(res.body.size(), static_cast<size_t>(b) + 1);
        res.body = Bytes(res.body.begin() + static_cast<long>(a), res.body.begin() + static_cast<long>(end));
        res.status = 206;
      }
      if (path.size() > 5 && path.compare(path.size() - 5, 5, ".json") == 0) res.contentType = "application/json";
    } else res.status = 404;
  } else if (!best && h.network && (request.url.compare(0, 8, "https://") == 0 || request.url.compare(0, 7, "http://") == 0)) {
    auto progress = request.progress;
    askNetwork(std::move(request), [r, progress](Response got) mutable {
      if (got.ok() && !got.body.empty()) native::bytesDownloaded += static_cast<double>(got.body.size());
      if (progress && got.ok()) progress(static_cast<double>(got.body.size()), static_cast<double>(got.body.size()));
      r.resolve(std::move(got));
    });
    return r.task();
  }
  auto progress = request.progress;
  // (the answer comes later, as in a browser: whoever asked goes on first)
  h.ready.push_back([r, res = std::move(res), progress]() mutable {
    if (progress && res.ok()) progress(static_cast<double>(res.body.size()), static_cast<double>(res.body.size()));
    r.resolve(std::move(res));
  });
  return r.task();
}

Task<Response> fetch(std::string url) {
  Request q;
  q.url = std::move(url);
  return fetch(std::move(q));
}

Storage& localStorage() { return local(); }
Storage& sessionStorage() {
  static MemoryStorage s;
  return s;
}

std::string locationSearch() { return host().search; }
std::string locationBase() { return "http://localhost/"; }
void replaceSearch(const std::string& search) { host().search = search; }
void backGuard(bool on) { native::backGuarded = on; }
void reload() {
  native::reloadCount++;
  if (native::reloadHook) native::reloadHook();
}
void openTab(const std::string& url) {
  native::openedTabs.push_back(url);
  if (native::openUrlHook && !url.empty()) native::openUrlHook(url);
}
void assign(const std::string& url) {
  native::assigned.push_back(url);
  if (native::openUrlHook && (url.rfind("https://", 0) == 0 || url.rfind("http://", 0) == 0)) native::openUrlHook(url);
}
void copyText(const std::string& text) {
  native::clipboard = text;
  if (native::copyHook) native::copyHook(text);
}
Task<std::optional<std::string>> pasteText() {
  // (2.6, lane t)
  std::optional<std::string> text = native::pasteHook ? native::pasteHook() : native::clipboard;
  co_await sleep(0);
  co_return text;
}
bool saveFile(const std::string& name, const std::string& mime, const Bytes& bytes) {
  native::savedFiles.push_back(native::SavedFile{name, mime, bytes});
  const char* dir = std::getenv("FS_SAVE_DIR");
  // (2.5, G5: the app's own way – the system's dialog, the device's Downloads)
  if ((!dir || !*dir) && native::saveHook) return native::saveHook(native::savedFiles.back());
  if (!dir || !*dir) return true;
  // (only the file's own name: nothing a name could say leads out of the folder)
  std::string plain;
  for (char c : name) plain += (c == '/' || c == '\\') ? '_' : c;
  FILE* f = std::fopen((std::string(dir) + "/" + plain).c_str(), "wb");
  if (!f) return false;
  const bool ok = bytes.empty() || std::fwrite(bytes.data(), 1, bytes.size(), f) == bytes.size();
  std::fclose(f);
  return ok;
}

bool canShareFiles() { return native::shareHook != nullptr; }

bool shareFile(const std::string& name, const std::string& mime, const Bytes& bytes) {
  if (!native::shareHook) return saveFile(name, mime, bytes);
  native::sharedFiles.push_back(native::SavedFile{name, mime, bytes});
  return native::shareHook(native::sharedFiles.back());
}

Task<std::optional<PickedFile>> pickFile(std::string accept) {
  co_await sleep(0);
  if (native::filesToPick.empty()) {
    // (2.3: the system's dialog where the app has one; else a path the environment names, once)
    if (native::pickHook) co_return co_await native::pickHook(accept);
    static bool picked = false;
    const char* path = std::getenv("FS_PICK_FILE");
    if (picked || !path || !*path) co_return std::nullopt;
    picked = true;
    PickedFile f;
    f.name = std::filesystem::path(path).filename().string();
    if (!fileSystemRead(path, f.bytes)) co_return std::nullopt;
    co_return f;
  }
  PickedFile f{native::filesToPick.front().first, std::move(native::filesToPick.front().second)};
  native::filesToPick.erase(native::filesToPick.begin());
  co_return f;
}

/** files of the machine as a page would have them chosen (pickFiles, dropFiles) */
static std::vector<ChosenFile> chosenOf(std::vector<std::pair<std::string, Bytes>> picked, int head, const std::string& whole) {
  std::vector<ChosenFile> out;
  const std::regex wholeRe(whole.empty() ? std::string("$^") : whole, std::regex::icase);
  for (auto& [name, bytes] : picked) {
    ChosenFile f;
    f.name = name;
    const std::string lower = toLowerAscii(name);
    f.type = endsWith(lower, ".png") ? "image/png" : endsWith(lower, ".webp") ? "image/webp" : endsWith(lower, ".avif") ? "image/avif"
             : (endsWith(lower, ".jpg") || endsWith(lower, ".jpeg")) ? "image/jpeg" : endsWith(lower, ".json") ? "application/json"
             : endsWith(lower, ".csv") ? "text/csv" : "";
    f.size = static_cast<double>(bytes.size());
    // (the address: the file itself, as a data: address – what loadImage takes natively)
    static const char* const A = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string b64;
    for (size_t i = 0; i < bytes.size(); i += 3) {
      const uint32_t v = (uint32_t(bytes[i]) << 16) | (i + 1 < bytes.size() ? uint32_t(bytes[i + 1]) << 8 : 0) | (i + 2 < bytes.size() ? uint32_t(bytes[i + 2]) : 0);
      b64 += A[(v >> 18) & 63];
      b64 += A[(v >> 12) & 63];
      b64 += i + 1 < bytes.size() ? A[(v >> 6) & 63] : '=';
      b64 += i + 2 < bytes.size() ? A[v & 63] : '=';
    }
    f.url = "data:" + (f.type.empty() ? std::string("application/octet-stream") : f.type) + ";base64," + b64;
    native::chosenFiles[f.url] = bytes;
    const bool all = std::regex_search(name, wholeRe) && bytes.size() < 30e6;
    if (!all && bytes.size() > static_cast<size_t>(std::max(0, head))) bytes.resize(static_cast<size_t>(std::max(0, head)));
    f.bytes = std::move(bytes);
    out.push_back(std::move(f));
  }
  return out;
}

Task<std::vector<ChosenFile>> pickFiles(std::string accept, bool folder, int head, std::string whole) {
  (void)folder;
  std::vector<std::pair<std::string, Bytes>> picked;
  if (!native::filesToPick.empty()) picked.swap(native::filesToPick);
  else if (std::optional<PickedFile> one = co_await pickFile(accept)) picked.emplace_back(std::move(one->name), std::move(one->bytes));
  else co_await sleep(0);
  co_return chosenOf(std::move(picked), head, whole);
}

namespace {
struct PendingDrop {
  int head = 0;
  std::string whole;
  Resolver<std::optional<std::vector<ChosenFile>>> done;
};
std::map<int, PendingDrop>& pendingDrops() {
  static std::map<int, PendingDrop> m;
  return m;
}
}  // namespace

Task<std::optional<std::vector<ChosenFile>>> dropFiles(int element, int head, std::string whole) {
  // (a drop still awaited there: it ends empty, this one takes its place)
  stopDrops(element);
  PendingDrop& d = pendingDrops()[element];
  d.head = head;
  d.whole = std::move(whole);
  d.done = Resolver<std::optional<std::vector<ChosenFile>>>();
  Task<std::optional<std::vector<ChosenFile>>> t = d.done.task();
  co_return co_await t;
}

void stopDrops(int element) {
  auto it = pendingDrops().find(element);
  if (it == pendingDrops().end()) return;
  Resolver<std::optional<std::vector<ChosenFile>>> r = it->second.done;
  pendingDrops().erase(it);
  r.resolve(std::nullopt);
}

bool native::dropOn(int element, std::vector<std::pair<std::string, Bytes>> files) {
  auto it = pendingDrops().find(element);
  if (it == pendingDrops().end()) return false;
  Resolver<std::optional<std::vector<ChosenFile>>> r = it->second.done;
  const int head = it->second.head;
  const std::string whole = it->second.whole;
  pendingDrops().erase(it);
  r.resolve(chosenOf(std::move(files), head, whole));
  return true;
}

Task<std::optional<Bytes>> readChosen(std::string url, double offset, double length) {
  co_await sleep(0);
  auto it = native::chosenFiles.find(url);
  if (it == native::chosenFiles.end()) co_return std::nullopt;
  const Bytes& b = it->second;
  const size_t from = static_cast<size_t>(std::clamp(offset, 0.0, static_cast<double>(b.size())));
  const size_t to = static_cast<size_t>(std::clamp(offset + length, static_cast<double>(from), static_cast<double>(b.size())));
  co_return Bytes(b.begin() + static_cast<long>(from), b.begin() + static_cast<long>(to));
}

Task<std::optional<StorageRoom>> storageEstimate() {
  co_await sleep(0);
  co_return native::storageRoom;
}

void persistStorage() {}

// --- 2.3 (editor B4): the store for large files – a folder, or memory ---
namespace {

class NativeBlobs : public Blobs {
 public:
  std::string dir;
  std::map<std::string, Bytes> memory;

  /** the file of a key: its bytes as hex where they are not plain letters, digits, '-', '_', '.' ('/' → a folder) */
  std::string pathOf(const std::string& key) const {
    std::string p;
    for (char c : key) {
      if (std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' || (c == '.' && !p.empty() && p.back() != '/')) p += c;
      else if (c == '/') p += '/';
      else {
        char hex[4];
        std::snprintf(hex, sizeof hex, "%%%02x", static_cast<unsigned char>(c));
        p += hex;
      }
    }
    return dir + "/" + p;
  }
  Task<std::optional<Bytes>> get(std::string key) override {
    if (dir.empty()) {
      auto it = memory.find(key);
      co_return it == memory.end() ? std::nullopt : std::optional<Bytes>(it->second);
    }
    Bytes b;
    if (!fileSystemRead(pathOf(key), b)) co_return std::nullopt;
    co_return b;
  }
  Task<bool> put(std::string key, Bytes bytes) override {
    if (dir.empty()) {
      memory[key] = std::move(bytes);
      co_return true;
    }
    const std::string p = pathOf(key);
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(p).parent_path(), ec);
    const std::string tmp = p + ".part";
    FILE* f = std::fopen(tmp.c_str(), "wb");
    if (!f) co_return false;
    const bool ok = bytes.empty() || std::fwrite(bytes.data(), 1, bytes.size(), f) == bytes.size();
    std::fclose(f);
    if (!ok) co_return false;
    std::filesystem::rename(tmp, p, ec);
    co_return !ec;
  }
  Task<bool> remove(std::string key) override {
    if (dir.empty()) co_return memory.erase(key) > 0;
    std::error_code ec;
    co_return std::filesystem::remove(pathOf(key), ec);
  }
  Task<std::vector<std::string>> keys(std::string prefix) override {
    std::vector<std::string> out;
    if (dir.empty()) {
      for (const auto& [k, v] : memory)
        if (k.rfind(prefix, 0) == 0) out.push_back(k);
      co_return out;
    }
    std::error_code ec;
    if (!std::filesystem::is_directory(dir, ec)) co_return out;
    for (auto it = std::filesystem::recursive_directory_iterator(dir, ec); !ec && it != std::filesystem::recursive_directory_iterator(); it.increment(ec)) {
      if (!it->is_regular_file()) continue;
      std::string rel = std::filesystem::relative(it->path(), dir, ec).generic_string();
      if (rel.size() > 5 && rel.ends_with(".part")) continue;
      // (the hex of pathOf back)
      std::string key;
      for (size_t i = 0; i < rel.size(); i++) {
        if (rel[i] == '%' && i + 2 < rel.size()) {
          key += static_cast<char>(std::strtol(rel.substr(i + 1, 2).c_str(), nullptr, 16));
          i += 2;
        } else key += rel[i];
      }
      if (key.rfind(prefix, 0) == 0) out.push_back(key);
    }
    std::sort(out.begin(), out.end());
    co_return out;
  }
};

NativeBlobs& nativeBlobs() {
  static auto* b = new NativeBlobs();
  return *b;
}

}  // namespace

Blobs& blobs() { return nativeBlobs(); }

std::vector<std::string> languages() { return host().langs; }
bool matchMedia(const std::string& query) {
  if (query.find("pointer: coarse") != std::string::npos) return host().coarse;
  return false;
}
int hardwareConcurrency() { return 8; }
double deviceMemory() { return 8; }
double devicePixelRatio() { return host().pixelRatio; }
int innerWidth() { return host().width; }
int innerHeight() { return host().height; }
void vibrate(double) {}
bool online() { return true; }
std::vector<Gamepad> gamepads() { return {}; }

// (WebHID is the browser's: this machine has none of it – no devices, no reports)
bool hidAvailable() { return false; }
Task<std::vector<HidDevice>> hidDevices() { co_return std::vector<HidDevice>{}; }
Task<std::vector<HidDevice>> hidRequest() { co_return std::vector<HidDevice>{}; }
Task<bool> hidOpen(int) { co_return false; }
void hidClose() {}
Task<std::string> hidDescriptor() { co_return std::string(); }
std::vector<uint8_t> hidTakeReport() { return {}; }

namespace native {

void mount(const std::string& prefix, const std::string& dir) { host().mounts.emplace_back(prefix, dir); }
void unmountAll() { host().mounts.clear(); }
void unmount(const std::string& prefix) {
  auto& m = host().mounts;
  m.erase(std::remove_if(m.begin(), m.end(), [&prefix](const auto& e) { return e.first == prefix; }), m.end());
}
void useNetwork(bool on) { host().network = on; }
void setNetwork(NetworkFetch fetch) {
  Net& n = net();
  std::lock_guard<std::mutex> lock(n.m);
  n.fetch = std::move(fetch);
}
void setFileReader(FileReader reader) { host().reader = std::move(reader); }
bool readFile(const std::string& path, Bytes& out) {
  const FileReader& reader = host().reader;
  return reader ? reader(path, out) : fileSystemRead(path, out);
}
void keepLocalStorage(const std::string& file) { local().keep(file); }
void keepBlobs(const std::string& dir) {
  nativeBlobs().dir = dir;
  if (!dir.empty()) {
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
  }
}
void flushLocalStorage() { local().flush(); }
void setSearch(const std::string& search) { host().search = search; }
void manualClock(bool on, double date) {
  Host& h = host();
  h.manual = on;
  h.manualNow = 0;
  h.manualDate = date;
}
void advance(double ms) {
  Host& h = host();
  if (!h.manual) {
    // (the real clock cannot be pushed: from here on it is driven by hand, starting at now)
    h.manualNow = nowMs();
    h.manualDate = dateMs() - h.manualNow;
    h.manual = true;
  }
  h.manualNow += ms;
}
void setLanguages(const std::vector<std::string>& langs) { host().langs = langs; }
void setCoarsePointer(bool on) { host().coarse = on; }
void setViewport(int width, int height, double pixelRatio) {
  Host& h = host();
  h.width = width;
  h.height = height;
  h.pixelRatio = pixelRatio;
}

int pump() {
  Host& h = host();
  int ran = 0;
  // the network's answers that have come
  {
    Net& n = net();
    std::deque<std::function<void()>> came;
    {
      std::lock_guard<std::mutex> lock(n.m);
      came.swap(n.answered);
      n.busy -= static_cast<int>(came.size());
    }
    for (auto& fn : came) {
      fn();
      ran++;
    }
  }
  local().flushSoon();
  // what is ready now (not what these add: that is the next round's)
  size_t n = h.ready.size();
  for (size_t i = 0; i < n && !h.ready.empty(); i++) {
    auto fn = std::move(h.ready.front());
    h.ready.pop_front();
    fn();
    ran++;
  }
  // the timers whose time has come, in the order they were set for
  double now = nowMs();
  for (;;) {
    int pick = -1;
    for (size_t i = 0; i < h.timers.size(); i++) {
      if (h.timers[i].at > now) continue;
      if (pick < 0 || h.timers[i].at < h.timers[pick].at || (h.timers[i].at == h.timers[pick].at && h.timers[i].seq < h.timers[pick].seq)) pick = static_cast<int>(i);
    }
    if (pick < 0) break;
    auto fn = std::move(h.timers[pick].fn);
    h.timers.erase(h.timers.begin() + pick);
    fn();
    ran++;
  }
  return ran;
}

void drain() {
  while (pump() > 0) {
  }
}

void post(std::function<void()> fn) {
  Net& n = net();
  std::lock_guard<std::mutex> lock(n.m);
  const long page = n.page;
  n.busy++;
  n.answered.push_back([page, fn = std::move(fn)]() mutable {
    if (page == net().page) fn();
    else forgotten().push_back(std::move(fn));
  });
}

long beginBackground() {
  Net& n = net();
  std::lock_guard<std::mutex> lock(n.m);
  n.busy++;
  return n.page;
}

void finishBackground(long page, std::function<void()> fn) {
  Net& n = net();
  std::lock_guard<std::mutex> lock(n.m);
  n.answered.push_back([page, fn = std::move(fn)]() mutable {
    if (page == net().page) fn();
    else forgotten().push_back(std::move(fn));
  });
}

int networkBusy() {
  Net& n = net();
  std::lock_guard<std::mutex> lock(n.m);
  return n.busy;
}

int pending() { return static_cast<int>(host().ready.size() + host().timers.size()) + networkBusy(); }

void forgetFramesAndObservers(std::vector<std::function<void()>>& into);   // (maps_native.cpp)

void forgetPage() {
  Host& h = host();
  std::vector<std::function<void()>>& kept = forgotten();
  for (auto& fn : h.ready) kept.push_back(std::move(fn));
  h.ready.clear();
  for (Timer& t : h.timers) kept.push_back(std::move(t.fn));
  h.timers.clear();
  {
    Net& n = net();
    std::lock_guard<std::mutex> lock(n.m);
    n.page++;
    // (asked, not yet fetched: not fetched at all; fetched: not given)
    for (auto& job : n.jobs) kept.push_back([done = std::move(job.second)] {});
    n.busy -= static_cast<int>(n.jobs.size() + n.answered.size());
    n.jobs.clear();
    for (auto& fn : n.answered) kept.push_back(std::move(fn));
    n.answered.clear();
  }
  forgetFramesAndObservers(kept);
}

}  // namespace native
}  // namespace fs::plat
