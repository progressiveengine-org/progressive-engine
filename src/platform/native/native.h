// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The native host (tests, tools, pictures without a browser): what a test or a
 * tool sets up and drives by hand.
 */
#pragma once

#include <chrono>
#include <map>
#include <optional>
#include <functional>
#include <stdexcept>
#include <thread>
#include <string>
#include <vector>

#include "core/task.h"
#include "platform/plat.h"

namespace fs::plat::native {

/**
 * Addresses that begin with `prefix` are read from the folder `dir` (the rest of
 * the address is the path below it).  The longest matching prefix wins; an
 * address nothing is mounted for answers with status 0.  A file `x.gz` is served
 * as it is (the game gunzips what it asks for by that name).
 */
void mount(const std::string& prefix, const std::string& dir);
/** 2.4: take back the folders mounted as this address (the others stay) */
void unmount(const std::string& prefix);
void unmountAll();
/**
 * Addresses that nothing is mounted for are fetched from the real network (with the `curl`
 * program) – for the tools that look at the published maps; off by default, and never on in a test.
 * A folder mounted as an address (`mount(prefix, "https://…/")`) is fetched from there over the
 * network too (when it is on).  The network is asked on threads of its own: the answer comes at a
 * later pump(), and the loop goes on meanwhile.
 */
void useNetwork(bool on);
/** what asks the network (run on a worker thread; unset: the `curl` program – Android sets its own) */
using NetworkFetch = std::function<Response(const Request& request)>;
void setNetwork(NetworkFetch fetch);

/**
 * How a file is read (mounted folders, the canvas's fonts).  Unset: from the file system.  The SDL
 * host on Android reads its APK's assets this way (a relative path is an asset there).
 */
using FileReader = std::function<bool(const std::string& path, Bytes& out)>;
void setFileReader(FileReader reader);
/** read a file as the host does (the reader above, or the file system) */
bool readFile(const std::string& path, Bytes& out);

/**
 * Keep localStorage in this file: what it holds is read now, and written back a moment after it
 * changed (and at flushLocalStorage()).  Not called: localStorage lives in memory only.
 */
void keepLocalStorage(const std::string& file);
/** write localStorage to its file now, if it changed since it was last written */
void flushLocalStorage();
/** what locationSearch() answers ("?start=free") */
void setSearch(const std::string& search);
/** the clock: `true` – nowMs()/dateMs() only move when advance() is called (tests); false – the real clock */
void manualClock(bool on, double dateMs = 1767268800000.0);
void advance(double ms);
/** what languages() and matchMedia("(pointer: coarse)") answer */
void setLanguages(const std::vector<std::string>& langs);
void setCoarsePointer(bool on);
void setViewport(int width, int height, double pixelRatio = 1);

/**
 * Run what is due: answers of fetch(), timers whose time has come, soon().
 * Returns how many things were run (0: nothing is waiting but timers of the future).
 */
int pump();
/** pump() until nothing is due any more (timers of the future stay) */
void drain();
/** how many answers and timers are still waiting (also those of the future, and the network's) */
int pending();

/**
 * A new page in the same process (2.2.3: the SDL host's game made again – Android makes its activity
 * anew when the screen turns, the program's main runs a second time): what the old page left
 * waiting – timers, soon(), answers of fetch() (also those still on the network), animation
 * frames, observers – is dropped and never run.  It would run into the old game, which is gone.
 * (Not destroyed either: what it holds may reach the old page's objects as it goes – it is kept
 * aside, a little memory once a restart.)  dom::native::reset() empties the page itself.
 */
void forgetPage();

/** how many requests the network's threads are still busy with */
int networkBusy();

/**
 * 2.4 (lane m): hand `fn` from another thread to the game's: it runs at a later pump() (the native
 * WebSocket's events come this way).  Dropped, never run, when the page is forgotten meanwhile.
 */
void post(std::function<void()> fn);

/**
 * Registers a background ThreadPool job whose completion must be delivered in pump():
 * `beginBackground()` increments the busy counter upfront (so `wait()` waits for completion),
 * and `finishBackground(page, fn)` enqueues the main-thread callback without double-counting.
 */
long beginBackground();
void finishBackground(long page, std::function<void()> fn);

/** Run the host until the task has finished, and hand back its value. */
template <class T>
T wait(Task<T> task) {
  while (!task.done()) {
    if (pump() == 0 && !task.done()) {
      if (pending() == 0) throw std::runtime_error("plat::native::wait: the task waits for something that never comes");
      if (networkBusy() > 0) std::this_thread::sleep_for(std::chrono::milliseconds(2));   // (the network answers in its own time)
      else advance(1);   // (only timers of the future are left: let time pass)
    }
  }
  if constexpr (!std::is_void_v<T>) return task.get();
}

/** what window.confirm answers on this machine (OK unless a test says otherwise), and the questions asked */
inline bool confirmAnswer = true;
inline std::vector<std::string> confirmed;
/** optional native confirm dialog hook (SDL desktop message box); null: confirmAnswer */
inline std::function<bool(const std::string&)> confirmHook;
/** optional in-process page reload hook (SDL/Android host restarts Game cleanly); null: no-op */
inline std::function<void()> reloadHook;
inline int reloadCount = 0;
/** optional external URL opener hook (Android ACTION_VIEW Intent / desktop SDL_OpenURL) */
inline std::function<void(const std::string&)> openUrlHook;
inline std::vector<std::string> openedTabs;
/** optional system clipboard writer hook (SDL_SetClipboardText) */
inline std::function<void(const std::string&)> copyHook;
/** 2.2.2: the back button is guarded (the browser's history, plat::backGuard) */
inline bool backGuarded = false;
/** 2.2: what plat::saveFile handed to the user so far */
struct SavedFile {
  std::string name;
  std::string mime;
  Bytes bytes;
};
inline std::vector<SavedFile> savedFiles;
/**
 * 2.5 (G5): how a file is handed to the user when FS_SAVE_DIR names no folder (the SDL app: the system's save dialog on
 * the desktop, the Downloads of an Android device; null: only remembered in savedFiles)
 */
inline std::function<bool(const SavedFile&)> saveHook;
/** 2.6 (lane t): the clipboard's text for plat::pasteText – the apps' own way (the system's clipboard); null: what tests put into `clipboard` */
inline std::function<std::optional<std::string>()> pasteHook;
inline std::optional<std::string> clipboard;
/** 2.5 (G5): how a file is handed to another app (the Android app: the share sheet; null: plat::canShareFiles is false) */
inline std::function<bool(const SavedFile&)> shareHook;
/** 2.5: what plat::shareFile handed on so far */
inline std::vector<SavedFile> sharedFiles;
/** 2.2: what plat::pickFile "chooses" next (name, bytes) – none left: nothing is chosen */
inline std::vector<std::pair<std::string, Bytes>> filesToPick;
/** 2.3: how a file is chosen when none is queued (the SDL app sets the system's dialog; null: FS_PICK_FILE) */
inline std::function<Task<std::optional<PickedFile>>(std::string accept)> pickHook;
/** 2.4: where plat::assign sent the page */
inline std::vector<std::string> assigned;
/** 2.4: the files plat::pickFiles chose, by their address (plat::readChosen reads them) */
inline std::map<std::string, Bytes> chosenFiles;
/**
 * 2.4 (lane p): files dropped onto an element (by its handle), as a desktop browser's drag and drop – what
 * plat::dropFiles waits for there gets them (name, bytes).  False: nothing waits for a drop there.
 */
bool dropOn(int element, std::vector<std::pair<std::string, Bytes>> files);
/** 2.4: what plat::storageEstimate answers (none: the device does not say) */
inline std::optional<StorageRoom> storageRoom;
/** 2.3: plat::blobs() keeps its files in this folder from now on (made if it is not there; '' in memory) */
void keepBlobs(const std::string& dir);
/** what downloaded() says (bytes; a test sets it) */
inline double bytesDownloaded = 0;

}  // namespace fs::plat::native
