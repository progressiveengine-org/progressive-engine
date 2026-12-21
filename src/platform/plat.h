// SPDX-License-Identifier: AGPL-3.0-only
/**
 * What the host gives the game besides the page (dom.h), drawing (canvas.h, the
 * engine) and sound (audio.h): the clock, files over the network, a small store
 * that survives a reload, the address of the page, what kind of device this is.
 *
 * Two hosts implement it: the browser (platform/web) and this machine
 * (platform/native: files from disk, a store in memory, a clock that can be set –
 * for tests and tools).  The game never calls a browser API directly.
 */
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "core/date.h"
#include "core/task.h"

namespace fs {

using Bytes = std::vector<uint8_t>;

namespace plat {

// --- the clock ---------------------------------------------------------------

/** performance.now(): milliseconds since the page was opened */
double nowMs();
/** window.confirm(text): a question the player answers with OK (true) or Cancel */
bool confirm(const std::string& text);
/** Date.now(): milliseconds since 1970 (UTC) */
double dateMs();
/** minutes the local time is behind UTC at that moment (`new Date(ms).getTimezoneOffset()`: -60 in a German winter) */
double timezoneOffsetMin(double ms);
/** the calendar fields of a moment in the device's local time (`new Date(ms).getHours()` …) */
DateFields localFields(double ms);
/** setTimeout(fn, ms) */
void setTimeout(std::function<void()> fn, double ms);
/** `await new Promise(r => setTimeout(r, ms))` */
Task<void> sleep(double ms);
/** queueMicrotask(fn) / `await Promise.resolve()`: soon, after what is running now */
void soon(std::function<void()> fn);

// --- the console -------------------------------------------------------------

void log(const std::string& text);
void warn(const std::string& text);
void error(const std::string& text);

// --- files over the network ---------------------------------------------------

struct Response {
  /** the HTTP status; 0: there was no answer at all (no connection, refused) */
  int status = 0;
  Bytes body;
  /** the Content-Type header ('' when the server sent none) */
  std::string contentType;
  bool ok() const { return status >= 200 && status < 300; }
  std::string text() const { return std::string(body.begin(), body.end()); }
};

struct Request {
  std::string url;
  std::string method = "GET";
  std::vector<std::pair<std::string, std::string>> headers;
  Bytes body;
  /** fetch's `cache` ('no-store', 'no-cache' …; '': the browser's default) */
  std::string cache;
  /** called while the answer arrives: bytes so far, and of how many (-1: the server did not say) */
  std::function<void(double got, double total)> progress;
  /** 2.4 (the reality view): `credentials: 'omit', referrerPolicy: 'no-referrer'` – the server learns the address asked for and nothing else */
  bool anonymous = false;
  /** Optional per-request network abort timeout in milliseconds (0 = default / none). */
  double timeoutMs = 0;
};

/** fetch(url) and `await response.arrayBuffer()` in one: never throws, see Response::status */
Task<Response> fetch(Request request);
Task<Response> fetch(std::string url);
/**
 * (the port's, 2.1.3) An answer that is asked for and does not come within `ms` counts as none (status 0, as a
 * refused connection) – the request may still finish later, unheard.  A fetch has no limit of its own: one that
 * hangs held the loading of the surroundings for ever.
 */
Task<Response> within(Task<Response> asked, double ms);

/** gunzip (the map's files are stored gzipped); empty when the bytes are not gzip */
Bytes gunzip(const Bytes& gz);
/** is it gzip (the magic number)? */
inline bool isGzip(const Bytes& b) { return b.size() > 2 && b[0] == 0x1f && b[1] == 0x8b; }

// --- the store that survives a reload ------------------------------------------

class Storage {
 public:
  virtual ~Storage() = default;
  /** localStorage.getItem (nullopt: nothing stored under the key) */
  virtual std::optional<std::string> getItem(const std::string& key) = 0;
  /** localStorage.setItem; false: it could not be stored (the store is full or shut) */
  virtual bool setItem(const std::string& key, const std::string& value) = 0;
  virtual void removeItem(const std::string& key) = 0;
};
Storage& localStorage();
Storage& sessionStorage();

// --- the page's address ---------------------------------------------------------

/** location.search ("?start=free&lang=de", or "") */
std::string locationSearch();
/** location.href without the query and the fragment, ending in "/" or the file's name */
std::string locationBase();
/** history.replaceState: the address bar shows this query from now on ("" or "?a=b") */
void replaceSearch(const std::string& search);
void reload();
/**
 * (2.2.2) The browser's back button: while on, a step back asks the game first – the drive's
 * "Leave?" question – instead of leaving the page, and leaving the drive turns it off again.
 * A host without a history (the apps: the system's back) does nothing.
 */
void backGuard(bool on);
/** 2.4 (the version picker): location.assign(url) – this page goes there (natively: noted in plat::native::assigned) */
void assign(const std::string& url);
/** window.open(url, '_blank', 'noopener') */
void openTab(const std::string& url);
/** navigator.clipboard.writeText */
void copyText(const std::string& text);
/**
 * 2.6 (lane t): navigator.clipboard.readText – the text the clipboard holds (the browser may ask the player first;
 * the apps: the system's clipboard).  None: there is no text, the player said no, or this host cannot read it.
 */
Task<std::optional<std::string>> pasteText();
/**
 * 2.2: hand a file to the user, as a web site does for a download (a Blob behind a link with `download`).
 * Natively the file is written into the folder FS_SAVE_DIR names (if it is set) and remembered
 * (plat::native::savedFiles).  False: it could not be done.
 */
bool saveFile(const std::string& name, const std::string& mime, const Bytes& bytes);
/**
 * 2.5 (G5): may a file be handed to another app of the device (the system's share sheet: a phone's browser with
 * `navigator.canShare({files})`, the Android app)?  False: shareFile saves it instead (the desktop).
 */
bool canShareFiles();
/**
 * 2.5 (G5): hand a file to another app (`navigator.share({files})`; the Android app: the share sheet, ACTION_SEND) –
 * where that is not possible, it is saved as saveFile does.  Only from a tap or a click.  False: neither could be done.
 */
bool shareFile(const std::string& name, const std::string& mime, const Bytes& bytes);
/** A file the user chose. */
struct PickedFile {
  std::string name;
  Bytes bytes;
};
/**
 * 2.2: let the user choose a file of the device (an `<input type="file">` clicked for them – so only from a
 * tap or a click); `accept` as that element's attribute (".fspatch,.json").  None: nothing was chosen.
 * Natively: the next of plat::native::filesToPick; else what plat::native::pickHook chooses (the SDL app: the system's
 * file dialog); else the file the environment's FS_PICK_FILE names (a path) – once.
 */
Task<std::optional<PickedFile>> pickFile(std::string accept);
/** 2.4 (the reality view): one of the files the user chose at once */
struct ChosenFile {
  /** its name – with the folders below the one chosen, when a folder was chosen (webkitRelativePath) */
  std::string name;
  /** its MIME type ('' when the device does not know) */
  std::string type;
  /** its size in bytes */
  double size = 0;
  /** the whole file where `whole` (a regular expression, case ignored) matches its name and it has less than 30 MB;
   *  else its first `head` bytes */
  Bytes bytes;
  /** an address the page shows it by while it is open (URL.createObjectURL; natively a data: address) */
  std::string url;
};
/**
 * 2.4: let the user choose several files – or, with `folder`, a folder and all in it (`<input type="file" multiple
 * [webkitdirectory]>`, from a tap or a click).  Big pictures stay where they are: only their first bytes come over,
 * and an address to show them by.  Nothing chosen: none.  Natively: all of plat::native::filesToPick; else one file
 * as pickFile has it.
 */
Task<std::vector<ChosenFile>> pickFiles(std::string accept, bool folder, int head, std::string whole);
/**
 * 2.4 (map packs): `length` bytes of a chosen file from `offset` on (`file.slice(…).arrayBuffer()`) – by its `url`.
 * Fewer at its end; none when there is no such file (any more) or it cannot be read.
 */
Task<std::optional<Bytes>> readChosen(std::string url, double offset, double length);
/**
 * 2.4 (lane p, the reality view): the next files dropped onto the element `element` (dom::El::handle()) –
 * a desktop browser's drag and drop; a dropped folder brings all in it.  As pickFiles: their first `head`
 * bytes, or the whole file where `whole` matches its name.  None: the waiting was ended (stopDrops), or
 * the host takes no drops.  The element accepts drops from the first call on.  Natively: what
 * plat::native::dropOn hands over.
 */
Task<std::optional<std::vector<ChosenFile>>> dropFiles(int element, int head, std::string whole);
/** End the waiting of dropFiles on that element (its task ends with none). */
void stopDrops(int element);
/** 2.4 (map packs): `navigator.storage.estimate()` – how much this site keeps in the device, and may keep (bytes); none: not said */
struct StorageRoom {
  double usage = 0;
  double quota = 0;
};
Task<std::optional<StorageRoom>> storageEstimate();
/** 2.4: `navigator.storage.persist()` – ask the browser to keep what is stored even when it is short of space */
void persistStorage();

// --- 2.3 (editor B4): a store for large files ------------------------------------
/**
 * Named byte blobs that survive a reload – what does not fit localStorage (a few megabytes for everything): the
 * world editor's imported models and pictures (docs/EDITOR.md 4.11).  IndexedDB in the browser; natively files in
 * the folder `native::keepBlobs` names (the app's own), else kept in memory (tests).  Keys are plain names with
 * '/' ("ed/assets/<sha256>").  Every call answers later: the browser's store is asynchronous.
 */
class Blobs {
 public:
  virtual ~Blobs() = default;
  /** the bytes under the key (none: nothing is stored there) */
  virtual Task<std::optional<Bytes>> get(std::string key) = 0;
  /** false: they could not be stored (the store is full or shut) */
  virtual Task<bool> put(std::string key, Bytes bytes) = 0;
  virtual Task<bool> remove(std::string key) = 0;
  /** the keys that begin with `prefix` */
  virtual Task<std::vector<std::string>> keys(std::string prefix) = 0;
};
Blobs& blobs();

// --- the device ------------------------------------------------------------------

/** navigator.languages (e.g. "de-DE", "de", "en") */
std::vector<std::string> languages();
/** matchMedia(query).matches, e.g. "(pointer: coarse)" */
bool matchMedia(const std::string& query);
/** navigator.hardwareConcurrency (8 when the browser does not say) */
int hardwareConcurrency();
/** navigator.deviceMemory in GB (8 when the browser does not say) */
double deviceMemory();
double devicePixelRatio();
/** window.innerWidth / innerHeight (CSS pixels) */
int innerWidth();
int innerHeight();
/** navigator.vibrate(ms) */
void vibrate(double ms);
/** navigator.onLine */
bool online();

/** One gamepad as navigator.getGamepads() has it (index: its slot). */
struct Gamepad {
  int index = 0;
  std::string id;
  std::vector<double> axes;
  /** how far each button is pressed (0 … 1) */
  std::vector<double> buttons;
};
std::vector<Gamepad> gamepads();

// ---------------------------------------------------------------------------
// WebHID (issue #4 item 1): joysticks the Gamepad API maps badly – a raw channel.
// The browser asks the player to choose a device (navigator.hid.requestDevice),
// reads its reports and hands the raw bytes to the C++ (platform/web/hid_web.cpp),
// which parses them by the device's report descriptor (hidreport.h).
// The native host has none of this: the functions answer "no device".
// ---------------------------------------------------------------------------

/** One HID device as the browser lists it (navigator.hid.getDevices). */
struct HidDevice {
  int index = 0;
  int vendorId = 0;
  int productId = 0;
  std::string name;
  bool opened = false;
};

/** Is the WebHID API there at all (navigator.hid)? */
bool hidAvailable();
/** The devices the browser already knows (and the ones the player chose earlier). */
Task<std::vector<HidDevice>> hidDevices();
/** Ask the player to choose a device (a user gesture; the browser asks for permission). */
Task<std::vector<HidDevice>> hidRequest();
/** Open the device with this index of the list and start reading its reports. */
Task<bool> hidOpen(int index);
/** Close it. */
void hidClose();
/** The report descriptor of the opened device, as text (a first look at a new device). */
Task<std::string> hidDescriptor();
/** The last report of the opened device: its bytes (may be empty).  Cleared by reading. */
std::vector<uint8_t> hidTakeReport();

}  // namespace plat

/** Bytes fetched since the page opened (browser resource timing / native test counter). */
double downloaded();

namespace plat {
inline double downloaded() { return ::fs::downloaded(); }
}  // namespace plat

}  // namespace fs
