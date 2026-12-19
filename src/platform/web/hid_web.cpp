// SPDX-License-Identifier: AGPL-3.0-only
/**
 * WebHID in the browser (platform/plat.h hid*): the raw channel beside the Gamepad
 * API for joysticks it maps badly (issue #4 item 1).
 *
 * The player chooses a device (navigator.hid.requestDevice, a user gesture), the
 * browser asks for permission, and its input reports arrive as bytes
 * (library_hid.js → _fsx_hid_report).  The bytes are kept for the game to read
 * (hidTakeReport); parsing them is the C++ side's job (hidreport.h: the device's
 * own report descriptor decides which byte is which).
 */
#include <cstdlib>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include <emscripten.h>

#include "core/task.h"
#include "platform/plat.h"

extern "C" {
int fsp_hid_available();
void fsp_hid_devices();
void fsp_hid_request();
void fsp_hid_open(int index);
void fsp_hid_close();
void fsp_hid_descriptor();
}

// (the file's own state, kept for the callbacks below and the functions above)
namespace hidstate {
std::unordered_map<int, fs::Resolver<std::vector<fs::plat::HidDevice>>> deviceAsks;
std::unordered_map<int, fs::Resolver<bool>> openAsks;
std::unordered_map<int, fs::Resolver<std::string>> descAsks;
std::vector<fs::plat::HidDevice> lastDevices;
std::vector<uint8_t> report;
int nextId = 0;
}  // namespace hidstate

namespace fs::plat {

namespace {

/** "index\tvendorId\tproductId\tname\topened\n" per line → the devices */
std::vector<HidDevice> parseDevices(const std::string& text) {
  std::vector<HidDevice> out;
  size_t at = 0;
  while (at < text.size()) {
    size_t nl = text.find('\n', at);
    if (nl == std::string::npos) nl = text.size();
    const std::string line = text.substr(at, nl - at);
    at = nl + 1;
    if (line.empty()) continue;
    std::vector<std::string> f;
    size_t p = 0;
    while (p <= line.size()) {
      size_t t = line.find('\t', p);
      if (t == std::string::npos) t = line.size();
      f.push_back(line.substr(p, t - p));
      p = t + 1;
    }
    if (f.size() < 5) continue;
    HidDevice d;
    d.index = std::atoi(f[0].c_str());
    d.vendorId = std::atoi(f[1].c_str());
    d.productId = std::atoi(f[2].c_str());
    d.name = f[3];
    d.opened = f[4] == "1";
    out.push_back(std::move(d));
  }
  return out;
}

/** the first ask that is still waiting (a list of devices may be asked once at a time) */
template <class T>
bool resolveFirst(std::unordered_map<int, fs::Resolver<T>>& asks, T value) {
  for (auto& [id, r] : asks) {
    if (!r.done()) {
      r.resolve(std::move(value));
      return true;
    }
  }
  return false;
}

}  // namespace

bool hidAvailable() { return fsp_hid_available() != 0; }

Task<std::vector<HidDevice>> hidDevices() {
  if (!hidAvailable()) co_return std::vector<HidDevice>{};
  const int id = hidstate::nextId++;
  hidstate::deviceAsks[id] = fs::Resolver<std::vector<HidDevice>>{};
  Task<std::vector<HidDevice>> answer = hidstate::deviceAsks[id].task();
  fsp_hid_devices();
  co_return co_await answer;
}

Task<std::vector<HidDevice>> hidRequest() {
  if (!hidAvailable()) co_return std::vector<HidDevice>{};
  const int id = hidstate::nextId++;
  hidstate::deviceAsks[id] = fs::Resolver<std::vector<HidDevice>>{};
  Task<std::vector<HidDevice>> answer = hidstate::deviceAsks[id].task();
  fsp_hid_request();
  co_return co_await answer;
}

Task<bool> hidOpen(int index) {
  if (!hidAvailable()) co_return false;
  const int id = hidstate::nextId++;
  hidstate::openAsks[id] = fs::Resolver<bool>{};
  Task<bool> answer = hidstate::openAsks[id].task();
  fsp_hid_open(index);
  const bool ok = co_await answer;
  if (ok) {
    // (the device opened: its name is what the browser reported for this index)
    // (the list the index came from is the last one; the game knows its own index)
  }
  co_return ok;
}

void hidClose() {
  hidstate::report.clear();
  fsp_hid_close();
}

Task<std::string> hidDescriptor() {
  if (!hidAvailable()) co_return std::string();
  const int id = hidstate::nextId++;
  hidstate::descAsks[id] = fs::Resolver<std::string>{};
  Task<std::string> answer = hidstate::descAsks[id].task();
  fsp_hid_descriptor();
  co_return co_await answer;
}

std::vector<uint8_t> hidTakeReport() {
  std::vector<uint8_t> out = std::move(hidstate::report);
  hidstate::report.clear();
  return out;
}

// (the parsers and the resolvers the callbacks need, outside the anonymous namespace)
std::vector<HidDevice> hidParseDevices(const std::string& text) { return parseDevices(text); }
bool hidResolveDevices(const std::string& text) { return resolveFirst(hidstate::deviceAsks, parseDevices(text)); }
bool hidResolveOpen(bool ok) { return resolveFirst(hidstate::openAsks, ok); }
bool hidResolveDescriptor(const std::string& text) { return resolveFirst(hidstate::descAsks, text); }
void hidSetReport(const uint8_t* bytes, int len) { hidstate::report.assign(bytes, bytes + (len > 0 ? len : 0)); }

}  // namespace fs::plat

// --- the answers of the browser (EMSCRIPTEN_KEEPALIVE: library_hid.js calls these) ---

extern "C" EMSCRIPTEN_KEEPALIVE void fsx_hid_devices_done(const char* text) {
  fs::plat::hidResolveDevices(text ? text : "");
}

extern "C" EMSCRIPTEN_KEEPALIVE void fsx_hid_open_done(int ok) { fs::plat::hidResolveOpen(ok != 0); }

extern "C" EMSCRIPTEN_KEEPALIVE void fsx_hid_report(const uint8_t* bytes, int len, int reportId) {
  (void)reportId;
  fs::plat::hidSetReport(bytes, len);
}

extern "C" EMSCRIPTEN_KEEPALIVE void fsx_hid_descriptor_done(const char* text) {
  fs::plat::hidResolveDescriptor(text ? text : "");
}
