// SPDX-License-Identifier: AGPL-3.0-only
// 2.6.0 (lane c): the page's movie encoder (library_movie.js) – see platform/movie.h
#include <emscripten.h>

#include <cstdlib>
#include <functional>
#include <string>

#include "platform/movie.h"

extern "C" {
int fsm_encoder();
int fsm_begin(int width, int height, double fps, int parts);
void fsm_part(int x, int y);
void fsm_frame(int index, double fps);
int fsm_pending();
void fsm_end(const char* name);
void fsm_cancel();
}

namespace moviestate {
std::function<void(bool ok, double bytes)> done;
}  // namespace moviestate

extern "C" {
EMSCRIPTEN_KEEPALIVE void fsx_movie_done(int ok, double bytes) {
  const std::function<void(bool, double)> fn = std::move(moviestate::done);
  moviestate::done = nullptr;
  if (fn) fn(ok != 0, bytes);
}
}

namespace fs::plat::movie {

std::string encoder() {
  const int e = fsm_encoder();
  return e == 2 ? "webcodecs" : e == 1 ? "recorder" : "";
}
bool begin(int width, int height, double fps) { return fsm_begin(width, height, fps, 0) != 0; }
bool beginParts(int width, int height, double fps) { return fsm_begin(width, height, fps, 1) != 0; }
void part(int x, int y) { fsm_part(x, y); }
void frame(int index, double fps) { fsm_frame(index, fps); }
int pending() { return fsm_pending(); }
void end(const std::string& name, std::function<void(bool ok, double bytes)> done) {
  moviestate::done = std::move(done);
  fsm_end(name.c_str());
}
void cancel() {
  moviestate::done = nullptr;
  fsm_cancel();
}

}  // namespace fs::plat::movie
