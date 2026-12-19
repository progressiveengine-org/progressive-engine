// SPDX-License-Identifier: AGPL-3.0-only
// 2.6.0 (lane c): no movie encoder natively – the pictures are PNG files (game_movie.cpp), see platform/movie.h
#include "platform/movie.h"

namespace fs::plat::movie {

std::string encoder() { return ""; }
bool begin(int, int, double) { return false; }
bool beginParts(int, int, double) { return false; }
void part(int, int) {}
void frame(int, double) {}
int pending() { return 0; }
void end(const std::string&, std::function<void(bool ok, double bytes)> done) {
  if (done) done(false, 0);
}
void cancel() {}

}  // namespace fs::plat::movie
