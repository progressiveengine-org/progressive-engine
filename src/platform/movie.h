// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 2.6.0 (lane c): the page's movie encoder – what the browser has to make a movie file of the canvas's pictures
 * (game/movie.h).  Natively there is none: the pictures are written as PNG files and ffmpeg makes the movie.
 *
 *   "webcodecs"  VideoEncoder (VP9, else VP8) and a small WebM writer of the game's own (library_movie.js): every
 *                picture is encoded exactly once with its own time stamp, however long it took to draw.
 *   "recorder"   MediaRecorder on canvas.captureStream(0) with requestFrame() a picture: the browser stamps the
 *                pictures with the real time, so the scene is stepped by the real time too – a device too slow
 *                for the size chosen gives a movie that stutters.
 */
#pragma once

#include <functional>
#include <string>

namespace fs::plat::movie {

/** which encoder the page has ('' : none) */
std::string encoder();
/** A movie begins: of the game's canvas, `width` × `height`, `fps` pictures a second.  False: it cannot. */
bool begin(int width, int height, double fps);
/**
 * … of pictures put together from parts: a picture of `width` × `height` of the page's own, into which part() copies
 * the game's canvas, is what the encoder takes.
 */
bool beginParts(int width, int height, double fps);
/** The canvas's picture, as it is now, is the part of the movie's picture whose top left corner is at x, y. */
void part(int x, int y);
/** The canvas's picture, as it is now, is picture `index` (from 0) of the movie. */
void frame(int index, double fps);
/** pictures handed over that are not encoded yet (the game waits while there are several) */
int pending();
/** The movie ends: the file is handed to the player under `name` (its ending is put right: .webm / .mp4).  `done`: whether, and its size in bytes. */
void end(const std::string& name, std::function<void(bool ok, double bytes)> done);
/** Given up: nothing is kept. */
void cancel();

}  // namespace fs::plat::movie
