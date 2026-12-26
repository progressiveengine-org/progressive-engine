// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The game in a window of its own (experimental, 2.1): SDL3 makes the window, an OpenGL
 * ES 3 context, the loudspeakers and the hands (keys, mouse, fingers, gamepads); everything
 * else is the native host (platform/native: files, the clock, the page in memory, the sound
 * graphs).  The renderer draws as it does off screen – into its own framebuffer, the
 * "canvas's drawing buffer" – and the window shows that, stretched to the window as a
 * browser stretches the canvas, with the interface's picture over it (platform/overlay.h).
 *
 * Only SDL's portable calls are used: Android follows through SDL's port.
 *
 * What goes where:
 *   keys        → keydown / keyup at the page's body (bubbling to window), with the browser's
 *                 `code` (KeyW, ArrowUp, Space, ShiftLeft …) and `key`
 *   the mouse   → pointerdown / pointermove / pointerup (pointerType 'mouse'), wheel, dblclick,
 *                 contextmenu at the canvas
 *   fingers     → pointer events (pointerType 'touch') and touchstart / touchmove / touchend
 *   gamepads    → navigator.getGamepads() (plat::getGamepads: the 'standard' layout)
 *   the window  → innerWidth / innerHeight / devicePixelRatio and the 'resize' event; focus
 *                 lost → 'blur'
 *   the sound   → audioNative::mix() into an SDL audio stream
 */
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "core/config.h"
#include "platform/dom.h"
#include "platform/native/netstream.h"
#include "platform/plat.h"

namespace fs::sdl {

struct Options {
  /** the window's name until the app sets its localized title (`setTitle`) */
  std::string title = PE_APP_TITLE;
  /** the window's size (points) */
  int width = 1280, height = 720;
  /** wait for the screen's refresh before each picture */
  bool vsync = true;
  /** play the sound */
  bool audio = true;
};

/**
 * Open the window and its OpenGL ES 3 context; the native host draws with it from now
 * on (plat::gl::createContext only makes the game's framebuffer).  False: no window can be
 * had here (no display – `why` says what SDL said).
 */
bool open(const Options& options, std::string* why = nullptr);
/** the element the hands are sent to (the game's canvas: it is put in the page's body) */
void attach(const dom::El& canvas);
/**
 * One turn of the loop: the window's events, what is due in the host's queue, the pictures
 * asked for (requestAnimationFrame), the sound, the frame shown.  False: the window was closed.
 */
bool frame();
/** a finger on the window (CSS pixels; type "down", "move", "up"), as if SDL had told of it – for the scripted runs */
void touch(const std::string& type, double x, double y);
/** The window's name (the game's, in the player's language). */
void setTitle(const std::string& title);
/** Current application title (from Options::title / setTitle, used for SDL hints and dialogs). */
const std::string& appTitle();
/** Native in-window modal confirmation dialog (fallback when SDL_ShowMessageBox is unavailable, e.g. Android NativeActivity). */
bool showConfirmDialog(const std::string& text);
/** how many requestAnimationFrame callbacks ran so far, and in how many turns of frame() some ran */
long callbacksRun();
long picturesShown();
/** the game's last frame (without what is drawn over it) as a PNG file */
bool screenshot(const std::string& path);
/** which driver draws, and which of SDL's video drivers is used ("wayland", "x11", "offscreen" …) */
std::string rendererName();
std::string videoDriver();
/** close the window, the context, the sound */
void close();
/**
 * (2.5, G5) Files between the app and the user (sdl_files.cpp): plat::pickFile through the system's dialog (Android:
 * the documents' picker), plat::saveFile through the save dialog (Android: into Downloads), plat::shareFile through
 * Android's share sheet.
 */
void installFiles();
/**
 * Install the native geolocation provider (Android LocationManager + runtime permission prompt via JNI).
 */
void installGeolocation();
/**
 * Install the native 3D IMU / accelerometer / gyroscope provider (Android NDK ASensorManager).
 */
void installImu();

/**
 * Android: a request over the network, through Java's HttpURLConnection (android_net.cpp – for
 * plat::native::setNetwork: it runs on a network thread and waits for its answer).
 */
plat::Response androidFetch(const plat::Request& request);
/**
 * (2.4, lane w) Android: a TLS stream for `wss://` through Java's SSLSocket, the certificate and
 * host name checked by the platform (android_tls.cpp – for plat::native::setSecureStreams).
 */
std::unique_ptr<plat::native::NetStream> androidSecureStream(const std::string& host, const std::string& port, int ms);

/** Resolve a sibling directory next to the executable (e.g. packaged `web/` or `fonts/`), or `""`. */
std::string besideProgram(const char* name, const char* mustHave);
/** Query OS preferred locale tags (e.g. `{"de-DE", "de", "en"}`), falling back to `fallback`. */
std::vector<std::string> deviceLanguages(const std::vector<std::string>& fallback = {"en"});
/** Mount SDL3 Android APK assets (`fonts/`, `SDL_LoadFile`), HTTP, and TLS providers. */
void installAndroidPlatform(const char* fontDir = "fonts");
/** Mount persistent `localStorage.txt` and `blobs/` under `SDL_GetPrefPath(org, app)`. */
void installStorage(const char* org, const char* app);

}  // namespace fs::sdl
