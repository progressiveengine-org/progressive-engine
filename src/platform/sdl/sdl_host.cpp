// SPDX-License-Identifier: AGPL-3.0-only
/** The game in an SDL3 window (sdl_host.h). */
#include "platform/sdl/sdl_host.h"

#include <SDL3/SDL.h>
#include <GLES3/gl3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <map>
#include <vector>

#include "platform/frame.h"
#include "platform/glhost.h"
#include "platform/native/audio_native.h"
#include "platform/native/canvas_fonts.h"
#include "platform/native/canvas_native.h"
#include "platform/native/dom_native.h"
#include "platform/native/gl_native.h"
#include "platform/native/maps_native.h"
#include "platform/native/native.h"
#include "platform/native/pageview.h"
#include "platform/native/sensors_native.h"
#include "platform/overlay.h"
#include "platform/plat.h"

namespace fs::sdl {

namespace {

struct Pad {
  SDL_JoystickID id = 0;
  SDL_Gamepad* pad = nullptr;
  std::string name;
};

struct Host {
  SDL_Window* window = nullptr;
  SDL_GLContext gl = nullptr;
  SDL_AudioStream* audio = nullptr;
  double audioRate = 48000;
  dom::El canvas;
  bool quit = false;
  long callbacks = 0, pictures = 0;
  std::vector<Pad> pads;
  /** fingers down: SDL's finger → the pointer id the page sees, and the first of them (the primary) */
  std::map<SDL_FingerID, int> fingers;
  int nextFinger = 2;
  SDL_FingerID primaryFinger = 0;
  bool primaryDown = false;
  // the picture over the frame
  GLuint program = 0, vao = 0, texture = 0;
  GLint pictureLoc = -1;
  GLint overlayBgraLoc = -1;
  uint64_t overlayVersion = 0;
  int overlayW = 0, overlayH = 0;
  // 3.1.6: OpenGL ES 3.0 GPU map compositor (textured satellite/base quads + AA vector polylines + markers)
  struct GpuTexEntry {
    GLuint tex = 0;
    int w = 0, h = 0;
    uint64_t version = 0;
    uint64_t lastUsed = 0;
    bool bgra = false;
    bool linear = true;
  };
  GLuint mapQuadProg = 0, mapQuadVao = 0, mapQuadVbo = 0;
  GLint mapQuadTexLoc = -1, mapQuadAlphaLoc = -1, mapQuadBgraLoc = -1;
  GLuint mapVecProg = 0, mapVecVao = 0, mapVecVbo = 0;
  GLuint mapCircProg = 0, mapCircVao = 0, mapCircVbo = 0;
  std::map<int64_t, GpuTexEntry> mapTexPool;
  uint64_t mapTexTick = 0;
  std::vector<uint8_t> mapUploadScratch;
  std::vector<float> mapVecVerts;
  std::vector<float> mapCircVerts;
  /** --shot: where the next picture shown is written, and whether it was */
  std::string shotPath;
  bool shotDone = false;
  /** window points per CSS pixel (Android counts the window in the screen's pixels: a browser there counts CSS pixels) */
  double cssScale = 1;
  /** the fingers the overlay took (platform/overlay.h), and whether it has the mouse */
  std::map<SDL_FingerID, bool> overlayFingers;
  bool overlayMouse = false;
  int overlayButton = 0;   // (2.5, lane d) which button the overlay holds
  /** true while SDL_SetWindowRelativeMouseMode is active for Free Mouse-Look */
  bool relativeMouse = false;
  /** the app is in the background (Android): no pictures until it comes back */
  bool background = false;
  /** application title used for SDL hints and confirmation dialogs */
  std::string appTitle = PE_APP_TITLE;
  /** guards against nested modal confirm loops */
  bool inConfirm = false;
};

Host& host() {
  static Host* h = new Host();
  return *h;
}

/** the browser's KeyboardEvent.code of a key (where it is on the keyboard, whatever is printed on it) */
std::string codeOf(SDL_Scancode s) {
  if (s >= SDL_SCANCODE_A && s <= SDL_SCANCODE_Z) return std::string("Key") + static_cast<char>('A' + (s - SDL_SCANCODE_A));
  if (s >= SDL_SCANCODE_1 && s <= SDL_SCANCODE_9) return std::string("Digit") + static_cast<char>('1' + (s - SDL_SCANCODE_1));
  if (s == SDL_SCANCODE_0) return "Digit0";
  if (s >= SDL_SCANCODE_F1 && s <= SDL_SCANCODE_F12) return "F" + std::to_string(1 + (s - SDL_SCANCODE_F1));
  if (s >= SDL_SCANCODE_KP_1 && s <= SDL_SCANCODE_KP_9) return std::string("Numpad") + static_cast<char>('1' + (s - SDL_SCANCODE_KP_1));
  switch (s) {
    case SDL_SCANCODE_RETURN: return "Enter";
    case SDL_SCANCODE_ESCAPE: return "Escape";
    case SDL_SCANCODE_BACKSPACE: return "Backspace";
    case SDL_SCANCODE_TAB: return "Tab";
    case SDL_SCANCODE_SPACE: return "Space";
    case SDL_SCANCODE_MINUS: return "Minus";
    case SDL_SCANCODE_EQUALS: return "Equal";
    case SDL_SCANCODE_LEFTBRACKET: return "BracketLeft";
    case SDL_SCANCODE_RIGHTBRACKET: return "BracketRight";
    case SDL_SCANCODE_BACKSLASH: return "Backslash";
    case SDL_SCANCODE_NONUSBACKSLASH: return "IntlBackslash";
    case SDL_SCANCODE_SEMICOLON: return "Semicolon";
    case SDL_SCANCODE_APOSTROPHE: return "Quote";
    case SDL_SCANCODE_GRAVE: return "Backquote";
    case SDL_SCANCODE_COMMA: return "Comma";
    case SDL_SCANCODE_PERIOD: return "Period";
    case SDL_SCANCODE_SLASH: return "Slash";
    case SDL_SCANCODE_CAPSLOCK: return "CapsLock";
    case SDL_SCANCODE_PRINTSCREEN: return "PrintScreen";
    case SDL_SCANCODE_SCROLLLOCK: return "ScrollLock";
    case SDL_SCANCODE_PAUSE: return "Pause";
    case SDL_SCANCODE_INSERT: return "Insert";
    case SDL_SCANCODE_HOME: return "Home";
    case SDL_SCANCODE_PAGEUP: return "PageUp";
    case SDL_SCANCODE_DELETE: return "Delete";
    case SDL_SCANCODE_END: return "End";
    case SDL_SCANCODE_PAGEDOWN: return "PageDown";
    case SDL_SCANCODE_RIGHT: return "ArrowRight";
    case SDL_SCANCODE_LEFT: return "ArrowLeft";
    case SDL_SCANCODE_DOWN: return "ArrowDown";
    case SDL_SCANCODE_UP: return "ArrowUp";
    case SDL_SCANCODE_NUMLOCKCLEAR: return "NumLock";
    case SDL_SCANCODE_KP_DIVIDE: return "NumpadDivide";
    case SDL_SCANCODE_KP_MULTIPLY: return "NumpadMultiply";
    case SDL_SCANCODE_KP_MINUS: return "NumpadSubtract";
    case SDL_SCANCODE_KP_PLUS: return "NumpadAdd";
    case SDL_SCANCODE_KP_ENTER: return "NumpadEnter";
    case SDL_SCANCODE_KP_0: return "Numpad0";
    case SDL_SCANCODE_KP_PERIOD: return "NumpadDecimal";
    case SDL_SCANCODE_LCTRL: return "ControlLeft";
    case SDL_SCANCODE_LSHIFT: return "ShiftLeft";
    case SDL_SCANCODE_LALT: return "AltLeft";
    case SDL_SCANCODE_LGUI: return "MetaLeft";
    case SDL_SCANCODE_RCTRL: return "ControlRight";
    case SDL_SCANCODE_RSHIFT: return "ShiftRight";
    case SDL_SCANCODE_RALT: return "AltRight";
    case SDL_SCANCODE_RGUI: return "MetaRight";
    case SDL_SCANCODE_APPLICATION: return "ContextMenu";
    case SDL_SCANCODE_AC_BACK: return "BrowserBack";
    default: return "";
  }
}

/** the browser's KeyboardEvent.key: the character typed, or the key's name */
std::string keyOf(SDL_Scancode s, SDL_Keycode k, SDL_Keymod mod) {
  switch (s) {
    case SDL_SCANCODE_LSHIFT:
    case SDL_SCANCODE_RSHIFT: return "Shift";
    case SDL_SCANCODE_LCTRL:
    case SDL_SCANCODE_RCTRL: return "Control";
    case SDL_SCANCODE_LALT: return "Alt";
    case SDL_SCANCODE_RALT: return "AltGraph";
    case SDL_SCANCODE_LGUI:
    case SDL_SCANCODE_RGUI: return "Meta";
    case SDL_SCANCODE_SPACE: return " ";
    case SDL_SCANCODE_AC_BACK: return "GoBack";
    default: break;
  }
  const std::string code = codeOf(s);
  if (code.rfind("Arrow", 0) == 0 || code == "Enter" || code == "Escape" || code == "Backspace" || code == "Tab" || code == "Home" || code == "End" ||
      code == "PageUp" || code == "PageDown" || code == "Insert" || code == "Delete" || code == "CapsLock" || code == "NumLock" || code == "ContextMenu" ||
      (code.size() >= 2 && code[0] == 'F' && code[1] >= '0' && code[1] <= '9'))
    return code == "ContextMenu" ? "ContextMenu" : code;
  // (the character, with Shift as it is held – SDL's key for the layout in use)
  const SDL_Keycode typed = SDL_GetKeyFromScancode(s, mod, false);
  const SDL_Keycode use = typed ? typed : k;
  if (use >= 32 && use < 0x110000 && !(use & SDLK_SCANCODE_MASK)) {
    // UTF-8 of the code point
    std::string out;
    const uint32_t c = static_cast<uint32_t>(use);
    if (c < 0x80) out += static_cast<char>(c);
    else if (c < 0x800) out += static_cast<char>(0xC0 | (c >> 6)), out += static_cast<char>(0x80 | (c & 0x3F));
    else if (c < 0x10000) out += static_cast<char>(0xE0 | (c >> 12)), out += static_cast<char>(0x80 | ((c >> 6) & 0x3F)), out += static_cast<char>(0x80 | (c & 0x3F));
    else
      out += static_cast<char>(0xF0 | (c >> 18)), out += static_cast<char>(0x80 | ((c >> 12) & 0x3F)), out += static_cast<char>(0x80 | ((c >> 6) & 0x3F)),
          out += static_cast<char>(0x80 | (c & 0x3F));
    return out;
  }
  return "Unidentified";
}

void modifiers(dom::Event& e, SDL_Keymod mod) {
  e.shiftKey = (mod & SDL_KMOD_SHIFT) != 0;
  e.ctrlKey = (mod & SDL_KMOD_CTRL) != 0;
  e.altKey = (mod & SDL_KMOD_ALT) != 0;
  e.metaKey = (mod & SDL_KMOD_GUI) != 0;
}

/** the browser's MouseEvent.buttons of SDL's (left 1, right 2, middle 4) */
int buttonsOf(SDL_MouseButtonFlags b) {
  return ((b & SDL_BUTTON_LMASK) ? 1 : 0) | ((b & SDL_BUTTON_RMASK) ? 2 : 0) | ((b & SDL_BUTTON_MMASK) ? 4 : 0) | ((b & SDL_BUTTON_X1MASK) ? 8 : 0) |
         ((b & SDL_BUTTON_X2MASK) ? 16 : 0);
}
/** MouseEvent.button (left 0, middle 1, right 2) */
int buttonOf(uint8_t b) {
  switch (b) {
    case SDL_BUTTON_LEFT: return 0;
    case SDL_BUTTON_MIDDLE: return 1;
    case SDL_BUTTON_RIGHT: return 2;
    case SDL_BUTTON_X1: return 3;
    case SDL_BUTTON_X2: return 4;
    default: return 0;
  }
}

/** the window's size → innerWidth/innerHeight/devicePixelRatio, the canvas's box, 'resize' */
void sized(bool tell) {
  Host& h = host();
  int w = 0, ht = 0;
  SDL_GetWindowSize(h.window, &w, &ht);
  float density = SDL_GetWindowPixelDensity(h.window);
  if (!(density > 0)) density = 1;
#if defined(SDL_PLATFORM_ANDROID)
  {
    // (the window's size is in the screen's pixels: the page is laid out in CSS pixels of the
    // display's scale, as a phone's browser does – devicePixelRatio is that scale)
    const float scale = SDL_GetWindowDisplayScale(h.window);
    h.cssScale = scale > 1 ? scale : 1;
    w = static_cast<int>(std::lround(w / h.cssScale));
    ht = static_cast<int>(std::lround(ht / h.cssScale));
    density *= static_cast<float>(h.cssScale);
  }
#endif
  plat::native::setViewport(std::max(1, w), std::max(1, ht), density);
  // 3.0.7: keep screenOrientationDeg synchronized with live display rotation (portrait & landscape on Android/mobile)
  {
    int deg = (w >= ht) ? 90 : 0;
    if (const SDL_DisplayID did = SDL_GetDisplayForWindow(h.window)) {
      switch (SDL_GetCurrentDisplayOrientation(did)) {
        case SDL_ORIENTATION_PORTRAIT: deg = 0; break;
        case SDL_ORIENTATION_LANDSCAPE: deg = 90; break;
        case SDL_ORIENTATION_PORTRAIT_FLIPPED: deg = 180; break;
        case SDL_ORIENTATION_LANDSCAPE_FLIPPED: deg = 270; break;
        default: break;
      }
    }
    plat::native::setScreenOrientationDeg(deg);
  }
  {
    // (2.4, lane n: what the system's bars and the display's cutout cover – env(safe-area-inset-*) of the page)
    SDL_Rect safe{0, 0, 0, 0};
    int ww = 0, wh = 0;
    SDL_GetWindowSize(h.window, &ww, &wh);
    if (SDL_GetWindowSafeArea(h.window, &safe) && safe.w > 0 && safe.h > 0) {
      const double k = h.cssScale > 0 ? h.cssScale : 1;
      pageview::safeArea(safe.y / k, (ww - safe.x - safe.w) / k, (wh - safe.y - safe.h) / k, safe.x / k);
    }
  }
  if (h.canvas) {
    dom::native::setRect(h.canvas, dom::Rect{0, 0, static_cast<double>(w), static_cast<double>(ht)});
    if (tell) plat::native::notifyResize(h.canvas);
  }
  if (tell) dom::native::dispatch(dom::window(), "resize");
}

void pointer(const std::string& type, double x, double y, int id, const std::string& kind, bool primary, int button, int buttons, double mx = 0, double my = 0,
             SDL_Keymod mod = SDL_KMOD_NONE) {
  Host& h = host();
  if (!h.canvas) return;
  dom::Event e;
  e.type = type;
  e.clientX = e.offsetX = x;
  e.clientY = e.offsetY = y;
  e.movementX = mx;
  e.movementY = my;
  e.pointerId = id;
  e.pointerType = kind;
  e.isPrimary = primary;
  e.button = button;
  e.buttons = buttons;
  modifiers(e, mod);
  dom::native::dispatch(h.canvas, e);
}

std::vector<dom::TouchPoint> touchesNow() {
  Host& h = host();
  std::vector<dom::TouchPoint> out;
  for (const auto& [finger, id] : h.fingers) {
    (void)finger;
    dom::TouchPoint t;
    t.identifier = id;
    out.push_back(t);
  }
  return out;
}

/** offer a pointer to the overlay (platform/overlay.h): true – it took it */
bool toOverlay(const char* type, int64_t id, double x, double y, int button = 0) {
  if (!sdlOverlayPointerHook) return false;
  OverlayPointer p;
  p.type = type;
  p.id = id;
  p.x = x;
  p.y = y;
  p.button = button;
  return sdlOverlayPointerHook(p);
}

void finger(const SDL_TouchFingerEvent& f, Uint32 type) {
  Host& h = host();
  const double x = f.x * plat::innerWidth(), y = f.y * plat::innerHeight();
  // the overlay's own controls first: a finger they take is theirs until it is lifted
  const char* otype = type == SDL_EVENT_FINGER_DOWN ? "down" : type == SDL_EVENT_FINGER_MOTION ? "move" : type == SDL_EVENT_FINGER_UP ? "up" : "cancel";
  if (type == SDL_EVENT_FINGER_DOWN && toOverlay(otype, static_cast<int64_t>(f.fingerID), x, y)) {
    h.overlayFingers[f.fingerID] = true;
    return;
  }
  if (h.overlayFingers.count(f.fingerID)) {
    toOverlay(otype, static_cast<int64_t>(f.fingerID), x, y);
    if (type == SDL_EVENT_FINGER_UP || type == SDL_EVENT_FINGER_CANCELED) h.overlayFingers.erase(f.fingerID);
    return;
  }
  int id;
  if (type == SDL_EVENT_FINGER_DOWN) {
    id = h.nextFinger++;
    h.fingers[f.fingerID] = id;
    if (!h.primaryDown) h.primaryDown = true, h.primaryFinger = f.fingerID;
  } else {
    auto it = h.fingers.find(f.fingerID);
    if (it == h.fingers.end()) return;
    id = it->second;
  }
  const bool primary = h.primaryDown && h.primaryFinger == f.fingerID;
  const char* ptype = type == SDL_EVENT_FINGER_DOWN ? "pointerdown" : type == SDL_EVENT_FINGER_MOTION ? "pointermove" : type == SDL_EVENT_FINGER_UP ? "pointerup" : "pointercancel";
  pointer(ptype, x, y, id, "touch", primary, 0, type == SDL_EVENT_FINGER_UP || type == SDL_EVENT_FINGER_CANCELED ? 0 : 1);
  // the touch events beside them (where they are: each finger's last place)
  static std::map<int, dom::TouchPoint> where;
  where[id] = dom::TouchPoint{id, x, y};
  if (type == SDL_EVENT_FINGER_UP || type == SDL_EVENT_FINGER_CANCELED) {
    h.fingers.erase(f.fingerID);
    if (primary) h.primaryDown = false;
  }
  dom::Event t;
  t.type = type == SDL_EVENT_FINGER_DOWN ? "touchstart" : type == SDL_EVENT_FINGER_MOTION ? "touchmove" : type == SDL_EVENT_FINGER_UP ? "touchend" : "touchcancel";
  for (const dom::TouchPoint& p : touchesNow()) t.touches.push_back(where[p.identifier]);
  t.changedTouches.push_back(where[id]);
  if (type == SDL_EVENT_FINGER_UP || type == SDL_EVENT_FINGER_CANCELED) where.erase(id);
  if (h.canvas) dom::native::dispatch(h.canvas, t);
}

/** the pads → navigator.getGamepads() in the 'standard' layout */
void readPads() {
  Host& h = host();
  std::vector<plat::GamepadState> out;
  int slot = 0;
  for (const Pad& p : h.pads) {
    plat::GamepadState g = plat::native::gamepad(p.name, "standard", 4, 17);
    g.index = slot++;
    auto axis = [&](SDL_GamepadAxis a) { return std::clamp(SDL_GetGamepadAxis(p.pad, a) / 32767.0, -1.0, 1.0); };
    g.axes[0] = axis(SDL_GAMEPAD_AXIS_LEFTX);
    g.axes[1] = axis(SDL_GAMEPAD_AXIS_LEFTY);
    g.axes[2] = axis(SDL_GAMEPAD_AXIS_RIGHTX);
    g.axes[3] = axis(SDL_GAMEPAD_AXIS_RIGHTY);
    const SDL_GamepadButton order[17] = {SDL_GAMEPAD_BUTTON_SOUTH,      SDL_GAMEPAD_BUTTON_EAST,           SDL_GAMEPAD_BUTTON_WEST,       SDL_GAMEPAD_BUTTON_NORTH,
                                         SDL_GAMEPAD_BUTTON_LEFT_SHOULDER, SDL_GAMEPAD_BUTTON_RIGHT_SHOULDER, SDL_GAMEPAD_BUTTON_INVALID,   SDL_GAMEPAD_BUTTON_INVALID,
                                         SDL_GAMEPAD_BUTTON_BACK,       SDL_GAMEPAD_BUTTON_START,          SDL_GAMEPAD_BUTTON_LEFT_STICK, SDL_GAMEPAD_BUTTON_RIGHT_STICK,
                                         SDL_GAMEPAD_BUTTON_DPAD_UP,    SDL_GAMEPAD_BUTTON_DPAD_DOWN,      SDL_GAMEPAD_BUTTON_DPAD_LEFT,  SDL_GAMEPAD_BUTTON_DPAD_RIGHT,
                                         SDL_GAMEPAD_BUTTON_GUIDE};
    for (int b = 0; b < 17; b++) {
      plat::GamepadButton& gb = g.buttons[static_cast<size_t>(b)];
      if (b == 6 || b == 7) {
        // (the triggers: how far they are pulled)
        gb.value = std::clamp(SDL_GetGamepadAxis(p.pad, b == 6 ? SDL_GAMEPAD_AXIS_LEFT_TRIGGER : SDL_GAMEPAD_AXIS_RIGHT_TRIGGER) / 32767.0, 0.0, 1.0);
        gb.pressed = gb.value > 0.1;
      } else {
        gb.pressed = SDL_GetGamepadButton(p.pad, order[b]);
        gb.value = gb.pressed ? 1 : 0;
      }
    }
    out.push_back(std::move(g));
  }
  plat::native::setGamepads(std::move(out));
}

void padAdded(SDL_JoystickID id) {
  Host& h = host();
  for (const Pad& p : h.pads)
    if (p.id == id) return;
  SDL_Gamepad* g = SDL_OpenGamepad(id);
  if (!g) return;
  const char* name = SDL_GetGamepadName(g);
  h.pads.push_back(Pad{id, g, name ? name : "Gamepad"});
  dom::Event e;
  e.type = "gamepadconnected";
  e.gamepadIndex = static_cast<int>(h.pads.size()) - 1;
  dom::native::dispatch(dom::window(), e, false);
}

void padRemoved(SDL_JoystickID id) {
  Host& h = host();
  for (size_t i = 0; i < h.pads.size(); i++)
    if (h.pads[i].id == id) {
      SDL_CloseGamepad(h.pads[i].pad);
      h.pads.erase(h.pads.begin() + static_cast<long>(i));
      dom::Event e;
      e.type = "gamepaddisconnected";
      e.gamepadIndex = static_cast<int>(i);
      dom::native::dispatch(dom::window(), e, false);
      return;
    }
}

void event(const SDL_Event& ev) {
  Host& h = host();
  switch (ev.type) {
    case SDL_EVENT_QUIT:
    case SDL_EVENT_WINDOW_CLOSE_REQUESTED: h.quit = true; break;
    case SDL_EVENT_WINDOW_RESIZED:
    case SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED:
    case SDL_EVENT_WINDOW_DISPLAY_SCALE_CHANGED:
    case SDL_EVENT_DISPLAY_ORIENTATION: sized(true); break;
    case SDL_EVENT_WINDOW_FOCUS_LOST:
      if (h.relativeMouse) dom::exitPointerLock();
      dom::native::dispatch(dom::window(), "blur");
      break;
    case SDL_EVENT_WINDOW_FOCUS_GAINED: dom::native::dispatch(dom::window(), "focus"); break;
    case SDL_EVENT_KEY_DOWN:
    case SDL_EVENT_KEY_UP: {
      dom::Event e;
      e.type = ev.type == SDL_EVENT_KEY_DOWN ? "keydown" : "keyup";
      e.code = codeOf(ev.key.scancode);
      e.key = keyOf(ev.key.scancode, ev.key.key, ev.key.mod);
      e.repeat = ev.key.repeat;
      modifiers(e, ev.key.mod);
      // (2.4, lane n: a field of the page being typed in takes its keys – Backspace, Enter … –, and the keys go
      //  to the element that has the focus, as a browser sends them: the game leaves keys typed into a field alone)
      if (sdlOverlayKeyHook && sdlOverlayKeyHook(e.code, e.type == "keydown")) break;
      dom::native::dispatch(dom::activeElement() ? dom::activeElement() : dom::body(), e);
      break;
    }
    case SDL_EVENT_TEXT_INPUT:
      if (sdlOverlayTextHook && ev.text.text) sdlOverlayTextHook(ev.text.text);
      break;
    case SDL_EVENT_MOUSE_MOTION: {
      if (ev.motion.which == SDL_TOUCH_MOUSEID) break;   // (a finger: its own events)
      const double x = ev.motion.x / h.cssScale, y = ev.motion.y / h.cssScale;
      if (!h.relativeMouse && h.overlayMouse) {
        toOverlay("move", -1, x, y);
        break;
      }
      pointer("pointermove", x, y, 1, "mouse", true, -1, buttonsOf(ev.motion.state), ev.motion.xrel / h.cssScale, ev.motion.yrel / h.cssScale, SDL_GetModState());
      break;
    }
    case SDL_EVENT_MOUSE_BUTTON_DOWN:
    case SDL_EVENT_MOUSE_BUTTON_UP: {
      if (ev.button.which == SDL_TOUCH_MOUSEID) break;
      const bool down = ev.type == SDL_EVENT_MOUSE_BUTTON_DOWN;
      const int button = buttonOf(ev.button.button);
      const double x = ev.button.x / h.cssScale, y = ev.button.y / h.cssScale;
      // (a button on the overlay's controls is theirs until it is let go – 2.5, lane d: the right and the middle one
      //  too, the world editor's layer moves the view with them; bypassed while relative mouse mode is engaged)
      if (!h.relativeMouse && button <= 2 && down && !h.overlayMouse && toOverlay("down", -1, x, y, button)) {
        h.overlayMouse = true;
        h.overlayButton = button;
        break;
      }
      if (!down && h.overlayMouse && button == h.overlayButton) {
        h.overlayMouse = false;
        toOverlay("up", -1, x, y, button);
        break;
      }
      if (!h.relativeMouse && h.overlayMouse) break;
      pointer(down ? "pointerdown" : "pointerup", x, y, 1, "mouse", true, button, buttonsOf(SDL_GetMouseState(nullptr, nullptr)), 0, 0, SDL_GetModState());
      if (!down && button == 2) pointer("contextmenu", x, y, 1, "mouse", true, button, 0);
      if (!down && button == 0) pointer("click", x, y, 1, "mouse", true, button, 0);
      if (!down && button == 0 && ev.button.clicks == 2) pointer("dblclick", x, y, 1, "mouse", true, button, 0);
      break;
    }
    case SDL_EVENT_MOUSE_WHEEL: {
      if (ev.wheel.which == SDL_TOUCH_MOUSEID || !h.canvas) break;
      dom::Event e;
      e.type = "wheel";
      e.clientX = e.offsetX = ev.wheel.mouse_x / h.cssScale;
      e.clientY = e.offsetY = ev.wheel.mouse_y / h.cssScale;
      // (a notch is 100 pixels in a browser; SDL counts up as away from the user, the browser's deltaY as down the page)
      const double flip = ev.wheel.direction == SDL_MOUSEWHEEL_FLIPPED ? -1 : 1;
      e.deltaX = ev.wheel.x * 100 * flip;
      e.deltaY = -ev.wheel.y * 100 * flip;
      e.pointerType = "mouse";
      modifiers(e, SDL_GetModState());
      // (over the page's interface: its – a box that scrolls, a map that zooms)
      if (sdlOverlayWheelHook && sdlOverlayWheelHook(e.clientX, e.clientY, e.deltaX, e.deltaY)) break;
      dom::native::dispatch(h.canvas, e);
      break;
    }
    case SDL_EVENT_FINGER_DOWN:
    case SDL_EVENT_FINGER_MOTION:
    case SDL_EVENT_FINGER_UP:
    case SDL_EVENT_FINGER_CANCELED: finger(ev.tfinger, ev.type); break;
    case SDL_EVENT_WILL_ENTER_BACKGROUND:
      // (Android: the window goes away – what is kept is written now, the pictures stop until it is back)
      h.background = true;
      if (h.relativeMouse) dom::exitPointerLock();
      plat::native::flushLocalStorage();
      if (h.audio) SDL_PauseAudioStreamDevice(h.audio);
      dom::native::dispatch(dom::window(), "blur");
      break;
    case SDL_EVENT_DID_ENTER_FOREGROUND:
      h.background = false;
      if (h.audio) SDL_ResumeAudioStreamDevice(h.audio);
      sized(true);
      break;
    case SDL_EVENT_TERMINATING:
    case SDL_EVENT_LOW_MEMORY: plat::native::flushLocalStorage(); break;
    case SDL_EVENT_GAMEPAD_ADDED: padAdded(ev.gdevice.which); break;
    case SDL_EVENT_GAMEPAD_REMOVED: padRemoved(ev.gdevice.which); break;
    default: break;
  }
}

/** the sound: what the device needs to hold about a tenth of a second, mixed from the graphs */
void feedAudio() {
  Host& h = host();
  if (!h.audio) return;
  const int queued = SDL_GetAudioStreamQueued(h.audio) / static_cast<int>(2 * sizeof(float));
  const int want = static_cast<int>(h.audioRate * 0.1) - queued;
  if (want <= 0) return;
  const int frames = (want + 127) / 128 * 128;
  static std::vector<float> buf;
  buf.resize(static_cast<size_t>(frames) * 2);
  audioNative::mix(buf.data(), frames, h.audioRate);
  SDL_PutAudioStreamData(h.audio, buf.data(), static_cast<int>(buf.size() * sizeof(float)));
}

// --- the picture: the game's framebuffer stretched over the window, the overlay over it ---

/** GL state the renderer keeps track of (engine/renderer: its own record of what is bound): put back as it was */
struct Saved {
  GLint drawFb = 0, readFb = 0, viewport[4] = {0, 0, 0, 0}, program = 0, vao = 0, arrayBuffer = 0, activeTexture = 0, texture = 0, sampler = 0;
  GLint blendSrcRgb = 0, blendDstRgb = 0, blendSrcA = 0, blendDstA = 0, blendEqRgb = 0, blendEqA = 0, unpackAlign = 4, unpackRow = 0, unpackBuffer = 0;
  GLboolean scissor = 0, depth = 0, cull = 0, blend = 0, stencil = 0, polyOffset = 0, alphaCoverage = 0, colorMask[4] = {1, 1, 1, 1}, depthMask = 1;

  void save() {
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &drawFb);
    glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &readFb);
    glGetIntegerv(GL_VIEWPORT, viewport);
    glGetIntegerv(GL_CURRENT_PROGRAM, &program);
    glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &vao);
    glGetIntegerv(GL_ARRAY_BUFFER_BINDING, &arrayBuffer);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &activeTexture);
    glActiveTexture(GL_TEXTURE0);
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &texture);
    glGetIntegerv(GL_SAMPLER_BINDING, &sampler);
    glGetIntegerv(GL_BLEND_SRC_RGB, &blendSrcRgb);
    glGetIntegerv(GL_BLEND_DST_RGB, &blendDstRgb);
    glGetIntegerv(GL_BLEND_SRC_ALPHA, &blendSrcA);
    glGetIntegerv(GL_BLEND_DST_ALPHA, &blendDstA);
    glGetIntegerv(GL_BLEND_EQUATION_RGB, &blendEqRgb);
    glGetIntegerv(GL_BLEND_EQUATION_ALPHA, &blendEqA);
    glGetIntegerv(GL_UNPACK_ALIGNMENT, &unpackAlign);
    glGetIntegerv(GL_UNPACK_ROW_LENGTH, &unpackRow);
    glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &unpackBuffer);
    scissor = glIsEnabled(GL_SCISSOR_TEST);
    depth = glIsEnabled(GL_DEPTH_TEST);
    cull = glIsEnabled(GL_CULL_FACE);
    blend = glIsEnabled(GL_BLEND);
    stencil = glIsEnabled(GL_STENCIL_TEST);
    polyOffset = glIsEnabled(GL_POLYGON_OFFSET_FILL);
    alphaCoverage = glIsEnabled(GL_SAMPLE_ALPHA_TO_COVERAGE);
    glGetBooleanv(GL_COLOR_WRITEMASK, colorMask);
    glGetBooleanv(GL_DEPTH_WRITEMASK, &depthMask);
  }
  static void enable(GLenum what, GLboolean on) { on ? glEnable(what) : glDisable(what); }
  void restore() const {
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(drawFb));
    glBindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(readFb));
    glViewport(viewport[0], viewport[1], viewport[2], viewport[3]);
    glUseProgram(static_cast<GLuint>(program));
    glBindVertexArray(static_cast<GLuint>(vao));
    glBindBuffer(GL_ARRAY_BUFFER, static_cast<GLuint>(arrayBuffer));
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(texture));
    glBindSampler(0, static_cast<GLuint>(sampler));
    glActiveTexture(static_cast<GLenum>(activeTexture));
    glBlendFuncSeparate(static_cast<GLenum>(blendSrcRgb), static_cast<GLenum>(blendDstRgb), static_cast<GLenum>(blendSrcA), static_cast<GLenum>(blendDstA));
    glBlendEquationSeparate(static_cast<GLenum>(blendEqRgb), static_cast<GLenum>(blendEqA));
    glPixelStorei(GL_UNPACK_ALIGNMENT, unpackAlign);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, unpackRow);
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, static_cast<GLuint>(unpackBuffer));
    enable(GL_SCISSOR_TEST, scissor);
    enable(GL_DEPTH_TEST, depth);
    enable(GL_CULL_FACE, cull);
    enable(GL_BLEND, blend);
    enable(GL_STENCIL_TEST, stencil);
    enable(GL_POLYGON_OFFSET_FILL, polyOffset);
    enable(GL_SAMPLE_ALPHA_TO_COVERAGE, alphaCoverage);
    glColorMask(colorMask[0], colorMask[1], colorMask[2], colorMask[3]);
    glDepthMask(depthMask);
  }
};

GLuint shader(GLenum kind, const char* src) {
  GLuint s = glCreateShader(kind);
  glShaderSource(s, 1, &src, nullptr);
  glCompileShader(s);
  GLint ok = 0;
  glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
  if (!ok) {
    char log[1024] = {0};
    glGetShaderInfoLog(s, sizeof log, nullptr, log);
    std::fprintf(stderr, "%s-sdl: the overlay's shader: %s\n", PE_LOG_TAG, log);
  }
  return s;
}

/** 3.1.6: Upload or fetch a cached GPU texture for a map quad (zero-copy BGRA upload + GPU swizzle). */
Host::GpuTexEntry* ensureMapTexture(Host& h, const GpuMapQuad& q) {
  if (q.handle <= 0) return nullptr;
  const int64_t key = q.fromCanvas ? -static_cast<int64_t>(q.handle) : static_cast<int64_t>(q.handle);
  auto it = h.mapTexPool.find(key);
  if (it != h.mapTexPool.end() && (!q.fromCanvas || it->second.version == q.version)) {
    it->second.lastUsed = ++h.mapTexTick;
    if (it->second.linear != q.linear) {
      it->second.linear = q.linear;
      glBindTexture(GL_TEXTURE_2D, it->second.tex);
      const GLint filt = q.linear ? GL_LINEAR : GL_NEAREST;
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filt);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filt);
    }
    return &it->second;
  }

  const uint8_t* ptr = nullptr;
  int w = 0, hh = 0, stride = 0;
  bool isBgra = false;
  bool haveRaw = false;
  if (q.fromCanvas) {
    haveRaw = canvasNative::rawSurface(q.handle, ptr, w, hh, stride, isBgra) && stride == w * 4;
  } else {
    haveRaw = canvasNative::rawImageSurface(q.handle, ptr, w, hh, stride, isBgra) && stride == w * 4;
  }
  if (!haveRaw) {
    bool ok = q.fromCanvas ? canvasNative::pixels(q.handle, h.mapUploadScratch, w, hh, true, false)
                           : canvasNative::imagePixels(q.handle, h.mapUploadScratch, w, hh, true, false);
    if (!ok || w <= 0 || hh <= 0 || h.mapUploadScratch.size() < static_cast<size_t>(w) * static_cast<size_t>(hh) * 4) {
      return nullptr;
    }
    ptr = h.mapUploadScratch.data();
    isBgra = false;
  }
  if (!ptr || w <= 0 || hh <= 0) return nullptr;

  Host::GpuTexEntry& entry = h.mapTexPool[key];
  if (!entry.tex) {
    glGenTextures(1, &entry.tex);
    glBindTexture(GL_TEXTURE_2D, entry.tex);
    const GLint filt = q.linear ? GL_LINEAR : GL_NEAREST;
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filt);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filt);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    entry.linear = q.linear;
  } else {
    glBindTexture(GL_TEXTURE_2D, entry.tex);
  }
  glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
  if (entry.w != w || entry.h != hh) {
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, hh, 0, GL_RGBA, GL_UNSIGNED_BYTE, ptr);
    entry.w = w;
    entry.h = hh;
  } else {
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, w, hh, GL_RGBA, GL_UNSIGNED_BYTE, ptr);
  }
  entry.version = q.version;
  entry.bgra = isBgra;
  entry.lastUsed = ++h.mapTexTick;
  if (sdlPerfCounters.enabled) sdlPerfCounters.underlayTexUploads++;

  // Keep LRU GPU texture pool bounded so satellite panning across whole countries stays lean on mobile GPUs.
  while (h.mapTexPool.size() > 180) {
    auto oldest = h.mapTexPool.end();
    for (auto pit = h.mapTexPool.begin(); pit != h.mapTexPool.end(); ++pit) {
      if (pit->first == key) continue;
      if (oldest == h.mapTexPool.end() || pit->second.lastUsed < oldest->second.lastUsed) oldest = pit;
    }
    if (oldest == h.mapTexPool.end()) break;
    if (oldest->second.tex) glDeleteTextures(1, &oldest->second.tex);
    h.mapTexPool.erase(oldest);
    if (sdlPerfCounters.enabled) sdlPerfCounters.underlayTexEvictions++;
  }
  return &entry;
}

/** 3.1.6: Render hardware-accelerated fullscreen map (satellite tiles + base map + AA vector routes + markers). */
bool drawGpuMap(int width, int height) {
  if (!sdlGpuUnderlayHook) return false;
  const GpuMapFrame* frame = sdlGpuUnderlayHook();
  if (!frame || !frame->active || frame->cssWidth <= 1.0f || frame->cssHeight <= 1.0f) return false;
  const uint64_t tStart = sdlPerfCounters.enabled ? SDL_GetPerformanceCounter() : 0;
  Host& h = host();
  const float cssW = frame->cssWidth;
  const float cssH = frame->cssHeight;
  const float pxPerCss = (cssW > 0.0f && cssH > 0.0f) ? 0.5f * (static_cast<float>(width) / cssW + static_cast<float>(height) / cssH) : 1.0f;
  const auto toNdcX = [cssW](float x) { return (x / cssW) * 2.0f - 1.0f; };
  const auto toNdcY = [cssH](float y) { return 1.0f - (y / cssH) * 2.0f; };

  if (!h.mapQuadProg) {
    const char* qvs =
        "#version 300 es\n"
        "layout(location=0) in vec2 aPos;\n"
        "layout(location=1) in vec2 aUv;\n"
        "out vec2 vUv;\n"
        "void main() {\n"
        "  vUv = aUv;\n"
        "  gl_Position = vec4(aPos, 0.0, 1.0);\n"
        "}\n";
    const char* qfs =
        "#version 300 es\n"
        "precision mediump float;\n"
        "uniform sampler2D uTex;\n"
        "uniform float uAlpha;\n"
        "uniform int uSwizzleBgra;\n"
        "in vec2 vUv;\n"
        "out vec4 color;\n"
        "void main() {\n"
        "  vec4 c = texture(uTex, vUv);\n"
        "  if (uSwizzleBgra != 0) c = c.bgra;\n"
        "  color = c * uAlpha;\n"
        "}\n";
    h.mapQuadProg = glCreateProgram();
    GLuint v = shader(GL_VERTEX_SHADER, qvs), f = shader(GL_FRAGMENT_SHADER, qfs);
    glAttachShader(h.mapQuadProg, v);
    glAttachShader(h.mapQuadProg, f);
    glLinkProgram(h.mapQuadProg);
    h.mapQuadTexLoc = glGetUniformLocation(h.mapQuadProg, "uTex");
    h.mapQuadAlphaLoc = glGetUniformLocation(h.mapQuadProg, "uAlpha");
    h.mapQuadBgraLoc = glGetUniformLocation(h.mapQuadProg, "uSwizzleBgra");
    glDeleteShader(v);
    glDeleteShader(f);
    glGenVertexArrays(1, &h.mapQuadVao);
    glGenBuffers(1, &h.mapQuadVbo);
    glBindVertexArray(h.mapQuadVao);
    glBindBuffer(GL_ARRAY_BUFFER, h.mapQuadVbo);
    glBufferData(GL_ARRAY_BUFFER, 16 * sizeof(float), nullptr, GL_STREAM_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), reinterpret_cast<void*>(2 * sizeof(float)));
  }

  if (!h.mapVecProg) {
    const char* vvs =
        "#version 300 es\n"
        "layout(location=0) in vec2 aPos;\n"
        "layout(location=1) in vec4 aCol;\n"
        "layout(location=2) in vec2 aEdge;\n"
        "out vec4 vCol;\n"
        "out vec2 vEdge;\n"
        "void main() {\n"
        "  vCol = aCol;\n"
        "  vEdge = aEdge;\n"
        "  gl_Position = vec4(aPos, 0.0, 1.0);\n"
        "}\n";
    const char* vfs =
        "#version 300 es\n"
        "precision mediump float;\n"
        "in vec4 vCol;\n"
        "in vec2 vEdge;\n"
        "out vec4 color;\n"
        "void main() {\n"
        "  float aa = clamp((1.0 - abs(vEdge.x)) / max(0.001, vEdge.y), 0.0, 1.0);\n"
        "  float a = vCol.a * aa;\n"
        "  color = vec4(vCol.rgb * a, a);\n"
        "}\n";
    h.mapVecProg = glCreateProgram();
    GLuint v = shader(GL_VERTEX_SHADER, vvs), f = shader(GL_FRAGMENT_SHADER, vfs);
    glAttachShader(h.mapVecProg, v);
    glAttachShader(h.mapVecProg, f);
    glLinkProgram(h.mapVecProg);
    glDeleteShader(v);
    glDeleteShader(f);
    glGenVertexArrays(1, &h.mapVecVao);
    glGenBuffers(1, &h.mapVecVbo);
    glBindVertexArray(h.mapVecVao);
    glBindBuffer(GL_ARRAY_BUFFER, h.mapVecVbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, 8 * sizeof(float), reinterpret_cast<void*>(2 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), reinterpret_cast<void*>(6 * sizeof(float)));
  }

  if (!h.mapCircProg) {
    const char* cvs =
        "#version 300 es\n"
        "layout(location=0) in vec2 aPos;\n"
        "layout(location=1) in vec2 aLocal;\n"
        "layout(location=2) in vec4 aFill;\n"
        "layout(location=3) in vec4 aRim;\n"
        "layout(location=4) in vec2 aParams;\n"
        "out vec2 vLocal;\n"
        "out vec4 vFill;\n"
        "out vec4 vRim;\n"
        "out vec2 vParams;\n"
        "void main() {\n"
        "  vLocal = aLocal;\n"
        "  vFill = aFill;\n"
        "  vRim = aRim;\n"
        "  vParams = aParams;\n"
        "  gl_Position = vec4(aPos, 0.0, 1.0);\n"
        "}\n";
    const char* cfs =
        "#version 300 es\n"
        "precision mediump float;\n"
        "in vec2 vLocal;\n"
        "in vec4 vFill;\n"
        "in vec4 vRim;\n"
        "in vec2 vParams;\n"
        "out vec4 color;\n"
        "void main() {\n"
        "  float d = length(vLocal);\n"
        "  float f = max(0.002, vParams.y);\n"
        "  float outer = 1.0 - smoothstep(1.0 - f, 1.0, d);\n"
        "  if (outer <= 0.001) discard;\n"
        "  float innerEdge = clamp(1.0 - vParams.x, 0.0, 1.0);\n"
        "  float fillT = 1.0 - smoothstep(innerEdge - f, innerEdge + f, d);\n"
        "  vec4 c = mix(vRim, vFill, fillT);\n"
        "  float a = c.a * outer;\n"
        "  color = vec4(c.rgb * a, a);\n"
        "}\n";
    h.mapCircProg = glCreateProgram();
    GLuint v = shader(GL_VERTEX_SHADER, cvs), f = shader(GL_FRAGMENT_SHADER, cfs);
    glAttachShader(h.mapCircProg, v);
    glAttachShader(h.mapCircProg, f);
    glLinkProgram(h.mapCircProg);
    glDeleteShader(v);
    glDeleteShader(f);
    glGenVertexArrays(1, &h.mapCircVao);
    glGenBuffers(1, &h.mapCircVbo);
    glBindVertexArray(h.mapCircVao);
    glBindBuffer(GL_ARRAY_BUFFER, h.mapCircVbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 14 * sizeof(float), reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 14 * sizeof(float), reinterpret_cast<void*>(2 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, 14 * sizeof(float), reinterpret_cast<void*>(4 * sizeof(float)));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, 14 * sizeof(float), reinterpret_cast<void*>(8 * sizeof(float)));
    glEnableVertexAttribArray(4);
    glVertexAttribPointer(4, 2, GL_FLOAT, GL_FALSE, 14 * sizeof(float), reinterpret_cast<void*>(12 * sizeof(float)));
  }

  glViewport(0, 0, width, height);
  glDisable(GL_DEPTH_TEST);
  glDisable(GL_CULL_FACE);
  glDisable(GL_STENCIL_TEST);
  glDisable(GL_POLYGON_OFFSET_FILL);
  glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
  glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
  glClearColor(frame->bgR, frame->bgG, frame->bgB, frame->bgA);
  glClear(GL_COLOR_BUFFER_BIT);
  glEnable(GL_BLEND);
  glBlendEquationSeparate(GL_FUNC_ADD, GL_FUNC_ADD);
  glBlendFuncSeparate(GL_ONE, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);

  // Pass 1: Textured GPU quads (satellite tiles + cached vector base map transformed in hardware!)
  if (!frame->quads.empty()) {
    glActiveTexture(GL_TEXTURE0);
    glBindSampler(0, 0);
    glUseProgram(h.mapQuadProg);
    if (h.mapQuadTexLoc >= 0) glUniform1i(h.mapQuadTexLoc, 0);
    glBindVertexArray(h.mapQuadVao);
    glBindBuffer(GL_ARRAY_BUFFER, h.mapQuadVbo);
    for (const GpuMapQuad& q : frame->quads) {
      if (q.alpha <= 0.001f) continue;
      Host::GpuTexEntry* tex = ensureMapTexture(h, q);
      if (!tex || !tex->tex) continue;
      glBindTexture(GL_TEXTURE_2D, tex->tex);
      if (h.mapQuadAlphaLoc >= 0) glUniform1f(h.mapQuadAlphaLoc, q.alpha);
      if (h.mapQuadBgraLoc >= 0) glUniform1i(h.mapQuadBgraLoc, tex->bgra ? 1 : 0);
      // Triangle strip: TL (0,1), TR (2,3), BL (6,7), BR (4,5)
      const float verts[16] = {
          toNdcX(q.dst[0]), toNdcY(q.dst[1]), q.uv[0], q.uv[1],
          toNdcX(q.dst[2]), toNdcY(q.dst[3]), q.uv[2], q.uv[1],
          toNdcX(q.dst[6]), toNdcY(q.dst[7]), q.uv[0], q.uv[3],
          toNdcX(q.dst[4]), toNdcY(q.dst[5]), q.uv[2], q.uv[3],
      };
      glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof(verts), verts);
      glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    }
  }

  // Pass 2: Batched hardware-AA vector polylines (City 50 km colored loops, GPS nav ribbon, tracks, zone border)
  if (!frame->polylines.empty()) {
    h.mapVecVerts.clear();
    const auto pushVert = [&](float px, float py, float r, float g, float b, float a, float u, float feather) {
      h.mapVecVerts.push_back(toNdcX(px));
      h.mapVecVerts.push_back(toNdcY(py));
      h.mapVecVerts.push_back(r);
      h.mapVecVerts.push_back(g);
      h.mapVecVerts.push_back(b);
      h.mapVecVerts.push_back(a);
      h.mapVecVerts.push_back(u);
      h.mapVecVerts.push_back(feather);
    };
    const auto emitRibbon = [&](const std::vector<float>& pts, float wCss, float r, float g, float b, float a) {
      if (pts.size() < 4 || wCss <= 0.1f || a <= 0.001f) return;
      const float aaPadCss = 0.85f / std::max(0.5f, pxPerCss);
      const float hw = wCss * 0.5f + aaPadCss;
      const float feather = std::clamp((1.35f / std::max(0.5f, pxPerCss)) / std::max(0.25f, hw), 0.02f, 0.95f);
      const size_t nPts = pts.size() / 2;
      bool prevValid = false;
      float prevLx = 0, prevLy = 0, prevRx = 0, prevRy = 0;
      float prevNx = 0, prevNy = 0;
      for (size_t i = 0; i + 1 < nPts; ++i) {
        const float x0 = pts[i * 2], y0 = pts[i * 2 + 1];
        const float x1 = pts[(i + 1) * 2], y1 = pts[(i + 1) * 2 + 1];
        if (!std::isfinite(x0) || !std::isfinite(y0) || !std::isfinite(x1) || !std::isfinite(y1)) {
          prevValid = false;
          continue;
        }
        // Quick viewport cull with generous stroke margin
        const float m = hw + 12.0f;
        if ((x0 < -m && x1 < -m) || (x0 > cssW + m && x1 > cssW + m) ||
            (y0 < -m && y1 < -m) || (y0 > cssH + m && y1 > cssH + m)) {
          prevValid = false;
          continue;
        }
        const float dx = x1 - x0;
        const float dy = y1 - y0;
        const float len = std::hypot(dx, dy);
        if (len < 0.05f) continue;
        const float nx = (-dy / len) * hw;
        const float ny = (dx / len) * hw;
        const float l0x = x0 + nx, l0y = y0 + ny;
        const float r0x = x0 - nx, r0y = y0 - ny;
        const float l1x = x1 + nx, l1y = y1 + ny;
        const float r1x = x1 - nx, r1y = y1 - ny;
        // Fill bevel join between previous and current segment so bends never show notches
        if (prevValid) {
          const float cross = prevNx * ny - prevNy * nx;
          if (std::fabs(cross) > 1e-4f) {
            if (cross > 0.0f) {
              pushVert(x0, y0, r, g, b, a, 0.0f, feather);
              pushVert(prevRx, prevRy, r, g, b, a, 1.0f, feather);
              pushVert(r0x, r0y, r, g, b, a, 1.0f, feather);
            } else {
              pushVert(x0, y0, r, g, b, a, 0.0f, feather);
              pushVert(prevLx, prevLy, r, g, b, a, -1.0f, feather);
              pushVert(l0x, l0y, r, g, b, a, -1.0f, feather);
            }
          }
        }
        pushVert(l0x, l0y, r, g, b, a, -1.0f, feather);
        pushVert(r0x, r0y, r, g, b, a, 1.0f, feather);
        pushVert(l1x, l1y, r, g, b, a, -1.0f, feather);
        pushVert(l1x, l1y, r, g, b, a, -1.0f, feather);
        pushVert(r0x, r0y, r, g, b, a, 1.0f, feather);
        pushVert(r1x, r1y, r, g, b, a, 1.0f, feather);
        prevValid = true;
        prevLx = l1x;
        prevLy = l1y;
        prevRx = r1x;
        prevRy = r1y;
        prevNx = nx;
        prevNy = ny;
      }
    };
    // Emit per-polyline (casing then core) to preserve exact back-to-front painter's order (selected route on top!)
    for (const GpuMapPolyline& pl : frame->polylines) {
      if (pl.casingWidth > 0.1f && pl.ca > 0.001f) {
        emitRibbon(pl.pts, pl.casingWidth, pl.cr, pl.cg, pl.cb, pl.ca);
      }
      emitRibbon(pl.pts, pl.width, pl.r, pl.g, pl.b, pl.a);
    }
    if (!h.mapVecVerts.empty()) {
      glUseProgram(h.mapVecProg);
      glBindVertexArray(h.mapVecVao);
      glBindBuffer(GL_ARRAY_BUFFER, h.mapVecVbo);
      glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(h.mapVecVerts.size() * sizeof(float)), h.mapVecVerts.data(), GL_STREAM_DRAW);
      glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(h.mapVecVerts.size() / 8));
    }
  }

  // Pass 3: Batched hardware-AA circular markers (depot S, GPS puck, car position, pins)
  if (!frame->circles.empty()) {
    h.mapCircVerts.clear();
    const auto pushC = [&](float px, float py, float lx, float ly, const GpuMapCircle& c, float rimRatio, float feather) {
      h.mapCircVerts.push_back(toNdcX(px));
      h.mapCircVerts.push_back(toNdcY(py));
      h.mapCircVerts.push_back(lx);
      h.mapCircVerts.push_back(ly);
      h.mapCircVerts.push_back(c.r);
      h.mapCircVerts.push_back(c.g);
      h.mapCircVerts.push_back(c.b);
      h.mapCircVerts.push_back(c.a);
      h.mapCircVerts.push_back(c.br);
      h.mapCircVerts.push_back(c.bg);
      h.mapCircVerts.push_back(c.bb);
      h.mapCircVerts.push_back(c.ba);
      h.mapCircVerts.push_back(rimRatio);
      h.mapCircVerts.push_back(feather);
    };
    const float aaCss = 1.25f / std::max(0.5f, pxPerCss);
    for (const GpuMapCircle& c : frame->circles) {
      if (c.radius <= 0.2f) continue;
      const float rOut = c.radius + c.borderWidth * 0.5f + aaCss;
      if (c.x < -rOut || c.x > cssW + rOut || c.y < -rOut || c.y > cssH + rOut) continue;
      const float rimRatio = std::clamp(c.borderWidth / std::max(0.5f, rOut), 0.0f, 0.95f);
      const float feather = std::clamp(aaCss / std::max(0.5f, rOut), 0.01f, 0.5f);
      pushC(c.x - rOut, c.y - rOut, -1.0f, -1.0f, c, rimRatio, feather);
      pushC(c.x + rOut, c.y - rOut,  1.0f, -1.0f, c, rimRatio, feather);
      pushC(c.x - rOut, c.y + rOut, -1.0f,  1.0f, c, rimRatio, feather);
      pushC(c.x - rOut, c.y + rOut, -1.0f,  1.0f, c, rimRatio, feather);
      pushC(c.x + rOut, c.y - rOut,  1.0f, -1.0f, c, rimRatio, feather);
      pushC(c.x + rOut, c.y + rOut,  1.0f,  1.0f, c, rimRatio, feather);
    }
    if (!h.mapCircVerts.empty()) {
      glUseProgram(h.mapCircProg);
      glBindVertexArray(h.mapCircVao);
      glBindBuffer(GL_ARRAY_BUFFER, h.mapCircVbo);
      glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(h.mapCircVerts.size() * sizeof(float)), h.mapCircVerts.data(), GL_STREAM_DRAW);
      glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(h.mapCircVerts.size() / 14));
    }
  }

  if (sdlPerfCounters.enabled) {
    const double freq = static_cast<double>(SDL_GetPerformanceFrequency());
    sdlPerfCounters.lastUnderlayMs = freq > 0.0 ? static_cast<double>(SDL_GetPerformanceCounter() - tStart) * 1000.0 / freq : 0.0;
    sdlPerfCounters.underlayQuads = static_cast<uint32_t>(frame->quads.size());
    sdlPerfCounters.underlayPolylines = static_cast<uint32_t>(frame->polylines.size());
    sdlPerfCounters.underlayCircles = static_cast<uint32_t>(frame->circles.size());
  }
  return true;
}

/** the overlay (platform/overlay.h) over the whole window, premultiplied */
void drawOverlay(int width, int height) {
  Host& h = host();
  const uint64_t tPaint0 = sdlPerfCounters.enabled ? SDL_GetPerformanceCounter() : 0;
  const OverlayImage img = sdlOverlay();
  if (sdlPerfCounters.enabled) {
    const double freq = static_cast<double>(SDL_GetPerformanceFrequency());
    sdlPerfCounters.lastOverlayPaintMs = freq > 0.0 ? static_cast<double>(SDL_GetPerformanceCounter() - tPaint0) * 1000.0 / freq : 0.0;
    sdlPerfCounters.lastOverlayUploadMs = 0.0;
  }
  if (!img.rgba || img.width <= 0 || img.height <= 0) return;
  if (!h.program) {
    const char* vs =
        "#version 300 es\n"
        "out vec2 uv;\n"
        "void main() {\n"
        "  vec2 p = vec2(float(gl_VertexID & 1), float(gl_VertexID >> 1));\n"
        "  uv = vec2(p.x, 1.0 - p.y);\n"   // (the picture's top row first)
        "  gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);\n"
        "}\n";
    const char* fs =
        "#version 300 es\n"
        "precision mediump float;\n"
        "uniform sampler2D picture;\n"
        "uniform int uSwizzleBgra;\n"
        "in vec2 uv;\n"
        "out vec4 color;\n"
        "void main() {\n"
        "  vec4 c = texture(picture, uv);\n"
        "  color = (uSwizzleBgra != 0) ? c.bgra : c;\n"
        "}\n";
    h.program = glCreateProgram();
    GLuint v = shader(GL_VERTEX_SHADER, vs), f = shader(GL_FRAGMENT_SHADER, fs);
    glAttachShader(h.program, v);
    glAttachShader(h.program, f);
    glLinkProgram(h.program);
    h.pictureLoc = glGetUniformLocation(h.program, "picture");
    h.overlayBgraLoc = glGetUniformLocation(h.program, "uSwizzleBgra");
    glDeleteShader(v);
    glDeleteShader(f);
    glGenVertexArrays(1, &h.vao);
    glGenTextures(1, &h.texture);
    glBindTexture(GL_TEXTURE_2D, h.texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    h.overlayVersion = img.version + 1;
  }
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, h.texture);
  glBindSampler(0, 0);
  if (img.version != h.overlayVersion || img.width != h.overlayW || img.height != h.overlayH) {
    const uint64_t tUp0 = sdlPerfCounters.enabled ? SDL_GetPerformanceCounter() : 0;
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
    if (img.width != h.overlayW || img.height != h.overlayH) glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, img.width, img.height, 0, GL_RGBA, GL_UNSIGNED_BYTE, img.rgba);
    else glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, img.width, img.height, GL_RGBA, GL_UNSIGNED_BYTE, img.rgba);
    h.overlayVersion = img.version;
    h.overlayW = img.width;
    h.overlayH = img.height;
    if (sdlPerfCounters.enabled) {
      const double freq = static_cast<double>(SDL_GetPerformanceFrequency());
      sdlPerfCounters.lastOverlayUploadMs = freq > 0.0 ? static_cast<double>(SDL_GetPerformanceCounter() - tUp0) * 1000.0 / freq : 0.0;
      sdlPerfCounters.overlayUploads++;
    }
  }
  glViewport(0, 0, width, height);
  glDisable(GL_DEPTH_TEST);
  glDisable(GL_CULL_FACE);
  glDisable(GL_STENCIL_TEST);
  glDisable(GL_POLYGON_OFFSET_FILL);
  glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
  glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
  glEnable(GL_BLEND);
  glBlendEquationSeparate(GL_FUNC_ADD, GL_FUNC_ADD);
  glBlendFuncSeparate(GL_ONE, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
  glUseProgram(h.program);
  if (h.pictureLoc >= 0) glUniform1i(h.pictureLoc, 0);
  if (h.overlayBgraLoc >= 0) glUniform1i(h.overlayBgraLoc, img.bgra ? 1 : 0);
  glBindVertexArray(h.vao);
  glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
}

void present() {
  Host& h = host();
  int pw = 0, ph = 0;
  SDL_GetWindowSizeInPixels(h.window, &pw, &ph);
  uint32_t fbo = 0;
  int bw = 0, bh = 0;
  plat::gl::native::drawingBuffer(fbo, bw, bh);
  Saved s;
  s.save();
  glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
  glDisable(GL_SCISSOR_TEST);
  if (sdlPerfCounters.enabled) {
    sdlPerfCounters.lastUnderlayMs = 0.0;
    sdlPerfCounters.lastBlitMs = 0.0;
  }
  const bool drewGpuMap = drawGpuMap(pw, ph);
  if (!drewGpuMap) {
    const uint64_t tBlit0 = sdlPerfCounters.enabled ? SDL_GetPerformanceCounter() : 0;
    if (fbo && bw > 0 && bh > 0) {
      // (the canvas stretched to the window, as a browser shows a canvas whose buffer is smaller than its box)
      glBindFramebuffer(GL_READ_FRAMEBUFFER, fbo);
      glBlitFramebuffer(0, 0, bw, bh, 0, 0, pw, ph, GL_COLOR_BUFFER_BIT, bw == pw && bh == ph ? GL_NEAREST : GL_LINEAR);
    } else {
      glClearColor(0.086f, 0.125f, 0.169f, 1);   // (the page's colour, #16202b)
      glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
      glClear(GL_COLOR_BUFFER_BIT);
    }
    if (sdlPerfCounters.enabled) {
      const double freq = static_cast<double>(SDL_GetPerformanceFrequency());
      sdlPerfCounters.lastBlitMs = freq > 0.0 ? static_cast<double>(SDL_GetPerformanceCounter() - tBlit0) * 1000.0 / freq : 0.0;
    }
  }
  drawOverlay(pw, ph);
  // (--shot: the window's picture as shown – the game's frame with the display drawn over it – before it is swapped away)
  if (!h.shotPath.empty()) {
    h.shotDone = plat::gl::savePng(h.shotPath, pw, ph, 0);
    h.shotPath.clear();
  }
  s.restore();
  SDL_GL_SwapWindow(h.window);
}

}  // namespace

bool open(const Options& options, std::string* why) {
  Host& h = host();
  if (h.window) return true;
  // (OpenGL ES through EGL wherever SDL can: the same driver path as the off-screen host and as Android)
  SDL_SetHint(SDL_HINT_VIDEO_FORCE_EGL, "1");
  h.appTitle = options.title.empty() ? std::string(PE_GAME_NAME) : options.title;
  SDL_SetHint(SDL_HINT_APP_NAME, h.appTitle.c_str());
#if defined(SDL_PLATFORM_ANDROID)
  // (the phone's back button: trap it so it comes as SDL_SCANCODE_AC_BACK, which the input layer
  //  maps to BrowserBack/GoBack and the game handles as "back" – plat::backGuard then guards it)
  SDL_SetHint(SDL_HINT_ANDROID_TRAP_BACK_BUTTON, "1");
#endif
#if defined(SDL_PLATFORM_WINDOWS) || defined(SDL_PLATFORM_MACOS)
  // (v22/apps: Windows and macOS have no OpenGL ES of their own – the packages carry ANGLE's libEGL and
  //  libGLESv2 beside the program, the very libraries it is linked with; SDL is told to load those)
  SDL_SetHint(SDL_HINT_OPENGL_ES_DRIVER, "1");
  if (const char* base = SDL_GetBasePath()) {
#if defined(SDL_PLATFORM_WINDOWS)
    const std::string egl = std::string(base) + "libEGL.dll", gles = std::string(base) + "libGLESv2.dll";
#else
    // (in a .app SDL_GetBasePath is Resources/: the libraries are in Frameworks/ beside it)
    std::string egl = std::string(base) + "libEGL.dylib", gles = std::string(base) + "libGLESv2.dylib";
    if (!SDL_GetPathInfo(egl.c_str(), nullptr)) egl = std::string(base) + "../Frameworks/libEGL.dylib", gles = std::string(base) + "../Frameworks/libGLESv2.dylib";
#endif
    if (SDL_GetPathInfo(egl.c_str(), nullptr) && SDL_GetPathInfo(gles.c_str(), nullptr)) {
      SDL_SetHint(SDL_HINT_EGL_LIBRARY, egl.c_str());
      SDL_SetHint(SDL_HINT_OPENGL_LIBRARY, gles.c_str());
    }
  }
#endif
  if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_EVENTS)) {
    if (why) *why = SDL_GetError();
    return false;
  }
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
  SDL_GL_SetAttribute(SDL_GL_RED_SIZE, 8);
  SDL_GL_SetAttribute(SDL_GL_GREEN_SIZE, 8);
  SDL_GL_SetAttribute(SDL_GL_BLUE_SIZE, 8);
  // (no alpha in the window: a compositor would see through it; no depth: the game draws into its own framebuffer)
  SDL_GL_SetAttribute(SDL_GL_ALPHA_SIZE, 0);
  SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 0);
  SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
  h.window = SDL_CreateWindow(options.title.c_str(), options.width, options.height, SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | SDL_WINDOW_HIGH_PIXEL_DENSITY);
  if (!h.window) {
    if (why) *why = SDL_GetError();
    SDL_Quit();
    return false;
  }
  h.gl = SDL_GL_CreateContext(h.window);
  if (!h.gl || !SDL_GL_MakeCurrent(h.window, h.gl)) {
    if (why) *why = SDL_GetError();
    SDL_DestroyWindow(h.window);
    h.window = nullptr;
    SDL_Quit();
    return false;
  }
  SDL_GL_SetSwapInterval(options.vsync ? 1 : 0);
  plat::gl::native::adoptCurrentContext();
  {
    // (the game's framebuffer, as main_web makes the context on the page's canvas before the game)
    int pw = 0, ph = 0;
    SDL_GetWindowSizeInPixels(h.window, &pw, &ph);
    plat::gl::createContext("view", std::max(1, pw), std::max(1, ph));
  }
  // (the hands that are not there are no reason to fail)
  SDL_InitSubSystem(SDL_INIT_GAMEPAD);
  if (options.audio && SDL_InitSubSystem(SDL_INIT_AUDIO)) {
    SDL_AudioSpec spec{SDL_AUDIO_F32, 2, static_cast<int>(h.audioRate)};
    h.audio = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, nullptr, nullptr);
    if (h.audio) SDL_ResumeAudioStreamDevice(h.audio);
    else std::fprintf(stderr, "%s-sdl: no sound (%s)\n", PE_LOG_TAG, SDL_GetError());
  }
  sized(false);
  sdlGpuUnderlaySupported = true;
  dom::native::setPointerLockHook([](bool locked) -> bool {
    Host& cur = host();
    if (!cur.window) return false;
    const bool ok = SDL_SetWindowRelativeMouseMode(cur.window, locked);
    if (ok) {
      cur.relativeMouse = locked;
      if (locked) cur.overlayMouse = false;
    }
    return ok;
  });
  return true;
}

void attach(const dom::El& canvas) {
  Host& h = host();
  h.canvas = canvas;
  if (!canvas.parentElement()) dom::body().append(canvas);
  sized(true);
}

bool frame() {
  Host& h = host();
  if (!h.window) return false;
  SDL_Event ev;
  while (SDL_PollEvent(&ev)) event(ev);
  if (h.quit) return false;
  while (h.background && !h.quit) {
    // (in the background: nothing is drawn – only the events are waited for, and what the network answered is taken)
    if (SDL_WaitEventTimeout(&ev, 200)) event(ev);
    plat::native::pump();
  }
  if (h.quit) return false;
  readPads();
  // (2.4, lane n: a field of the page waits for text – the keyboard, on a phone the one on the screen)
  {
    const bool want = sdlOverlayWantsText && sdlOverlayWantsText();
    if (want != SDL_TextInputActive(h.window)) {
      if (want) SDL_StartTextInput(h.window);
      else SDL_StopTextInput(h.window);
    }
  }
  // what is due in the host's queue (answers of fetch, timers): for a while, not for ever – the picture waits
  const double until = plat::nowMs() + 12;
  while (plat::native::pump() > 0 && plat::nowMs() < until) {
  }
  const int ran = plat::native::runFrames();
  h.callbacks += ran;
  if (ran > 0) h.pictures++;
  feedAudio();
  present();
  return !h.quit;
}

void touch(const std::string& type, double x, double y) {
  // (as SDL tells of a finger: the same way through event() as a real one – 2.4, lane n: the scripted runs)
  Host& h = host();
  if (!h.window) return;
  const double W = std::max(1.0, static_cast<double>(plat::innerWidth())), H = std::max(1.0, static_cast<double>(plat::innerHeight()));
  SDL_Event ev{};
  ev.type = type == "down" ? SDL_EVENT_FINGER_DOWN : type == "up" ? SDL_EVENT_FINGER_UP : SDL_EVENT_FINGER_MOTION;
  ev.tfinger.touchID = 0x7a7a;
  ev.tfinger.fingerID = 0x5c;
  ev.tfinger.x = static_cast<float>(x / W);
  ev.tfinger.y = static_cast<float>(y / H);
  ev.tfinger.pressure = type == "up" ? 0 : 1;
  ev.tfinger.windowID = SDL_GetWindowID(h.window);
  event(ev);
}

long callbacksRun() { return host().callbacks; }
long picturesShown() { return host().pictures; }

bool screenshot(const std::string& path) {
  // (the next picture shown is written: present() reads the window's own framebuffer, the display over the game's frame)
  Host& h = host();
  h.shotPath = path;
  h.shotDone = false;
  present();
  return h.shotDone;
}

std::string rendererName() { return plat::gl::rendererName(); }

std::string videoDriver() {
  const char* d = SDL_GetCurrentVideoDriver();
  return d ? d : "none";
}

void setTitle(const std::string& title) {
  Host& h = host();
  if (!title.empty()) h.appTitle = title;
  if (h.window) SDL_SetWindowTitle(h.window, title.c_str());
}

const std::string& appTitle() { return host().appTitle; }

bool showConfirmDialog(const std::string& text) {
  Host& h = host();
  if (!h.window || h.inConfirm || !sdlOverlayPointerHook) return plat::native::confirmAnswer;
  h.inConfirm = true;
  const bool wasRelative = h.relativeMouse;
  if (wasRelative) SDL_SetWindowRelativeMouseMode(h.window, false);

  bool done = false;
  bool answer = false;
  dom::El backdrop = dom::el("div", "pe-confirm-backdrop");
  backdrop.style("position", "fixed");
  backdrop.style("inset", "0");
  backdrop.style("z-index", "2147483000");
  backdrop.style("background", "rgba(6, 12, 20, 0.74)");
  backdrop.style("display", "flex");
  backdrop.style("align-items", "center");
  backdrop.style("justify-content", "center");
  backdrop.style("padding", "20px");
  backdrop.style("pointer-events", "auto");

  dom::El card = dom::el("div", "pe-confirm-card");
  card.style("background", "#141e2b");
  card.style("color", "#f2f6fb");
  card.style("border", "1px solid rgba(255, 255, 255, 0.18)");
  card.style("border-radius", "14px");
  card.style("padding", "18px 20px");
  card.style("max-width", "440px");
  card.style("width", "100%");
  card.style("display", "flex");
  card.style("flex-direction", "column");
  card.style("gap", "14px");
  card.style("font-family", "sans-serif");

  dom::El titleEl = dom::el("div", "pe-confirm-title", h.appTitle.empty() ? std::string(PE_GAME_NAME) : h.appTitle);
  titleEl.style("font-weight", "700");
  titleEl.style("font-size", "17px");
  titleEl.style("color", "#ffffff");

  dom::El msgEl = dom::el("div", "pe-confirm-msg", text);
  msgEl.style("font-size", "14px");
  msgEl.style("line-height", "1.45");
  msgEl.style("color", "#d6e2f0");
  msgEl.style("white-space", "pre-wrap");

  dom::El row = dom::el("div", "pe-confirm-actions");
  row.style("display", "flex");
  row.style("justify-content", "flex-end");
  row.style("gap", "10px");
  row.style("margin-top", "4px");

  dom::El cancelBtn = dom::el("button", "pe-confirm-cancel", "Cancel");
  cancelBtn.type("button");
  cancelBtn.style("min-width", "96px");
  cancelBtn.style("min-height", "44px");
  cancelBtn.style("padding", "10px 16px");
  cancelBtn.style("border-radius", "10px");
  cancelBtn.style("border", "1px solid rgba(255, 255, 255, 0.22)");
  cancelBtn.style("background", "#223042");
  cancelBtn.style("color", "#f2f6fb");
  cancelBtn.style("font-size", "14px");
  cancelBtn.style("font-weight", "600");
  cancelBtn.onclick([&] {
    answer = false;
    done = true;
  });

  dom::El okBtn = dom::el("button", "pe-confirm-ok", "OK");
  okBtn.type("button");
  okBtn.style("min-width", "96px");
  okBtn.style("min-height", "44px");
  okBtn.style("padding", "10px 16px");
  okBtn.style("border-radius", "10px");
  okBtn.style("border", "none");
  okBtn.style("background", "#2c7be5");
  okBtn.style("color", "#ffffff");
  okBtn.style("font-size", "14px");
  okBtn.style("font-weight", "700");
  okBtn.onclick([&] {
    answer = true;
    done = true;
  });

  row.append(cancelBtn, okBtn);
  card.append(titleEl, msgEl, row);
  backdrop.append(card);
  dom::body().append(backdrop);

  auto handleModalEvent = [&](const SDL_Event& ev) {
    switch (ev.type) {
      case SDL_EVENT_QUIT:
      case SDL_EVENT_WINDOW_CLOSE_REQUESTED:
        h.quit = true;
        answer = false;
        done = true;
        break;
      case SDL_EVENT_WINDOW_RESIZED:
      case SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED:
      case SDL_EVENT_WINDOW_DISPLAY_SCALE_CHANGED:
      case SDL_EVENT_DISPLAY_ORIENTATION:
        sized(true);
        break;
      case SDL_EVENT_KEY_DOWN:
        if (ev.key.scancode == SDL_SCANCODE_ESCAPE || ev.key.scancode == SDL_SCANCODE_AC_BACK) {
          answer = false;
          done = true;
        } else if (ev.key.scancode == SDL_SCANCODE_RETURN || ev.key.scancode == SDL_SCANCODE_KP_ENTER) {
          answer = true;
          done = true;
        }
        break;
      case SDL_EVENT_MOUSE_BUTTON_DOWN:
      case SDL_EVENT_MOUSE_BUTTON_UP:
        if (ev.button.which != SDL_TOUCH_MOUSEID) {
          const int b = buttonOf(ev.button.button);
          if (b == 0) {
            toOverlay(ev.type == SDL_EVENT_MOUSE_BUTTON_DOWN ? "down" : "up", -1, ev.button.x / h.cssScale, ev.button.y / h.cssScale, b);
          }
        }
        break;
      case SDL_EVENT_MOUSE_MOTION:
        if (ev.motion.which != SDL_TOUCH_MOUSEID) {
          toOverlay("move", -1, ev.motion.x / h.cssScale, ev.motion.y / h.cssScale, 0);
        }
        break;
      case SDL_EVENT_FINGER_DOWN:
      case SDL_EVENT_FINGER_MOTION:
      case SDL_EVENT_FINGER_UP:
      case SDL_EVENT_FINGER_CANCELED: {
        const char* otype = ev.type == SDL_EVENT_FINGER_DOWN     ? "down"
                            : ev.type == SDL_EVENT_FINGER_MOTION ? "move"
                            : ev.type == SDL_EVENT_FINGER_UP     ? "up"
                                                                 : "cancel";
        const double fx = ev.tfinger.x * plat::innerWidth();
        const double fy = ev.tfinger.y * plat::innerHeight();
        toOverlay(otype, static_cast<int64_t>(ev.tfinger.fingerID), fx, fy, 0);
        break;
      }
      default:
        break;
    }
  };

  while (!done && !h.quit) {
    present();
    SDL_Event ev;
    if (SDL_WaitEventTimeout(&ev, 33)) {
      handleModalEvent(ev);
      while (!done && !h.quit && SDL_PollEvent(&ev)) handleModalEvent(ev);
    }
  }

  backdrop.remove();
  if (wasRelative && !h.quit) SDL_SetWindowRelativeMouseMode(h.window, true);
  h.inConfirm = false;
  if (!h.quit) present();
  return answer;
}

void close() {
  Host& h = host();
  sdlGpuUnderlaySupported = false;
  if (h.window && h.relativeMouse) SDL_SetWindowRelativeMouseMode(h.window, false);
  h.relativeMouse = false;
  dom::native::setPointerLockHook(nullptr);
  plat::native::flushLocalStorage();
  for (const Pad& p : h.pads) SDL_CloseGamepad(p.pad);
  h.pads.clear();
  plat::native::setGamepads({});
  if (h.audio) SDL_DestroyAudioStream(h.audio);
  h.audio = nullptr;
  if (h.gl) SDL_GL_DestroyContext(h.gl);
  h.gl = nullptr;
  if (h.window) SDL_DestroyWindow(h.window);
  h.window = nullptr;
  h.canvas = dom::El();
  SDL_Quit();
  // (2.2.3: open() may come again in this process – Android makes the activity anew and main runs a second time.
  //  Nothing of this window may be left: not `quit` – the next window would close at once –, not the overlay's
  //  program and textures – handles of the context that has gone –, not the fingers or the background)
  plat::gl::native::forgetContext();
  h = Host();
}

std::string besideProgram(const char* name, const char* mustHave) {
  const char* base = SDL_GetBasePath();
  if (!base) return "";
  const std::string dir = std::string(base) + name;
  return std::filesystem::exists(dir + "/" + mustHave) ? dir : "";
}

std::vector<std::string> deviceLanguages(const std::vector<std::string>& fallback) {
  std::vector<std::string> out;
  int n = 0;
  if (SDL_Locale** locales = SDL_GetPreferredLocales(&n)) {
    for (int i = 0; i < n; i++) {
      if (!locales[i] || !locales[i]->language) continue;
      std::string l = locales[i]->language;
      if (locales[i]->country) out.push_back(l + "-" + locales[i]->country);
      out.push_back(l);
    }
    SDL_free(locales);
  }
  if (out.empty()) return fallback;
  return out;
}

void installAndroidPlatform(const char* fontDir) {
#if defined(SDL_PLATFORM_ANDROID)
  plat::native::setFileReader([](const std::string& path, Bytes& out) {
    size_t n = 0;
    void* data = SDL_LoadFile(path.c_str(), &n);
    if (!data) return false;
    out.assign(static_cast<const uint8_t*>(data), static_cast<const uint8_t*>(data) + n);
    SDL_free(data);
    return true;
  });
  if (fontDir && *fontDir) canvasFonts::useFontDir(fontDir);
  plat::native::setNetwork(sdl::androidFetch);
  plat::native::setSecureStreams(sdl::androidSecureStream);
#else
  (void)fontDir;
#endif
}

void installStorage(const char* org, const char* app) {
  if (char* pref = SDL_GetPrefPath(org, app)) {
    plat::native::keepLocalStorage(std::string(pref) + "localStorage.txt");
    plat::native::keepBlobs(std::string(pref) + "blobs");
    SDL_free(pref);
  }
}

}  // namespace fs::sdl
