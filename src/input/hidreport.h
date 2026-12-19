// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Reading a HID report descriptor and the reports that follow it (issue #4 item 1).
 *
 * A HID device describes itself: a report descriptor says how many bits each input
 * is, in which order, and what it is (an axis, a button, padding).  The browser hands
 * the raw bytes of a report to the game (platform/web/hid_web.cpp → hidTakeReport);
 * this is what turns them into axes and buttons the input layer can use (input/input.h
 * Pad) without knowing the device – the descriptor decides, and one device's
 * descriptor is not another's.
 *
 * Only what the game reads is parsed: the main input collection's axes and buttons
 * (Usage Page Generic Desktop / Button, Input items).  Feature and Output items,
 * vendor pages and reports of another report id are skipped.
 *
 * The Logitech Attack 3 (046d:c214), checked against the device itself:
 *
 *     05 01 09 04 a1 01 a1 02 15 00 26 ff 00 35 00 46 ff 00 75 08 95 03
 *     09 30 09 31 09 32 81 02 25 01 45 01 75 01 95 0b 05 09 19 01 29 0b
 *     81 02 75 01 95 05 81 01 c0 a1 02 26 ff 00 46 ff 00 75 08 95 04
 *     06 00 ff 09 01 b1 02 c0 c0
 *
 *   byte 0 … 2   X, Y, Z – three 8-bit axes (Z is the throttle wheel)
 *   byte 3       buttons 1…8   (one bit each)
 *   byte 4       buttons 9…11  (three bits), then five bits of padding
 *
 * = 3×8 + 11 + 5 = 40 bits = the 5 bytes every report of it carries.
 */
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace fs::hid {

/** One input of the device: an axis or a button, by where its bits are in a report. */
struct Field {
  enum class Kind { axis, button };
  Kind kind = Kind::axis;
  /** the byte it begins in (0-based) */
  int byte = 0;
  /** the bit it begins at in that byte (0 = least significant) */
  int bit = 0;
  /** how wide it is (8 for an axis, 1 for a button) */
  int width = 8;
  /** for an axis: what the device reports at rest and at the end (0…255) */
  int logicalMin = 0;
  int logicalMax = 255;
  /** for a button: its number, 1-based (as the descriptor's Usage Min/Max gives it) */
  int button = 0;
};

/** What the descriptor says of one device's input reports. */
struct Layout {
  std::vector<Field> axes;     // in the order the descriptor lists them
  std::vector<Field> buttons;  // in the order the descriptor lists them
  /** bytes an input report of this device has */
  int reportBytes = 0;
  /** false: the descriptor could not be read (no axes and no buttons) */
  bool ok = false;
};

/** The axes and buttons of a report descriptor – false when it is not readable. */
Layout parseDescriptor(const uint8_t* desc, int len);

/** The values a report gives, by the layout the descriptor described. */
struct Reading {
  std::vector<double> axes;     // each 0…1 (mid = 0.5), by index in Layout::axes
  std::vector<bool> buttons;    // by index in Layout::buttons
};

/** Read one report's bytes into axes and buttons (`layout` from parseDescriptor). */
Reading readReport(const Layout& layout, const uint8_t* report, int len);

}  // namespace fs::hid
