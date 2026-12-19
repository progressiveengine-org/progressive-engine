// LINK: input core
// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The report descriptor of a HID device (input/hidreport.h): the Logitech Attack 3
 * (046d:c214) as the device itself reports it, checked against reports actually
 * received from it (issue #4 item 1).
 *
 *   tools/t.sh hidreport_test
 */
#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>

#include "core/js.h"
#include "input/hidreport.h"

using namespace fs;
using namespace fs::hid;

namespace {

/** the descriptor read from the device (/dev/hidraw0, HIDIOCGRDESC): 74 bytes */
const uint8_t ATTACK3[] = {
    0x05, 0x01, 0x09, 0x04, 0xa1, 0x01, 0xa1, 0x02, 0x15, 0x00, 0x26, 0xff, 0x00, 0x35, 0x00, 0x46, 0xff, 0x00, 0x75, 0x08, 0x95, 0x03, 0x09, 0x30, 0x09, 0x31, 0x09, 0x32, 0x81, 0x02,
    0x25, 0x01, 0x45, 0x01, 0x75, 0x01, 0x95, 0x0b, 0x05, 0x09, 0x19, 0x01, 0x29, 0x0b, 0x81, 0x02, 0x75, 0x01, 0x95, 0x05, 0x81, 0x01, 0xc0, 0xa1, 0x02, 0x26, 0xff, 0x00, 0x46, 0xff, 0x00,
    0x75, 0x08, 0x95, 0x04, 0x06, 0x00, 0xff, 0x09, 0x01, 0xb1, 0x02, 0xc0, 0xc0,
};

/** a report as the device sent it, stick centred, no button */
const uint8_t REST[] = {0x80, 0x80, 0xb1, 0x00, 0x00};
/** the same with the stick to the right */
const uint8_t MOVED[] = {0x97, 0x80, 0xb1, 0x00, 0x00};

}  // namespace

int main() {
  std::printf("  the Attack 3's descriptor: three axes and eleven buttons\n");
  {
    const Layout l = parseDescriptor(ATTACK3, static_cast<int>(sizeof(ATTACK3)));
    assert(l.ok);
    assert(l.reportBytes == 5);
    assert(l.axes.size() == 3);
    assert(l.buttons.size() == 11);
    for (int i = 0; i < 3; i++) {
      assert(l.axes[i].byte == i && l.axes[i].width == 8);
      assert(l.axes[i].logicalMin == 0 && l.axes[i].logicalMax == 255);
    }
    for (int i = 0; i < 8; i++) assert(l.buttons[i].byte == 3 && l.buttons[i].bit == i);
    for (int i = 8; i < 11; i++) assert(l.buttons[i].byte == 4 && l.buttons[i].bit == i - 8);
    assert(l.buttons.front().button == 1 && l.buttons.back().button == 11);
  }

  std::printf("  a report at rest: the two centred axes, the throttle at its own rest\n");
  {
    const Layout l = parseDescriptor(ATTACK3, static_cast<int>(sizeof(ATTACK3)));
    const Reading r = readReport(l, REST, static_cast<int>(sizeof(REST)));
    assert(r.axes.size() == 3);
    // the stick's two axes sit in the middle (0x80 of 0…255)
    assert(std::abs(r.axes[0] - 0.5) < 0.01);
    assert(std::abs(r.axes[1] - 0.5) < 0.01);
    // the throttle wheel is a rotary: its rest is wherever it was left (here 0xb1), not the middle
    assert(r.axes[2] > 0.68 && r.axes[2] < 0.71);
    for (bool b : r.buttons) assert(!b);
  }

  std::printf("  a report with the stick to the right: that axis moves\n");
  {
    const Layout l = parseDescriptor(ATTACK3, static_cast<int>(sizeof(ATTACK3)));
    const Reading r = readReport(l, MOVED, static_cast<int>(sizeof(MOVED)));
    assert(r.axes[0] > 0.55 && r.axes[0] < 0.62);   // 0x97 of 0…255
    assert(std::abs(r.axes[1] - 0.5) < 0.01);
    for (bool b : r.buttons) assert(!b);
  }

  std::printf("  a button: the bits the device reports\n");
  {
    const Layout l = parseDescriptor(ATTACK3, static_cast<int>(sizeof(ATTACK3)));
    const uint8_t b1[] = {0x80, 0x80, 0xb1, 0x01, 0x00};
    const uint8_t b9[] = {0x80, 0x80, 0xb1, 0x00, 0x01};
    const uint8_t b11[] = {0x80, 0x80, 0xb1, 0x00, 0x04};
    const Reading r1 = readReport(l, b1, 5);
    const Reading r9 = readReport(l, b9, 5);
    const Reading r11 = readReport(l, b11, 5);
    assert(r1.buttons[0] && !r1.buttons[8]);
    assert(r9.buttons[8] && !r9.buttons[0]);
    assert(r11.buttons[10] && !r11.buttons[9]);
    int held = 0;
    for (bool b : r1.buttons) held += b ? 1 : 0;
    assert(held == 1);
  }

  std::printf("  a descriptor that is not readable: nothing\n");
  {
    const uint8_t junk[] = {0x00, 0x00, 0x00};
    const Layout l = parseDescriptor(junk, 3);
    assert(!l.ok);
    assert(l.axes.empty() && l.buttons.empty());
  }

  std::printf("hidreport_test: ok\n");
  return 0;
}
