// SPDX-License-Identifier: AGPL-3.0-only
// Origin: none – new in 2.3 (issue #4 item 1): the report descriptor of a HID device.
#include "input/hidreport.h"

#include <algorithm>

namespace fs::hid {

namespace {

/** the short item's first byte: bits 0…1 the size, 2…3 the type, 4…7 the tag */
enum Type : uint8_t { MAIN = 0, GLOBAL = 1, LOCAL = 2 };

/** a long item (0xfe): its size and the bytes it skips */
constexpr uint8_t LONG_ITEM = 0xfe;

/** the state a descriptor builds up as it is read */
struct State {
  uint8_t usagePage = 0;
  int reportSize = 0;
  int reportCount = 0;
  int logicalMin = 0;
  int logicalMax = 0;
  int usageMin = 0;
  int usageMax = 0;
  /** the bit where the next input item begins in the report */
  int bitPos = 0;
};

/** the size of an item's data, by the two size bits (0, 1, 2, then 4 for the long item) */
int dataSize(uint8_t b) {
  switch (b & 3) {
    case 0: return 0;
    case 1: return 1;
    case 2: return 2;
    default: return 4;
  }
}

/** the value of an item's data (up to 4 bytes, little endian) */
int dataValue(const uint8_t* p, int n) {
  int v = 0;
  for (int i = 0; i < n && i < 4; i++) v |= static_cast<int>(p[i]) << (8 * i);
  return v;
}

}  // namespace

Layout parseDescriptor(const uint8_t* desc, int len) {
  Layout out;
  if (!desc || len <= 0) return out;
  State st;
  // (the buttons of one input item, collected until the item is added)
  std::vector<Field> pending;
  const uint8_t* p = desc;
  const uint8_t* end = desc + len;

  while (p < end) {
    const uint8_t head = *p++;
    if (head == LONG_ITEM) {
      // (a long item: one size byte, one tag byte, then its data – none of it is an input)
      if (p >= end) break;
      const int n = *p++;
      p++;  // (the tag)
      p += n;
      continue;
    }
    const int n = dataSize(head);
    if (p + n > end) break;
    const uint8_t* data = p;
    p += n;
    const int value = dataValue(data, n);
    const uint8_t type = (head >> 2) & 3;
    const uint8_t tag = head >> 4;

    if (type == GLOBAL) {
      switch (tag) {
        case 0x0: st.usagePage = static_cast<uint8_t>(value); break;              // Usage Page
        case 0x1: st.logicalMin = value; break;                                   // Logical Minimum
        case 0x2: st.logicalMax = value; break;                                   // Logical Maximum
        case 0x7: st.reportSize = value; break;                                   // Report Size
        case 0x9: st.reportCount = value; break;                                  // Report Count
        default: break;
      }
    } else if (type == LOCAL) {
      switch (tag) {
        case 0x1: st.usageMin = value; break;                                     // Usage Minimum
        case 0x2: st.usageMax = value; break;                                     // Usage Maximum
        default: break;
      }
    } else if (type == MAIN) {
      if (tag == 0x8) {  // Input
        // (one input item: reportCount fields of reportSize bits, in order)
        const bool constant = (value & 1) != 0;  // (the constant bit: padding, not a field)
        const bool relative = (value & 2) != 0;
        (void)relative;  // (the game reads absolute axes only)
        for (int i = 0; i < st.reportCount; i++) {
          if (constant) {  // (padding: not a field, but it still takes its bits)
            st.bitPos += st.reportSize;
            continue;
          }
          Field f;
          f.byte = st.bitPos / 8;
          f.bit = st.bitPos % 8;
          f.width = st.reportSize;
          if (st.usagePage == 0x09) {  // Usage Page (Button)
            f.kind = Field::Kind::button;
            f.button = st.usageMin + i;  // (the buttons are numbered from Usage Minimum)
            f.logicalMin = 0;
            f.logicalMax = 1;
          } else {  // an axis (Generic Desktop: X, Y, Z … by the order they come)
            f.kind = Field::Kind::axis;
            f.logicalMin = st.logicalMin;
            f.logicalMax = st.logicalMax;
          }
          if (f.kind == Field::Kind::axis) out.axes.push_back(f);
          else out.buttons.push_back(f);
          st.bitPos += st.reportSize;
        }
        // (the report is as wide as the bits of its items so far)
        out.reportBytes = std::max(out.reportBytes, (st.bitPos + 7) / 8);
        pending.clear();
      }
      // (0x9 Output, 0xb Feature: their bits are not read as input; the game skips them)
      else if (tag == 0x9 || tag == 0xb) {
        st.bitPos += st.reportSize * st.reportCount;
      }
      st.usageMin = 0;
      st.usageMax = 0;
    }
  }
  out.ok = !out.axes.empty() || !out.buttons.empty();
  return out;
}

Reading readReport(const Layout& layout, const uint8_t* report, int len) {
  Reading out;
  out.axes.reserve(layout.axes.size());
  out.buttons.reserve(layout.buttons.size());
  for (const Field& f : layout.axes) {
    // (the field's bits: little endian, as a HID report stores them)
    uint32_t raw = 0;
    for (int i = 0; i < f.width && i < 32; i++) {
      const int bit = f.bit + i;
      const int byte = f.byte + bit / 8;
      if (byte < 0 || byte >= len) break;
      if ((report[byte] >> (bit % 8)) & 1) raw |= 1u << i;
    }
    const double span = static_cast<double>(f.logicalMax - f.logicalMin);
    double v = span > 0 ? static_cast<double>(raw - f.logicalMin) / span : 0.0;
    out.axes.push_back(std::clamp(v, 0.0, 1.0));
  }
  for (const Field& f : layout.buttons) {
    const int byte = f.byte;
    const bool on = byte >= 0 && byte < len && ((report[byte] >> f.bit) & 1) != 0;
    out.buttons.push_back(on);
  }
  return out;
}

}  // namespace fs::hid
