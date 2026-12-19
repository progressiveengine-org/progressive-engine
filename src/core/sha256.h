// SPDX-License-Identifier: AGPL-3.0-only
/**
 * SHA-256 (FIPS 180-4): the name of an imported asset is the hash of its bytes, so the same file brought by two
 * patches is stored once (docs/EDITOR.md 3.4 "same asset id").  (New in 2.3: there is no file of the original.)
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace fs {

/** the 32 bytes of the hash of `n` bytes */
std::array<uint8_t, 32> sha256(const uint8_t* data, size_t n);
/** … as 64 lower-case hex digits */
std::string sha256Hex(const uint8_t* data, size_t n);

}  // namespace fs
