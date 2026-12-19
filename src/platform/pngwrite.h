// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 2.6.0 (lane c): a picture as the bytes of a PNG file – in the browser as natively, so that a picture of the
 * world can be handed to the player as a file (plat::saveFile) wherever the game runs.  (plat::gl::savePng writes
 * a file with libpng and exists natively only.)  8 bits a channel, RGB, deflated with zlib (which the game has
 * for the map's files), each row filtered by what makes it smallest of none / left / above.
 */
#pragma once

#include <cstdint>
#include <vector>

namespace fs {

/**
 * `rgba`: width × height × 4 bytes, the first row the picture's bottom one when `bottomUp` (as glReadPixels gives
 * it).  The alpha is left out.  Empty: no picture (a size of nothing).  `level`: zlib's 1 (fast) … 9.
 */
std::vector<uint8_t> encodePng(const uint8_t* rgba, int width, int height, bool bottomUp = true, int level = 4);

/** The size a PNG file says it has (false: not a PNG). */
bool pngSize(const std::vector<uint8_t>& file, int& width, int& height);

/** For the tests: the picture of a PNG written here, as RGB rows from the top (false: not one of them). */
bool decodeOwnPng(const std::vector<uint8_t>& file, int& width, int& height, std::vector<uint8_t>& rgb);

}  // namespace fs
