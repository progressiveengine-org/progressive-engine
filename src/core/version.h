// SPDX-License-Identifier: AGPL-3.0-only
/** Progressive Engine version constants. */
#pragma once

#define PE_VERSION_MAJOR 0
#define PE_VERSION_MINOR 2
#define PE_VERSION_PATCH 0
#define PE_VERSION_STRING "0.2.0"

namespace fs::pe {

inline constexpr int VERSION_MAJOR = PE_VERSION_MAJOR;
inline constexpr int VERSION_MINOR = PE_VERSION_MINOR;
inline constexpr int VERSION_PATCH = PE_VERSION_PATCH;
inline constexpr const char* VERSION_STRING = PE_VERSION_STRING;

}  // namespace fs::pe
