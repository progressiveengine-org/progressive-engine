// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Compile-time host branding defaults for Progressive Engine (overridable via
 * CMake `-DPE_GAME_NAME=...` and `-DPE_GAME_SITE=...`, written to pe_config.h).
 */
#pragma once

#if __has_include("pe_config.h")
#include "pe_config.h"
#endif

#ifndef PE_GAME_NAME
#define PE_GAME_NAME "DriveSim"
#endif

#ifndef PE_GAME_SITE
#define PE_GAME_SITE "https://drivesim.org"
#endif
