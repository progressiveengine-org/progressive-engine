// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Compile-time host branding and diagnostic defaults for Progressive Engine.
 * Host applications override these via CMake variables (`PE_GAME_NAME`, `PE_GAME_SITE`,
 * `PE_APP_TITLE`, `PE_LOG_TAG`) before calling `add_subdirectory(external/progressive-engine)`.
 */
#pragma once

#if __has_include("pe_config.h")
#include "pe_config.h"
#endif

#ifndef PE_GAME_NAME
#define PE_GAME_NAME "ProgressiveEngine"
#endif

#ifndef PE_GAME_SITE
#define PE_GAME_SITE "https://progressiveengine.org"
#endif

#ifndef PE_APP_TITLE
#define PE_APP_TITLE PE_GAME_NAME
#endif

#ifndef PE_LOG_TAG
#define PE_LOG_TAG "pe"
#endif

#ifndef PE_ANDROID_PACKAGE
#define PE_ANDROID_PACKAGE "org.progressiveengine.app"
#endif
