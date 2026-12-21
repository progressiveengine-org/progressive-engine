# SPDX-License-Identifier: AGPL-3.0-only
#
# Progressive Engine — standalone C++26 3D engine & runtime foundation.
#
#   Standalone native build & tests:
#     cmake -B build -G Ninja && cmake --build build -j2 && ctest --test-dir build --output-on-failure
#
#   Embedded in a host project (native, SDL3, Android, or Emscripten/WASM):
#     add_subdirectory(external/progressive-engine)
#
cmake_minimum_required(VERSION 3.20)
project(progressive-engine VERSION 0.1.0 LANGUAGES CXX C)

if(ANDROID)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
endif()

set(CMAKE_CXX_STANDARD 26)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(PE_WASM "Build Progressive Engine for WebAssembly (Emscripten)" ${EMSCRIPTEN})
option(PE_TESTS "Build Progressive Engine unit tests" ${PROJECT_IS_TOP_LEVEL})
option(PE_TOOLS "Build Progressive Engine CLI tools" OFF)
option(FS_FETCH_HARFBUZZ "Build HarfBuzz from its release tarball even when system pkg-config has it" OFF)
set(FS_ANGLE_DIR "" CACHE PATH "Folder with ANGLE libEGL/libGLESv2 and include/ (EGL, GLES3, KHR)")

if(PE_WASM)
  set(PE_OPT "-O2" CACHE STRING "Optimisation level")
else()
  set(PE_OPT "-O1" CACHE STRING "Optimisation level")
endif()

# Share ccache across worktrees when available and not already configured by the caller.
find_program(PE_CCACHE ccache)
if(PE_CCACHE AND NOT CMAKE_CXX_COMPILER_LAUNCHER)
  set(CMAKE_CXX_COMPILER_LAUNCHER env "CCACHE_BASEDIR=${CMAKE_SOURCE_DIR}" CCACHE_NOHASHDIR=1
      "CCACHE_SLOPPINESS=pch_defines,time_macros,include_file_mtime,include_file_ctime" "${PE_CCACHE}")
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    add_compile_options(-fpch-preprocess)
  endif()
endif()

set(PE_ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
set(PE_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/src")
set(PE_THIRD_PARTY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party")
set(PE_SDL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/src/platform/sdl")
set(PE_WARN -Wall -Wextra -Wno-unused-parameter)
set(PE_PCH <algorithm> <array> <cmath> <cstdint> <cstdio> <cstdlib> <cstring> <functional>
    <map> <memory> <optional> <set> <string> <unordered_map> <unordered_set> <utility> <vector>)

# --- WebAssembly (Emscripten) source & JS-library exports --------------------
if(PE_WASM)
  file(GLOB_RECURSE PE_WASM_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/core/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/platform/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/engine/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/i18n/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/audio/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/input/*.cpp")
  list(FILTER PE_WASM_SOURCES EXCLUDE REGEX "/src/platform/(native|sdl)/")
  file(GLOB PE_WASM_JS_LIBS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/platform/web/library_*.js")

  if(NOT PROJECT_IS_TOP_LEVEL)
    set(PE_ROOT_DIR "${PE_ROOT_DIR}" PARENT_SCOPE)
    set(PE_INCLUDE_DIR "${PE_INCLUDE_DIR}" PARENT_SCOPE)
    set(PE_THIRD_PARTY_DIR "${PE_THIRD_PARTY_DIR}" PARENT_SCOPE)
    set(PE_SDL_DIR "${PE_SDL_DIR}" PARENT_SCOPE)
    set(PE_WASM_SOURCES "${PE_WASM_SOURCES}" PARENT_SCOPE)
    set(PE_WASM_JS_LIBS "${PE_WASM_JS_LIBS}" PARENT_SCOPE)
    set(PE_PCH "${PE_PCH}" PARENT_SCOPE)
  endif()
  return()
endif()

# --- Native (Linux, macOS, Windows, Android) ---------------------------------
find_package(ZLIB REQUIRED)
find_package(Threads REQUIRED)

set(PE_EGL_FOUND FALSE)
set(PE_PNG_FOUND FALSE)
set(PE_HB_FOUND FALSE)

if(ANDROID)
  set(PE_EGL_FOUND TRUE)
else()
  find_package(PkgConfig)
  if(FS_ANGLE_DIR)
    find_library(FS_ANGLE_EGL NAMES EGL libEGL PATHS "${FS_ANGLE_DIR}" "${FS_ANGLE_DIR}/lib" NO_DEFAULT_PATH REQUIRED)
    find_library(FS_ANGLE_GLES NAMES GLESv2 libGLESv2 PATHS "${FS_ANGLE_DIR}" "${FS_ANGLE_DIR}/lib" NO_DEFAULT_PATH REQUIRED)
    include_directories(BEFORE SYSTEM "${FS_ANGLE_DIR}/include")
    if(WIN32)
      add_compile_definitions(EGL_NO_PLATFORM_SPECIFIC_TYPES NOMINMAX WIN32_LEAN_AND_MEAN)
    endif()
    add_library(pe_angle INTERFACE)
    target_link_libraries(pe_angle INTERFACE "${FS_ANGLE_EGL}" "${FS_ANGLE_GLES}")
    set(PE_EGL_FOUND TRUE)
  elseif(PkgConfig_FOUND)
    pkg_check_modules(PE_EGL IMPORTED_TARGET egl glesv2)
  endif()
  if(PkgConfig_FOUND)
    pkg_check_modules(PE_PNG IMPORTED_TARGET libpng)
  endif()
endif()

if(PE_EGL_FOUND)
  add_compile_definitions(FS_NATIVE_GL=1)
endif()
if(PE_PNG_FOUND)
  add_compile_definitions(FS_HAVE_PNG=1)
  include_directories(SYSTEM ${PE_PNG_INCLUDE_DIRS})
endif()

# Shared precompiled header across Progressive Engine and host project targets.
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/pe_pch.cpp" "// standard headers parsed once\n")
add_library(pe_pch STATIC "${CMAKE_CURRENT_BINARY_DIR}/pe_pch.cpp")
target_compile_options(pe_pch PRIVATE ${PE_OPT} ${PE_WARN})
target_precompile_headers(pe_pch PRIVATE ${PE_PCH})

# Third-party 2D raster/SVG/bidi/shaping libraries (plutovg, plutosvg, SheenBidi, HarfBuzz).
file(GLOB PE_PLUTO_SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/plutovg/source/*.c"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/plutosvg/source/plutosvg.c")
add_library(pe_pluto STATIC ${PE_PLUTO_SOURCES})
target_include_directories(pe_pluto PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/plutovg/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/plutosvg/source")
target_compile_definitions(pe_pluto PUBLIC PLUTOVG_BUILD_STATIC PLUTOSVG_BUILD_STATIC PRIVATE PLUTOVG_BUILD PLUTOSVG_BUILD)
target_compile_options(pe_pluto PRIVATE -O2 -w)
find_library(PE_MATH_LIBRARY m)
if(PE_MATH_LIBRARY)
  target_link_libraries(pe_pluto PUBLIC ${PE_MATH_LIBRARY})
endif()

# SheenBidi unity build (single translation unit).
add_library(pe_sheenbidi STATIC "${CMAKE_CURRENT_SOURCE_DIR}/third_party/sheenbidi/Source/SheenBidi.c")
target_include_directories(pe_sheenbidi PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/third_party/sheenbidi/Headers")
target_compile_definitions(pe_sheenbidi PRIVATE SB_CONFIG_UNITY)
target_compile_options(pe_sheenbidi PRIVATE -O2 -w)

# HarfBuzz shaping (system pkg-config on Linux when present, otherwise fetched unity build).
if(NOT FS_FETCH_HARFBUZZ AND NOT ANDROID AND NOT WIN32 AND NOT APPLE AND PkgConfig_FOUND)
  pkg_check_modules(PE_HB IMPORTED_TARGET harfbuzz)
endif()
if(PE_HB_FOUND)
  add_library(pe_harfbuzz INTERFACE)
  target_include_directories(pe_harfbuzz SYSTEM INTERFACE ${PE_HB_INCLUDE_DIRS})
  target_link_libraries(pe_harfbuzz INTERFACE ${PE_HB_LINK_LIBRARIES})
else()
  include(FetchContent)
  FetchContent_Declare(harfbuzz
    URL https://github.com/harfbuzz/harfbuzz/releases/download/14.6.0/harfbuzz-14.6.0.tar.xz
    URL_HASH SHA256=d07a007327277708a2a73ae437887cdbaf282937f6d03ca5467723e9099af586
    SOURCE_SUBDIR pe-not-built)
  FetchContent_MakeAvailable(harfbuzz)
  add_library(pe_harfbuzz STATIC "${harfbuzz_SOURCE_DIR}/src/harfbuzz.cc")
  target_include_directories(pe_harfbuzz SYSTEM PUBLIC "${harfbuzz_SOURCE_DIR}/src")
  set_target_properties(pe_harfbuzz PROPERTIES CXX_STANDARD 17 CXX_EXTENSIONS OFF)
  target_compile_options(pe_harfbuzz PRIVATE -O2 -w -fno-exceptions -fno-rtti)
endif()

set(PE_SYSTEM_LIBS ZLIB::ZLIB pe_pluto pe_sheenbidi pe_harfbuzz)
if(NOT ANDROID)
  # Android bionic provides POSIX threads in libc; linking Threads::Threads on NDK injects
  # -pthread into target compile options and triggers a Clang PCH mismatch against pe_pch.
  list(APPEND PE_SYSTEM_LIBS Threads::Threads)
endif()
if(ANDROID)
  list(APPEND PE_SYSTEM_LIBS EGL GLESv3)
elseif(TARGET pe_angle)
  list(APPEND PE_SYSTEM_LIBS pe_angle)
elseif(PE_EGL_FOUND)
  list(APPEND PE_SYSTEM_LIBS PkgConfig::PE_EGL)
endif()
if(PE_PNG_FOUND)
  list(APPEND PE_SYSTEM_LIBS PkgConfig::PE_PNG)
endif()
if(WIN32)
  list(APPEND PE_SYSTEM_LIBS winhttp)
elseif(APPLE)
  list(APPEND PE_SYSTEM_LIBS "-framework Network")
endif()

# Core engine layer libraries.
set(PE_LAYERS "")
foreach(layer core platform engine i18n audio input)
  file(GLOB_RECURSE layer_sources CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/${layer}/*.cpp")
  if(layer STREQUAL "platform")
    list(FILTER layer_sources EXCLUDE REGEX "/src/platform/(web|sdl)/")
  endif()
  add_library(pe_${layer} STATIC ${layer_sources})
  target_include_directories(pe_${layer} PUBLIC "${PE_INCLUDE_DIR}")
  target_compile_options(pe_${layer} PRIVATE ${PE_OPT} ${PE_WARN})
  target_precompile_headers(pe_${layer} REUSE_FROM pe_pch)
  list(APPEND PE_LAYERS pe_${layer})
endforeach()

set_source_files_properties(
  "${CMAKE_CURRENT_SOURCE_DIR}/src/platform/native/canvas_native.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/platform/native/canvas_fonts.cpp"
  PROPERTIES
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/third_party/plutovg/include;${CMAKE_CURRENT_SOURCE_DIR}/third_party/plutosvg/source;${CMAKE_CURRENT_SOURCE_DIR}/third_party/plutovg/source"
    COMPILE_DEFINITIONS "PLUTOVG_BUILD_STATIC;PLUTOSVG_BUILD_STATIC;FS_FONT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/third_party/fonts\"")

target_link_libraries(pe_platform PUBLIC pe_core ${PE_SYSTEM_LIBS})
target_link_libraries(pe_engine PUBLIC pe_core pe_platform)
target_link_libraries(pe_i18n PUBLIC pe_core pe_platform)
target_link_libraries(pe_audio PUBLIC pe_core pe_platform)
target_link_libraries(pe_input PUBLIC pe_core pe_platform)

if(PE_EGL_FOUND)
  target_compile_definitions(pe_platform PUBLIC FS_NATIVE_GL=1)
endif()
if(PE_PNG_FOUND)
  target_compile_definitions(pe_platform PUBLIC FS_HAVE_PNG=1)
endif()

# Helper function for linking all engine layers cleanly regardless of link order.
function(pe_link target)
  if(APPLE)
    target_link_libraries(${target} PRIVATE ${PE_LAYERS} ${PE_SYSTEM_LIBS})
  else()
    string(REPLACE ";" "," pe_group "${PE_LAYERS}")
    target_link_libraries(${target} PRIVATE "$<LINK_GROUP:RESCAN,${pe_group}>" ${PE_SYSTEM_LIBS})
  endif()
  target_compile_options(${target} PRIVATE ${PE_OPT} ${PE_WARN})
  target_precompile_headers(${target} REUSE_FROM pe_pch)
endfunction()

if(PE_TESTS)
  enable_testing()
  set(PE_TEST_TARGETS
    threadpool_test
    engine_test
    math_test
    input_test
    hidreport_test
    dom_test
    canvas_native_test
    i18n_test
    audio_test
    audio_music_test
    audio_soundscape300_test
    audio_speech_test
    pageview_test
    pagereset_test
    websocket_test
    renderer_perf_test)
  foreach(t ${PE_TEST_TARGETS})
    add_executable(${t} "${CMAKE_CURRENT_SOURCE_DIR}/tests/${t}.cpp")
    target_compile_definitions(${t} PRIVATE "FS_SOURCE_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}\"")
    pe_link(${t})
    add_test(NAME ${t} COMMAND ${t} WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
  endforeach()
endif()

if(PE_TOOLS)
  foreach(tool gl_probe three_x_dump)
    add_executable(${tool} "${CMAKE_CURRENT_SOURCE_DIR}/tools/${tool}.cpp")
    pe_link(${tool})
  endforeach()
endif()

if(NOT PROJECT_IS_TOP_LEVEL)
  set(PE_ROOT_DIR "${PE_ROOT_DIR}" PARENT_SCOPE)
  set(PE_INCLUDE_DIR "${PE_INCLUDE_DIR}" PARENT_SCOPE)
  set(PE_THIRD_PARTY_DIR "${PE_THIRD_PARTY_DIR}" PARENT_SCOPE)
  set(PE_SDL_DIR "${PE_SDL_DIR}" PARENT_SCOPE)
  set(PE_LAYERS "${PE_LAYERS}" PARENT_SCOPE)
  set(PE_SYSTEM_LIBS "${PE_SYSTEM_LIBS}" PARENT_SCOPE)
  set(PE_EGL_FOUND "${PE_EGL_FOUND}" PARENT_SCOPE)
  set(PE_PNG_FOUND "${PE_PNG_FOUND}" PARENT_SCOPE)
  set(PE_PCH "${PE_PCH}" PARENT_SCOPE)
endif()
