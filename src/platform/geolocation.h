// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Where the device is, asked of the browser: `navigator.geolocation` (the Geolocation
 * API).  The browser asks the player before it answers.
 *
 *     navigator.geolocation.getCurrentPosition(ok, fail, { enableHighAccuracy, timeout, maximumAge })
 *
 * Two hosts implement geolocation(): the browser (platform/web: the real API; null where
 * `navigator.geolocation` is missing) and this machine (platform/native/maps_native.cpp:
 * null until a test sets a position or an error – maps_native.h).
 */
#pragma once

#include <functional>
#include <string>

namespace fs::plat {

/** GeolocationCoordinates: what the game reads of it */
struct GeoCoords {
  double latitude = 0;
  double longitude = 0;
  /** metres */
  double accuracy = 0;
  /** metres above WGS84 ellipsoid (valid when hasAltitude is true) */
  double altitude = 0;
  bool hasAltitude = false;
  /** ground speed in m/s (valid when hasSpeed is true) */
  double speed = 0;
  bool hasSpeed = false;
  /** clockwise bearing in degrees from true north 0..360 (valid when hasHeading is true) */
  double heading = 0;
  bool hasHeading = false;
  /** UTC epoch milliseconds of this fix (0 if unset) */
  double timestampMs = 0;
};

/** GeolocationPosition */
struct GeoPosition {
  GeoCoords coords;
};

/** GeolocationPositionError: code 1 PERMISSION_DENIED, 2 POSITION_UNAVAILABLE, 3 TIMEOUT */
struct GeoError {
  int code = 2;
};

/** PositionOptions (timeout and maximumAge in milliseconds; minTimeMs/minDistanceM hint continuous watch cadence) */
struct GeoOptions {
  bool enableHighAccuracy = false;
  double timeout = 1e300;
  double maximumAge = 0;
  /** minimum update interval for watchPosition in ms (0 = continuous / fastest hardware rate) */
  double minTimeMs = 1000;
  /** minimum displacement in metres for watchPosition (0 = report every fix) */
  double minDistanceM = 0;
};

/** `Geolocation`: one-shot getCurrentPosition plus optional continuous watchPosition / clearWatch and permission helpers. */
struct Geolocation {
  std::function<void(std::function<void(const GeoPosition&)> ok, std::function<void(const GeoError&)> fail, const GeoOptions& options)> getCurrentPosition;
  /** Optional continuous watcher (returns watch id > 0, or 0 if unsupported; callers fall back to polling getCurrentPosition). */
  std::function<int(std::function<void(const GeoPosition&)> ok, std::function<void(const GeoError&)> fail, const GeoOptions& options)> watchPosition;
  std::function<void(int id)> clearWatch;
  /**
   * Optional silent permission probe: calls `done` with "granted", "prompt", "denied", or "unsupported"
   * without displaying a system prompt.
   */
  std::function<void(std::function<void(const std::string& state)> done)> queryPermission;
  /**
   * Optional interactive permission request: prompts the OS/browser for location access and calls `done`
   * with the resulting state ("granted", "denied", "prompt", or "unsupported").
   */
  std::function<void(std::function<void(const std::string& state)> done)> requestPermission;
  /** Optional OS app-permission settings opener (Android fallback when the OS blocks repeated prompts). */
  std::function<bool()> openAppSettings;
};

/** `navigator.geolocation` – null: the browser has none (`undefined`) */
const Geolocation* geolocation();

}  // namespace fs::plat
