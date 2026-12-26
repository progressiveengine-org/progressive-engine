// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/game/netstats.ts @ v1.7.7
/**
 * How much has been downloaded since the page opened – the program, the
 * map, the tiles, the pictures – for the loading screens ("12.4 MB").
 *
 * (The original counts it from the browser's own resource timing – `startNetStats`,
 * `downloaded` – which the host layer has no word for yet: the two are not here.  What
 * is here is how the number is written.)
 *
 * DriveSim 3.0.0 adds live telemetry for the rich loading screen: instantaneous
 * MB/s throughput, active network requests and cache-hit ratio.
 */
#pragma once

#include <string>

namespace fs {

/** "12.4 MB" (or kB below one megabyte), in the language's number format. */
std::string formatBytes(double n, const std::string& locale = "en");

/** "4.8 MB/s" (or "—" when there is no measurable throughput yet). */
std::string formatSpeed(double mbPerSec);

/** Live loading telemetry counters fed by the network/resource host layer. */
struct NetTelemetry {
  double bytes = 0.0;
  double speedMbPerSec = 0.0;
  int activeRequests = 0;
  double cacheHits = 0.0;
  double cacheMisses = 0.0;
  double cacheRatio = 0.0;
};

/** Reset the live telemetry counters (start of a new loading run or test). */
void netTelemetryReset();

/**
 * Sample cumulative downloaded bytes at time `nowMs` (milliseconds) and update
 * the smoothed MB/s figure and active-request count.
 */
void netTelemetrySample(double bytesNow, double nowMs, int activeRequests = -1);

/** Count one cached or network-fetched resource for the cache ratio readout. */
void netTelemetryRecordCache(bool hit);

/** Return the current live telemetry snapshot. */
NetTelemetry netTelemetrySnapshot();

}  // namespace fs
