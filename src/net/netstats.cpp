// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/game/netstats.ts @ v1.7.7
#include "net/netstats.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "platform/intl.h"

namespace fs {

namespace {

struct LiveNetState {
  double bytes = 0.0;
  double speedMbPerSec = 0.0;
  int activeRequests = 0;
  double cacheHits = 0.0;
  double cacheMisses = 0.0;
  double lastBytes = 0.0;
  double lastMs = -1.0;
  double startMs = -1.0;
  double totalBytesAtStart = 0.0;
  bool sampled = false;
};

LiveNetState& liveState() {
  static LiveNetState s;
  return s;
}

}  // namespace

std::string formatBytes(double n, const std::string& locale) {
  const double mb = n / 1e6;
  const auto f = [&locale](double v, int d) { return plat::formatNumber(v, locale, {.minimumFractionDigits = d, .maximumFractionDigits = d}); };
  return mb >= 1 ? f(mb, mb >= 100 ? 0 : 1) + " MB" : f(n / 1e3, 0) + " kB";
}

std::string formatSpeed(double mbPerSec) {
  if (!std::isfinite(mbPerSec) || mbPerSec <= 0.0005) return "—";
  char buf[32];
  if (mbPerSec >= 10.0) std::snprintf(buf, sizeof buf, "%.1f MB/s", mbPerSec);
  else std::snprintf(buf, sizeof buf, "%.2f MB/s", mbPerSec);
  return buf;
}

void netTelemetryReset() { liveState() = LiveNetState{}; }

void netTelemetrySample(double bytesNow, double nowMs, int activeRequests) {
  LiveNetState& s = liveState();
  if (!std::isfinite(bytesNow) || bytesNow < 0.0) bytesNow = 0.0;
  if (!std::isfinite(nowMs)) nowMs = 0.0;
  s.bytes = bytesNow;
  if (activeRequests >= 0) s.activeRequests = activeRequests;
  if (s.lastMs < 0.0 || nowMs < s.lastMs || bytesNow < s.lastBytes) {
    // First sample or clock/byte reset: establish a baseline rather than a spike.
    s.lastMs = nowMs;
    s.lastBytes = bytesNow;
    if (!s.sampled) {
      s.startMs = nowMs;
      s.totalBytesAtStart = bytesNow;
      s.speedMbPerSec = 0.0;
      s.sampled = true;
    }
    return;
  }
  const double dtMs = nowMs - s.lastMs;
  if (dtMs < 16.0) return;
  const double deltaBytes = std::max(0.0, bytesNow - s.lastBytes);
  const double dtSec = dtMs / 1000.0;
  double instMb = deltaBytes / 1e6 / dtSec;
  if (!std::isfinite(instMb) || instMb < 0.0) instMb = 0.0;
  if (deltaBytes <= 0.0) {
    // No traffic over this window: decay quickly so the readout settles to "—".
    s.speedMbPerSec *= (dtMs >= 250.0 ? 0.45 : 0.85);
    if (s.speedMbPerSec < 0.001) s.speedMbPerSec = 0.0;
  } else {
    // Exponential moving average dampens single-chunk jitter while staying responsive.
    const double alpha = std::clamp(dtMs / 260.0, 0.18, 0.75);
    s.speedMbPerSec = s.speedMbPerSec <= 0.0 ? instMb : (alpha * instMb + (1.0 - alpha) * s.speedMbPerSec);
  }
  s.lastMs = nowMs;
  s.lastBytes = bytesNow;
}

void netTelemetryRecordCache(bool hit) {
  LiveNetState& s = liveState();
  if (hit) s.cacheHits += 1.0;
  else s.cacheMisses += 1.0;
}

NetTelemetry netTelemetrySnapshot() {
  const LiveNetState& s = liveState();
  NetTelemetry t;
  t.bytes = s.bytes;
  t.speedMbPerSec = s.speedMbPerSec;
  t.activeRequests = s.activeRequests;
  t.cacheHits = s.cacheHits;
  t.cacheMisses = s.cacheMisses;
  const double total = s.cacheHits + s.cacheMisses;
  t.cacheRatio = total > 0.0 ? std::clamp(s.cacheHits / total, 0.0, 1.0) : 0.0;
  return t;
}

}  // namespace fs
