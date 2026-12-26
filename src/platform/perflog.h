// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Optional, privacy-preserving performance log collector (off by default, toggled in Settings).
 *
 * Strictly records anonymous numeric engine/map timings and counters so users can copy or attach
 * a compact diagnostics log to GitHub issues (e.g. map lag or route planning stalls).
 *
 * Privacy invariant: NEVER collects or outputs device model, manufacturer, OS/SDK version,
 * browser User-Agent, GPU vendor/renderer strings, display resolution, CPU/RAM specs, IP address,
 * locale/timezone, GPS coordinates, street/city names, or addresses.
 */
#pragma once

#include "core/config.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "platform/overlay.h"
#include "platform/plat.h"

namespace fs {

enum class MapDrawMode : uint8_t {
  None = 0,
  GpuFast,
  GpuRebuild,
  CpuFast,
  CpuFull,
};

struct MapDrawPerfSample {
  MapDrawMode mode = MapDrawMode::None;
  double totalMs = 0.0;
  double aerialMs = 0.0;
  double vectorMs = 0.0;
  double overlayFgMs = 0.0;
  uint32_t quads = 0;
  uint32_t polylines = 0;
  uint32_t circles = 0;
  bool gesturing = false;
  bool tilted25d = false;
  bool aerial = false;
  bool navMode = false;
};

struct FramePerfSample {
  /** Anonymous scene tag: "drive" | "map" | "map-nav" | "map-2.5d" | "menu" | "settings" | "other" */
  const char* scene = "other";
  double dtMs = 0.0;
  double cpuFrameMs = 0.0;
  double simMs = 0.0;
  double render3dMs = 0.0;
  bool pause3d = false;
};

class PerfLog {
 public:
  bool enabled() const { return enabled_; }

  void setEnabled(bool on) {
    if (enabled_ == on) {
      sdlPerfCounters.enabled = on;
      return;
    }
    enabled_ = on;
    sdlPerfCounters.enabled = on;
    if (on) {
      const double now = plat::nowMs();
      if (startMs_ <= 0.0) startMs_ = now;
      winStartMs_ = now;
      prevOverlayUploads_ = sdlPerfCounters.overlayUploads;
      prevTexUploads_ = sdlPerfCounters.underlayTexUploads;
      prevTexEvictions_ = sdlPerfCounters.underlayTexEvictions;
    }
  }

  void clear() {
    const double now = plat::nowMs();
    startMs_ = now;
    winStartMs_ = now;
    totalFrames_ = 0;
    hasPendingMap_ = false;
    pendingMap_ = MapDrawPerfSample{};
    curWin_ = WindowBucket{};
    curWinDts_.clear();
    windows_.clear();
    spikes_.clear();
    routeEvents_.clear();
    prevOverlayUploads_ = sdlPerfCounters.overlayUploads;
    prevTexUploads_ = sdlPerfCounters.underlayTexUploads;
    prevTexEvictions_ = sdlPerfCounters.underlayTexEvictions;
  }

  /** Record anonymous app configuration flags (no hardware, OS, screen, or location data). */
  void setConfig(const std::string& appVersion, const std::string& qualityPreset, bool pause3dInMenus, bool aerialOn, bool gpuMapSupported) {
    if (!appVersion.empty()) appVersion_ = appVersion;
    if (!qualityPreset.empty()) qualityPreset_ = qualityPreset;
    pause3dInMenus_ = pause3dInMenus;
    aerialOn_ = aerialOn;
    gpuMapSupported_ = gpuMapSupported;
  }

  /** Record one BigMap::draw() pass (no-op unless enabled). */
  void recordMapDraw(const MapDrawPerfSample& sample) {
    if (!enabled_) return;
    if (!hasPendingMap_) {
      pendingMap_ = sample;
      hasPendingMap_ = true;
    } else {
      pendingMap_.totalMs += sample.totalMs;
      pendingMap_.aerialMs += sample.aerialMs;
      pendingMap_.vectorMs += sample.vectorMs;
      pendingMap_.overlayFgMs += sample.overlayFgMs;
      pendingMap_.quads = std::max(pendingMap_.quads, sample.quads);
      pendingMap_.polylines = std::max(pendingMap_.polylines, sample.polylines);
      pendingMap_.circles = std::max(pendingMap_.circles, sample.circles);
      if (sample.mode == MapDrawMode::CpuFull || sample.mode == MapDrawMode::GpuRebuild) {
        pendingMap_.mode = sample.mode;
      }
      pendingMap_.gesturing = pendingMap_.gesturing || sample.gesturing;
      pendingMap_.tilted25d = pendingMap_.tilted25d || sample.tilted25d;
      pendingMap_.aerial = pendingMap_.aerial || sample.aerial;
      pendingMap_.navMode = pendingMap_.navMode || sample.navMode;
    }
  }

  /** Record one main-loop frame and pull delta counters from `sdlPerfCounters` (no-op unless enabled). */
  void recordFrame(const FramePerfSample& sample) {
    if (!enabled_) return;
    const double now = plat::nowMs();
    if (startMs_ <= 0.0) {
      startMs_ = now;
      winStartMs_ = now;
    }
    const double relSec = std::max(0.0, (now - startMs_) * 0.001);
    const std::string sceneStr = sample.scene ? std::string(sample.scene) : std::string("other");

    const uint64_t ovUpNow = sdlPerfCounters.overlayUploads;
    const uint64_t txUpNow = sdlPerfCounters.underlayTexUploads;
    const uint64_t txEvNow = sdlPerfCounters.underlayTexEvictions;
    const uint32_t ovUpDelta = ovUpNow >= prevOverlayUploads_ ? static_cast<uint32_t>(ovUpNow - prevOverlayUploads_) : 0;
    const uint32_t txUpDelta = txUpNow >= prevTexUploads_ ? static_cast<uint32_t>(txUpNow - prevTexUploads_) : 0;
    const uint32_t txEvDelta = txEvNow >= prevTexEvictions_ ? static_cast<uint32_t>(txEvNow - prevTexEvictions_) : 0;
    prevOverlayUploads_ = ovUpNow;
    prevTexUploads_ = txUpNow;
    prevTexEvictions_ = txEvNow;

    const double glMapMs = sdlPerfCounters.lastUnderlayMs;
    const double domPaintMs = sdlPerfCounters.lastOverlayPaintMs;
    const double domUpMs = sdlPerfCounters.lastOverlayUploadMs;

    if (curWin_.frames > 0 && (now - winStartMs_ >= 1000.0 || curWin_.scene != sceneStr)) {
      flushCurrentWindow(now);
    }
    if (curWin_.frames == 0) {
      curWin_.relSec = relSec;
      curWin_.scene = sceneStr;
    }

    totalFrames_++;
    const double dtMs = std::clamp(sample.dtMs, 0.0, 5000.0);
    curWin_.frames++;
    curWin_.sumDtMs += dtMs;
    curWin_.maxDtMs = std::max(curWin_.maxDtMs, dtMs);
    curWinDts_.push_back(dtMs);
    if (dtMs >= 33.3) curWin_.jank33++;
    if (dtMs >= 100.0) curWin_.jank100++;
    curWin_.sumCpuMs += std::max(0.0, sample.cpuFrameMs);
    curWin_.sumSimMs += std::max(0.0, sample.simMs);
    curWin_.sumR3dMs += std::max(0.0, sample.render3dMs);
    curWin_.sumGlMapMs += std::max(0.0, glMapMs);
    curWin_.sumDomPaintMs += std::max(0.0, domPaintMs);
    curWin_.sumDomUpMs += std::max(0.0, domUpMs);
    curWin_.domUploads += static_cast<int>(ovUpDelta);
    curWin_.texUploads += static_cast<int>(txUpDelta);
    curWin_.texEvictions += static_cast<int>(txEvDelta);

    MapDrawPerfSample mapS{};
    const bool hadMap = hasPendingMap_;
    if (hadMap) {
      mapS = pendingMap_;
      hasPendingMap_ = false;
      curWin_.mapDraws++;
      curWin_.sumMapMs += mapS.totalMs;
      curWin_.maxMapMs = std::max(curWin_.maxMapMs, mapS.totalMs);
      if (mapS.mode == MapDrawMode::GpuFast) curWin_.mapGpuFast++;
      else if (mapS.mode == MapDrawMode::GpuRebuild) curWin_.mapGpuRebuild++;
      else if (mapS.mode == MapDrawMode::CpuFast) curWin_.mapCpuFast++;
      else if (mapS.mode == MapDrawMode::CpuFull) curWin_.mapCpuFull++;
      curWin_.gesturing = curWin_.gesturing || mapS.gesturing;
      curWin_.tilted25d = curWin_.tilted25d || mapS.tilted25d;
      curWin_.aerial = curWin_.aerial || mapS.aerial;
    }

    const bool isSpike = (dtMs >= 36.0) || (hadMap && mapS.totalMs >= 16.0) || (domPaintMs >= 12.0) || (glMapMs >= 12.0);
    if (isSpike) {
      SpikeEntry sp;
      sp.relSec = relSec;
      sp.scene = sceneStr;
      sp.dtMs = dtMs;
      sp.cpuMs = sample.cpuFrameMs;
      sp.r3dMs = sample.render3dMs;
      sp.mapMs = hadMap ? mapS.totalMs : 0.0;
      sp.mapMode = hadMap ? mapS.mode : MapDrawMode::None;
      sp.mapVecMs = hadMap ? mapS.vectorMs : 0.0;
      sp.mapAerMs = hadMap ? mapS.aerialMs : 0.0;
      sp.mapFgMs = hadMap ? mapS.overlayFgMs : 0.0;
      sp.quads = hadMap ? mapS.quads : sdlPerfCounters.underlayQuads;
      sp.polylines = hadMap ? mapS.polylines : sdlPerfCounters.underlayPolylines;
      sp.glMapMs = glMapMs;
      sp.domPaintMs = domPaintMs;
      sp.domUpMs = domUpMs;
      sp.domUpDelta = ovUpDelta;
      sp.texUpDelta = txUpDelta;
      sp.gesturing = hadMap && mapS.gesturing;
      sp.tilted25d = hadMap && mapS.tilted25d;
      sp.aerial = hadMap && mapS.aerial;
      spikes_.push_back(std::move(sp));
      if (spikes_.size() > MAX_SPIKES) spikes_.pop_front();
    }
  }

  /** Record an anonymous route-planner timing event (counts & durations only — no coordinates or names). */
  void recordRouteEvent(const char* kind, bool ok, double elapsedMs, int routeCount, double totalKm, int freshPct, const char* tag = "") {
    if (!enabled_) return;
    const double now = plat::nowMs();
    if (startMs_ <= 0.0) startMs_ = now;
    RouteEvent ev;
    ev.relSec = std::max(0.0, (now - startMs_) * 0.001);
    ev.kind = kind ? std::string(kind) : std::string("route");
    ev.ok = ok;
    ev.elapsedMs = std::max(0.0, elapsedMs);
    ev.routeCount = routeCount;
    ev.totalKm = std::max(0.0, totalKm);
    ev.freshPct = std::clamp(freshPct, 0, 100);
    ev.tag = tag ? std::string(tag) : std::string();
    routeEvents_.push_back(std::move(ev));
    if (routeEvents_.size() > MAX_ROUTES) routeEvents_.pop_front();
  }

  /** Short human-readable summary for the Settings UI (e.g. "42s · 2180 frames · 14 spikes"). */
  std::string summaryLine() const {
    if (!hasData()) return "0 frames";
    const double secs = startMs_ > 0.0 ? std::max(0.0, (plat::nowMs() - startMs_) * 0.001) : 0.0;
    return fmt0(secs) + "s · " + std::to_string(totalFrames_) + " frames · " + std::to_string(spikes_.size()) + " spikes";
  }
  bool hasData() const { return totalFrames_ > 0 || !routeEvents_.empty(); }

  /** Format a compact, privacy-clean Markdown report ready to paste into a GitHub Issue. */
  std::string formatForIssue() const {
    std::vector<WindowBucket> allWin(windows_.begin(), windows_.end());
    if (curWin_.frames > 0) {
      WindowBucket tail = curWin_;
      if (!curWinDts_.empty()) {
        std::vector<double> dts = curWinDts_;
        std::sort(dts.begin(), dts.end());
        tail.p95DtMs = dts[std::min(dts.size() - 1, static_cast<size_t>(std::floor(static_cast<double>(dts.size() - 1) * 0.95)))];
      }
      allWin.push_back(std::move(tail));
    }

    std::ostringstream os;
    os << "<details>\n<summary>" << PE_GAME_NAME << " Performance Log (v" << appVersion_ << " · " << totalFrames_ << " frames)</summary>\n\n";
    os << "```text\n";
    os << "# " << PE_GAME_NAME << " Anonymous Performance Log\n";
    os << "# Privacy: numeric engine/map timings & counters only — NO device, OS, GPU, screen size, IP, GPS, or address data.\n";
    os << "app_version=" << appVersion_
       << " quality=" << qualityPreset_
       << " pause3d_menus=" << (pause3dInMenus_ ? 1 : 0)
       << " aerial=" << (aerialOn_ ? 1 : 0)
       << " gpu_map_host=" << (gpuMapSupported_ ? 1 : 0)
       << " total_frames=" << totalFrames_
       << " spikes=" << spikes_.size() << "\n\n";

    struct SceneAgg {
      int frames = 0;
      double sumDt = 0.0;
      double maxDt = 0.0;
      double maxP95 = 0.0;
      int jank33 = 0;
      int jank100 = 0;
      double sumCpu = 0.0;
      double sumR3d = 0.0;
      double sumMap = 0.0;
      double maxMap = 0.0;
      int mapDraws = 0;
      int gpuFast = 0;
      int gpuRebuild = 0;
      int cpuFast = 0;
      int cpuFull = 0;
      double sumGlMap = 0.0;
      double sumDomPaint = 0.0;
      double sumDomUp = 0.0;
      int domUps = 0;
      int texUps = 0;
      int texEv = 0;
    };
    std::map<std::string, SceneAgg> byScene;
    for (const WindowBucket& w : allWin) {
      SceneAgg& a = byScene[w.scene];
      a.frames += w.frames;
      a.sumDt += w.sumDtMs;
      a.maxDt = std::max(a.maxDt, w.maxDtMs);
      a.maxP95 = std::max(a.maxP95, w.p95DtMs);
      a.jank33 += w.jank33;
      a.jank100 += w.jank100;
      a.sumCpu += w.sumCpuMs;
      a.sumR3d += w.sumR3dMs;
      a.sumMap += w.sumMapMs;
      a.maxMap = std::max(a.maxMap, w.maxMapMs);
      a.mapDraws += w.mapDraws;
      a.gpuFast += w.mapGpuFast;
      a.gpuRebuild += w.mapGpuRebuild;
      a.cpuFast += w.mapCpuFast;
      a.cpuFull += w.mapCpuFull;
      a.sumGlMap += w.sumGlMapMs;
      a.sumDomPaint += w.sumDomPaintMs;
      a.sumDomUp += w.sumDomUpMs;
      a.domUps += w.domUploads;
      a.texUps += w.texUploads;
      a.texEv += w.texEvictions;
    }

    os << "## Scene Summary\n";
    for (const auto& [name, a] : byScene) {
      if (a.frames <= 0) continue;
      const double avgDt = a.sumDt / static_cast<double>(a.frames);
      const double fps = avgDt > 0.01 ? 1000.0 / avgDt : 0.0;
      const double avgCpu = a.sumCpu / static_cast<double>(a.frames);
      const double avgR3d = a.sumR3d / static_cast<double>(a.frames);
      const double avgGlMap = a.sumGlMap / static_cast<double>(a.frames);
      const double avgDomP = a.sumDomPaint / static_cast<double>(a.frames);
      const double avgDomU = a.sumDomUp / static_cast<double>(a.frames);
      const double avgMap = a.mapDraws > 0 ? (a.sumMap / static_cast<double>(a.mapDraws)) : 0.0;
      os << name
         << ": frames=" << a.frames
         << " fps=" << fmt1(fps)
         << " dt_avg=" << fmt1(avgDt) << "ms"
         << " dt_p95_peak=" << fmt1(a.maxP95) << "ms"
         << " dt_max=" << fmt1(a.maxDt) << "ms"
         << " jank33=" << a.jank33
         << " jank100=" << a.jank100
         << " cpu_avg=" << fmt1(avgCpu) << "ms"
         << " r3d_avg=" << fmt1(avgR3d) << "ms";
      if (a.mapDraws > 0 || a.sumGlMap > 0.0) {
        os << " map_avg=" << fmt1(avgMap) << "ms"
           << " map_max=" << fmt1(a.maxMap) << "ms"
           << " modes(gf=" << a.gpuFast << ",gr=" << a.gpuRebuild << ",cf=" << a.cpuFast << ",c=" << a.cpuFull << ")"
           << " gl_map_avg=" << fmt1(avgGlMap) << "ms"
           << " tex_up=" << a.texUps
           << " tex_ev=" << a.texEv;
      }
      os << " dom_paint_avg=" << fmt1(avgDomP) << "ms"
         << " dom_up_avg=" << fmt1(avgDomU) << "ms"
         << " dom_ups=" << a.domUps << "\n";
    }

    if (!routeEvents_.empty()) {
      os << "\n## Route Planner Events\n";
      for (const RouteEvent& ev : routeEvents_) {
        os << "t+" << fmt1(ev.relSec) << "s"
           << " kind=" << ev.kind
           << " ok=" << (ev.ok ? 1 : 0)
           << " ms=" << fmt1(ev.elapsedMs)
           << " routes=" << ev.routeCount
           << " km=" << fmt1(ev.totalKm)
           << " fresh=" << ev.freshPct << "%";
        if (!ev.tag.empty()) os << " note=" << ev.tag;
        os << "\n";
      }
    }

    if (!spikes_.empty()) {
      os << "\n## Recent Lag Spikes (last " << std::min<size_t>(spikes_.size(), 45) << ")\n";
      const size_t startIdx = spikes_.size() > 45 ? spikes_.size() - 45 : 0;
      for (size_t i = startIdx; i < spikes_.size(); ++i) {
        const SpikeEntry& s = spikes_[i];
        os << "t+" << fmt1(s.relSec) << "s"
           << " " << s.scene
           << " dt=" << fmt1(s.dtMs) << "ms"
           << " cpu=" << fmt1(s.cpuMs) << "ms"
           << " r3d=" << fmt1(s.r3dMs) << "ms";
        if (s.mapMode != MapDrawMode::None || s.mapMs > 0.05) {
          os << " map=" << fmt1(s.mapMs) << "ms(" << modeTag(s.mapMode)
             << " vec=" << fmt1(s.mapVecMs)
             << " aer=" << fmt1(s.mapAerMs)
             << " fg=" << fmt1(s.mapFgMs)
             << " q=" << s.quads
             << " pl=" << s.polylines << ")";
        }
        if (s.glMapMs > 0.05 || s.texUpDelta > 0) {
          os << " gl_map=" << fmt1(s.glMapMs) << "ms"
             << " tex_up=" << s.texUpDelta;
        }
        os << " dom_p=" << fmt1(s.domPaintMs) << "ms"
           << " dom_u=" << fmt1(s.domUpMs) << "ms(" << s.domUpDelta << ")"
           << " flags=" << (s.gesturing ? "G" : "-") << (s.tilted25d ? "T" : "-") << (s.aerial ? "A" : "-")
           << "\n";
      }
    }

    if (!allWin.empty()) {
      const size_t startW = allWin.size() > 90 ? allWin.size() - 90 : 0;
      os << "\n## 1s Timeline (last " << (allWin.size() - startW) << "s)\n";
      for (size_t i = startW; i < allWin.size(); ++i) {
        const WindowBucket& w = allWin[i];
        const double avgDt = w.frames > 0 ? (w.sumDtMs / static_cast<double>(w.frames)) : 0.0;
        const double fps = avgDt > 0.01 ? 1000.0 / avgDt : 0.0;
        os << "t+" << fmt0(w.relSec) << "s"
           << " " << w.scene
           << " fps=" << fmt1(fps)
           << " p95=" << fmt1(w.p95DtMs)
           << " max=" << fmt1(w.maxDtMs)
           << " j33=" << w.jank33
           << " map=" << fmt1(w.mapDraws > 0 ? w.sumMapMs / static_cast<double>(w.mapDraws) : 0.0)
           << "(gf=" << w.mapGpuFast << ",gr=" << w.mapGpuRebuild << ",cf=" << w.mapCpuFast << ",c=" << w.mapCpuFull << ")"
           << " gl=" << fmt1(w.frames > 0 ? w.sumGlMapMs / static_cast<double>(w.frames) : 0.0)
           << " dom=" << fmt1(w.frames > 0 ? w.sumDomPaintMs / static_cast<double>(w.frames) : 0.0)
           << "/" << w.domUploads
           << " tex=" << w.texUploads
           << "\n";
      }
    }

    os << "```\n</details>\n";
    return os.str();
  }

 private:
  struct WindowBucket {
    double relSec = 0.0;
    std::string scene;
    int frames = 0;
    double sumDtMs = 0.0;
    double p95DtMs = 0.0;
    double maxDtMs = 0.0;
    int jank33 = 0;
    int jank100 = 0;
    double sumCpuMs = 0.0;
    double sumSimMs = 0.0;
    double sumR3dMs = 0.0;
    double sumMapMs = 0.0;
    double maxMapMs = 0.0;
    int mapDraws = 0;
    int mapGpuFast = 0;
    int mapGpuRebuild = 0;
    int mapCpuFast = 0;
    int mapCpuFull = 0;
    double sumGlMapMs = 0.0;
    double sumDomPaintMs = 0.0;
    double sumDomUpMs = 0.0;
    int domUploads = 0;
    int texUploads = 0;
    int texEvictions = 0;
    bool gesturing = false;
    bool tilted25d = false;
    bool aerial = false;
  };

  struct SpikeEntry {
    double relSec = 0.0;
    std::string scene;
    double dtMs = 0.0;
    double cpuMs = 0.0;
    double r3dMs = 0.0;
    double mapMs = 0.0;
    MapDrawMode mapMode = MapDrawMode::None;
    double mapVecMs = 0.0;
    double mapAerMs = 0.0;
    double mapFgMs = 0.0;
    uint32_t quads = 0;
    uint32_t polylines = 0;
    double glMapMs = 0.0;
    double domPaintMs = 0.0;
    double domUpMs = 0.0;
    uint32_t domUpDelta = 0;
    uint32_t texUpDelta = 0;
    bool gesturing = false;
    bool tilted25d = false;
    bool aerial = false;
  };

  struct RouteEvent {
    double relSec = 0.0;
    std::string kind;
    bool ok = false;
    double elapsedMs = 0.0;
    int routeCount = 0;
    double totalKm = 0.0;
    int freshPct = 0;
    std::string tag;
  };

  static const char* modeTag(MapDrawMode m) {
    switch (m) {
      case MapDrawMode::GpuFast: return "gpu_fast";
      case MapDrawMode::GpuRebuild: return "gpu_rebuild";
      case MapDrawMode::CpuFast: return "cpu_fast";
      case MapDrawMode::CpuFull: return "cpu_full";
      default: return "none";
    }
  }

  static std::string fmt1(double v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.1f", std::isfinite(v) ? v : 0.0);
    return std::string(buf);
  }

  static std::string fmt0(double v) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.0f", std::isfinite(v) ? v : 0.0);
    return std::string(buf);
  }

  void flushCurrentWindow(double nowMs) {
    if (curWin_.frames <= 0) {
      winStartMs_ = nowMs;
      return;
    }
    if (!curWinDts_.empty()) {
      std::sort(curWinDts_.begin(), curWinDts_.end());
      const size_t idx = std::min(curWinDts_.size() - 1, static_cast<size_t>(std::floor(static_cast<double>(curWinDts_.size() - 1) * 0.95)));
      curWin_.p95DtMs = curWinDts_[idx];
    }
    windows_.push_back(curWin_);
    if (windows_.size() > MAX_WINDOWS) windows_.pop_front();
    curWin_ = WindowBucket{};
    curWinDts_.clear();
    winStartMs_ = nowMs;
  }

  bool enabled_ = false;
  double startMs_ = 0.0;
  double winStartMs_ = 0.0;
  uint64_t totalFrames_ = 0;

  std::string appVersion_ = "3.1.6";
  std::string qualityPreset_ = "medium";
  bool pause3dInMenus_ = true;
  bool aerialOn_ = true;
  bool gpuMapSupported_ = false;

  bool hasPendingMap_ = false;
  MapDrawPerfSample pendingMap_{};

  uint64_t prevOverlayUploads_ = 0;
  uint64_t prevTexUploads_ = 0;
  uint64_t prevTexEvictions_ = 0;

  WindowBucket curWin_{};
  std::vector<double> curWinDts_;

  static constexpr size_t MAX_WINDOWS = 600;
  static constexpr size_t MAX_SPIKES = 100;
  static constexpr size_t MAX_ROUTES = 40;
  std::deque<WindowBucket> windows_;
  std::deque<SpikeEntry> spikes_;
  std::deque<RouteEvent> routeEvents_;
};

inline PerfLog& perfLog() {
  static PerfLog inst;
  return inst;
}

}  // namespace fs
