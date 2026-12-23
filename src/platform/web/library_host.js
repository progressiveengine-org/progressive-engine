// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The rest of what the browser gives the game (platform/frame.h, sensors.h,
 * geolocation.h, and window.confirm and the bytes downloaded of ui/hud_parts.h).
 * Answers that come later go back to the C++ through _fsx_* functions by an id.
 */
addToLibrary({
  fsx_raf__deps: ['fsx_frame'],
  fsx_raf: function (id) {
    return requestAnimationFrame((now) => _fsx_frame(id, now));
  },
  fsx_caf: function (handle) {
    cancelAnimationFrame(handle);
  },
  fsx_debug: function (text) {
    console.debug(UTF8ToString(text));
  },
  fsx_orientation_known: function () {
    return typeof window.DeviceOrientationEvent !== 'undefined' ? 1 : 0;
  },
  fsx_orientation_asks: function () {
    return typeof window.DeviceOrientationEvent !== 'undefined' && typeof DeviceOrientationEvent.requestPermission === 'function' ? 1 : 0;
  },
  fsx_orientation_permission__deps: ['fsx_text_done', '$stringToNewUTF8', 'free'],
  fsx_orientation_permission: function (id) {
    const done = (text) => {
      const p = stringToNewUTF8(text);
      _fsx_text_done(id, p);
      _free(p);
    };
    try {
      DeviceOrientationEvent.requestPermission().then((r) => done(String(r)), () => done(''));
    } catch (e) {
      setTimeout(() => done(''));
    }
  },
  fsx_screen_orientation: function () {
    let a = 0;
    try {
      if (window.screen && screen.orientation && typeof screen.orientation.angle === 'number') {
        a = screen.orientation.angle;
      } else if (typeof window.orientation === 'number') {
        a = window.orientation;
      }
    } catch (e) {}
    if (!Number.isFinite(a)) return 0;
    return ((Math.round(a / 90) * 90) % 360 + 360) % 360;
  },
  /** the pads as lines: index \t id \t mapping \t axes (comma) \t buttons (pressed:value, comma) */
  fsx_gamepads__deps: ['$stringToNewUTF8'],
  fsx_gamepads: function () {
    let text = '';
    const pads = navigator.getGamepads ? navigator.getGamepads() : [];
    for (const g of pads) {
      if (!g || !g.connected) continue;
      const clean = (s) => String(s).replace(/[\t\n]/g, ' ');
      text += g.index + '\t' + clean(g.id) + '\t' + clean(g.mapping) + '\t' + Array.from(g.axes).join(',') + '\t' +
        Array.from(g.buttons).map((b) => (b.pressed ? 1 : 0) + ':' + b.value).join(',') + '\n';
    }
    return stringToNewUTF8(text);
  },
  fsx_has_geolocation: function () {
    return navigator.geolocation ? 1 : 0;
  },
  fsx_set_screen_orientation: function (modePtr) {
    const mode = UTF8ToString(modePtr);
    try {
      const o = screen && screen.orientation;
      if (!o) return 0;
      if (mode === 'portrait' && o.lock) {
        Promise.resolve(o.lock('portrait')).catch(() => {});
        return 1;
      }
      if (mode === 'landscape' && o.lock) {
        Promise.resolve(o.lock('landscape')).catch(() => {});
        return 1;
      }
      if (mode === 'auto' && o.unlock) {
        o.unlock();
        return 1;
      }
    } catch (e) {}
    return 0;
  },
  fsx_set_keep_screen_on: function (on) {
    try {
      const want = on !== 0;
      globalThis.__fsxWantWake = want;
      if (!navigator || !navigator.wakeLock || !navigator.wakeLock.request) return 0;
      const acquire = () => {
        if (!globalThis.__fsxWantWake || globalThis.__fsxWakeSentinel) return;
        Promise.resolve(navigator.wakeLock.request('screen'))
          .then((sentinel) => {
            if (!globalThis.__fsxWantWake) {
              try { sentinel.release(); } catch (e) {}
              return;
            }
            globalThis.__fsxWakeSentinel = sentinel;
            sentinel.addEventListener('release', () => {
              if (globalThis.__fsxWakeSentinel === sentinel) globalThis.__fsxWakeSentinel = null;
            });
          })
          .catch(() => {});
      };
      if (!globalThis.__fsxWakeVisBound && typeof document !== 'undefined') {
        globalThis.__fsxWakeVisBound = true;
        document.addEventListener('visibilitychange', () => {
          if (document.visibilityState === 'visible' && globalThis.__fsxWantWake) acquire();
        });
      }
      if (want) {
        acquire();
      } else if (globalThis.__fsxWakeSentinel) {
        const s = globalThis.__fsxWakeSentinel;
        globalThis.__fsxWakeSentinel = null;
        Promise.resolve(s.release()).catch(() => {});
      }
      return 1;
    } catch (e) {}
    return 0;
  },
  fsx_geolocate__deps: ['fsx_geo_done'],
  fsx_geolocate: function (id, high, timeout, maximumAge) {
    const opts = { enableHighAccuracy: !!high, maximumAge: maximumAge };
    if (timeout < 1e15) opts.timeout = timeout;
    const emit = (p) => {
      window.__fsGeoGranted = true;
      const c = p.coords || {};
      const hasAlt = typeof c.altitude === 'number' && Number.isFinite(c.altitude) ? 1 : 0;
      const hasSpd = typeof c.speed === 'number' && Number.isFinite(c.speed) && c.speed >= 0 ? 1 : 0;
      const hasHdg = typeof c.heading === 'number' && Number.isFinite(c.heading) && c.heading >= 0 ? 1 : 0;
      _fsx_geo_done(id, 0, c.latitude || 0, c.longitude || 0, c.accuracy || 0,
        hasAlt ? c.altitude : 0, hasAlt, hasSpd ? c.speed : 0, hasSpd, hasHdg ? c.heading : 0, hasHdg, p.timestamp || Date.now());
    };
    try {
      navigator.geolocation.getCurrentPosition(
        emit,
        (e) => _fsx_geo_done(id, (e && e.code) || 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
        opts,
      );
    } catch (e) {
      setTimeout(() => _fsx_geo_done(id, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0));
    }
  },
  fsx_geo_watch__deps: ['fsx_geo_watch_cb'],
  fsx_geo_watch: function (id, high, timeout, maximumAge) {
    if (!navigator.geolocation || !navigator.geolocation.watchPosition) return 0;
    const opts = { enableHighAccuracy: !!high, maximumAge: maximumAge };
    if (timeout < 1e15) opts.timeout = timeout;
    const emit = (p) => {
      window.__fsGeoGranted = true;
      const c = p.coords || {};
      const hasAlt = typeof c.altitude === 'number' && Number.isFinite(c.altitude) ? 1 : 0;
      const hasSpd = typeof c.speed === 'number' && Number.isFinite(c.speed) && c.speed >= 0 ? 1 : 0;
      const hasHdg = typeof c.heading === 'number' && Number.isFinite(c.heading) && c.heading >= 0 ? 1 : 0;
      _fsx_geo_watch_cb(id, 0, c.latitude || 0, c.longitude || 0, c.accuracy || 0,
        hasAlt ? c.altitude : 0, hasAlt, hasSpd ? c.speed : 0, hasSpd, hasHdg ? c.heading : 0, hasHdg, p.timestamp || Date.now());
    };
    try {
      return navigator.geolocation.watchPosition(
        emit,
        (e) => _fsx_geo_watch_cb(id, (e && e.code) || 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
        opts,
      );
    } catch (e) {
      return 0;
    }
  },
  fsx_geo_clear_watch: function (nativeId) {
    try {
      if (navigator.geolocation && navigator.geolocation.clearWatch && nativeId > 0) navigator.geolocation.clearWatch(nativeId);
    } catch (e) {}
  },
  fsx_geo_query_perm__deps: ['fsx_geo_perm_done', '$stringToNewUTF8', 'free'],
  fsx_geo_query_perm: function (id) {
    const reply = (s) => {
      const p = stringToNewUTF8(String(s || 'prompt'));
      _fsx_geo_perm_done(id, p);
      _free(p);
    };
    if (!navigator.geolocation) {
      setTimeout(() => reply('unsupported'));
      return;
    }
    if (navigator.permissions && navigator.permissions.query) {
      navigator.permissions.query({ name: 'geolocation' }).then(
        (res) => reply(res && res.state ? res.state : (window.__fsGeoGranted ? 'granted' : 'prompt')),
        () => reply(window.__fsGeoGranted ? 'granted' : 'prompt'),
      );
    } else {
      setTimeout(() => reply(window.__fsGeoGranted ? 'granted' : 'prompt'));
    }
  },
  fsx_geo_request_perm__deps: ['fsx_geo_perm_done', '$stringToNewUTF8', 'free'],
  fsx_geo_request_perm: function (id) {
    const reply = (s) => {
      const p = stringToNewUTF8(String(s || 'prompt'));
      _fsx_geo_perm_done(id, p);
      _free(p);
    };
    if (!navigator.geolocation) {
      setTimeout(() => reply('unsupported'));
      return;
    }
    try {
      navigator.geolocation.getCurrentPosition(
        () => {
          window.__fsGeoGranted = true;
          reply('granted');
        },
        (e) => {
          if (e && e.code === 1) {
            reply('denied');
            return;
          }
          if (navigator.permissions && navigator.permissions.query) {
            navigator.permissions.query({ name: 'geolocation' }).then(
              (res) => reply(res && res.state ? res.state : 'prompt'),
              () => reply('prompt'),
            );
          } else {
            reply('prompt');
          }
        },
        { enableHighAccuracy: true, timeout: 15000, maximumAge: 60000 },
      );
    } catch (e) {
      setTimeout(() => reply('denied'));
    }
  },
  fsx_has_imu: function () {
    return (typeof window.DeviceMotionEvent !== 'undefined' || typeof window.DeviceOrientationEvent !== 'undefined') ? 1 : 0;
  },
  fsx_imu_start__deps: ['fsx_imu_sample'],
  fsx_imu_start: function (id, rateHz) {
    const w = window;
    if (!w.__fsImu) w.__fsImu = {};
    const minDt = Math.max(10, Math.round(1000 / Math.max(1, Math.min(100, rateHz || 25))));
    const st = { last: 0, pitch: 0, roll: 0, yaw: 0, hasOri: 0 };
    const onOri = (e) => {
      if (typeof e.beta === 'number' && Number.isFinite(e.beta)) {
        st.pitch = e.beta;
        st.roll = (typeof e.gamma === 'number' && Number.isFinite(e.gamma)) ? e.gamma : 0;
        st.yaw = (typeof e.alpha === 'number' && Number.isFinite(e.alpha)) ? ((360 - e.alpha) % 360 + 360) % 360 : 0;
        st.hasOri = 1;
      }
    };
    const onMot = (e) => {
      const now = Date.now();
      if (now - st.last < minDt) return;
      st.last = now;
      const ag = e.accelerationIncludingGravity || {};
      const la = e.acceleration || {};
      const rr = e.rotationRate || {};
      const hasA = typeof ag.x === 'number' && Number.isFinite(ag.x) ? 1 : 0;
      const hasL = typeof la.x === 'number' && Number.isFinite(la.x) ? 1 : 0;
      const hasG = typeof rr.alpha === 'number' && Number.isFinite(rr.alpha) ? 1 : 0;
      const deg2rad = Math.PI / 180;
      _fsx_imu_sample(id, now,
        hasA ? ag.x : 0, hasA ? ag.y : 0, hasA ? ag.z : 0, hasA,
        hasL ? la.x : 0, hasL ? la.y : 0, hasL ? la.z : 0, hasL,
        hasG ? (rr.beta || 0) * deg2rad : 0, hasG ? (rr.gamma || 0) * deg2rad : 0, hasG ? (rr.alpha || 0) * deg2rad : 0, hasG,
        st.pitch, st.roll, st.yaw, st.hasOri);
    };
    try {
      window.addEventListener('deviceorientation', onOri);
      window.addEventListener('devicemotion', onMot);
      w.__fsImu[id] = { onOri, onMot };
      return 1;
    } catch (e) {
      return 0;
    }
  },
  fsx_imu_stop: function (id) {
    const w = window;
    if (!w.__fsImu || !w.__fsImu[id]) return;
    try {
      window.removeEventListener('deviceorientation', w.__fsImu[id].onOri);
      window.removeEventListener('devicemotion', w.__fsImu[id].onMot);
    } catch (e) {}
    delete w.__fsImu[id];
  },
  fsx_confirm: function (text) {
    try {
      return window.confirm(UTF8ToString(text)) ? 1 : 0;
    } catch (e) {
      return 0;
    }
  },
  /** what the page has fetched so far (bytes over the wire: the browser's resource timing) */
  // (added up as the entries come: the browser's own list keeps only the first ~250 of them)
  fsx_downloaded: function () {
    const w = window;
    if (w.__fsBytes === undefined) {
      w.__fsBytes = 0;
      try {
        const add = (list) => {
          for (const e of list.getEntries()) w.__fsBytes += e.transferSize || e.encodedBodySize || 0;
        };
        new PerformanceObserver(add).observe({ type: 'resource', buffered: true });
        new PerformanceObserver(add).observe({ type: 'navigation', buffered: true });
      } catch (e) {
        // (no observer: what the list holds)
        try {
          for (const e of performance.getEntriesByType('navigation')) w.__fsBytes += e.transferSize || e.encodedBodySize || 0;
          for (const e of performance.getEntriesByType('resource')) w.__fsBytes += e.transferSize || e.encodedBodySize || 0;
        } catch (e2) {}
      }
    }
    return Math.max(w.__fsBytes || 0, w.__fsFetchBytes || 0);
  },
});
