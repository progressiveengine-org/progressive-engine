// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 2.6.0 (lane c): a movie of the game's canvas (platform/movie.h; src/platform/web/movie_web.cpp).
 *
 * Two ways, the better one where the browser has it:
 *
 *  - WebCodecs: each picture of the canvas becomes a VideoFrame with the time stamp index / fps and goes through a
 *    VideoEncoder (VP9, else VP8); the encoded chunks are written into a WebM file by the small writer below
 *    ($FSMOVIE.webm: EBML header, Segment with Info, Tracks, Clusters of SimpleBlocks – a new cluster at each key
 *    frame – and Cues).  Every picture is in the file exactly once, however slowly it was drawn.
 *  - MediaRecorder on canvas.captureStream(0): requestFrame() after each picture.  The recorder stamps pictures
 *    with the real time.
 *
 * The file is handed to the player as a download (a Blob behind a link, as plat::saveFile does).
 * The answer of the end comes back through _fsx_movie_done.  tools/dev/webm-check.mjs checks the writer in Node.
 *
 * An Emscripten "JS library" (--js-library): every src/platform/web/library_*.js is linked.
 */
addToLibrary({
  $FSMOVIE: {
    // ---- the WebM writer ------------------------------------------------------------------------------------
    /** an element id's bytes (ids are written as they are: 1 … 4 bytes) */
    id: function (n) {
      const out = [];
      for (let s = 24; s >= 0; s -= 8) { const b = (n >>> s) & 255; if (out.length || b) out.push(b); }
      return out;
    },
    /** a size as an EBML variable-length number (up to 2^53) */
    size: function (n) {
      let len = 1;
      while (len < 8 && n >= Math.pow(2, 7 * len) - 1) len++;
      const out = new Array(len);
      let v = n;
      for (let i = len - 1; i >= 0; i--) { out[i] = v % 256; v = Math.floor(v / 256); }
      out[0] |= 1 << (8 - len);
      return out;
    },
    /** an unsigned whole number in as few bytes as it needs */
    uint: function (n) {
      const out = [];
      let v = n;
      do { out.unshift(v % 256); v = Math.floor(v / 256); } while (v > 0);
      return out;
    },
    float64: function (x) {
      const b = new DataView(new ArrayBuffer(8));
      b.setFloat64(0, x);
      return Array.from(new Uint8Array(b.buffer));
    },
    text: function (s) {
      const out = [];
      for (let i = 0; i < s.length; i++) out.push(s.charCodeAt(i) & 127);
      return out;
    },
    /** an element: id, size, and its content (an array of bytes or of Uint8Arrays / arrays) */
    element: function (id, content) {
      const parts = Array.isArray(content) && content.length && typeof content[0] !== 'number' ? content : [content];
      let n = 0;
      for (const p of parts) n += p.length;
      const head = FSMOVIE.id(id).concat(FSMOVIE.size(n));
      const out = new Uint8Array(head.length + n);
      out.set(head, 0);
      let at = head.length;
      for (const p of parts) { out.set(p, at); at += p.length; }
      return out;
    },
    /**
     * The file: `chunks` – {data: Uint8Array, ms: time stamp in milliseconds, key: a key frame} in order –,
     * `codec` "V_VP9" | "V_VP8", the picture's size, the movie's length in milliseconds.
     */
    webm: function (chunks, codec, width, height, durationMs) {
      const E = FSMOVIE.element, U = FSMOVIE.uint, T = FSMOVIE.text;
      const header = E(0x1A45DFA3, [
        E(0x4286, U(1)), E(0x42F7, U(1)), E(0x42F2, U(4)), E(0x42F3, U(8)),
        E(0x4282, T('webm')), E(0x4287, U(2)), E(0x4285, U(2))]);
      const appTag = (typeof Module !== 'undefined' && Module.peAppName) ? Module.peAppName : 'ProgressiveEngine';
      const info = E(0x1549A966, [
        E(0x2AD7B1, U(1000000)), E(0x4D80, T(appTag)), E(0x5741, T(appTag)), E(0x4489, FSMOVIE.float64(durationMs))]);
      const tracks = E(0x1654AE6B, [E(0xAE, [
        E(0xD7, U(1)), E(0x73C5, U(1)), E(0x9C, U(0)), E(0x22B59C, T('und')), E(0x86, T(codec)), E(0x83, U(1)),
        E(0xE0, [E(0xB0, U(width)), E(0xBA, U(height))])])]);
      // the clusters: a new one at each key frame, and before a block's time would not fit 15 bits
      const clusters = [];
      let blocks = null, base = 0;
      const shut = function () {
        if (blocks) clusters.push({ ms: base, bytes: E(0x1F43B675, [E(0xE7, U(base))].concat(blocks)) });
        blocks = null;
      };
      for (const c of chunks) {
        const ms = Math.round(c.ms);
        if (!blocks || c.key || ms - base > 30000) { shut(); blocks = []; base = ms; }
        const rel = ms - base;
        const head = new Uint8Array([0x81, (rel >> 8) & 255, rel & 255, c.key ? 0x80 : 0]);
        blocks.push(E(0xA3, [head, c.data]));
      }
      shut();
      // the cues: where each cluster begins, from the start of the segment's content
      let at = info.length + tracks.length;
      const points = [];
      for (const cl of clusters) {
        points.push(E(0xBB, [E(0xB3, U(cl.ms)), E(0xB7, [E(0xF7, U(1)), E(0xF1, U(at))])]));
        at += cl.bytes.length;
      }
      const cues = points.length ? E(0x1C53BB6B, points) : new Uint8Array(0);
      const segment = E(0x18538067, [info, tracks].concat(clusters.map(function (c) { return c.bytes; }), [cues]));
      return [header, segment];
    },

    // ---- the state of a movie being made -----------------------------------------------------------------------
    how: 0, canvas: null, encoder: null, chunks: [], codec: '', width: 0, height: 0, fps: 30, frames: 0, failed: false,
    recorder: null, track: null, parts: [], mime: '', source: null, ctx: null,
    canvasNow: function () {
      const gl = (typeof GL !== 'undefined') && GL.currentContext && GL.currentContext.GLctx;
      return gl ? gl.canvas : null;
    },
    recorderMime: function () {
      if (typeof MediaRecorder === 'undefined') return '';
      const all = ['video/webm;codecs=vp9', 'video/webm;codecs=vp8', 'video/webm', 'video/mp4'];
      for (const m of all) if (MediaRecorder.isTypeSupported && MediaRecorder.isTypeSupported(m)) return m;
      return '';
    },
    download: function (blob, name) {
      const a = document.createElement('a');
      a.href = URL.createObjectURL(blob);
      a.download = name;
      document.body.appendChild(a);
      a.click();
      setTimeout(function () { URL.revokeObjectURL(a.href); a.remove(); }, 4000);
    },
    reset: function () {
      const M = FSMOVIE;
      try { if (M.encoder && M.encoder.state !== 'closed') M.encoder.close(); } catch (e) { /* closed already */ }
      try { if (M.recorder && M.recorder.state !== 'inactive') M.recorder.stop(); } catch (e) { /* stopped already */ }
      try { if (M.track) M.track.stop(); } catch (e) { /* gone already */ }
      M.how = 0; M.encoder = null; M.recorder = null; M.track = null; M.chunks = []; M.parts = []; M.frames = 0; M.failed = false;
      M.source = null; M.ctx = null;
    },
  },
  // 2: WebCodecs, 1: MediaRecorder, 0: neither
  fsm_encoder__deps: ['$FSMOVIE'],
  fsm_encoder: function () {
    if (typeof VideoEncoder !== 'undefined' && typeof VideoFrame !== 'undefined') return 2;
    const c = document.createElement('canvas');
    if (c.captureStream && FSMOVIE.recorderMime()) return 1;
    return 0;
  },
  fsm_begin__deps: ['$FSMOVIE', 'fsm_encoder'],
  fsm_begin: function (width, height, fps, parts) {
    const M = FSMOVIE;
    M.reset();
    M.canvas = M.canvasNow();
    if (!M.canvas) return 0;
    if (parts) {
      // (a picture drawn in parts: a canvas of the page's own of the whole size, which fsm_part fills – the
      //  encoder and the recorder take that one)
      try {
        const whole = document.createElement('canvas');
        whole.width = width; whole.height = height;
        const ctx = whole.getContext('2d', { alpha: false });
        if (!ctx || whole.width !== width || whole.height !== height) return 0;
        ctx.fillStyle = '#000';
        ctx.fillRect(0, 0, width, height);
        M.source = M.canvas; M.ctx = ctx; M.canvas = whole;
      } catch (e) { M.reset(); return 0; }
    }
    M.width = width; M.height = height; M.fps = fps;
    const bits = Math.round(Math.min(width * height > 8912896 ? 160e6 : 60e6, Math.max(1.5e6, width * height * fps * 0.14)));
    const how = _fsm_encoder();
    if (how === 2) {
      try {
        M.codec = 'V_VP9';
        M.encoder = new VideoEncoder({
          output: function (chunk) {
            const data = new Uint8Array(chunk.byteLength);
            chunk.copyTo(data);
            M.chunks.push({ data: data, ms: chunk.timestamp / 1000, key: chunk.type === 'key' });
          },
          error: function () { M.failed = true; },
        });
        // (VP9's level by the picture's size: 4.0 to 1080p, 5.1 to 4K, 6.1 beyond)
        const px = width * height;
        const level = px <= 2228224 ? '40' : px <= 8912896 ? '51' : '61';
        const config = { codec: 'vp09.00.' + level + '.08', width: width, height: height, bitrate: bits, framerate: fps };
        M.encoder.configure(config);
        // (a browser without VP9 encoding says so later, through `error`: VP8 is asked for then – in fsm_frame)
        M.how = 2;
        return 1;
      } catch (e) {
        M.reset();
      }
    }
    if (how >= 1 && M.canvas.captureStream) {
      try {
        M.mime = M.recorderMime();
        if (!M.mime) return 0;
        const stream = M.canvas.captureStream(0);
        M.track = stream.getVideoTracks()[0];
        M.recorder = new MediaRecorder(stream, { mimeType: M.mime, videoBitsPerSecond: bits });
        M.recorder.ondataavailable = function (e) { if (e.data && e.data.size) M.parts.push(e.data); };
        M.recorder.start();
        M.how = 1;
        return 1;
      } catch (e) {
        M.reset();
      }
    }
    return 0;
  },
  fsm_part__deps: ['$FSMOVIE'],
  fsm_part: function (x, y) {
    const M = FSMOVIE;
    if (!M.ctx || !M.source) return;
    try { M.ctx.drawImage(M.source, x, y); } catch (e) { M.failed = true; }
  },
  fsm_frame__deps: ['$FSMOVIE'],
  fsm_frame: function (index, fps) {
    const M = FSMOVIE;
    if (M.how === 2 && M.encoder) {
      if (M.failed && M.codec === 'V_VP9' && M.frames === 0) {
        // (no VP9 encoder after all: VP8)
        try {
          M.failed = false;
          M.codec = 'V_VP8';
          M.chunks = [];
          M.encoder = new VideoEncoder({
            output: function (chunk) {
              const data = new Uint8Array(chunk.byteLength);
              chunk.copyTo(data);
              M.chunks.push({ data: data, ms: chunk.timestamp / 1000, key: chunk.type === 'key' });
            },
            error: function () { M.failed = true; },
          });
          M.encoder.configure({ codec: 'vp8', width: M.width, height: M.height, bitrate: Math.round(Math.min(60e6, Math.max(1.5e6, M.width * M.height * M.fps * 0.14))), framerate: M.fps });
        } catch (e) { M.failed = true; }
      }
      if (M.failed) return;
      try {
        const frame = new VideoFrame(M.canvas, { timestamp: Math.round(index * 1e6 / fps), duration: Math.round(1e6 / fps) });
        M.encoder.encode(frame, { keyFrame: index % Math.max(1, Math.round(fps * 2)) === 0 });
        frame.close();
        M.frames = index + 1;
      } catch (e) { M.failed = true; }
    } else if (M.how === 1 && M.track) {
      if (M.track.requestFrame) M.track.requestFrame();
      M.frames = index + 1;
    }
  },
  fsm_pending__deps: ['$FSMOVIE'],
  fsm_pending: function () {
    const M = FSMOVIE;
    return M.how === 2 && M.encoder && M.encoder.state === 'configured' ? M.encoder.encodeQueueSize : 0;
  },
  fsm_end__deps: ['$FSMOVIE', '$UTF8ToString'],
  fsm_end: function (namePtr) {
    const M = FSMOVIE;
    let name = UTF8ToString(namePtr).replace(/\.(webm|mp4)$/i, '');
    if (M.how === 2 && M.encoder && !M.failed) {
      const enc = M.encoder;
      enc.flush().then(function () {
        const ok = !M.failed && M.chunks.length > 0;
        let bytes = 0;
        if (ok) {
          const blob = new Blob(M.webm(M.chunks, M.codec, M.width, M.height, M.frames * 1000 / M.fps), { type: 'video/webm' });
          bytes = blob.size;
          M.download(blob, name + '.webm');
        }
        M.reset();
        _fsx_movie_done(ok ? 1 : 0, bytes);
      }, function () { M.reset(); _fsx_movie_done(0, 0); });
      return;
    }
    if (M.how === 1 && M.recorder) {
      const rec = M.recorder, mime = M.mime;
      rec.onstop = function () {
        const blob = new Blob(M.parts, { type: mime.split(';')[0] });
        const ok = blob.size > 0;
        if (ok) M.download(blob, name + (mime.indexOf('mp4') >= 0 ? '.mp4' : '.webm'));
        M.reset();
        _fsx_movie_done(ok ? 1 : 0, blob.size);
      };
      try { rec.stop(); } catch (e) { M.reset(); _fsx_movie_done(0, 0); }
      return;
    }
    M.reset();
    _fsx_movie_done(0, 0);
  },
  fsm_cancel__deps: ['$FSMOVIE'],
  fsm_cancel: function () { FSMOVIE.reset(); },
});
