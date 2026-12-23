// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 2.4: the browser's WebSocket for platform/websocket.h (platform/web/websocket_web.cpp).
 * A socket is known by the number the C++ gave it; its events go back through
 * _fsx_ws_event(id, kind, code, text): kind 0 open, 1 message, 2 close, 3 error.
 *
 * An Emscripten "JS library" (--js-library): every src/platform/web/library_*.js is linked.
 */
addToLibrary({
  $FSWS__deps: ['$stringToNewUTF8', 'malloc', 'free'],
  $FSWS: {
    sockets: {},
    event: function (id, kind, code, text) {
      const t = stringToNewUTF8(text || '');
      _fsx_ws_event(id, kind, code, t);
      _free(t);
    },
  },
  fsp_ws_open__deps: ['$FSWS', '$FSD'],
  fsp_ws_open: function (id, urlPtr) {
    let ws;
    try {
      ws = new WebSocket(FSD.str(urlPtr));
    } catch (e) {
      // (an address the browser refuses: closed at once, as a socket that never came)
      setTimeout(() => {
        FSWS.event(id, 3, 0, '');
        FSWS.event(id, 2, 1006, '');
      }, 0);
      return;
    }
    FSWS.sockets[id] = ws;
    ws.binaryType = 'arraybuffer';
    ws.onopen = () => FSWS.event(id, 0, 0, '');
    ws.onmessage = (e) => {
      if (typeof e.data === 'string') {
        FSWS.event(id, 1, 0, e.data);
      } else if (e.data instanceof ArrayBuffer) {
        const u8 = new Uint8Array(e.data);
        const ptr = _malloc(u8.length);
        if (ptr) {
          HEAPU8.set(u8, ptr);
          _fsx_ws_binary(id, ptr, u8.length);
          _free(ptr);
        }
      }
    };
    ws.onerror = () => FSWS.event(id, 3, 0, '');
    ws.onclose = (e) => {
      delete FSWS.sockets[id];
      FSWS.event(id, 2, e.code || 1006, e.reason || '');
    };
  },
  fsp_ws_send__deps: ['$FSWS', '$FSD'],
  fsp_ws_send: function (id, textPtr) {
    const ws = FSWS.sockets[id];
    if (!ws || ws.readyState !== 1) return 0;
    try {
      ws.send(FSD.str(textPtr));
      return 1;
    } catch (e) {
      return 0;
    }
  },
  fsp_ws_send_binary__deps: ['$FSWS'],
  fsp_ws_send_binary: function (id, ptr, len) {
    const ws = FSWS.sockets[id];
    if (!ws || ws.readyState !== 1) return 0;
    try {
      ws.send(HEAPU8.slice(ptr, ptr + len));
      return 1;
    } catch (e) {
      return 0;
    }
  },
  fsp_ws_close__deps: ['$FSWS', '$FSD'],
  fsp_ws_close: function (id, code, reasonPtr) {
    const ws = FSWS.sockets[id];
    if (!ws) return;
    try {
      ws.close(code, FSD.str(reasonPtr));
    } catch (e) {
      ws.close();
    }
  },
  fsp_ws_state__deps: ['$FSWS'],
  fsp_ws_state: function (id) {
    const ws = FSWS.sockets[id];
    return ws ? ws.readyState : 3;
  },
});
