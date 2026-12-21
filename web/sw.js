// SPDX-License-Identifier: AGPL-3.0-only
/*
 * COI/COEP service worker for the browser build.
 *
 * SharedArrayBuffer (required by Emscripten pthreads / Web Workers) is only available in a
 * cross-origin isolated document.  GitHub Pages cannot send COOP/COEP headers, so this worker
 * adds them to every response it serves and answers the document navigation with
 * Cross-Origin-Embedder-Policy: require-corp.
 *
 * Registered from web/index.html (navigator.serviceWorker.register('/sw.js')).
 */
self.addEventListener('install', (event) => {
  self.skipWaiting();
});

self.addEventListener('activate', (event) => {
  event.waitUntil(self.clients.claim());
});

self.addEventListener('fetch', (event) => {
  const req = event.request;
  if (req.method !== 'GET') return;
  if (req.cache === 'only-if-cached' && req.mode !== 'same-origin') return;
  event.respondWith(
    fetch(req).then((res) => {
      if (res.status === 0) return res;
      const headers = new Headers(res.headers);
      headers.set('Cross-Origin-Opener-Policy', 'same-origin');
      headers.set('Cross-Origin-Embedder-Policy', 'require-corp');
      headers.set('Cross-Origin-Resource-Policy', 'cross-origin');
      return new Response(res.body, { status: res.status, statusText: res.statusText, headers });
    }).catch(() => fetch(req)),
  );
});
