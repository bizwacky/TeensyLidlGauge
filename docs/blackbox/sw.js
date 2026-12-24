// Gauge black box - service worker.
//
// One job: after a single visit with a signal, the page opens with none (the side of a rally stage).
//
//   * It keeps a copy of the page's OWN files - the short list below - and nothing else. Any other request is
//     not touched: it goes to the network exactly as if this file did not exist, and is never stored.
//   * A kept file is answered from the copy at once, then fetched again in the background. If the server's file
//     has changed, the copy is replaced and the open page is told, so it can offer "reload".
//   * The cache has one fixed name and holds only these files. A site can host other pages on the same address
//     (GitHub Pages does: every repository of an owner shares one origin), so nothing else is ever deleted.

'use strict';

const CACHE = 'gauge-blackbox-page';
const FILES = ['index.html', 'manifest.webmanifest', 'icon.svg', 'icon-192.png', 'icon-512.png', 'icon-maskable-512.png'];

const HERE = new URL('./', self.location.href);                    // the folder this file is served from
const KEPT = new Map(FILES.map((name) => [new URL(name, HERE).href, name]));

// Which kept file, if any, does this request ask for? The folder itself ("…/blackbox/") is index.html.
function keyFor(request) {
  if (request.method !== 'GET') return null;
  const url = new URL(request.url);
  url.search = '';
  url.hash = '';
  if (url.href === HERE.href) return new URL('index.html', HERE).href;
  return KEPT.has(url.href) ? url.href : null;
}

self.addEventListener('install', (event) => {
  event.waitUntil((async () => {
    const cache = await caches.open(CACHE);
    // 'reload': straight from the server, not from the browser's own HTTP cache.
    await cache.addAll(Array.from(KEPT.keys(), (href) => new Request(href, { cache: 'reload' })));
    await self.skipWaiting();
  })());
});

self.addEventListener('activate', (event) => {
  event.waitUntil((async () => {
    // Drop anything in OUR cache that is no longer on the list (a file this page used to have).
    const cache = await caches.open(CACHE);
    for (const request of await cache.keys()) if (!KEPT.has(request.url)) await cache.delete(request);
    await self.clients.claim();
  })());
});

// When a kept file was last replaced by a newer one from the server, for as long as this worker has been awake.
let changedAt = 0;

async function sameBytes(a, b) {
  const [x, y] = await Promise.all([a.arrayBuffer(), b.arrayBuffer()]);
  if (x.byteLength !== y.byteLength) return false;
  const p = new Uint8Array(x), q = new Uint8Array(y);
  for (let i = 0; i < p.length; i++) if (p[i] !== q[i]) return false;
  return true;
}

// Fetch the server's current copy; if it differs from the one kept, keep the new one and tell the open pages.
async function refresh(cache, href, had) {
  let fresh;
  try {
    fresh = await fetch(href, { cache: 'no-cache' });
  } catch (e) {
    return null;                                // no signal: the kept copy stands
  }
  if (!fresh.ok || fresh.redirected) return null;
  const changed = !had || !(await sameBytes(had.clone(), fresh.clone()));
  if (changed) {
    await cache.put(href, fresh.clone());
    if (had) {
      changedAt = Date.now();
      for (const client of await self.clients.matchAll({ type: 'window' })) client.postMessage({ type: 'bbx-updated', file: KEPT.get(href) });
    }
  }
  return fresh;
}

// A page that has just loaded asks whether the copy it was given has been replaced since it set off. The
// message above cannot be relied on for that: on a fast connection the new file is in before the page that
// asked for it exists, and there is nobody to tell.
self.addEventListener('message', (event) => {
  const said = event.data;
  if (said && said.type === 'bbx-loaded' && typeof said.since === 'number' && changedAt >= said.since && event.source) {
    event.source.postMessage({ type: 'bbx-updated' });
  }
});

self.addEventListener('fetch', (event) => {
  const href = keyFor(event.request);
  if (!href) return;                            // not one of ours: hands off
  event.respondWith((async () => {
    const cache = await caches.open(CACHE);
    const had = await cache.match(href);
    if (had) {
      event.waitUntil(refresh(cache, href, had.clone()));
      return had;
    }
    return (await refresh(cache, href, null)) || fetch(event.request);
  })());
});
