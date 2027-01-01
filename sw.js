// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Lucas S. Hindman
// The standalone edition's service worker (studio/README.md, "Offline"): every file of the build,
// kept in this browser, so that the page opens and simulates with no network. The build writes
// this file into dist-standalone/sw.js with FILES (every file beside it) and VERSION (a hash of
// their contents) filled in (vite.config.ts).
//
// A new version installs beside the one in use and waits: the page says "New version" and, when
// asked, tells it to take over (SKIP), then reloads. Each version's files are a cache of their own,
// kept for as long as a tab open on that version is (each page says USING when it starts), so a tab
// still on an old version can fetch what it had not loaded yet.

const VERSION = "7a6e4061809b80a6";
const FILES = ["./assets/__vite-browser-external-DARz7mPJ.js","./assets/__vite-browser-external-DscN2dqY.js","./assets/ends-lab-dark-DvqGl3xw.svg","./assets/ends-lab-light-Dl7vRW-H.svg","./assets/index-B2B433hs.js","./assets/index-BHXZ4mlB.css","./assets/ps_wasm_bg-DAvzyyeK.wasm","./assets/psim-CPbkXmb4.wasm","./assets/rtworker-Bbv7Wq7Z.js","./assets/worker-BjeRpCLV.js","./icons/apple-touch-icon.png","./icons/icon-192.png","./icons/icon-512.png","./icons/maskable-512.png","./index.html","./manifest.webmanifest"];
const PREFIX = "picospinn-studio-";
const CACHE = PREFIX + VERSION;
const META = PREFIX + "meta";
/** The page itself: the scope's own address, and index.html. */
const PAGES = new Set([new URL("./", location.href).href, new URL("./index.html", location.href).href]);

self.addEventListener("install", (event) => {
  // from the server itself, not the browser's HTTP cache: GitHub Pages lets a file be kept for ten
  // minutes, and an index.html from before this version would name files it does not have
  const fresh = ["./", ...FILES].map((f) => new Request(f, { cache: "reload" }));
  event.waitUntil(caches.open(CACHE).then((c) => c.addAll(fresh)));
});

// The versions open tabs use ("used": client id -> version), and the caches of any other old
// version deleted. One change at a time (a tab's USING and an activation may come together).
let queue = Promise.resolve();
function tidy(change) {
  queue = queue.then(async () => {
    const meta = await caches.open(META);
    const was = await meta.match("used");
    const used = was ? await was.json() : {};
    if (change) change(used);
    const open = new Set((await self.clients.matchAll({ type: "window", includeUncontrolled: true })).map((c) => c.id));
    for (const id of Object.keys(used)) if (!open.has(id)) delete used[id];
    await meta.put("used", new Response(JSON.stringify(used)));
    const keep = new Set([CACHE, META, ...Object.values(used).map((v) => PREFIX + v)]);
    for (const k of await caches.keys()) if (k.startsWith(PREFIX) && !keep.has(k)) await caches.delete(k);
  }).catch(() => {});
  return queue;
}

self.addEventListener("activate", (event) => {
  event.waitUntil(tidy().then(() => self.clients.claim()));
});

self.addEventListener("message", (event) => {
  const type = event.data?.type;
  if (type === "SKIP") self.skipWaiting();
  else if (type === "VERSION") event.source?.postMessage({ type: "VERSION", version: VERSION });
  // a page that has just started, on this version's files (the worker that served it is this one)
  else if (type === "USING" && event.source?.id) event.waitUntil(tidy((used) => void (used[event.source.id] = VERSION)));
});

/** A file of this version first, then of an older one still kept (by URL alone: not by Vary, since
 * the page asks for its scripts with an Origin header, "crossorigin", and they were kept without). */
async function kept(req) {
  const options = { ignoreSearch: true, ignoreVary: true };
  return (await (await caches.open(CACHE)).match(req, options)) ?? (await caches.match(req, options));
}

self.addEventListener("fetch", (event) => {
  const req = event.request;
  const url = new URL(req.url);
  if (req.method !== "GET" || url.origin !== location.origin) return;
  // the page itself, whatever its query ("?bridge=..."): this version's
  if (req.mode === "navigate" && PAGES.has(url.origin + url.pathname)) {
    event.respondWith(caches.open(CACHE).then((c) => c.match("./", { ignoreVary: true })).then((r) => r ?? fetch(req)));
    return;
  }
  // anything else kept, or from the network
  event.respondWith(kept(req).then((r) => r ?? fetch(req)));
});
