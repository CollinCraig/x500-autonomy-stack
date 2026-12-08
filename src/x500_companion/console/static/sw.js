/* Service worker for the X500 field console.
   Caches the console shell so the page opens instantly and survives a
   companion restart. Live data (REST, map tiles, WebSocket, MJPEG) is never cached here:
   map tiles are cached on the companion, which serves them without internet. */

var CACHE = 'x500-console-v3';
var SHELL = [
  '/',
  '/static/app.css',
  '/static/map.js',
  '/static/app.js',
  '/static/plan.js',
  '/static/system.js',
  '/static/logs.js',
  '/manifest.webmanifest',
  '/static/icons/icon-180.png',
  '/static/icons/icon-192.png',
  '/static/icons/icon-512.png',
  '/static/icons/icon-512-maskable.png'
];

self.addEventListener('install', function (event) {
  event.waitUntil(
    caches.open(CACHE).then(function (cache) { return cache.addAll(SHELL); }).then(function () {
      return self.skipWaiting();
    })
  );
});

self.addEventListener('activate', function (event) {
  event.waitUntil(
    caches.keys().then(function (keys) {
      return Promise.all(keys.filter(function (key) { return key !== CACHE; }).map(function (key) {
        return caches.delete(key);
      }));
    }).then(function () { return self.clients.claim(); })
  );
});

function isLive(url) {
  return url.pathname.indexOf('/api/') === 0 || url.pathname === '/video.mjpg' || url.pathname === '/ws';
}

self.addEventListener('fetch', function (event) {
  var request = event.request;
  if (request.method !== 'GET') { return; }
  var url = new URL(request.url);
  if (url.origin !== self.location.origin || isLive(url)) { return; }
  // Network first so an updated console is picked up, cache as the fallback.
  event.respondWith(
    fetch(request).then(function (response) {
      if (response && response.ok) {
        var copy = response.clone();
        caches.open(CACHE).then(function (cache) { cache.put(request, copy); });
      }
      return response;
    }).catch(function () {
      return caches.match(request, { ignoreSearch: true }).then(function (cached) {
        return cached || caches.match('/');
      });
    })
  );
});
