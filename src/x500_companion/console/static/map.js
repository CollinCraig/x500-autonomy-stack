/* Slippy map for the X500 field console.
   Web Mercator, drawn on a canvas by this file alone: no map library and no
   external tile server. Tiles come from the console itself (/api/tiles), which
   serves the on-disk cache or a generated tactical tile. When the tile route
   is not reachable the map still works on a plain grid. */

(function () {
  'use strict';

  var TILE = 256;
  var EARTH_M_PER_PX = 156543.03392;   // metres per pixel at zoom 0 on the equator
  var MAX_TILES = 500;
  var maps = [];
  var tiles = {};
  var tileOrder = [];
  var failStreak = 0;
  var pausedUntil = 0;

  function clamp(value, low, high) { return Math.max(low, Math.min(high, value)); }

  function lonToX(lon, zoom) { return (lon + 180) / 360 * TILE * Math.pow(2, zoom); }

  function latToY(lat, zoom) {
    var s = clamp(Math.sin(lat * Math.PI / 180), -0.9999, 0.9999);
    return (0.5 - Math.log((1 + s) / (1 - s)) / (4 * Math.PI)) * TILE * Math.pow(2, zoom);
  }

  function xToLon(x, zoom) { return x / (TILE * Math.pow(2, zoom)) * 360 - 180; }

  function yToLat(y, zoom) {
    var n = Math.PI - 2 * Math.PI * y / (TILE * Math.pow(2, zoom));
    return 180 / Math.PI * Math.atan(0.5 * (Math.exp(n) - Math.exp(-n)));
  }

  function metersPerPixel(lat, zoom) {
    return EARTH_M_PER_PX * Math.cos(lat * Math.PI / 180) / Math.pow(2, zoom);
  }

  // North and east offset in metres from (lat0, lon0) to (lat, lon).
  function offsetNE(lat0, lon0, lat, lon) {
    var north = (lat - lat0) * 111319.4908;
    var east = (lon - lon0) * 111319.4908 * Math.cos(lat0 * Math.PI / 180);
    return { north: north, east: east };
  }

  function distanceM(lat0, lon0, lat, lon) {
    var d = offsetNE(lat0, lon0, lat, lon);
    return Math.sqrt(d.north * d.north + d.east * d.east);
  }

  function invalidateAll() {
    for (var i = 0; i < maps.length; i++) { maps[i].invalidate(); }
  }

  function getTile(z, x, y) {
    var key = z + '/' + x + '/' + y;
    var tile = tiles[key];
    if (tile) { return tile; }
    if (Date.now() < pausedUntil) { return null; }
    tile = { state: 'loading', img: new Image() };
    tiles[key] = tile;
    tileOrder.push(key);
    if (tileOrder.length > MAX_TILES) { delete tiles[tileOrder.shift()]; }
    tile.img.onload = function () {
      tile.state = 'ok';
      failStreak = 0;
      invalidateAll();
    };
    tile.img.onerror = function () {
      tile.state = 'failed';
      failStreak += 1;
      // The tile route is missing or the server is down: stop asking for a while.
      if (failStreak >= 6) {
        pausedUntil = Date.now() + 20000;
        failStreak = 0;
        setTimeout(function () {
          Object.keys(tiles).forEach(function (k) { if (tiles[k].state === 'failed') { delete tiles[k]; } });
          tileOrder = Object.keys(tiles);
          invalidateAll();
        }, 20500);
      }
    };
    tile.img.src = '/api/tiles/' + key;
    return tile;
  }

  function SlippyMap(canvas, options) {
    options = options || {};
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.lat = options.lat || 0;
    this.lon = options.lon || 0;
    this.zoom = options.zoom || 19;
    this.minZoom = options.minZoom || 3;
    this.maxZoom = options.maxZoom || 22;
    this.maxTileZoom = options.maxTileZoom || 22;
    this.width = 1;
    this.height = 1;
    this.layers = [];
    this.onTap = null;        // function (latlon, x, y)
    this.pick = null;         // function (x, y) -> object or null
    this.onPick = null;       // function (object)
    this.onDrag = null;       // function (object, latlon)
    this.onDrop = null;       // function (object, latlon)
    this.onUserMove = null;   // function ()
    this.hasView = false;
    this._dirty = false;
    this._pointers = {};
    this._gesture = null;
    this._bind();
    maps.push(this);
    this.resize();
  }

  SlippyMap.prototype.resize = function () {
    var rect = this.canvas.getBoundingClientRect();
    var ratio = window.devicePixelRatio || 1;
    this.width = Math.max(1, Math.round(rect.width));
    this.height = Math.max(1, Math.round(rect.height));
    var w = Math.round(this.width * ratio);
    var h = Math.round(this.height * ratio);
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
    }
    this.invalidate();
  };

  SlippyMap.prototype.invalidate = function () {
    var self = this;
    if (this._dirty) { return; }
    this._dirty = true;
    window.requestAnimationFrame(function () {
      self._dirty = false;
      self.render();
    });
  };

  SlippyMap.prototype.setView = function (lat, lon, zoom) {
    this.lat = clamp(lat, -85, 85);
    this.lon = lon;
    if (zoom !== undefined && zoom !== null) { this.zoom = clamp(zoom, this.minZoom, this.maxZoom); }
    this.hasView = true;
    this.invalidate();
  };

  SlippyMap.prototype.project = function (lat, lon) {
    var z = this.zoom;
    return {
      x: lonToX(lon, z) - lonToX(this.lon, z) + this.width / 2,
      y: latToY(lat, z) - latToY(this.lat, z) + this.height / 2
    };
  };

  SlippyMap.prototype.unproject = function (x, y) {
    var z = this.zoom;
    return {
      lat: yToLat(latToY(this.lat, z) + y - this.height / 2, z),
      lon: xToLon(lonToX(this.lon, z) + x - this.width / 2, z)
    };
  };

  SlippyMap.prototype.mpp = function () { return metersPerPixel(this.lat, this.zoom); };

  SlippyMap.prototype.panBy = function (dx, dy) {
    var centre = this.unproject(this.width / 2 + dx, this.height / 2 + dy);
    this.setView(centre.lat, centre.lon);
  };

  // Zoom to a level while the map point under (x, y) stays where it is.
  SlippyMap.prototype.zoomTo = function (zoom, x, y) {
    if (x === undefined) { x = this.width / 2; y = this.height / 2; }
    var anchor = this.unproject(x, y);
    this.zoom = clamp(zoom, this.minZoom, this.maxZoom);
    var moved = this.project(anchor.lat, anchor.lon);
    this.panBy(moved.x - x, moved.y - y);
  };

  SlippyMap.prototype.bounds = function () {
    var a = this.unproject(0, this.height);
    var b = this.unproject(this.width, 0);
    return { south: a.lat, west: a.lon, north: b.lat, east: b.lon };
  };

  SlippyMap.prototype.fitBounds = function (south, west, north, east, padding) {
    var pad = padding === undefined ? 40 : padding;
    var lat = (south + north) / 2;
    var lon = (west + east) / 2;
    var zoom = this.maxZoom;
    var w = Math.max(40, this.width - 2 * pad);
    var h = Math.max(40, this.height - 2 * pad);
    while (zoom > this.minZoom) {
      var dx = Math.abs(lonToX(east, zoom) - lonToX(west, zoom));
      var dy = Math.abs(latToY(south, zoom) - latToY(north, zoom));
      if (dx <= w && dy <= h) { break; }
      zoom -= 0.25;
    }
    this.setView(lat, lon, zoom);
  };

  SlippyMap.prototype.render = function () {
    var ctx = this.ctx;
    var ratio = window.devicePixelRatio || 1;
    var W = this.width, H = this.height;
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.fillStyle = '#070c11';
    ctx.fillRect(0, 0, W, H);

    var tz = clamp(Math.round(this.zoom), 0, this.maxTileZoom);
    var scale = Math.pow(2, this.zoom - tz);
    var size = TILE * scale;
    var cx = lonToX(this.lon, this.zoom);
    var cy = latToY(this.lat, this.zoom);
    var count = Math.pow(2, tz);
    var x0 = Math.floor((cx - W / 2) / size);
    var x1 = Math.floor((cx + W / 2) / size);
    var y0 = Math.max(0, Math.floor((cy - H / 2) / size));
    var y1 = Math.min(count - 1, Math.floor((cy + H / 2) / size));
    ctx.strokeStyle = '#13202b';
    ctx.lineWidth = 1;
    for (var ty = y0; ty <= y1; ty++) {
      for (var tx = x0; tx <= x1; tx++) {
        var sx = Math.round(tx * size - cx + W / 2);
        var sy = Math.round(ty * size - cy + H / 2);
        var wrapped = ((tx % count) + count) % count;
        var tile = getTile(tz, wrapped, ty);
        if (tile && tile.state === 'ok') {
          ctx.drawImage(tile.img, sx, sy, Math.ceil(size) + 1, Math.ceil(size) + 1);
        } else {
          ctx.strokeRect(sx + 0.5, sy + 0.5, size, size);
        }
      }
    }
    for (var i = 0; i < this.layers.length; i++) {
      ctx.save();
      this.layers[i](ctx, this);
      ctx.restore();
    }
    this._scaleBar(ctx);
  };

  SlippyMap.prototype._scaleBar = function (ctx) {
    var mpp = this.mpp();
    var target = 110 * mpp;
    var pow = Math.pow(10, Math.floor(Math.log(target) / Math.LN10));
    var steps = [1, 2, 5, 10];
    var metres = pow;
    for (var i = 0; i < steps.length; i++) {
      if (steps[i] * pow <= target) { metres = steps[i] * pow; }
    }
    var px = metres / mpp;
    // Bottom right: the lower left corner of the stage holds the camera inset.
    var x = this.width - 14 - px, y = this.height - 14;
    ctx.strokeStyle = '#eef5fa';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(x, y - 6); ctx.lineTo(x, y); ctx.lineTo(x + px, y); ctx.lineTo(x + px, y - 6);
    ctx.stroke();
    ctx.font = 'bold 12px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillStyle = '#eef5fa';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'alphabetic';
    var label = metres >= 1000 ? (metres / 1000) + ' km' : metres + ' m';
    ctx.fillText('Z' + this.zoom.toFixed(1) + '   ' + label, x + px - 4, y - 8);
  };

  SlippyMap.prototype._point = function (event) {
    var rect = this.canvas.getBoundingClientRect();
    return { x: event.clientX - rect.left, y: event.clientY - rect.top };
  };

  SlippyMap.prototype._bind = function () {
    var self = this;
    var canvas = this.canvas;

    function ids() { return Object.keys(self._pointers); }

    function startPinch() {
      var keys = ids();
      var a = self._pointers[keys[0]], b = self._pointers[keys[1]];
      self._gesture = {
        kind: 'pinch',
        dist: Math.max(1, Math.sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y))),
        zoom: self.zoom
      };
    }

    canvas.addEventListener('pointerdown', function (event) {
      var p = self._point(event);
      self._pointers[event.pointerId] = p;
      try { canvas.setPointerCapture(event.pointerId); } catch (err) { /* not capturable */ }
      if (ids().length === 1) {
        var picked = self.pick ? self.pick(p.x, p.y) : null;
        self._gesture = { kind: picked ? 'drag' : 'pan', picked: picked, x0: p.x, y0: p.y, moved: false };
      } else if (ids().length === 2) {
        startPinch();
      }
      event.preventDefault();
    });

    canvas.addEventListener('pointermove', function (event) {
      var last = self._pointers[event.pointerId];
      var g = self._gesture;
      if (!last || !g) { return; }
      var p = self._point(event);
      self._pointers[event.pointerId] = p;
      if (g.kind === 'pinch') {
        var keys = ids();
        if (keys.length < 2) { return; }
        var a = self._pointers[keys[0]], b = self._pointers[keys[1]];
        var dist = Math.max(1, Math.sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y)));
        self.zoomTo(g.zoom + Math.log(dist / g.dist) / Math.LN2, (a.x + b.x) / 2, (a.y + b.y) / 2);
        if (self.onUserMove) { self.onUserMove(); }
        return;
      }
      if (!g.moved && Math.abs(p.x - g.x0) + Math.abs(p.y - g.y0) < 7) { return; }
      g.moved = true;
      if (g.kind === 'drag') {
        if (self.onDrag) { self.onDrag(g.picked, self.unproject(p.x, p.y)); }
      } else {
        self.panBy(last.x - p.x, last.y - p.y);
        if (self.onUserMove) { self.onUserMove(); }
      }
    });

    function finish(event, cancelled) {
      var p = self._pointers[event.pointerId];
      var g = self._gesture;
      delete self._pointers[event.pointerId];
      if (!p || !g) { return; }
      if (g.kind === 'pinch') {
        self._gesture = null;
        self._pointers = {};
        return;
      }
      self._gesture = null;
      if (cancelled) { return; }
      var where = self.unproject(p.x, p.y);
      if (g.kind === 'drag') {
        if (g.moved) {
          if (self.onDrop) { self.onDrop(g.picked, where); }
        } else if (self.onPick) {
          self.onPick(g.picked);
        }
      } else if (!g.moved && self.onTap) {
        self.onTap(where, p.x, p.y);
      }
    }

    canvas.addEventListener('pointerup', function (event) { finish(event, false); });
    canvas.addEventListener('pointercancel', function (event) { finish(event, true); });
    canvas.addEventListener('wheel', function (event) {
      var p = self._point(event);
      self.zoomTo(self.zoom + (event.deltaY < 0 ? 0.5 : -0.5), p.x, p.y);
      if (self.onUserMove) { self.onUserMove(); }
      event.preventDefault();
    }, { passive: false });
  };

  // Drawing helpers shared by the tabs ------------------------------------

  var MONO = 'ui-monospace, Menlo, Consolas, monospace';

  function drawFence(ctx, map, home, radiusM, limitM) {
    if (!home) { return; }
    var c = map.project(home.lat, home.lon);
    var mpp = metersPerPixel(home.lat, map.zoom);
    ctx.lineWidth = 2.5;
    ctx.strokeStyle = '#ff3b4e';
    ctx.setLineDash([10, 6]);
    ctx.beginPath(); ctx.arc(c.x, c.y, radiusM / mpp, 0, Math.PI * 2); ctx.stroke();
    if (limitM && limitM < radiusM) {
      ctx.lineWidth = 1.5;
      ctx.strokeStyle = '#ffb020';
      ctx.setLineDash([4, 6]);
      ctx.beginPath(); ctx.arc(c.x, c.y, limitM / mpp, 0, Math.PI * 2); ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.font = 'bold 11px ' + MONO;
    ctx.fillStyle = '#ff3b4e';
    ctx.textAlign = 'center';
    ctx.fillText('GEOFENCE ' + Math.round(radiusM) + ' m', c.x, c.y - radiusM / mpp - 6);
  }

  function drawHome(ctx, map, home) {
    if (!home) { return; }
    var c = map.project(home.lat, home.lon);
    ctx.fillStyle = '#04080b';
    ctx.strokeStyle = '#35d6ff';
    ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.arc(c.x, c.y, 12, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    ctx.font = 'bold 14px ' + MONO;
    ctx.fillStyle = '#35d6ff';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('H', c.x, c.y + 1);
    ctx.textBaseline = 'alphabetic';
  }

  function drawVehicle(ctx, x, y, headingDeg, colour) {
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(headingDeg * Math.PI / 180);
    ctx.beginPath();
    ctx.moveTo(0, -17); ctx.lineTo(11, 12); ctx.lineTo(0, 5); ctx.lineTo(-11, 12); ctx.closePath();
    ctx.fillStyle = colour || '#eef5fa';
    ctx.strokeStyle = '#05080b';
    ctx.lineWidth = 2;
    ctx.fill(); ctx.stroke();
    ctx.restore();
  }

  function drawPath(ctx, map, points, colour, width, dash) {
    if (!points || points.length < 2) { return; }
    ctx.strokeStyle = colour;
    ctx.lineWidth = width;
    ctx.lineJoin = 'round';
    ctx.setLineDash(dash || []);
    ctx.beginPath();
    for (var i = 0; i < points.length; i++) {
      var p = map.project(points[i][0], points[i][1]);
      if (i === 0) { ctx.moveTo(p.x, p.y); } else { ctx.lineTo(p.x, p.y); }
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawMarker(ctx, x, y, label, fill, stroke, radius) {
    var r = radius || 12;
    ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2);
    ctx.fillStyle = fill;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = 2.5;
    ctx.fill(); ctx.stroke();
    if (label !== null && label !== undefined && label !== '') {
      ctx.font = 'bold 12px ' + MONO;
      ctx.fillStyle = stroke;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(String(label), x, y + 1);
      ctx.textBaseline = 'alphabetic';
    }
  }

  window.X500Map = {
    SlippyMap: SlippyMap,
    metersPerPixel: metersPerPixel,
    offsetNE: offsetNE,
    distanceM: distanceM,
    drawFence: drawFence,
    drawHome: drawHome,
    drawVehicle: drawVehicle,
    drawPath: drawPath,
    drawMarker: drawMarker
  };
})();
