/* X500 field console client.
   Plain JavaScript, no framework and no external requests. Telemetry arrives
   over a WebSocket (with a REST polling fallback), video over MJPEG, and the
   overlay canvas is redrawn from the same perception tick as the frame. */

(function () {
  'use strict';

  var $ = function (id) { return document.getElementById(id); };

  var state = null;          // latest snapshot
  var socket = null;
  var socketOpen = false;
  var lastStateAt = 0;
  var nextId = 1;
  var pending = {};          // command acks by id
  var tapArmed = false;
  var radarRanges = [60, 30, 15];
  var radarIndex = 0;
  var lastEventKey = '';
  var prevArmed = null;
  var toastTimer = null;
  var videoRetry = null;

  var ui = {
    link: $('linkBadge'), mode: $('modeBadge'), armed: $('armedBadge'), pill: $('autonomyPill'),
    nav: $('navSource'), navValue: $('navValue'), sessionTag: $('sessionTag'),
    banner: $('banner'), bannerTitle: $('bannerTitle'), bannerDetail: $('bannerDetail'),
    wrap: $('videoWrap'), video: $('video'), overlay: $('overlay'), noVideo: $('noVideo'),
    camTag: $('camTag'), detTag: $('detTag'), tapHint: $('tapHint'),
    timeline: $('timeline'), timelineNote: $('timelineNote'),
    radar: $('radar'), radarZoom: $('radarZoom'),
    toast: $('toast'), modal: $('summaryModal'), summaryBody: $('summaryBody')
  };

  // Helpers ---------------------------------------------------------------

  function esc(value) {
    return String(value).replace(/[&<>"']/g, function (c) {
      return { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c];
    });
  }

  function num(value, digits) {
    if (value === null || value === undefined || isNaN(value)) { return '--'; }
    return Number(value).toFixed(digits);
  }

  function clamp01(x) { return Math.max(0, Math.min(1, x)); }

  function setText(id, text) {
    var el = $(id);
    if (el && el.textContent !== text) { el.textContent = text; }
  }

  function setLevel(el, level) {
    if (el && el.getAttribute('data-level') !== level) { el.setAttribute('data-level', level); }
  }

  function toast(message, ok) {
    ui.toast.textContent = message;
    setLevel(ui.toast, ok ? 'ok' : 'bad');
    ui.toast.classList.remove('hidden');
    if (toastTimer) { clearTimeout(toastTimer); }
    toastTimer = setTimeout(function () { ui.toast.classList.add('hidden'); }, 3200);
  }

  // Transport -------------------------------------------------------------

  function socketUrl() {
    var scheme = location.protocol === 'https:' ? 'wss' : 'ws';
    return scheme + '://' + location.host + '/ws';
  }

  function connect() {
    try {
      socket = new WebSocket(socketUrl());
    } catch (err) {
      setTimeout(connect, 1500);
      return;
    }
    socket.onopen = function () { socketOpen = true; };
    socket.onmessage = function (event) {
      var message;
      try { message = JSON.parse(event.data); } catch (err) { return; }
      if (message.type === 'state') {
        onState(message.data);
      } else if (message.type === 'ack' && pending[message.id]) {
        pending[message.id](message.result || { ok: false, message: 'no result' });
        delete pending[message.id];
      }
    };
    socket.onclose = function () {
      socketOpen = false;
      socket = null;
      Object.keys(pending).forEach(function (id) {
        pending[id]({ ok: false, message: 'connection lost' });
        delete pending[id];
      });
      setTimeout(connect, 1000);
    };
    socket.onerror = function () { try { socket.close(); } catch (err) { /* closed */ } };
  }

  function poll() {
    // REST fallback while the WebSocket is down.
    if (socketOpen) { return; }
    fetch('/api/state', { cache: 'no-store' })
      .then(function (response) { return response.json(); })
      .then(onState)
      .catch(function () { /* console server unreachable */ });
  }

  function send(cmd, params) {
    return new Promise(function (resolve) {
      if (socketOpen && socket) {
        var id = nextId++;
        pending[id] = resolve;
        socket.send(JSON.stringify({ id: id, cmd: cmd, params: params || {} }));
        setTimeout(function () {
          if (pending[id]) { delete pending[id]; resolve({ ok: false, message: 'command timed out' }); }
        }, 4000);
        return;
      }
      fetch('/api/command/' + cmd, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(params || {})
      })
        .then(function (response) {
          return response.json().then(function (body) {
            if (response.ok) { return body; }
            return { ok: false, message: body.detail || 'request failed' };
          });
        })
        .then(resolve)
        .catch(function () { resolve({ ok: false, message: 'console server unreachable' }); });
    });
  }

  function runCommand(cmd, params, button) {
    if (button) { button.classList.add('busy'); }
    return send(cmd, params).then(function (result) {
      if (button) { button.classList.remove('busy'); }
      toast((result.ok ? 'OK  ' : 'REFUSED  ') + (result.message || cmd), !!result.ok);
      return result;
    });
  }

  // Rendering -------------------------------------------------------------

  var STATE_LEVELS = {
    IDLE: 'idle', HOLD: 'warn', RTL: 'warn', YIELDED_TO_PILOT: 'warn', FAULT: 'bad',
    ABORT_CLIMB: 'bad', REPLAN_OFFSET: 'warn', DEGRADED_HOLD: 'bad'
  };

  function onState(snap) {
    if (!snap || snap.starting) { return; }
    state = snap;
    lastStateAt = Date.now();
    renderTop(snap);
    renderHud(snap);
    renderRadar(snap);
    renderTimeline(snap);
    drawOverlay(snap);
    var armed = !!snap.vehicle.armed;
    if (prevArmed === true && !armed) { openSummary(); }
    prevArmed = armed;
  }

  function renderTop(snap) {
    var v = snap.vehicle;
    var a = snap.autonomy;
    var linkOk = v.connected && v.heartbeat_age_s !== null && v.heartbeat_age_s < 2.0;
    ui.link.textContent = linkOk ? 'LINK ' + num(v.heartbeat_age_s, 1) + 's' : 'NO LINK';
    setLevel(ui.link, linkOk ? 'ok' : 'bad');
    ui.mode.textContent = v.mode || 'UNKNOWN';
    ui.armed.textContent = v.armed ? 'ARMED' : 'DISARMED';
    setLevel(ui.armed, v.armed ? 'warn' : 'idle');
    ui.pill.textContent = a.state.replace(/_/g, ' ');
    setLevel(ui.pill, STATE_LEVELS[a.state] || 'active');
    ui.navValue.textContent = v.ekf.nav_source;
    ui.nav.setAttribute('data-src', String(v.ekf.source_set));
    ui.sessionTag.textContent = (snap.sim.commands ? 'SIMULATION' : 'LIVE VEHICLE') + '  T+' + num(snap.t, 0) + 's';

    var showBanner = false;
    if (a.yielded) {
      showBanner = true;
      setLevel(ui.banner, 'warn');
      ui.bannerTitle.textContent = 'YIELDED TO PILOT';
      ui.bannerDetail.textContent = 'Pilot selected ' + (a.yield_mode || v.mode) + '. No setpoints are being sent. Switch to GUIDED, then re-engage.';
    } else if (a.state === 'FAULT') {
      showBanner = true;
      setLevel(ui.banner, 'bad');
      ui.bannerTitle.textContent = 'FAULT';
      ui.bannerDetail.textContent = a.fault_reason || 'autonomy disengaged';
    } else if (!linkOk) {
      showBanner = true;
      setLevel(ui.banner, 'bad');
      ui.bannerTitle.textContent = 'NO AUTOPILOT LINK';
      ui.bannerDetail.textContent = 'Waiting for a MAVLink heartbeat.';
    }
    ui.banner.classList.toggle('hidden', !showBanner);

    var simOnly = document.querySelectorAll('.sim-only');
    for (var i = 0; i < simOnly.length; i++) { simOnly[i].disabled = !snap.sim.commands; }
    ui.detTag.textContent = (snap.perception.backend || 'detector').toUpperCase() +
      (snap.perception.latency_ms === null ? '' : '  ' + num(snap.perception.latency_ms, 0) + ' ms') +
      '  #' + snap.frame_seq;
    ui.noVideo.classList.toggle('hidden', snap.frame_seq > 0);
  }

  function ekfLevel(value) { return value >= 0.8 ? 'bad' : (value >= 0.5 ? 'warn' : 'ok'); }

  function renderHud(snap) {
    var v = snap.vehicle;
    var p = snap.perception;
    var s = snap.safety;

    // EKF3
    var meters = document.querySelectorAll('#ekfMeters .meter');
    for (var i = 0; i < meters.length; i++) {
      var value = v.ekf[meters[i].getAttribute('data-key')] || 0;
      meters[i].querySelector('.meter-fill').style.width = (clamp01(value) * 100).toFixed(1) + '%';
      meters[i].querySelector('.meter-val').textContent = num(value, 2);
      setLevel(meters[i], ekfLevel(value));
    }
    var chip = $('ekfChip');
    chip.textContent = v.ekf.healthy ? (v.ekf.pos_abs ? 'HEALTHY ABS' : 'HEALTHY REL') : 'DEGRADED';
    setLevel(chip, v.ekf.healthy ? 'ok' : 'bad');
    var fixNames = ['NO GPS', 'NO FIX', '2D', '3D', 'DGPS', 'RTK FLT', 'RTK FIX'];
    setText('gpsFix', fixNames[v.gps.fix_type] || String(v.gps.fix_type));
    setText('gpsSats', String(v.gps.sats));
    setText('flowQual', String(v.flow.quality));
    setText('ekfFlags', '0x' + Number(v.ekf.flags).toString(16).toUpperCase());

    // MTF-01P
    setText('rangeAlt', num(p.range_agl_m, 2));
    setText('altHome', 'HOME ' + (v.alt_rel_home_m >= 0 ? '+' : '') + num(v.alt_rel_home_m, 1) + ' m');
    var rangeBar = $('rangeBar');
    rangeBar.style.width = (clamp01(p.range_agl_m / 12.0) * 100).toFixed(1) + '%';
    setLevel(rangeBar, v.rangefinder.valid ? 'ok' : 'bad');
    setText('flatVar', num(p.range_variance_m2, 4));
    setText('flatLimit', num(p.range_variance_limit_m2, 4));
    setText('hazCount', String(p.hazard_count));
    setText('slzCount', String(p.candidate_count));
    var flat = $('flatChip');
    if (!v.rangefinder.valid) {
      flat.textContent = 'OUT OF RANGE'; setLevel(flat, 'bad');
    } else if (p.flat_ok) {
      flat.textContent = 'FLAT'; setLevel(flat, 'ok');
    } else {
      flat.textContent = 'UNEVEN'; setLevel(flat, 'bad');
    }

    // Battery
    var b = v.battery;
    var low = s.batt_low_v, crit = s.batt_critical_v, full = 16.8;
    var floor = crit - 1.0;
    setText('battV', num(b.voltage, 2));
    setText('battCell', num(b.voltage / 4.0, 2) + ' V/cell');
    var battBar = $('battBar');
    battBar.style.width = (clamp01((b.voltage - floor) / (full - floor)) * 100).toFixed(1) + '%';
    var battLevel = s.battery_critical || b.voltage < crit ? 'bad' : (s.battery_low || b.voltage < low ? 'warn' : 'ok');
    setLevel(battBar, battLevel);
    $('battLowMark').style.left = (clamp01((low - floor) / (full - floor)) * 100).toFixed(1) + '%';
    $('battCritMark').style.left = (clamp01((crit - floor) / (full - floor)) * 100).toFixed(1) + '%';
    var battChip = $('battChip');
    battChip.textContent = battLevel === 'bad' ? 'CRITICAL' : (battLevel === 'warn' ? 'LOW' : 'OK');
    setLevel(battChip, b.voltage > 1 ? battLevel : 'idle');
    $('sagBar').style.width = (clamp01(b.sag / 2.0) * 100).toFixed(1) + '%';
    setText('sagVal', num(b.sag, 2) + ' V');
    setText('battA', num(b.current, 1));
    setText('battMah', num(b.consumed_mah, 0));
    setText('battPct', b.remaining_pct === null || b.remaining_pct < 0 ? '--' : String(b.remaining_pct));
    setText('battMin', num(b.min_voltage, 2));

    // Radar footer
    setText('distHome', num(v.home.dist_m, 1));
    var hdg = ((v.attitude.yaw * 180 / Math.PI) % 360 + 360) % 360;
    setText('heading', ('00' + Math.round(hdg) % 360).slice(-3));
    setText('speed', num(Math.sqrt(v.local.vn * v.local.vn + v.local.ve * v.local.ve), 1));
    setText('clamps', String(s.clamps));
  }

  // Radar. X is east, Y is north up. Units are metres from home.
  function renderRadar(snap) {
    var r = snap.radar;
    var span = radarRanges[radarIndex];
    ui.radar.setAttribute('viewBox', (-span) + ' ' + (-span) + ' ' + (2 * span) + ' ' + (2 * span));
    var k = span / 60;                       // stroke scale
    var fence = r.fence_radius_m;
    var parts = [];
    var ring;
    for (ring = 10; ring < span; ring += (span > 30 ? 10 : 5)) {
      parts.push('<circle cx="0" cy="0" r="' + ring + '" fill="none" stroke="#1b2a36" stroke-width="' + (0.4 * k) + '"/>');
    }
    parts.push('<path d="M' + (-span) + ' 0H' + span + 'M0 ' + (-span) + 'V' + span + '" stroke="#1b2a36" stroke-width="' + (0.4 * k) + '"/>');
    parts.push('<circle cx="0" cy="0" r="' + fence + '" fill="none" stroke="#ff3b4e" stroke-width="' + (1.2 * k) + '" stroke-dasharray="' + (4 * k) + ' ' + (2.5 * k) + '"/>');
    parts.push('<text x="' + (span - 2 * k) + '" y="' + (-span + 7 * k) + '" font-size="' + (6 * k) + '" text-anchor="end">N</text>');
    // Home pad.
    parts.push('<circle cx="0" cy="0" r="' + (2.2 * k) + '" fill="#04080b" stroke="#35d6ff" stroke-width="' + (0.9 * k) + '"/>');
    parts.push('<path d="M' + (-1 * k) + ' ' + (-1.2 * k) + 'V' + (1.2 * k) + 'M' + (1 * k) + ' ' + (-1.2 * k) + 'V' + (1.2 * k) + 'M' + (-1 * k) + ' 0H' + (1 * k) + '" stroke="#35d6ff" stroke-width="' + (0.6 * k) + '"/>');
    // Hazard tracks.
    (r.hazards || []).forEach(function (h) {
      parts.push('<circle cx="' + h[1] + '" cy="' + (-h[0]) + '" r="' + Math.max(h[2], 0.9 * k) + '" fill="#ff3b4e" fill-opacity="0.55" stroke="#ff3b4e" stroke-width="' + (0.3 * k) + '"/>');
    });
    // Orbit path and progress.
    if (r.orbit) {
      var ox = r.orbit.target[1], oy = -r.orbit.target[0], orad = r.orbit.radius_m;
      parts.push('<circle cx="' + ox + '" cy="' + oy + '" r="' + orad + '" fill="none" stroke="#ff5cf0" stroke-width="' + (0.8 * k) + '" stroke-dasharray="' + (2 * k) + ' ' + (1.5 * k) + '"/>');
      parts.push('<path d="M' + (ox - 1.6 * k) + ' ' + oy + 'L' + ox + ' ' + (oy - 1.6 * k) + 'L' + (ox + 1.6 * k) + ' ' + oy + 'L' + ox + ' ' + (oy + 1.6 * k) + 'Z" fill="#ff5cf0"/>');
      parts.push('<text x="' + ox + '" y="' + (oy - orad - 2 * k) + '" font-size="' + (5 * k) + '" text-anchor="middle" fill="#ff5cf0">' + Math.round(Math.min(r.orbit.progress_deg, 360)) + ' deg</text>');
    }
    // Aborted pad and the active or replanned pad.
    if (r.aborted_pad) {
      var ax = r.aborted_pad[1], ay = -r.aborted_pad[0], d = 1.6 * k;
      parts.push('<path d="M' + (ax - d) + ' ' + (ay - d) + 'L' + (ax + d) + ' ' + (ay + d) + 'M' + (ax + d) + ' ' + (ay - d) + 'L' + (ax - d) + ' ' + (ay + d) + '" stroke="#ff3b4e" stroke-width="' + (0.9 * k) + '"/>');
    }
    if (r.pad) {
      var px = r.pad[1], py = -r.pad[0], half = 1.7 * k;
      parts.push('<rect x="' + (px - half) + '" y="' + (py - half) + '" width="' + (2 * half) + '" height="' + (2 * half) + '" fill="#3dff8f" fill-opacity="0.25" stroke="#3dff8f" stroke-width="' + (0.8 * k) + '"/>');
      if (r.aborted_pad) {
        parts.push('<path d="M' + r.aborted_pad[1] + ' ' + (-r.aborted_pad[0]) + 'L' + px + ' ' + py + '" stroke="#3dff8f" stroke-width="' + (0.5 * k) + '" stroke-dasharray="' + (1.2 * k) + ' ' + (1 * k) + '"/>');
      }
    }
    // Vehicle with heading arrow.
    var vx = r.vehicle[1], vy = -r.vehicle[0];
    var deg = r.yaw * 180 / Math.PI;
    parts.push('<g transform="translate(' + vx + ' ' + vy + ') rotate(' + deg.toFixed(1) + ') scale(' + k + ')">' +
      '<path d="M0 -5.2L3.4 3.6L0 1.6L-3.4 3.6Z" fill="#eef5fa" stroke="#05080b" stroke-width="0.5"/></g>');
    ui.radar.innerHTML = parts.join('');
  }

  var EVENT_LEVELS = {
    HAZARD_ABORT: 'bad', PILOT_OVERRIDE: 'warn', LINK_LOST: 'bad', SAFETY_LAND: 'bad', SAFETY_RTL: 'warn',
    SAFETY_HOLD: 'warn', SAFETY_CLAMP: 'warn', DEGRADED_FLOW: 'bad', DEGRADED_FLOW_LAND: 'bad', SLZ_FAILED: 'bad',
    SRC2_FAILED: 'bad', GPS_KILL: 'warn', NO_VISUAL_LOCK: 'warn', HAZARD_INJECTED: 'warn', PAD_REJECTED: 'warn',
    LOOP_ERROR: 'bad', TOUCHDOWN: 'ok', GPS_DENIED_TOUCHDOWN: 'ok', ORBIT_COMPLETE: 'ok', HOME_PAD_LOCK: 'ok',
    SLZ_VERIFIED: 'ok', SLZ_SELECTED: 'ok', REPLAN_OFFSET: 'ok', SRC2_ACTIVE: 'ok', SRC1_ACTIVE: 'ok',
    FLOW_NAV_VERIFIED: 'ok', FLOW_RECOVERED: 'ok', STATE: 'state'
  };

  function eventDetail(event) {
    var d = event.data || {};
    var bits = [];
    ['trigger', 'climb_delta_m', 'offset_m', 'drift_m', 'return_error_truth_m', 'pad_error_m', 'ack_latency_s',
      'azimuth_deg', 'frames_captured', 'radius_mean_m', 'mode', 'reason'].forEach(function (key) {
      if (d[key] !== undefined && d[key] !== null && d[key] !== '') { bits.push(key.replace(/_/g, ' ') + ' ' + d[key]); }
    });
    return bits.length ? event.message + '  [' + bits.join(', ') + ']' : event.message;
  }

  function renderTimeline(snap) {
    var events = snap.events || [];
    var last = events.length ? events[events.length - 1] : null;
    var key = events.length + ':' + (last ? last.t + last.kind : '');
    if (key === lastEventKey) { return; }
    lastEventKey = key;
    var rows = [];
    for (var i = events.length - 1; i >= 0; i--) {
      var e = events[i];
      var level = EVENT_LEVELS[e.kind] || (e.kind === 'COMMAND' && e.data && e.data.ok === false ? 'warn' : 'info');
      rows.push('<li data-level="' + level + '"><span class="ev-t">' + num(e.t, 1) + '</span><span class="ev-kind">' +
        esc(e.kind) + '</span><span class="ev-msg">' + esc(eventDetail(e)) + '</span></li>');
    }
    ui.timeline.innerHTML = rows.join('');
    ui.timelineNote.textContent = events.length + ' recent events';
  }

  // Overlay canvas --------------------------------------------------------

  function resizeOverlay() {
    var rect = ui.wrap.getBoundingClientRect();
    var ratio = window.devicePixelRatio || 1;
    var w = Math.max(1, Math.round(rect.width * ratio));
    var h = Math.max(1, Math.round(rect.height * ratio));
    if (ui.overlay.width !== w || ui.overlay.height !== h) {
      ui.overlay.width = w;
      ui.overlay.height = h;
    }
  }

  function drawOverlay(snap) {
    resizeOverlay();
    var ctx = ui.overlay.getContext('2d');
    var W = ui.overlay.width, H = ui.overlay.height;
    var px = (window.devicePixelRatio || 1);
    var o = snap.overlay;
    ctx.clearRect(0, 0, W, H);
    ctx.lineJoin = 'round';
    ctx.font = 'bold ' + (12 * px) + 'px ui-monospace, Menlo, Consolas, monospace';

    // Centre reticle (rangefinder boresight).
    ctx.strokeStyle = 'rgba(238,245,250,0.55)';
    ctx.lineWidth = 1.2 * px;
    ctx.beginPath();
    ctx.moveTo(W / 2 - 14 * px, H / 2); ctx.lineTo(W / 2 - 4 * px, H / 2);
    ctx.moveTo(W / 2 + 4 * px, H / 2); ctx.lineTo(W / 2 + 14 * px, H / 2);
    ctx.moveTo(W / 2, H / 2 - 14 * px); ctx.lineTo(W / 2, H / 2 - 4 * px);
    ctx.moveTo(W / 2, H / 2 + 4 * px); ctx.lineTo(W / 2, H / 2 + 14 * px);
    ctx.stroke();

    // Safe landing zone patches (green).
    (o.candidates || []).forEach(function (c, index) {
      var w = c[2] * W, h = c[3] * H;
      var x = c[0] * W - w / 2, y = c[1] * H - h / 2;
      ctx.strokeStyle = '#3dff8f';
      ctx.lineWidth = (index === 0 ? 3 : 1.4) * px;
      ctx.globalAlpha = index === 0 ? 1 : 0.55;
      if (index === 0) {
        ctx.fillStyle = 'rgba(61,255,143,0.12)';
        ctx.fillRect(x, y, w, h);
      }
      ctx.strokeRect(x, y, w, h);
      if (index === 0) {
        ctx.fillStyle = '#3dff8f';
        ctx.fillText('SLZ ' + c[4].toFixed(2), x + 4 * px, y + 14 * px);
      }
    });
    ctx.globalAlpha = 1;

    // Hazard boxes (red).
    (o.hazards || []).forEach(function (b) {
      var x = b[0] * W, y = b[1] * H, w = b[2] * W, h = b[3] * H;
      ctx.fillStyle = 'rgba(255,59,78,0.20)';
      ctx.fillRect(x, y, w, h);
      ctx.strokeStyle = '#ff3b4e';
      ctx.lineWidth = 2.4 * px;
      ctx.strokeRect(x, y, w, h);
    });

    // Home pad lock (cyan ring).
    if (o.home_lock) {
      var hx = o.home_lock.u * W, hy = o.home_lock.v * H, hr = Math.max(o.home_lock.r * W, 10 * px);
      ctx.strokeStyle = '#35d6ff';
      ctx.lineWidth = 3 * px;
      ctx.setLineDash([8 * px, 5 * px]);
      ctx.beginPath(); ctx.arc(hx, hy, hr * 1.25, 0, Math.PI * 2); ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = '#35d6ff';
      ctx.fillText('HOME LOCK ' + o.home_lock.score.toFixed(2), hx + hr * 1.25 + 6 * px, hy + 4 * px);
    }

    // Landing target crosshair.
    if (o.target) {
      var tx = o.target.u * W, ty = o.target.v * H, tr = Math.max(o.target.r * W, 14 * px);
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 2.6 * px;
      ctx.beginPath(); ctx.arc(tx, ty, tr, 0, Math.PI * 2); ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(tx - tr * 1.35, ty); ctx.lineTo(tx - tr * 0.45, ty);
      ctx.moveTo(tx + tr * 0.45, ty); ctx.lineTo(tx + tr * 1.35, ty);
      ctx.moveTo(tx, ty - tr * 1.35); ctx.lineTo(tx, ty - tr * 0.45);
      ctx.moveTo(tx, ty + tr * 0.45); ctx.lineTo(tx, ty + tr * 1.35);
      ctx.stroke();
      ctx.fillStyle = '#ffffff';
      ctx.fillText('LANDING TARGET', tx + tr + 6 * px, ty - tr);
    }

    // Orbit target (magenta diamond).
    if (o.orbit_target) {
      var mx = o.orbit_target.u * W, my = o.orbit_target.v * H, mr = 12 * px;
      ctx.strokeStyle = '#ff5cf0';
      ctx.lineWidth = 3 * px;
      ctx.beginPath();
      ctx.moveTo(mx, my - mr); ctx.lineTo(mx + mr, my); ctx.lineTo(mx, my + mr); ctx.lineTo(mx - mr, my); ctx.closePath();
      ctx.stroke();
      ctx.fillStyle = '#ff5cf0';
      ctx.fillText('ORBIT TARGET', mx + mr + 6 * px, my + 4 * px);
    }
  }

  // Tap-to-orbit ----------------------------------------------------------

  function setTapArmed(armed) {
    tapArmed = armed;
    $('btnOrbit').setAttribute('aria-pressed', armed ? 'true' : 'false');
    ui.wrap.classList.toggle('tap-armed', armed);
    ui.tapHint.classList.toggle('hidden', !armed);
  }

  function onVideoTap(event) {
    if (!tapArmed) { return; }
    event.preventDefault();
    var rect = ui.wrap.getBoundingClientRect();
    var u = clamp01((event.clientX - rect.left) / rect.width);
    var v = clamp01((event.clientY - rect.top) / rect.height);
    setTapArmed(false);
    runCommand('orbit', { u: Number(u.toFixed(4)), v: Number(v.toFixed(4)) }, $('btnOrbit'));
  }

  function onRadarTap(event) {
    if (!tapArmed) { return; }
    if (!state) { return; }
    var rect = ui.radar.getBoundingClientRect();
    var span = radarRanges[radarIndex];
    // The square view box is centred in the element and scaled to fit it.
    var size = Math.min(rect.width, rect.height);
    var east = (event.clientX - (rect.left + rect.width / 2)) / size * 2 * span;
    var north = -(event.clientY - (rect.top + rect.height / 2)) / size * 2 * span;
    var home = state.vehicle.home;
    setTapArmed(false);
    runCommand('orbit', { north: Number((north + home.north).toFixed(2)), east: Number((east + home.east).toFixed(2)) }, $('btnOrbit'));
  }

  // Summary ---------------------------------------------------------------

  function row(label, value) {
    var text = value === null || value === undefined || value === '' ? '--' : value;
    if (Array.isArray(text)) { text = text.length ? text.join(', ') : '--'; }
    return '<div class="sum-row"><span>' + esc(label) + '</span><span>' + esc(text) + '</span></div>';
  }

  function card(title, rows, wide) {
    return '<div class="sum-card' + (wide ? ' wide' : '') + '"><div class="sum-title">' + esc(title) + '</div>' + rows.join('') + '</div>';
  }

  function renderSummary(c) {
    var seq = (c.state_transitions.sequence || []).map(function (name) { return '<b>' + esc(name) + '</b>'; }).join(' &gt; ');
    ui.summaryBody.innerHTML = [
      card('SESSION', [
        row('Started (UTC)', c.session.started_utc),
        row('Session duration', c.session.duration_s + ' s'),
        row('Armed flight time', c.session.flight_time_s + ' s'),
        row('State transitions', c.state_transitions.count)
      ]),
      card('SAFETY', [
        row('Manual overrides', c.safety.manual_override_count),
        row('Link losses', c.safety.link_losses),
        row('Setpoint clamps', c.safety.setpoint_clamps),
        row('Setpoints sent', c.safety.setpoints_sent)
      ]),
      card('SAFE LANDING', [
        row('Hazard aborts', c.slz_landing.hazard_aborts),
        row('Abort trigger', c.slz_landing.abort_triggers),
        row('Abort climb (m)', c.slz_landing.abort_climb_delta_m),
        row('Replan offset (m)', c.slz_landing.replan_offset_m),
        row('Touchdowns', c.slz_landing.touchdowns)
      ]),
      card('GPS-DENIED RETURN', [
        row('GPS-kill switches', c.gps_denied.gps_kill_switches),
        row('SRC2 ack latency (s)', c.gps_denied.src2_ack_latency_s),
        row('Visual home locks', c.gps_denied.visual_home_locks),
        row('Flow drift at lock (m)', c.gps_denied.dead_reckoning_drift_m),
        row('Return error, EKF (m)', c.gps_denied.return_error_ekf_m),
        row('Return error, truth (m)', c.gps_denied.return_error_truth_m),
        row('Degraded flow events', c.gps_denied.degraded_flow_events),
        row('GPS restored', c.gps_denied.gps_restored ? 'yes' : 'no')
      ]),
      card('INSPECTION ORBIT', [
        row('Orbits completed', c.orbit.orbits_completed),
        row('Frames captured', c.orbit.frames_captured),
        row('Mean radius (m)', c.orbit.radius_mean_m),
        row('Max radius error (m)', c.orbit.radius_max_error_m)
      ]),
      card('BATTERY AND EKF', [
        row('Minimum voltage', c.battery.min_voltage_v + ' V'),
        row('Maximum sag', c.battery.max_sag_v + ' V'),
        row('Consumed', c.battery.consumed_mah + ' mAh'),
        row('Peak EKF variance', c.ekf.peak_variance),
        row('Peak vel / pos H / pos V', [c.ekf.peak_vel_variance, c.ekf.peak_pos_horiz_variance, c.ekf.peak_pos_vert_variance]),
        row('Peak compass / terrain', [c.ekf.peak_compass_variance, c.ekf.peak_terrain_variance])
      ]),
      '<div class="sum-card wide"><div class="sum-title">STATE SEQUENCE</div><div class="sum-seq">' + (seq || '--') + '</div></div>'
    ].join('');
  }

  function openSummary() {
    fetch('/api/summary', { cache: 'no-store' })
      .then(function (response) { return response.json(); })
      .then(function (cardData) {
        renderSummary(cardData);
        ui.modal.classList.remove('hidden');
      })
      .catch(function () { toast('summary unavailable', false); });
  }

  // Video -----------------------------------------------------------------

  function startVideo() {
    ui.video.src = '/video.mjpg?t=' + Date.now();
  }

  ui.video.addEventListener('error', function () {
    if (videoRetry) { clearTimeout(videoRetry); }
    videoRetry = setTimeout(startVideo, 2000);
  });

  // Wiring ----------------------------------------------------------------

  var buttons = document.querySelectorAll('button[data-cmd]');
  for (var i = 0; i < buttons.length; i++) {
    (function (button) {
      button.addEventListener('click', function () {
        runCommand(button.getAttribute('data-cmd'), {}, button);
      });
    })(buttons[i]);
  }

  $('btnOrbit').addEventListener('click', function () { setTapArmed(!tapArmed); });
  ui.overlay.addEventListener('pointerdown', onVideoTap);
  ui.radar.addEventListener('click', onRadarTap);
  ui.radarZoom.addEventListener('click', function () {
    radarIndex = (radarIndex + 1) % radarRanges.length;
    ui.radarZoom.textContent = radarRanges[radarIndex] + ' m';
    if (state) { renderRadar(state); }
  });
  $('btnSummary').addEventListener('click', openSummary);
  $('summaryClose').addEventListener('click', function () { ui.modal.classList.add('hidden'); });
  ui.modal.addEventListener('click', function (event) {
    if (event.target === ui.modal) { ui.modal.classList.add('hidden'); }
  });
  window.addEventListener('resize', function () { if (state) { drawOverlay(state); } });
  window.addEventListener('orientationchange', function () { if (state) { drawOverlay(state); } });
  document.addEventListener('gesturestart', function (event) { event.preventDefault(); });

  // Stale-data watchdog: grey the link badge when snapshots stop arriving.
  setInterval(function () {
    if (lastStateAt && Date.now() - lastStateAt > 2500) {
      ui.link.textContent = 'CONSOLE STALE';
      setLevel(ui.link, 'bad');
    }
  }, 1000);
  setInterval(poll, 500);

  // The service worker caches the console shell. Browsers only allow it in
  // a secure context (HTTPS or localhost).
  if ('serviceWorker' in navigator && window.isSecureContext) {
    navigator.serviceWorker.register('/sw.js', { scope: '/' }).catch(function () { /* optional */ });
  }

  connect();
  startVideo();
  if (location.hash === '#summary') { openSummary(); }
})();
