/* X500 field console client: shell, telemetry bar and the FLY tab.
   Plain JavaScript, no framework and no external requests. Telemetry arrives
   over a WebSocket (with a REST polling fallback), video over MJPEG, and the
   overlay canvas is redrawn from the same perception tick as the frame.

   The other tabs live in plan.js, system.js and logs.js. They use the small
   API this file publishes as window.x500.

   Test hooks (also used by scripts/capture_screenshots.cjs):
     window.x500.setTab('plan')           switch tab: fly, plan, system, logs
     window.x500.confirmSlide('arm')      complete a slide-to-confirm control
     window.x500.getState()               latest telemetry snapshot */

(function () {
  'use strict';

  var $ = function (id) { return document.getElementById(id); };
  var M = window.X500Map;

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
  var listeners = [];        // snapshot subscribers of the other tabs
  var tabs = {};             // tab name -> { show: function }
  var currentTab = 'fly';
  var slides = {};           // slide name -> controller
  var slideGuards = {};      // slide name -> function returning true or a refusal text
  var follow = true;
  var flyTap = null;         // pending Fly Here target { lat, lon }
  var swapped = false;
  var pfdOn = false;
  var modesKey = '';

  var ui = {
    link: $('linkBadge'), mode: $('modeBadge'), armed: $('armedBadge'), pill: $('autonomyPill'),
    nav: $('navSource'), navValue: $('navValue'), sessionTag: $('sessionTag'),
    banner: $('banner'), bannerTitle: $('bannerTitle'), bannerDetail: $('bannerDetail'),
    stage: $('flyStage'), camPane: $('camPane'), mapPane: $('mapPane'),
    wrap: $('videoWrap'), video: $('video'), overlay: $('overlay'), noVideo: $('noVideo'),
    camTag: $('camTag'), detTag: $('detTag'), tapHint: $('tapHint'), stageNote: $('stageNote'),
    pfdWrap: $('pfdWrap'), pfd: $('pfd'),
    pop: $('flyPop'), popCoord: $('flyPopCoord'), popDist: $('flyPopDist'), popWarn: $('flyPopWarn'),
    popMsg: $('flyPopMsg'), popAlt: $('flyAlt'),
    timeline: $('timeline'), timelineNote: $('timelineNote'),
    radar: $('radar'), radarZoom: $('radarZoom'),
    toast: $('toast'), modal: $('summaryModal'), summaryBody: $('summaryBody'),
    modeSelect: $('modeSelect')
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

  function clamp(x, low, high) { return Math.max(low, Math.min(high, x)); }
  function clamp01(x) { return clamp(x, 0, 1); }

  function setText(id, text) {
    var el = typeof id === 'string' ? document.getElementById(id) : id;
    if (el && el.textContent !== text) { el.textContent = text; }
  }

  function setLevel(el, level) {
    if (el && el.getAttribute('data-level') !== level) { el.setAttribute('data-level', level); }
  }

  function setPressed(el, on) { el.setAttribute('aria-pressed', on ? 'true' : 'false'); }

  function toast(message, ok) {
    ui.toast.textContent = message;
    setLevel(ui.toast, ok ? 'ok' : 'bad');
    ui.toast.classList.remove('hidden');
    if (toastTimer) { clearTimeout(toastTimer); }
    toastTimer = setTimeout(function () { ui.toast.classList.add('hidden'); }, 3600);
  }

  function fmtTime(seconds) {
    if (seconds === null || seconds === undefined || isNaN(seconds)) { return '--'; }
    var total = Math.max(0, Math.round(seconds));
    var m = Math.floor(total / 60);
    var s = total % 60;
    return m + ':' + (s < 10 ? '0' : '') + s;
  }

  function home() {
    if (!state || !state.vehicle.home || !state.vehicle.home.known) { return null; }
    return { lat: state.vehicle.home_lat, lon: state.vehicle.home_lon };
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
    socket.onclose = function (event) {
      socketOpen = false;
      socket = null;
      if (event && event.code === 1008) { authLost(); return; }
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
    fetch('/api/state', { cache: 'no-store', credentials: 'same-origin' })
      .then(function (response) {
        if (response.status === 401) { authLost(); throw new Error('unauthorized'); }
        return response.json();
      })
      .then(onState)
      .catch(function () { /* console server unreachable */ });
  }

  // The console token lives in an HttpOnly, SameSite=Strict cookie that the
  // server sets when the console is opened with /?token=... Same-origin
  // requests, the WebSocket, the video stream and map tiles carry it by
  // themselves. When it is missing or stale, the server answers 401 (or closes
  // the WebSocket with 1008) and the page goes back to the sign-in page.
  var CSRF_HEADER = 'X-X500-CSRF';
  var authLostOnce = false;

  function authLost() {
    if (authLostOnce) { return; }
    authLostOnce = true;
    location.replace('/');
  }

  // REST helper. Always resolves: { status, ok, body }. Status 0 means the
  // console server could not be reached. Every request carries the CSRF
  // header, and every state-changing request a JSON content type, which the
  // server requires.
  function api(method, path, body) {
    var options = { method: method, cache: 'no-store', credentials: 'same-origin', headers: {} };
    options.headers[CSRF_HEADER] = '1';
    if (method !== 'GET' && method !== 'HEAD') {
      options.headers['Content-Type'] = 'application/json';
      options.body = JSON.stringify(body === undefined ? {} : body);
    }
    return fetch(path, options).then(function (response) {
      if (response.status === 401) { authLost(); }
      return response.json().catch(function () { return {}; }).then(function (data) {
        return { status: response.status, ok: response.ok, body: data || {} };
      });
    }).catch(function () {
      return { status: 0, ok: false, body: { ok: false, code: 'UNREACHABLE', message: 'console server unreachable' } };
    });
  }

  // Text of a failed REST answer: "CODE: message".
  function errorText(result) {
    var body = result.body || {};
    var message = body.message || body.detail || ('request failed with status ' + result.status);
    if (typeof message !== 'string') { message = JSON.stringify(message); }
    return (body.code ? body.code + ': ' : '') + message;
  }

  function send(cmd, params) {
    return new Promise(function (resolve) {
      if (socketOpen && socket) {
        var id = nextId++;
        pending[id] = resolve;
        socket.send(JSON.stringify({ id: id, cmd: cmd, params: params || {} }));
        setTimeout(function () {
          if (pending[id]) { delete pending[id]; resolve({ ok: false, message: 'command timed out' }); }
        }, 10000);  // a mission start is answered once the vehicle reports AUTO
        return;
      }
      api('POST', '/api/command/' + cmd, params || {}).then(function (result) {
        if (result.ok) { resolve(result.body); } else { resolve({ ok: false, message: errorText(result) }); }
      });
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

  // Tabs ------------------------------------------------------------------

  function setTab(name) {
    if (['fly', 'plan', 'system', 'logs'].indexOf(name) < 0) { return; }
    currentTab = name;
    var buttons = document.querySelectorAll('.tab');
    for (var i = 0; i < buttons.length; i++) {
      buttons[i].setAttribute('aria-selected', buttons[i].getAttribute('data-tab') === name ? 'true' : 'false');
    }
    var panels = document.querySelectorAll('.panel');
    for (var j = 0; j < panels.length; j++) {
      panels[j].classList.toggle('hidden', panels[j].getAttribute('data-panel') !== name);
    }
    // Portrait pages scroll: every tab opens at its top.
    window.scrollTo(0, 0);
    if (tabs[name] && tabs[name].show) { tabs[name].show(); }
  }

  // Slide to confirm -----------------------------------------------------
  // Touch: drag the handle to the right end. Mouse click or keyboard (Enter
  // or Space on the focused control): press once to prime, press again within
  // three seconds to confirm. Tests call window.x500.confirmSlide(name).

  var SLIDE_PARAMS = {
    guided_takeoff: function () { return { alt_m: state ? state.limits.takeoff_alt_m : 6 }; }
  };

  function initSlide(el) {
    var name = el.getAttribute('data-slide');
    var label = el.querySelector('.slide-label').textContent;
    var thumb = el.querySelector('.slide-thumb');
    var fill = el.querySelector('.slide-fill');
    var drag = null;
    var primeTimer = null;

    function travel() { return Math.max(10, el.clientWidth - thumb.offsetWidth - 4); }
    function disabled() { return el.getAttribute('aria-disabled') === 'true'; }

    function setPos(px) {
      thumb.style.transform = 'translateX(' + px + 'px)';
      fill.style.width = (px > 0 ? px + 24 : 0) + 'px';
    }

    function reset() {
      el.classList.add('settle');
      el.classList.remove('dragging');
      setPos(0);
      setTimeout(function () { el.classList.remove('settle'); }, 220);
    }

    function confirm() {
      if (disabled()) { return Promise.resolve({ ok: false, message: label + ' is not available now' }); }
      var guard = slideGuards[name];
      var verdict = guard ? guard() : true;
      if (verdict !== true) {
        toast('REFUSED  ' + verdict, false);
        reset();
        return Promise.resolve({ ok: false, message: verdict });
      }
      el.classList.remove('primed');
      el.classList.add('done');
      setPos(travel());
      var cmd = el.getAttribute('data-cmd');
      var params = SLIDE_PARAMS[cmd] ? SLIDE_PARAMS[cmd]() : {};
      return runCommand(cmd, params, null).then(function (result) {
        setTimeout(function () { el.classList.remove('done'); reset(); }, 450);
        return result;
      });
    }

    function prime() {
      if (disabled()) { return; }
      if (el.classList.contains('primed')) {
        clearTimeout(primeTimer);
        confirm();
        return;
      }
      el.classList.add('primed');
      toast('PRESS AGAIN TO CONFIRM ' + label, true);
      primeTimer = setTimeout(function () { el.classList.remove('primed'); }, 3000);
    }

    el.addEventListener('pointerdown', function (event) {
      if (disabled() || (event.button && event.button !== 0)) { return; }
      drag = { id: event.pointerId, x0: event.clientX, dx: 0, moved: false, type: event.pointerType };
      try { el.setPointerCapture(event.pointerId); } catch (err) { /* not capturable */ }
      el.classList.remove('settle');
      el.classList.add('dragging');
      event.preventDefault();
    });
    el.addEventListener('pointermove', function (event) {
      if (!drag || event.pointerId !== drag.id) { return; }
      drag.dx = clamp(event.clientX - drag.x0, 0, travel());
      if (drag.dx > 5) { drag.moved = true; }
      setPos(drag.dx);
    });
    el.addEventListener('pointerup', function (event) {
      if (!drag || event.pointerId !== drag.id) { return; }
      var done = drag;
      drag = null;
      el.classList.remove('dragging');
      if (done.moved) {
        if (done.dx >= 0.9 * travel()) { confirm(); } else { reset(); }
      } else {
        reset();
        if (done.type === 'mouse') { prime(); } else { toast('SLIDE THE HANDLE RIGHT TO CONFIRM ' + label, false); }
      }
    });
    el.addEventListener('pointercancel', function () { drag = null; reset(); });
    el.addEventListener('keydown', function (event) {
      if (event.key === 'Enter' || event.key === ' ' || event.key === 'Spacebar') {
        event.preventDefault();
        prime();
      }
    });

    slides[name] = {
      el: el,
      confirm: confirm,
      setDisabled: function (off) {
        var value = off ? 'true' : 'false';
        if (el.getAttribute('aria-disabled') !== value) { el.setAttribute('aria-disabled', value); }
      }
    };
  }

  function confirmSlide(name) {
    if (!slides[name]) { return Promise.resolve({ ok: false, message: 'unknown slide: ' + name }); }
    return slides[name].confirm();
  }

  // Rendering -------------------------------------------------------------

  var STATE_LEVELS = {
    IDLE: 'idle', HOLD: 'warn', RTL: 'warn', YIELDED_TO_PILOT: 'warn', FAULT: 'bad',
    ABORT_CLIMB: 'bad', REPLAN_OFFSET: 'warn', DEGRADED_HOLD: 'bad'
  };
  var FIX_NAMES = ['NO GPS', 'NO FIX', '2D', '3D', 'DGPS', 'RTK FLT', 'RTK FIX'];

  function onState(snap) {
    if (!snap || snap.starting) { return; }
    state = snap;
    lastStateAt = Date.now();
    renderTop(snap);
    renderStrip(snap);
    renderSlides(snap);
    renderHud(snap);
    renderRadar(snap);
    renderTimeline(snap);
    if (currentTab === 'fly') {
      drawOverlay(snap);
      updateFlyMap(snap);
      if (pfdOn) { drawPfd(snap.vehicle); }
    }
    for (var i = 0; i < listeners.length; i++) {
      try { listeners[i](snap); } catch (err) { /* one tab must not stop the others */ }
    }
    var armed = !!snap.vehicle.armed;
    if (prevArmed === true && !armed) { openSummary(); }
    prevArmed = armed;
  }

  function linkOk(v) { return v.connected && v.heartbeat_age_s !== null && v.heartbeat_age_s < 2.0; }

  function renderTop(snap) {
    var v = snap.vehicle;
    var a = snap.autonomy;
    var ok = linkOk(v);
    ui.link.textContent = ok ? 'LINK ' + num(v.heartbeat_age_s, 1) + 's' : 'NO LINK';
    setLevel(ui.link, ok ? 'ok' : 'bad');
    ui.mode.textContent = v.mode || 'UNKNOWN';
    ui.armed.textContent = v.armed ? 'ARMED' : 'DISARMED';
    setLevel(ui.armed, v.armed ? 'warn' : 'idle');
    ui.pill.textContent = a.state.replace(/_/g, ' ');
    setLevel(ui.pill, STATE_LEVELS[a.state] || 'active');
    ui.navValue.textContent = v.ekf.nav_source;
    ui.nav.setAttribute('data-src', String(v.ekf.source_set));
    ui.sessionTag.textContent = (snap.sim.commands ? 'SIMULATION' : 'LIVE VEHICLE') + '  T+' + num(snap.t, 0) + 's';

    var showBanner = false;
    var modeAlarm = snap.safety && snap.safety.mode_alarm;
    if (modeAlarm) {
      // A safety RTL or LAND that the vehicle never reported: the hard alarm.
      showBanner = true;
      setLevel(ui.banner, 'bad');
      ui.bannerTitle.textContent = 'SAFETY MODE NOT CONFIRMED';
      ui.bannerDetail.textContent = modeAlarm + '. Take control with the transmitter.';
    } else if (a.yielded) {
      showBanner = true;
      setLevel(ui.banner, 'warn');
      ui.bannerTitle.textContent = 'YIELDED TO PILOT';
      ui.bannerDetail.textContent = 'Pilot selected ' + (a.yield_mode || v.mode) + '. No setpoints are being sent. Switch to GUIDED, then re-engage.';
    } else if (a.state === 'FAULT') {
      showBanner = true;
      setLevel(ui.banner, 'bad');
      ui.bannerTitle.textContent = 'FAULT';
      ui.bannerDetail.textContent = a.fault_reason || 'autonomy disengaged';
    } else if (!ok) {
      showBanner = true;
      setLevel(ui.banner, 'bad');
      ui.bannerTitle.textContent = 'NO AUTOPILOT LINK';
      ui.bannerDetail.textContent = 'Waiting for a MAVLink heartbeat.';
    }
    if (ui.banner.classList.contains('hidden') === showBanner) {
      ui.banner.classList.toggle('hidden', !showBanner);
      relayout();
    }

    var simOnly = document.querySelectorAll('.sim-only');
    for (var i = 0; i < simOnly.length; i++) { simOnly[i].disabled = !snap.sim.commands; }
    ui.detTag.textContent = (snap.perception.backend || 'detector').toUpperCase() +
      (snap.perception.latency_ms === null ? '' : '  ' + num(snap.perception.latency_ms, 0) + ' ms') +
      '  #' + snap.frame_seq;
    ui.noVideo.classList.toggle('hidden', snap.frame_seq > 0);

    var modes = (snap.limits && snap.limits.operator_modes) || [];
    var key = modes.join(',');
    if (key && key !== modesKey) {
      modesKey = key;
      var keep = ui.modeSelect.value;
      ui.modeSelect.innerHTML = modes.map(function (name) {
        return '<option value="' + esc(name) + '">' + esc(name) + '</option>';
      }).join('');
      ui.modeSelect.value = modes.indexOf(keep) >= 0 ? keep : (modes.indexOf('GUIDED') >= 0 ? 'GUIDED' : modes[0]);
    }
  }

  function battLevel(snap) {
    var b = snap.vehicle.battery;
    var s = snap.safety;
    if (!(b.voltage > 1)) { return 'idle'; }
    if (s.battery_critical || b.voltage < s.batt_critical_v) { return 'bad'; }
    if (s.battery_low || b.voltage < s.batt_low_v) { return 'warn'; }
    return 'ok';
  }

  function renderStrip(snap) {
    var v = snap.vehicle;
    var b = v.battery;
    var profile = snap.battery_profile || {};
    setText('tmBattV', num(b.voltage, 2) + ' V');
    setText('tmBattPct', b.remaining_pct === null || b.remaining_pct < 0 ? '-- %' : b.remaining_pct + ' %');
    setText('tmBattProfile', (profile.cells || 4) + 'S ' + (profile.chemistry === 'liion' ? 'LI-ION' : 'LIPO'));
    setLevel($('cellBatt'), battLevel(snap));
    setText('tmGps', v.gps_sats + ' SATS');
    setText('tmFix', FIX_NAMES[v.gps_fix_type] || String(v.gps_fix_type));
    setLevel($('cellGps'), v.gps_fix_type >= 3 ? 'ok' : (v.ekf.source_set === 2 ? 'warn' : 'bad'));
    setText('tmAgl', num(v.agl_m, 1) + ' m');
    setText('tmGs', num(v.groundspeed_ms, 1) + ' m/s');
    setText('tmAlt', num(v.alt_rel_m, 1) + ' m');
    setText('tmHdg', ('00' + (Math.round(v.heading_deg) % 360)).slice(-3));
    setText('tmHome', num(v.home.dist_m, 1) + ' m');
  }

  function renderSlides(snap) {
    var v = snap.vehicle;
    var mission = snap.mission || {};
    var noMission = !(mission.mission_count > 0) || !!mission.active;
    if (slides.arm) { slides.arm.setDisabled(!!v.armed); }
    if (slides.takeoff) { slides.takeoff.setDisabled(v.alt_rel_m > 1.0); }
    if (slides.mission) { slides.mission.setDisabled(noMission); }
    if (slides.plan_mission) { slides.plan_mission.setDisabled(noMission); }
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
    setText('gpsFix', FIX_NAMES[v.gps.fix_type] || String(v.gps.fix_type));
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
    var level = battLevel(snap);
    setLevel(battBar, level === 'idle' ? 'ok' : level);
    $('battLowMark').style.left = (clamp01((low - floor) / (full - floor)) * 100).toFixed(1) + '%';
    $('battCritMark').style.left = (clamp01((crit - floor) / (full - floor)) * 100).toFixed(1) + '%';
    var battChip = $('battChip');
    battChip.textContent = level === 'bad' ? 'CRITICAL' : (level === 'warn' ? 'LOW' : (level === 'idle' ? 'NO DATA' : 'OK'));
    setLevel(battChip, level);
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
    if (currentTab !== 'system') { return; }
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
    SRC2_FAILED: 'bad', GPS_KILL: 'warn', NO_VISUAL_LOCK: 'warn', HAZARD_INJECTED: 'warn', PAD_REJECTED: 'warn', ORBIT_SAVE_FAILED: 'warn',
    ATTITUDE_LOST: 'bad', CENTER_FAILED: 'bad', CENTER_TIMEOUT: 'warn',
    LOOP_ERROR: 'bad', TOUCHDOWN: 'ok', GPS_DENIED_TOUCHDOWN: 'ok', ORBIT_COMPLETE: 'ok', HOME_PAD_LOCK: 'ok',
    SLZ_VERIFIED: 'ok', SLZ_SELECTED: 'ok', REPLAN_OFFSET: 'ok', SRC2_ACTIVE: 'ok', SRC1_ACTIVE: 'ok',
    FLOW_NAV_VERIFIED: 'ok', FLOW_RECOVERED: 'ok', STATE: 'state',
    GOTO_ARRIVED: 'ok', GOTO_TIMEOUT: 'warn', GOTO_REJECTED: 'warn', MISSION_UPLOAD: 'ok', MISSION_ACTIVE: 'ok',
    MISSION_COMPLETE: 'ok', MISSION_REJECTED: 'bad', MISSION_ABORT: 'warn', PARAM_SET: 'ok', PARAM_REJECTED: 'warn'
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

  // The camera frame is 16:10. Fit it into its pane (inset or full stage).
  function layoutCamera() {
    var rect = ui.camPane.getBoundingClientRect();
    if (rect.width < 2 || rect.height < 2) { return; }
    var w = Math.min(rect.width, rect.height * 1.6);
    ui.wrap.style.width = Math.round(w) + 'px';
    ui.wrap.style.height = Math.round(w / 1.6) + 'px';
  }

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
    // Line widths follow the size of the camera view, so the inset stays readable.
    var px = (window.devicePixelRatio || 1) * clamp(W / ((window.devicePixelRatio || 1) * 640), 0.5, 1);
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

  // FLY map ---------------------------------------------------------------

  var flyMap = new M.SlippyMap($('flyMap'), { zoom: 19.3 });

  // Route of a mission as [lat, lon] points. TAKEOFF and RTL sit at home.
  function routePoints(items, homePoint) {
    var points = [];
    for (var i = 0; i < items.length; i++) {
      var item = items[i];
      var located = (item.lat !== 0 || item.lon !== 0) &&
        ['WAYPOINT', 'LOITER_TURNS', 'LOITER_TIME', 'LAND'].indexOf(item.command) >= 0;
      if (located) {
        points.push([item.lat, item.lon, i]);
      } else if (homePoint && (item.command === 'TAKEOFF' || item.command === 'RTL')) {
        points.push([homePoint.lat, homePoint.lon, -1]);
      }
    }
    return points;
  }

  function drawFlyLayer(ctx, map) {
    if (!state) { return; }
    var v = state.vehicle;
    var limits = state.limits;
    var h = home();
    M.drawFence(ctx, map, h, limits.geofence_radius_m, limits.geofence_limit_m);

    // Mission on the vehicle.
    var mission = state.mission || {};
    var items = (mission.mission_items || []).map(function (row) {
      return { seq: row[0], command: row[1], lat: row[2], lon: row[3], alt_m: row[4] };
    });
    var route = routePoints(items, h);
    M.drawPath(ctx, map, route, '#35d6ff', 2.5, [9, 6]);
    for (var i = 0; i < route.length; i++) {
      if (route[i][2] < 0) { continue; }
      var item = items[route[i][2]];
      var p = map.project(item.lat, item.lon);
      var current = mission.active && item.seq === mission.mission_current_seq;
      M.drawMarker(ctx, p.x, p.y, item.seq, current ? '#35d6ff' : '#04161d', current ? '#03161d' : '#35d6ff', 12);
    }

    M.drawPath(ctx, map, state.trail, '#3dff8f', 2.5);
    M.drawHome(ctx, map, h);

    var vp = v.position_known ? map.project(v.lat, v.lon) : null;
    if (state.goto) {
      var g = map.project(state.goto.lat, state.goto.lon);
      if (vp) {
        ctx.strokeStyle = '#ff5cf0'; ctx.lineWidth = 2; ctx.setLineDash([5, 5]);
        ctx.beginPath(); ctx.moveTo(vp.x, vp.y); ctx.lineTo(g.x, g.y); ctx.stroke(); ctx.setLineDash([]);
      }
      M.drawMarker(ctx, g.x, g.y, '', 'rgba(255,92,240,0.25)', '#ff5cf0', 11);
      ctx.font = 'bold 11px ui-monospace, Menlo, Consolas, monospace';
      ctx.fillStyle = '#ff5cf0'; ctx.textAlign = 'left';
      ctx.fillText('GOTO ' + num(state.goto.alt_m, 0) + ' m', g.x + 15, g.y + 4);
    }
    if (flyTap) {
      var t = map.project(flyTap.lat, flyTap.lon);
      ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 2.5;
      ctx.beginPath(); ctx.arc(t.x, t.y, 13, 0, Math.PI * 2);
      ctx.moveTo(t.x - 20, t.y); ctx.lineTo(t.x - 6, t.y); ctx.moveTo(t.x + 6, t.y); ctx.lineTo(t.x + 20, t.y);
      ctx.moveTo(t.x, t.y - 20); ctx.lineTo(t.x, t.y - 6); ctx.moveTo(t.x, t.y + 6); ctx.lineTo(t.x, t.y + 20);
      ctx.stroke();
    }
    if (vp) { M.drawVehicle(ctx, vp.x, vp.y, v.heading_deg, '#eef5fa'); }
  }

  function setFollow(on) {
    follow = on;
    setPressed($('btnFollow'), on);
    if (on && state) { updateFlyMap(state); }
  }

  function updateFlyMap(snap) {
    var v = snap.vehicle;
    var centre = v.position_known ? { lat: v.lat, lon: v.lon } : home();
    if (centre && (follow || !flyMap.hasView)) {
      flyMap.setView(centre.lat, centre.lon);
    }
    flyMap.invalidate();
    updateStageNote();
  }

  function updateStageNote() {
    var note = ui.stageNote;
    if (tapArmed) {
      note.textContent = 'TAP A GROUND TARGET TO ORBIT';
      setLevel(note, 'orbit');
    } else if (state && state.goto) {
      note.textContent = 'GOTO ACTIVE - TAP FOR A NEW TARGET';
      setLevel(note, 'orbit');
    } else if (swapped) {
      note.textContent = 'CAMERA VIEW - TAP THE INSET MAP TO SWAP BACK';
      setLevel(note, 'info');
    } else {
      note.textContent = 'TAP THE MAP TO FLY THERE';
      setLevel(note, 'info');
    }
  }

  function closeFlyPop() {
    flyTap = null;
    ui.pop.classList.add('hidden');
    flyMap.invalidate();
  }

  function openFlyPop(where, x, y) {
    if (!state) { return; }
    flyTap = { lat: where.lat, lon: where.lon };
    var h = home();
    var limits = state.limits;
    var dist = h ? M.distanceM(h.lat, h.lon, where.lat, where.lon) : null;
    ui.popCoord.textContent = where.lat.toFixed(6) + ', ' + where.lon.toFixed(6);
    ui.popDist.textContent = dist === null ? 'HOME UNKNOWN' : num(dist, 1) + ' m';
    var warn = '';
    if (dist === null) {
      warn = 'Home is not set yet. The target cannot be checked against the geofence.';
    } else if (dist > limits.geofence_limit_m) {
      warn = 'OUTSIDE THE USABLE GEOFENCE (' + num(limits.geofence_limit_m, 0) + ' m). The companion will refuse this target.';
    }
    ui.popWarn.textContent = warn;
    ui.popWarn.classList.toggle('hidden', !warn);
    ui.popMsg.classList.add('hidden');
    if (!ui.popAlt.value || ui.pop.classList.contains('hidden')) {
      var current = state.vehicle.alt_rel_m;
      ui.popAlt.value = String(Math.round(current > limits.alt_floor_m + 1 ? current : limits.goto_default_alt_m));
    }
    ui.pop.classList.remove('hidden');
    var stage = ui.stage.getBoundingClientRect();
    var w = ui.pop.offsetWidth, hgt = ui.pop.offsetHeight;
    var left = x + 22 + w > stage.width - 80 ? x - w - 22 : x + 22;
    ui.pop.style.left = clamp(left, 8, Math.max(8, stage.width - w - 8)) + 'px';
    ui.pop.style.top = clamp(y - hgt / 2, 8, Math.max(8, stage.height - hgt - 8)) + 'px';
    flyMap.invalidate();
  }

  function sendGoto() {
    if (!flyTap) { return; }
    var alt = Number(ui.popAlt.value);
    var button = $('btnFlyGo');
    if (!isFinite(alt)) {
      ui.popMsg.textContent = 'INVALID_REQUEST: altitude must be a number';
      ui.popMsg.classList.remove('hidden');
      return;
    }
    button.classList.add('busy');
    api('POST', '/api/command/goto', { lat: flyTap.lat, lon: flyTap.lon, alt_m: alt }).then(function (result) {
      button.classList.remove('busy');
      if (result.status === 200 && result.body.ok) {
        toast('OK  ' + result.body.message, true);
        closeFlyPop();
        return;
      }
      // HTTP 400: the envelope refused the target. HTTP 200 with ok false:
      // an operational refusal (pilot has control, not GUIDED, disarmed).
      ui.popMsg.textContent = errorText(result);
      ui.popMsg.classList.remove('hidden');
      toast('REFUSED  ' + errorText(result), false);
    });
  }

  function onMapTap(where, x, y) {
    if (swapped) { setSwapped(false); return; }
    if (tapArmed) {
      var h = home();
      if (!h || !state) { toast('REFUSED  home is not known', false); return; }
      var offset = M.offsetNE(h.lat, h.lon, where.lat, where.lon);
      setTapArmed(false);
      runCommand('orbit', {
        north: Number((offset.north + state.vehicle.home.north).toFixed(2)),
        east: Number((offset.east + state.vehicle.home.east).toFixed(2))
      }, $('btnOrbit'));
      return;
    }
    openFlyPop(where, x, y);
  }

  function setSwapped(on) {
    swapped = on;
    ui.stage.classList.toggle('swapped', on);
    setPressed($('btnSwap'), on);
    closeFlyPop();
    relayout();
    updateStageNote();
  }

  function cacheArea() {
    var b = flyMap.bounds();
    var z = Math.round(flyMap.zoom);
    var button = $('btnCacheArea');
    button.classList.add('busy');
    api('POST', '/api/tiles/prefetch', {
      south: b.south, west: b.west, north: b.north, east: b.east,
      z_min: Math.max(0, z - 2), z_max: Math.min(22, z + 1), max_tiles: 4000
    }).then(function (result) {
      button.classList.remove('busy');
      if (result.ok && result.body.ok !== false) {
        var body = result.body;
        toast('MAP CACHED  ' + (body.tiles || 0) + ' tiles, ' + num((body.bytes || 0) / 1024, 0) + ' kB', true);
      } else {
        toast('MAP CACHE FAILED  ' + errorText(result), false);
      }
    });
  }

  // Primary flight display ---------------------------------------------------

  function drawPfd(v) {
    var canvas = ui.pfd;
    var ratio = window.devicePixelRatio || 1;
    var W = 260, H = 190;
    if (canvas.width !== W * ratio) { canvas.width = W * ratio; canvas.height = H * ratio; }
    var ctx = canvas.getContext('2d');
    var mono = 'ui-monospace, Menlo, Consolas, monospace';
    var cx = W / 2, cy = H / 2 + 10;
    var ppd = 3.0;                               // pixels per degree of pitch
    var roll = (v.roll_deg || 0) * Math.PI / 180;
    var pitch = clamp(v.pitch_deg || 0, -45, 45);
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, W, H);

    // Horizon.
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(-roll);
    ctx.translate(0, pitch * ppd);
    ctx.fillStyle = '#12507a';
    ctx.fillRect(-400, -400, 800, 400);
    ctx.fillStyle = '#5a3a16';
    ctx.fillRect(-400, 0, 800, 400);
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(-400, 0); ctx.lineTo(400, 0); ctx.stroke();
    ctx.font = 'bold 10px ' + mono;
    ctx.fillStyle = '#ffffff';
    ctx.textBaseline = 'middle';
    ctx.lineWidth = 1.5;
    for (var p = -30; p <= 30; p += 5) {
      if (p === 0) { continue; }
      var half = p % 10 === 0 ? 26 : 12;
      ctx.beginPath(); ctx.moveTo(-half, -p * ppd); ctx.lineTo(half, -p * ppd); ctx.stroke();
      if (p % 10 === 0) {
        ctx.textAlign = 'right'; ctx.fillText(String(Math.abs(p)), -half - 4, -p * ppd);
        ctx.textAlign = 'left'; ctx.fillText(String(Math.abs(p)), half + 4, -p * ppd);
      }
    }
    ctx.restore();

    // Roll scale and pointer.
    ctx.save();
    ctx.translate(cx, cy);
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.5;
    [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60].forEach(function (mark) {
      var a = (mark - 90) * Math.PI / 180;
      var r0 = 66, r1 = mark % 30 === 0 ? 76 : 72;
      ctx.beginPath(); ctx.moveTo(r0 * Math.cos(a), r0 * Math.sin(a)); ctx.lineTo(r1 * Math.cos(a), r1 * Math.sin(a)); ctx.stroke();
    });
    ctx.rotate(-roll);
    ctx.fillStyle = '#ffb020';
    ctx.beginPath(); ctx.moveTo(0, -65); ctx.lineTo(-6, -54); ctx.lineTo(6, -54); ctx.closePath(); ctx.fill();
    ctx.restore();

    // Aircraft symbol.
    ctx.strokeStyle = '#ffb020';
    ctx.lineWidth = 3.5;
    ctx.beginPath();
    ctx.moveTo(cx - 46, cy); ctx.lineTo(cx - 16, cy); ctx.lineTo(cx - 16, cy + 8);
    ctx.moveTo(cx + 46, cy); ctx.lineTo(cx + 16, cy); ctx.lineTo(cx + 16, cy + 8);
    ctx.stroke();
    ctx.fillStyle = '#ffb020';
    ctx.fillRect(cx - 2.5, cy - 2.5, 5, 5);

    // Heading tape.
    var hdg = ((v.heading_deg || 0) % 360 + 360) % 360;
    ctx.fillStyle = 'rgba(5,8,11,0.82)';
    ctx.fillRect(0, 0, W, 24);
    ctx.save();
    ctx.beginPath(); ctx.rect(0, 0, W, 24); ctx.clip();
    ctx.strokeStyle = '#eef5fa';
    ctx.fillStyle = '#eef5fa';
    ctx.lineWidth = 1.5;
    ctx.font = 'bold 10px ' + mono;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'alphabetic';
    var names = { 0: 'N', 90: 'E', 180: 'S', 270: 'W' };
    for (var d = Math.floor(hdg / 10) * 10 - 50; d <= hdg + 50; d += 10) {
      var x = cx + (d - hdg) * 2.4;
      var mod = ((d % 360) + 360) % 360;
      ctx.beginPath(); ctx.moveTo(x, 24); ctx.lineTo(x, mod % 30 === 0 ? 15 : 19); ctx.stroke();
      if (mod % 30 === 0) { ctx.fillText(names[mod] || ('00' + mod).slice(-3), x, 11); }
    }
    ctx.restore();
    ctx.fillStyle = '#ffb020';
    ctx.beginPath(); ctx.moveTo(cx, 30); ctx.lineTo(cx - 6, 24); ctx.lineTo(cx + 6, 24); ctx.closePath(); ctx.fill();

    // Speed, altitude and climb boxes.
    function box(x, y, w, title, value, align) {
      ctx.fillStyle = 'rgba(5,8,11,0.82)';
      ctx.fillRect(x, y, w, 36);
      ctx.strokeStyle = '#33465a';
      ctx.lineWidth = 1;
      ctx.strokeRect(x + 0.5, y + 0.5, w - 1, 35);
      ctx.textAlign = align;
      var tx = align === 'left' ? x + 5 : x + w - 5;
      ctx.font = 'bold 9px ' + mono;
      ctx.fillStyle = '#8ea3b5';
      ctx.fillText(title, tx, y + 11);
      ctx.font = 'bold 16px ' + mono;
      ctx.fillStyle = '#eef5fa';
      ctx.fillText(value, tx, y + 29);
    }
    ctx.textBaseline = 'alphabetic';
    box(4, cy - 18, 62, 'GS m/s', num(v.groundspeed_ms, 1), 'left');
    box(W - 66, cy - 18, 62, 'ALT m', num(v.alt_rel_m, 1), 'right');
    box(W - 66, H - 40, 62, 'VS m/s', (v.climb_rate_ms >= 0 ? '+' : '') + num(v.climb_rate_ms, 1), 'right');
    box(4, H - 40, 62, 'HDG', ('00' + (Math.round(hdg) % 360)).slice(-3), 'left');
  }

  // Tap-to-orbit ----------------------------------------------------------

  function setTapArmed(armed) {
    tapArmed = armed;
    $('btnOrbit').setAttribute('aria-pressed', armed ? 'true' : 'false');
    ui.wrap.classList.toggle('tap-armed', armed);
    ui.tapHint.classList.toggle('hidden', !armed);
    if (armed) { closeFlyPop(); }
    updateStageNote();
  }

  function onVideoTap(event) {
    if (!tapArmed) {
      // The camera inset swaps with the map on a tap.
      if (!swapped) { setSwapped(true); }
      return;
    }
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
    var origin = state.vehicle.home;
    setTapArmed(false);
    runCommand('orbit', { north: Number((north + origin.north).toFixed(2)), east: Number((east + origin.east).toFixed(2)) }, $('btnOrbit'));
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
    fetch('/api/summary', { cache: 'no-store', credentials: 'same-origin' })
      .then(function (response) {
        if (response.status === 401) { authLost(); throw new Error('unauthorized'); }
        return response.json();
      })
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

  // Layout ----------------------------------------------------------------

  function relayout() {
    // Wait a frame so the browser has applied the class changes.
    window.requestAnimationFrame(function () {
      if (currentTab === 'fly') {
        layoutCamera();
        flyMap.resize();
        if (state) { drawOverlay(state); }
      } else if (tabs[currentTab] && tabs[currentTab].show) {
        tabs[currentTab].show();
      }
    });
  }

  tabs.fly = { show: function () { relayout(); updateStageNote(); } };

  // Wiring ----------------------------------------------------------------

  var buttons = document.querySelectorAll('button[data-cmd]');
  for (var i = 0; i < buttons.length; i++) {
    (function (button) {
      button.addEventListener('click', function () {
        runCommand(button.getAttribute('data-cmd'), {}, button);
      });
    })(buttons[i]);
  }

  var slideEls = document.querySelectorAll('.slide');
  for (var s = 0; s < slideEls.length; s++) { initSlide(slideEls[s]); }

  var tabButtons = document.querySelectorAll('.tab');
  for (var t = 0; t < tabButtons.length; t++) {
    (function (button) {
      button.addEventListener('click', function () { setTab(button.getAttribute('data-tab')); });
    })(tabButtons[t]);
  }

  flyMap.layers.push(drawFlyLayer);
  flyMap.onTap = onMapTap;
  flyMap.onUserMove = function () { if (follow) { setFollow(false); } };

  $('btnZoomIn').addEventListener('click', function () { flyMap.zoomTo(flyMap.zoom + 0.5); });
  $('btnZoomOut').addEventListener('click', function () { flyMap.zoomTo(flyMap.zoom - 0.5); });
  $('btnFollow').addEventListener('click', function () { setFollow(!follow); });
  $('btnPfd').addEventListener('click', function () {
    pfdOn = !pfdOn;
    setPressed($('btnPfd'), pfdOn);
    ui.pfdWrap.classList.toggle('hidden', !pfdOn);
    if (pfdOn && state) { drawPfd(state.vehicle); }
  });
  $('btnSwap').addEventListener('click', function () { setSwapped(!swapped); });
  $('btnCacheArea').addEventListener('click', cacheArea);
  $('btnFlyGo').addEventListener('click', sendGoto);
  $('btnFlyCancel').addEventListener('click', closeFlyPop);
  $('flyAltDown').addEventListener('click', function () { ui.popAlt.value = String(Math.max(1, (Number(ui.popAlt.value) || 0) - 1)); });
  $('flyAltUp').addEventListener('click', function () { ui.popAlt.value = String((Number(ui.popAlt.value) || 0) + 1); });
  $('btnSetMode').addEventListener('click', function () {
    runCommand('set_mode', { mode: ui.modeSelect.value }, $('btnSetMode'));
  });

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
  window.addEventListener('resize', relayout);
  window.addEventListener('orientationchange', relayout);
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

  // Shared API for the other tabs and for tests ---------------------------

  window.x500 = {
    $: $,
    esc: esc,
    num: num,
    clamp: clamp,
    setText: setText,
    setLevel: setLevel,
    setPressed: setPressed,
    toast: toast,
    fmtTime: fmtTime,
    api: api,
    errorText: errorText,
    send: send,
    runCommand: runCommand,
    home: home,
    routePoints: routePoints,
    getState: function () { return state; },
    onState: function (fn) { listeners.push(fn); },
    registerTab: function (name, hooks) { tabs[name] = hooks; },
    currentTab: function () { return currentTab; },
    setTab: setTab,
    slideGuards: slideGuards,
    confirmSlide: confirmSlide,
    flyMap: flyMap
  };

  connect();
  startVideo();
  layoutCamera();
  updateStageNote();
  // Not the window load event: the MJPEG stream never finishes loading.
  document.addEventListener('DOMContentLoaded', function () {
    var hash = location.hash.replace('#', '');
    if (hash === 'summary') { openSummary(); } else if (hash) { setTab(hash); }
    relayout();
  });
})();
