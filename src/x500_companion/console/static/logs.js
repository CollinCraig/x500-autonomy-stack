/* LOGS tab of the X500 field console: recorded sessions and DataFlash logs,
   post-flight health cards, time series sparklines and a replay scrubber
   that moves a marker along the flown track.

   Test hooks:
     window.x500.logs.refresh()        reload the list of logs
     window.x500.logs.select(id)       open one log
     window.x500.logs.demo()           write a demo log and open it
     window.x500.logs.seek(fraction)   move the replay cursor, 0 to 1
     window.x500.logs.getReport()      report of the open log */

(function () {
  'use strict';

  var X = window.x500;
  var M = window.X500Map;
  var $ = X.$;

  var SPARKS = [
    { key: 'alt_m', svg: $('sparkAlt'), val: $('sparkAltVal'), colour: '#35d6ff', digits: 1, unit: ' m' },
    { key: 'batt_v', svg: $('sparkBatt'), val: $('sparkBattVal'), colour: '#3dff8f', digits: 2, unit: ' V' },
    { key: 'ekf_var', svg: $('sparkEkf'), val: $('sparkEkfVal'), colour: '#ffb020', digits: 2, unit: '' },
    { key: 'vib_rms', svg: $('sparkVib'), val: $('sparkVibVal'), colour: '#ff5cf0', digits: 2, unit: '' }
  ];
  var LEVELS = { PASS: 'ok', WARN: 'warn', FAIL: 'bad' };
  var VIEW_W = 600, VIEW_H = 64;

  var logs = [];
  var selectedId = '';
  var report = null;
  var times = [];            // series.t
  var index = 0;             // replay position in the series
  var playing = false;
  var speed = 1;
  var timer = null;
  var playTime = 0;
  var loaded = false;
  var loadSeq = 0;

  var map = new M.SlippyMap($('logMap'), { zoom: 18 });
  var list = $('logList');
  var scrub = $('logScrub');

  // List --------------------------------------------------------------------

  function kb(bytes) {
    if (!(bytes > 0)) { return '0 kB'; }
    return bytes >= 1048576 ? X.num(bytes / 1048576, 1) + ' MB' : X.num(bytes / 1024, 0) + ' kB';
  }

  function renderList() {
    X.setText('logsNote', logs.length + (logs.length === 1 ? ' log' : ' logs'));
    if (!logs.length) {
      list.innerHTML = '<li class="log-empty">No flight logs yet. Fly a session, or press GENERATE DEMO LOG.</li>';
      return;
    }
    list.innerHTML = logs.map(function (log) {
      var kind = log.active ? 'LIVE' : String(log.kind || 'log').toUpperCase();
      var level = log.active ? 'warn' : (LEVELS[log.overall] || 'idle');
      var meta = (log.started_utc ? String(log.started_utc).replace('T', ' ').replace(/\.\d+/, '').replace('Z', '') + '  ' : '') +
        (log.duration_s !== null && log.duration_s !== undefined ? X.fmtTime(log.duration_s) + '  ' : '') + kb(log.size_bytes);
      return '<li class="log-item" role="button" tabindex="0" data-id="' + X.esc(log.id) + '" aria-selected="' +
        (log.id === selectedId ? 'true' : 'false') + '"><span class="li-name">' + X.esc(log.name || log.id) + '</span>' +
        '<span class="chip" data-level="' + level + '">' + X.esc(log.overall || kind) + '</span>' +
        '<span class="li-meta">' + X.esc(kind + '  ' + meta) + '</span></li>';
    }).join('');
  }

  function refresh() {
    return X.api('GET', '/api/logs').then(function (result) {
      loaded = true;
      if (!result.ok || !Array.isArray(result.body.logs)) {
        list.innerHTML = '<li class="log-empty">' + X.esc('Logs unavailable: ' + X.errorText(result)) + '</li>';
        X.setText('logsNote', 'unavailable');
        return logs;
      }
      logs = result.body.logs;
      renderList();
      return logs;
    });
  }

  // Report ------------------------------------------------------------------

  function clearReport(title) {
    report = null;
    times = [];
    stop();
    X.setText('logTitle', title);
    X.setText('logSource', '');
    var chip = $('logOverall');
    chip.textContent = 'NO LOG';
    X.setLevel(chip, 'idle');
    var cards = document.querySelectorAll('#logCards .health-card');
    for (var i = 0; i < cards.length; i++) {
      X.setLevel(cards[i], 'idle');
      cards[i].querySelector('.hc-value').textContent = '--';
      cards[i].querySelector('.hc-status').textContent = '--';
      cards[i].removeAttribute('title');
    }
    SPARKS.forEach(function (s) { s.svg.innerHTML = ''; s.val.textContent = '--'; });
    scrub.max = '0';
    scrub.value = '0';
    X.setText('logTime', 'T+0.0 s');
    map.invalidate();
  }

  function cardValue(check, metrics) {
    if (check.status === 'N/A' && (check.value === null || check.value === undefined)) { return 'N/A'; }
    switch (check.id) {
      case 'duration': return X.fmtTime(check.value);
      case 'max_alt': return X.num(check.value, 1) + ' m';
      case 'distance': return X.num(check.value, 0) + ' m';
      case 'vibration': return X.num(check.value, 2);
      case 'battery': return X.num(check.value, 2) + ' V<i>sag ' + X.num(metrics.batt_sag_v, 2) + ' V</i>';
      case 'ekf': return X.num(check.value, 2);
      case 'landing': return X.num(check.value, 2) + ' m';
      default: return X.num(check.value, 2) + (check.unit ? ' ' + X.esc(check.unit) : '');
    }
  }

  function renderCards() {
    var health = report.health || {};
    var metrics = report.metrics || {};
    var chip = $('logOverall');
    chip.textContent = health.overall || 'N/A';
    X.setLevel(chip, LEVELS[health.overall] || 'idle');
    (health.checks || []).forEach(function (check) {
      var card = document.querySelector('#logCards .health-card[data-check="' + check.id + '"]');
      if (!card) { return; }
      X.setLevel(card, LEVELS[check.status] || 'idle');
      card.querySelector('.hc-value').innerHTML = cardValue(check, metrics);   // numbers and fixed text only
      card.querySelector('.hc-status').textContent = check.status;
      card.setAttribute('title', check.detail || '');
    });
  }

  function seriesOf(key) {
    var series = (report && report.series) || {};
    return Array.isArray(series[key]) ? series[key] : [];
  }

  function renderSparks() {
    var n = times.length;
    var t0 = n ? times[0] : 0;
    var span = n > 1 ? Math.max(1e-6, times[n - 1] - t0) : 1;
    var step = Math.max(1, Math.ceil(n / 600));
    SPARKS.forEach(function (s) {
      var values = seriesOf(s.key);
      var low = Infinity, high = -Infinity, i;
      for (i = 0; i < values.length; i++) {
        if (values[i] === null || values[i] === undefined) { continue; }
        low = Math.min(low, values[i]);
        high = Math.max(high, values[i]);
      }
      var name = s.svg.parentNode.querySelector('.spark-name');
      var title = name.getAttribute('data-title') || name.textContent;
      name.setAttribute('data-title', title);
      if (!isFinite(low)) {
        s.svg.innerHTML = '';
        name.innerHTML = X.esc(title) + '<i>no data</i>';
        return;
      }
      var range = Math.max(1e-6, high - low);
      var points = [];
      for (i = 0; i < values.length && i < n; i += step) {
        if (values[i] === null || values[i] === undefined) { continue; }
        var x = (times[i] - t0) / span * VIEW_W;
        var y = VIEW_H - 5 - (values[i] - low) / range * (VIEW_H - 10);
        points.push(x.toFixed(1) + ',' + y.toFixed(1));
      }
      s.svg.innerHTML = '<polyline points="' + points.join(' ') + '" fill="none" stroke="' + s.colour +
        '" stroke-width="2" stroke-linejoin="round" vector-effect="non-scaling-stroke"/>' +
        '<line class="spark-cursor" x1="0" x2="0" y1="0" y2="' + VIEW_H + '" stroke="#ffffff" stroke-width="1.5" vector-effect="non-scaling-stroke"/>';
      name.innerHTML = X.esc(title) + '<i>' + X.num(low, s.digits) + ' .. ' + X.num(high, s.digits) + '</i>';
    });
  }

  function setIndex(next) {
    var n = times.length;
    if (!n) { return; }
    index = Math.max(0, Math.min(n - 1, Math.round(next)));
    var t0 = times[0];
    var span = n > 1 ? Math.max(1e-6, times[n - 1] - t0) : 1;
    var x = ((times[index] - t0) / span * VIEW_W).toFixed(1);
    var parts = [];
    SPARKS.forEach(function (s) {
      var cursor = s.svg.querySelector('.spark-cursor');
      if (cursor) { cursor.setAttribute('x1', x); cursor.setAttribute('x2', x); }
      var value = seriesOf(s.key)[index];
      var text = value === null || value === undefined ? '--' : X.num(value, s.digits) + s.unit;
      s.val.textContent = text;
      parts.push(text);
    });
    if (scrub.value !== String(index)) { scrub.value = String(index); }
    X.setText('logTime', 'T+' + X.num(times[index] - t0, 1) + ' s of ' + X.num(span, 0) + ' s');
    X.setText('logCursor', 'T+' + X.num(times[index] - t0, 1) + ' s   alt ' + parts[0] + '   batt ' + parts[1]);
    map.invalidate();
  }

  function seek(fraction) { setIndex(Math.max(0, Math.min(1, fraction)) * (times.length - 1)); }

  function fitTrack() {
    var track = (report && report.track) || [];
    var south = 90, north = -90, west = 180, east = -180, count = 0;
    function add(lat, lon) {
      if (lat === null || lon === null || lat === undefined || lon === undefined) { return; }
      south = Math.min(south, lat); north = Math.max(north, lat);
      west = Math.min(west, lon); east = Math.max(east, lon);
      count += 1;
    }
    for (var i = 0; i < track.length; i++) { add(track[i][1], track[i][2]); }
    if (report && report.home) { add(report.home.lat, report.home.lon); }
    if (!count) { return; }
    // Keep a few metres around a hover-only track.
    var pad = 4 / 111319.4908;
    map.maxZoom = 21;
    map.fitBounds(south - pad, west - pad, north + pad, east + pad, 26);
  }

  function drawLayer(ctx, m) {
    if (!report) { return; }
    var track = report.track || [];
    var points = [];
    var done = [];
    var now = times.length ? times[index] : 0;
    for (var i = 0; i < track.length; i++) {
      if (track[i][1] === null || track[i][2] === null) { continue; }
      points.push([track[i][1], track[i][2]]);
      if (track[i][0] <= now) { done.push([track[i][1], track[i][2]]); }
    }
    M.drawPath(ctx, m, points, '#2c5f73', 2.5);
    M.drawPath(ctx, m, done, '#3dff8f', 3);
    M.drawHome(ctx, m, report.home);
    var lat = seriesOf('lat')[index];
    var lon = seriesOf('lon')[index];
    if (lat === null || lat === undefined || lon === null || lon === undefined) {
      if (!done.length) { return; }
      lat = done[done.length - 1][0];
      lon = done[done.length - 1][1];
    }
    // Heading from the direction of travel.
    var heading = 0;
    var back = Math.max(0, index - 3);
    var lat0 = seriesOf('lat')[back], lon0 = seriesOf('lon')[back];
    if (lat0 !== null && lat0 !== undefined && lon0 !== null && lon0 !== undefined) {
      var d = M.offsetNE(lat0, lon0, lat, lon);
      if (Math.abs(d.north) + Math.abs(d.east) > 0.05) { heading = Math.atan2(d.east, d.north) * 180 / Math.PI; }
    }
    var p = m.project(lat, lon);
    M.drawVehicle(ctx, p.x, p.y, heading, '#eef5fa');
  }

  function select(id) {
    var ticket = ++loadSeq;
    selectedId = id;
    renderList();
    stop();
    X.setText('logTitle', 'LOADING ...');
    return X.api('GET', '/api/logs/' + encodeURIComponent(id)).then(function (result) {
      if (ticket !== loadSeq) { return report; }
      if (!result.ok || !result.body.health) {
        clearReport('LOG UNAVAILABLE');
        X.setText('logSource', X.errorText(result));
        X.toast('LOG UNAVAILABLE  ' + X.errorText(result), false);
        return null;
      }
      report = result.body;
      times = seriesOf('t');
      index = 0;
      X.setText('logTitle', report.name || report.id);
      X.setText('logSource', String(report.kind || '').toUpperCase() + (report.started_utc ? '  ' + String(report.started_utc).replace('T', ' ').replace(/\.\d+/, '') : '') +
        '  ' + times.length + ' samples');
      renderCards();
      renderSparks();
      scrub.max = String(Math.max(0, times.length - 1));
      map.resize();
      fitTrack();
      // Open at the highest point of the flight, which is more useful than T+0.
      var alt = seriesOf('alt_m');
      var peak = 0;
      for (var i = 1; i < alt.length; i++) { if (alt[i] !== null && alt[i] > (alt[peak] || 0)) { peak = i; } }
      setIndex(peak);
      return report;
    });
  }

  // Replay ------------------------------------------------------------------

  function stop() {
    playing = false;
    if (timer) { clearInterval(timer); timer = null; }
    var button = $('btnLogPlay');
    button.textContent = 'PLAY';
    X.setPressed(button, false);
  }

  function play() {
    if (!times.length) { return; }
    if (index >= times.length - 1) { setIndex(0); }
    playing = true;
    playTime = times[index];
    var button = $('btnLogPlay');
    button.textContent = 'PAUSE';
    X.setPressed(button, true);
    timer = setInterval(function () {
      playTime += 0.1 * speed;
      var next = index;
      while (next < times.length - 1 && times[next + 1] <= playTime) { next += 1; }
      setIndex(next);
      if (next >= times.length - 1) { stop(); }
    }, 100);
  }

  function setSpeed(value) {
    speed = value;
    var buttons = document.querySelectorAll('.btn-speed');
    for (var i = 0; i < buttons.length; i++) {
      X.setPressed(buttons[i], Number(buttons[i].getAttribute('data-speed')) === value);
    }
  }

  function demo() {
    var button = $('btnLogDemo');
    button.classList.add('busy');
    return X.api('POST', '/api/logs/demo').then(function (result) {
      button.classList.remove('busy');
      if (!result.ok || !result.body.id) {
        X.toast('DEMO LOG FAILED  ' + X.errorText(result), false);
        return null;
      }
      X.toast('OK  demo log written', true);
      return refresh().then(function () { return select(result.body.id); });
    });
  }

  // Wiring ------------------------------------------------------------------

  map.layers.push(drawLayer);

  function onListActivate(event) {
    var row = event.target.closest ? event.target.closest('.log-item') : null;
    if (row) { select(row.getAttribute('data-id')); }
  }
  list.addEventListener('click', onListActivate);
  list.addEventListener('keydown', function (event) {
    if (event.key === 'Enter' || event.key === ' ') { event.preventDefault(); onListActivate(event); }
  });

  $('btnLogsRefresh').addEventListener('click', refresh);
  $('btnLogDemo').addEventListener('click', demo);
  $('btnLogPlay').addEventListener('click', function () { if (playing) { stop(); } else { play(); } });
  var speedButtons = document.querySelectorAll('.btn-speed');
  for (var b = 0; b < speedButtons.length; b++) {
    (function (button) {
      button.addEventListener('click', function () { setSpeed(Number(button.getAttribute('data-speed'))); });
    })(speedButtons[b]);
  }
  scrub.addEventListener('input', function () {
    if (playing) { stop(); }
    setIndex(Number(scrub.value));
  });

  // Drag across a chart to scrub.
  SPARKS.forEach(function (s) {
    var active = false;
    function at(event) {
      var rect = s.svg.getBoundingClientRect();
      if (rect.width < 1 || !times.length) { return; }
      var fraction = Math.max(0, Math.min(1, (event.clientX - rect.left) / rect.width));
      var target = times[0] + fraction * (times[times.length - 1] - times[0]);
      // Nearest sample by time.
      var low = 0, high = times.length - 1;
      while (low < high) {
        var mid = (low + high) >> 1;
        if (times[mid] < target) { low = mid + 1; } else { high = mid; }
      }
      if (playing) { stop(); }
      setIndex(low);
    }
    s.svg.addEventListener('pointerdown', function (event) {
      active = true;
      try { s.svg.setPointerCapture(event.pointerId); } catch (err) { /* not capturable */ }
      at(event);
      event.preventDefault();
    });
    s.svg.addEventListener('pointermove', function (event) { if (active) { at(event); } });
    s.svg.addEventListener('pointerup', function () { active = false; });
    s.svg.addEventListener('pointercancel', function () { active = false; });
  });

  var cards = document.querySelectorAll('#logCards .health-card');
  for (var c = 0; c < cards.length; c++) {
    (function (card) {
      card.addEventListener('click', function () {
        var detail = card.getAttribute('title');
        if (detail) { X.toast(card.querySelector('.hc-title').textContent.toUpperCase() + '  ' + detail, card.getAttribute('data-level') !== 'bad'); }
      });
    })(cards[c]);
  }

  X.registerTab('logs', {
    show: function () {
      map.resize();
      if (report) { fitTrack(); }
      if (!loaded) {
        refresh().then(function () {
          // Open the newest finished log on the first visit.
          if (selectedId) { return; }
          for (var i = 0; i < logs.length; i++) {
            if (!logs[i].active) { select(logs[i].id); return; }
          }
        });
      }
    }
  });

  X.logs = {
    map: map,
    refresh: refresh,
    select: select,
    demo: demo,
    seek: seek,
    play: play,
    stop: stop,
    getLogs: function () { return logs; },
    getReport: function () { return report; }
  };
})();
