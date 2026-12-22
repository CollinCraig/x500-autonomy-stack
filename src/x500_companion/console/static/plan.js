/* PLAN tab: mission editor of the X500 field console.
   Tap the map to add waypoints, drag a marker to move it, edit the items in
   the list, generate a survey grid, and upload, download, import or export
   the mission. Every change is validated by the companion (geofence, altitude
   limits, flight time per battery profile) before it can be uploaded.

   Test hooks:
     window.x500.plan.getItems()          copy of the plan
     window.x500.plan.setItems(items)     replace the plan
     window.x500.plan.surveyDefaultBox()  generate the default test box grid
     window.x500.plan.getReport()         last validation answer */

(function () {
  'use strict';

  var X = window.x500;
  var M = window.X500Map;
  var $ = X.$;

  var LOCATED = ['WAYPOINT', 'LOITER_TURNS', 'LOITER_TIME', 'ROI', 'LAND'];
  var FIELDS = ['lat', 'lon', 'alt_m', 'hold_s', 'radius_m', 'turns', 'time_s', 'speed_ms'];
  var STORE_KEY = 'x500.plan';

  var items = [];            // plan in the editor
  var selected = -1;
  var mode = 'add';          // add | corners
  var corners = [];          // survey corners [[lat, lon], ...]
  var polygon = null;        // outline of the last generated survey
  var report = null;         // last answer of /api/mission/validate
  var violating = {};        // 1-based seq -> true
  var validateTimer = null;
  var validateSeq = 0;
  var shown = false;
  var vehicleKey = '';

  var map = new M.SlippyMap($('planMap'), { zoom: 18.7 });
  var list = $('planList');
  var editor = $('planEditor');
  var inputs = {
    alt_m: $('edAlt'), hold_s: $('edHold'), turns: $('edTurns'), radius_m: $('edRadius'),
    time_s: $('edTime'), speed_ms: $('edSpeed'), lat: $('edLat'), lon: $('edLon')
  };

  function limits() {
    var state = X.getState();
    return state ? state.limits : { takeoff_alt_m: 6, goto_default_alt_m: 10, geofence_radius_m: 50, geofence_limit_m: 48, max_speed_ms: 3 };
  }

  function isLocated(item) {
    return LOCATED.indexOf(item.command) >= 0 && (item.lat !== 0 || item.lon !== 0);
  }

  function clean(raw) {
    var item = { command: String(raw.command) };
    FIELDS.forEach(function (key) {
      var value = Number(raw[key]);
      item[key] = isFinite(value) ? value : 0;
    });
    return item;
  }

  function lastAlt() {
    for (var i = items.length - 1; i >= 0; i--) {
      if (items[i].alt_m > 0 && items[i].command !== 'LAND') { return items[i].alt_m; }
    }
    return limits().goto_default_alt_m;
  }

  // Storage ---------------------------------------------------------------

  function save() {
    try { window.localStorage.setItem(STORE_KEY, JSON.stringify(items)); } catch (err) { /* storage is optional */ }
  }

  function restore() {
    try {
      var saved = JSON.parse(window.localStorage.getItem(STORE_KEY) || '[]');
      if (Array.isArray(saved) && saved.length) { items = saved.map(clean); }
    } catch (err) { /* storage is optional */ }
  }

  // Validation --------------------------------------------------------------

  function applyReport(body) {
    report = body;
    violating = {};
    var validation = body && body.validation;
    ((validation && validation.violating_seqs) || []).forEach(function (seq) { violating[seq] = true; });
    renderSummary();
    renderList();
    map.invalidate();
  }

  function validateNow() {
    if (validateTimer) { clearTimeout(validateTimer); validateTimer = null; }
    if (!items.length) {
      validateSeq += 1;
      applyReport(null);
      return Promise.resolve(null);
    }
    var ticket = ++validateSeq;
    return X.api('POST', '/api/mission/validate', { items: items }).then(function (result) {
      if (ticket !== validateSeq) { return report; }
      if (result.ok && result.body.validation) {
        applyReport(result.body);
      } else {
        report = null;
        violating = {};
        X.setText('sumMsg', X.errorText(result));
        X.setLevel($('sumMsg'), 'bad');
      }
      return report;
    });
  }

  function changed(immediate) {
    save();
    renderList();
    renderEditor();
    renderVehicle(X.getState());
    map.invalidate();
    if (immediate) { return validateNow(); }
    if (validateTimer) { clearTimeout(validateTimer); }
    validateTimer = setTimeout(validateNow, 350);
    return null;
  }

  function setItems(next, keepPolygon) {
    items = (next || []).map(clean);
    selected = -1;
    if (!keepPolygon) { polygon = null; }
    return changed(true);
  }

  // Summary bar -----------------------------------------------------------

  function battText(entry) {
    if (!entry) { return '--'; }
    return X.fmtTime(entry.flight_time_s) + '  ' + X.num(entry.used_pct, 0) + '%';
  }

  function renderSummary() {
    var fence = $('sumFence');
    var msg = $('sumMsg');
    X.setText('sumItems', String(items.length));
    if (!report || !items.length) {
      X.setText('sumDist', '0 m');
      X.setText('sumLipo', '--');
      X.setText('sumLiion', '--');
      fence.textContent = 'GEOFENCE --';
      X.setLevel(fence, 'idle');
      X.setLevel($('sumLipo').parentNode, 'idle');
      X.setLevel($('sumLiion').parentNode, 'idle');
      msg.textContent = 'Tap the map to add waypoints, or generate a survey grid.';
      X.setLevel(msg, 'idle');
      return;
    }
    var metrics = report.metrics || {};
    var validation = report.validation || {};
    var batteries = metrics.batteries || {};
    var lipo = batteries.battery_zeee_lipo;
    var liion = batteries.battery_auline_liion;
    X.setText('sumDist', X.num(metrics.total_distance_m, 0) + ' m');
    X.setText('sumLipo', battText(lipo));
    X.setText('sumLiion', battText(liion));
    X.setLevel($('sumLipo').parentNode, lipo ? (lipo.within_endurance ? 'ok' : 'bad') : 'idle');
    X.setLevel($('sumLiion').parentNode, liion ? (liion.within_endurance ? 'ok' : 'bad') : 'idle');

    var geo = metrics.geofence || {};
    if (geo.home_known === false) {
      fence.textContent = 'GEOFENCE HOME UNKNOWN';
      X.setLevel(fence, 'warn');
    } else if (geo.compliant) {
      fence.textContent = 'GEOFENCE PASS';
      X.setLevel(fence, 'ok');
    } else {
      fence.textContent = 'GEOFENCE VIOLATION';
      X.setLevel(fence, 'bad');
    }

    var errors = validation.errors || [];
    var warnings = validation.warnings || [];
    if (errors.length) {
      var first = errors[0];
      msg.textContent = (first.seq ? 'ITEM ' + first.seq + '  ' : '') + first.code + ': ' + first.message +
        (errors.length > 1 ? '  (+' + (errors.length - 1) + ' more)' : '');
      X.setLevel(msg, 'bad');
    } else if (warnings.length) {
      msg.textContent = 'VALID WITH WARNINGS  ' + warnings.map(function (w) { return w.code + ': ' + w.message; }).join('  |  ');
      X.setLevel(msg, 'warn');
    } else {
      msg.textContent = 'MISSION VALID  max ' + X.num(metrics.max_distance_from_home_m, 0) + ' m from home, max altitude ' +
        X.num(metrics.max_alt_m, 0) + ' m';
      X.setLevel(msg, 'ok');
    }
  }

  // List and editor -------------------------------------------------------

  // Without a radius the autopilot flies its default 10 m circle (mission.py, loiter_radius_m).
  function loiterRadius(item) { return item.radius_m > 0 ? item.radius_m : 10; }

  function detail(item) {
    var h = X.home();
    var range = h && isLocated(item) ? ', ' + X.num(M.distanceM(h.lat, h.lon, item.lat, item.lon), 0) + ' m from home' : '';
    switch (item.command) {
      case 'TAKEOFF': return 'climb to ' + X.num(item.alt_m, 0) + ' m';
      case 'WAYPOINT': return X.num(item.alt_m, 0) + ' m' + (item.hold_s > 0 ? ', hold ' + X.num(item.hold_s, 0) + ' s' : '') + range;
      case 'LOITER_TURNS': return X.num(item.turns, 0) + ' turns, r ' + X.num(loiterRadius(item), 0) + ' m at ' + X.num(item.alt_m, 0) + ' m' + range;
      case 'LOITER_TIME': return X.num(item.time_s, 0) + ' s at ' + X.num(item.alt_m, 0) + ' m' + range;
      case 'ROI': return 'camera target' + range;
      case 'DO_CHANGE_SPEED': return X.num(item.speed_ms, 1) + ' m/s';
      case 'RTL': return 'return to launch';
      case 'LAND': return isLocated(item) ? 'at the marked point' + range : 'at the current position';
      default: return 'not editable here';
    }
  }

  function errorsFor(seq) {
    var errors = (report && report.validation && report.validation.errors) || [];
    return errors.filter(function (e) { return e.seq === seq; });
  }

  function renderList() {
    X.setText('planCount', items.length + (items.length === 1 ? ' item' : ' items'));
    if (!items.length) {
      list.innerHTML = '<li class="plan-empty">No mission items. Tap the map to add waypoints.</li>';
      return;
    }
    var rows = [];
    for (var i = 0; i < items.length; i++) {
      var item = items[i];
      var bad = violating[i + 1];
      var problems = bad ? errorsFor(i + 1) : [];
      var text = problems.length ? problems[0].code + ': ' + problems[0].message : detail(item);
      rows.push('<li class="plan-item" data-index="' + i + '" aria-selected="' + (i === selected ? 'true' : 'false') + '"' +
        (bad ? ' data-level="bad"' : '') + '>' +
        '<span class="pi-seq">' + (i + 1) + '</span>' +
        '<span class="pi-text"><b class="pi-cmd">' + X.esc(item.command.replace(/_/g, ' ')) + '</b><i class="pi-detail">' + X.esc(text) + '</i></span>' +
        '<button class="btn btn-row" type="button" data-act="up" aria-label="Move item ' + (i + 1) + ' up"' + (i === 0 ? ' disabled' : '') + '>UP</button>' +
        '<button class="btn btn-row" type="button" data-act="down" aria-label="Move item ' + (i + 1) + ' down"' + (i === items.length - 1 ? ' disabled' : '') + '>DN</button>' +
        '<button class="btn btn-row btn-del" type="button" data-act="del" aria-label="Delete item ' + (i + 1) + '">DEL</button>' +
        '</li>');
    }
    list.innerHTML = rows.join('');
  }

  function renderEditor() {
    var item = items[selected];
    editor.classList.toggle('hidden', !item);
    if (!item) { return; }
    $('edCommand').value = item.command;
    var fields = editor.querySelectorAll('[data-for]');
    for (var i = 0; i < fields.length; i++) {
      var show = fields[i].getAttribute('data-for').split(' ').indexOf(item.command) >= 0;
      fields[i].classList.toggle('hidden', !show);
    }
    Object.keys(inputs).forEach(function (key) {
      var input = inputs[key];
      if (document.activeElement === input) { return; }
      var digits = key === 'lat' || key === 'lon' ? 6 : 2;
      input.value = String(Number(Number(item[key]).toFixed(digits)));
    });
  }

  function select(index, scroll) {
    selected = index;
    renderList();
    renderEditor();
    map.invalidate();
    if (scroll && index >= 0) {
      var row = list.querySelector('[data-index="' + index + '"]');
      if (row && row.scrollIntoView) { row.scrollIntoView({ block: 'nearest' }); }
    }
  }

  function addItem(item, index) {
    var at = index === undefined ? items.length : index;
    items.splice(at, 0, clean(item));
    selected = at;
    changed(false);
    select(at, true);
  }

  // New waypoints go in front of a closing RTL or LAND.
  function appendIndex() {
    var last = items[items.length - 1];
    return last && (last.command === 'RTL' || last.command === 'LAND') ? items.length - 1 : items.length;
  }

  function onListClick(event) {
    var target = event.target;
    var row = target.closest ? target.closest('.plan-item') : null;
    if (!row) { return; }
    var index = Number(row.getAttribute('data-index'));
    var act = target.getAttribute('data-act');
    if (!act) { select(index === selected ? -1 : index, false); return; }
    if (act === 'del') {
      items.splice(index, 1);
      selected = -1;
    } else {
      var other = act === 'up' ? index - 1 : index + 1;
      if (other < 0 || other >= items.length) { return; }
      var moved = items[index];
      items[index] = items[other];
      items[other] = moved;
      selected = other;
    }
    changed(false);
  }

  function onCommandChange() {
    var item = items[selected];
    if (!item) { return; }
    var command = $('edCommand').value;
    item.command = command;
    var lim = limits();
    if (LOCATED.indexOf(command) >= 0 && command !== 'LAND' && !isLocated(item)) {
      item.lat = Number(map.lat.toFixed(7));
      item.lon = Number(map.lon.toFixed(7));
    }
    if (LOCATED.indexOf(command) < 0) { item.lat = 0; item.lon = 0; }
    if (command === 'TAKEOFF' && !(item.alt_m > 0)) { item.alt_m = lim.takeoff_alt_m; }
    if (['WAYPOINT', 'LOITER_TURNS', 'LOITER_TIME'].indexOf(command) >= 0 && !(item.alt_m > 0)) { item.alt_m = lastAlt(); }
    if (command === 'LOITER_TURNS') { item.turns = item.turns || 1; item.radius_m = item.radius_m || 5; }
    if (command === 'LOITER_TIME') { item.time_s = item.time_s || 10; }
    if (command === 'DO_CHANGE_SPEED') { item.speed_ms = item.speed_ms || Math.min(2, lim.max_speed_ms); }
    if (command === 'RTL' || command === 'LAND' || command === 'DO_CHANGE_SPEED') { item.alt_m = 0; }
    changed(false);
  }

  function onFieldInput(key) {
    return function () {
      var item = items[selected];
      var value = Number(inputs[key].value);
      if (!item || inputs[key].value === '' || !isFinite(value)) { return; }
      item[key] = value;
      save();
      renderList();
      map.invalidate();
      if (validateTimer) { clearTimeout(validateTimer); }
      validateTimer = setTimeout(validateNow, 350);
    };
  }

  // Map ---------------------------------------------------------------------

  function drawLayer(ctx, m) {
    var state = X.getState();
    var lim = limits();
    var h = X.home();
    var i, p;
    M.drawFence(ctx, m, h, lim.geofence_radius_m, lim.geofence_limit_m);

    var outline = polygon || (corners.length ? corners : null);
    if (outline && outline.length > 1) {
      M.drawPath(ctx, m, outline.concat([outline[0]]), '#ff5cf0', 2, [6, 5]);
    }
    for (i = 0; i < corners.length; i++) {
      p = m.project(corners[i][0], corners[i][1]);
      M.drawMarker(ctx, p.x, p.y, 'C' + (i + 1), '#1d0a1b', '#ff5cf0', 13);
    }

    M.drawPath(ctx, m, X.routePoints(items, h), '#35d6ff', 3);
    M.drawHome(ctx, m, h);

    for (i = 0; i < items.length; i++) {
      var item = items[i];
      if (!isLocated(item)) { continue; }
      p = m.project(item.lat, item.lon);
      var stroke = violating[i + 1] ? '#ff3b4e' : (item.command === 'ROI' ? '#ff5cf0' : (item.command === 'LAND' ? '#3dff8f' : '#35d6ff'));
      if (item.command === 'LOITER_TURNS') {
        ctx.strokeStyle = stroke; ctx.lineWidth = 1.5; ctx.setLineDash([4, 4]);
        ctx.beginPath(); ctx.arc(p.x, p.y, loiterRadius(item) / m.mpp(), 0, Math.PI * 2); ctx.stroke(); ctx.setLineDash([]);
      }
      if (i === selected) {
        ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(p.x, p.y, 19, 0, Math.PI * 2); ctx.stroke();
        M.drawMarker(ctx, p.x, p.y, i + 1, stroke, '#03161d', 14);
      } else {
        M.drawMarker(ctx, p.x, p.y, i + 1, violating[i + 1] ? '#2a0a0f' : '#04161d', stroke, 14);
      }
    }

    if (state && state.vehicle.position_known) {
      p = m.project(state.vehicle.lat, state.vehicle.lon);
      ctx.globalAlpha = 0.85;
      M.drawVehicle(ctx, p.x, p.y, state.vehicle.heading_deg, '#eef5fa');
      ctx.globalAlpha = 1;
    }
  }

  function pick(x, y) {
    var best = null;
    var bestDist = 24;
    for (var i = 0; i < items.length; i++) {
      if (!isLocated(items[i])) { continue; }
      var p = map.project(items[i].lat, items[i].lon);
      var d = Math.sqrt((p.x - x) * (p.x - x) + (p.y - y) * (p.y - y));
      if (d < bestDist) { bestDist = d; best = { index: i }; }
    }
    return best;
  }

  function moveItem(picked, where) {
    var item = items[picked.index];
    if (!item) { return; }
    item.lat = Number(where.lat.toFixed(7));
    item.lon = Number(where.lon.toFixed(7));
    if (selected !== picked.index) { selected = picked.index; renderList(); }
    renderEditor();
    map.invalidate();
  }

  function onTap(where) {
    var lat = Number(where.lat.toFixed(7));
    var lon = Number(where.lon.toFixed(7));
    if (mode === 'corners') {
      if (corners.length >= 4) { corners = []; }
      corners.push([lat, lon]);
      polygon = null;
      renderHint();
      map.invalidate();
      return;
    }
    addItem({ command: 'WAYPOINT', lat: lat, lon: lon, alt_m: lastAlt() }, appendIndex());
  }

  function renderHint() {
    X.setPressed($('btnPlanAdd'), mode === 'add');
    X.setPressed($('btnPlanCorners'), mode === 'corners');
    if (mode === 'corners') {
      X.setText('planHint', corners.length >= 4 ? 'CORNERS SET - PRESS GRID FROM CORNERS' : 'TAP CORNER ' + (corners.length + 1) + ' OF 4 OF THE SURVEY AREA');
    } else {
      X.setText('planHint', 'TAP: ADD WAYPOINT - DRAG A MARKER: MOVE IT');
    }
    X.setLevel($('planHint'), mode === 'corners' ? 'orbit' : 'info');
  }

  function fitFence() {
    var h = X.home();
    if (!h) { return false; }
    var r = limits().geofence_radius_m * 1.12;
    var dLat = r / 111319.4908;
    var dLon = dLat / Math.cos(h.lat * Math.PI / 180);
    map.fitBounds(h.lat - dLat, h.lon - dLon, h.lat + dLat, h.lon + dLon, 24);
    return true;
  }

  function fitPlan() {
    var south = 90, north = -90, west = 180, east = -180, count = 0;
    function add(lat, lon) {
      south = Math.min(south, lat); north = Math.max(north, lat);
      west = Math.min(west, lon); east = Math.max(east, lon);
      count += 1;
    }
    items.forEach(function (item) { if (isLocated(item)) { add(item.lat, item.lon); } });
    var h = X.home();
    if (h) { add(h.lat, h.lon); }
    if (count < 2) { fitFence(); return; }
    map.fitBounds(south, west, north, east, 70);
  }

  // Survey ------------------------------------------------------------------

  function survey(body) {
    var note = $('surveyNote');
    body.alt_m = Number($('surveyAlt').value);
    body.spacing_m = Number($('surveySpacing').value);
    body.angle_deg = Number($('surveyAngle').value);
    body.takeoff = true;
    body.rtl = true;
    return X.api('POST', '/api/mission/survey', body).then(function (result) {
      if (!result.ok || !result.body.items) {
        note.textContent = 'SURVEY REFUSED  ' + X.errorText(result);
        X.setLevel(note, 'bad');
        X.toast('REFUSED  ' + X.errorText(result), false);
        return result.body;
      }
      var answer = result.body;
      var grid = answer.grid || {};
      items = answer.items.map(clean);
      selected = -1;
      polygon = answer.polygon || null;
      corners = [];
      save();
      renderEditor();
      renderVehicle(X.getState());
      validateSeq += 1;
      applyReport(answer);
      fitPlan();
      renderHint();
      note.textContent = 'SURVEY GRID  ' + ((grid.transects || []).length || '--') + ' transects, ' + items.length + ' items, spacing ' +
        X.num(body.spacing_m, 0) + ' m, angle ' + X.num(body.angle_deg, 0) + ' deg, altitude ' + X.num(body.alt_m, 0) + ' m';
      X.setLevel(note, 'ok');
      X.toast('OK  survey grid with ' + items.length + ' items', true);
      return answer;
    });
  }

  function surveyDefaultBox() { return survey({ use_default_box: true }); }

  function surveyFromCorners() {
    if (corners.length < 3) {
      $('surveyNote').textContent = 'SELECT SURVEY CORNERS, THEN TAP 4 CORNERS ON THE MAP';
      X.setLevel($('surveyNote'), 'warn');
      mode = 'corners';
      renderHint();
      return Promise.resolve(null);
    }
    return survey({ polygon: corners });
  }

  // Vehicle mission -------------------------------------------------------

  // True, false, or null when the vehicle mission is not known in full.
  function matchesVehicle(mission) {
    if (!mission || !mission.known || mission.truncated) { return null; }
    var rows = mission.mission_items || [];
    if (rows.length !== items.length) { return false; }
    for (var i = 0; i < rows.length; i++) {
      var item = items[i];
      var located = LOCATED.indexOf(item.command) >= 0;
      if (rows[i][1] !== item.command) { return false; }
      if (located && (Math.abs(rows[i][2] - item.lat) > 2e-6 || Math.abs(rows[i][3] - item.lon) > 2e-6)) { return false; }
      if (Math.abs(rows[i][4] - item.alt_m) > 0.05) { return false; }
    }
    return true;
  }

  function renderVehicle(state) {
    if (!state) { return; }
    var mission = state.mission || {};
    var match = matchesVehicle(mission);
    var key = [mission.known, mission.revision, mission.vehicle_count, mission.mission_count, mission.verified, mission.active,
      mission.busy, mission.mission_current_seq, match, items.length].join('|');
    if (key === vehicleKey) { return; }
    vehicleKey = key;
    var el = $('planVehicle');
    var count = mission.mission_count || 0;
    var text, level;
    if (mission.busy) {
      text = 'VEHICLE MISSION: TRANSFER IN PROGRESS'; level = 'warn';
    } else if (!mission.known) {
      text = 'VEHICLE MISSION: NOT READ YET - PRESS DOWNLOAD'; level = 'idle';
    } else if (!count) {
      text = 'VEHICLE MISSION: NONE'; level = 'idle';
    } else if (mission.active) {
      text = 'VEHICLE MISSION: ACTIVE, ITEM ' + mission.mission_current_seq + ' OF ' + count; level = 'ok';
    } else {
      text = 'VEHICLE MISSION: ' + count + ' ITEMS' + (mission.verified ? ', VERIFIED' : ', NOT VERIFIED');
      level = mission.verified ? 'ok' : 'warn';
    }
    if (items.length && match === false && !mission.busy) {
      text += '  |  PLAN NOT UPLOADED';
      level = 'warn';
    } else if (items.length && match === true) {
      text += '  |  PLAN MATCHES';
    }
    el.textContent = text;
    X.setLevel(el, level);
  }

  function busy(button, on) { button.classList.toggle('busy', on); }

  function upload() {
    var button = $('btnPlanUpload');
    if (!items.length) { X.toast('REFUSED  the plan is empty', false); return Promise.resolve(null); }
    busy(button, true);
    return X.api('POST', '/api/mission/upload', { items: items, verify: true }).then(function (result) {
      busy(button, false);
      var body = result.body;
      if (result.ok && body.ok) {
        X.toast('OK  ' + (body.message || 'mission uploaded') + (body.verified ? '  (verified)' : ''), true);
      } else {
        if (body.validation) { applyReport(body); }
        X.toast('UPLOAD REFUSED  ' + X.errorText(result), false);
        if (!body.validation) {
          X.setText('sumMsg', 'UPLOAD REFUSED  ' + X.errorText(result));
          X.setLevel($('sumMsg'), 'bad');
        }
      }
      vehicleKey = '';
      return body;
    });
  }

  function download() {
    var button = $('btnPlanDownload');
    busy(button, true);
    return X.api('POST', '/api/mission/download').then(function (result) {
      busy(button, false);
      var body = result.body;
      if (result.ok && body.ok && Array.isArray(body.items)) {
        setItems(body.items);
        fitPlan();
        X.toast('OK  downloaded ' + body.items.length + ' items from the vehicle', true);
      } else {
        X.toast('DOWNLOAD FAILED  ' + X.errorText(result), false);
      }
      vehicleKey = '';
      return body;
    });
  }

  // CLEAR empties the plan in the editor. With an empty plan it clears the
  // mission on the vehicle.
  function clearPlan() {
    var state = X.getState();
    var onVehicle = state && state.mission && state.mission.mission_count > 0;
    if (items.length) {
      corners = [];
      setItems([]);
      renderHint();
      X.toast('PLAN CLEARED' + (onVehicle ? '  press CLEAR again to clear the vehicle mission' : ''), true);
      return Promise.resolve(null);
    }
    if (!onVehicle) {
      corners = [];
      polygon = null;
      renderHint();
      map.invalidate();
      X.toast('OK  nothing to clear', true);
      return Promise.resolve(null);
    }
    var button = $('btnPlanClear');
    busy(button, true);
    return X.api('POST', '/api/mission/clear').then(function (result) {
      busy(button, false);
      if (result.ok && result.body.ok) {
        X.toast('OK  ' + (result.body.message || 'vehicle mission cleared'), true);
      } else {
        X.toast('CLEAR REFUSED  ' + X.errorText(result), false);
      }
      vehicleKey = '';
      return result.body;
    });
  }

  function importText(text) {
    return X.api('POST', '/api/mission/import', { text: text }).then(function (result) {
      var body = result.body;
      if (result.ok && Array.isArray(body.items)) {
        setItems(body.items);
        fitPlan();
        X.toast('OK  imported ' + body.items.length + ' items', true);
      } else {
        X.toast('IMPORT FAILED  ' + X.errorText(result) + (body.line ? ' (line ' + body.line + ')' : ''), false);
        X.setText('sumMsg', 'IMPORT FAILED  ' + X.errorText(result) + (body.line ? ' (line ' + body.line + ')' : ''));
        X.setLevel($('sumMsg'), 'bad');
      }
      return body;
    });
  }

  function onFile() {
    var input = $('planFile');
    var file = input.files && input.files[0];
    if (!file) { return; }
    var reader = new FileReader();
    reader.onload = function () { importText(String(reader.result || '')); };
    reader.onerror = function () { X.toast('IMPORT FAILED  the file could not be read', false); };
    reader.readAsText(file);
    input.value = '';
  }

  function exportFile() {
    if (!items.length) { X.toast('REFUSED  the plan is empty', false); return Promise.resolve(null); }
    return X.api('POST', '/api/mission/export', { items: items }).then(function (result) {
      var body = result.body;
      if (!result.ok || typeof body.text !== 'string') {
        X.toast('EXPORT FAILED  ' + X.errorText(result), false);
        return body;
      }
      var blob = new Blob([body.text], { type: 'text/plain' });
      var url = URL.createObjectURL(blob);
      var link = document.createElement('a');
      link.href = url;
      link.download = body.filename || 'x500-mission.waypoints';
      document.body.appendChild(link);
      link.click();
      document.body.removeChild(link);
      setTimeout(function () { URL.revokeObjectURL(url); }, 2000);
      X.toast('OK  exported ' + (body.count || items.length) + ' items to ' + link.download, true);
      return body;
    });
  }

  // Wiring ------------------------------------------------------------------

  map.layers.push(drawLayer);
  map.pick = pick;
  map.onPick = function (picked) { select(picked.index === selected ? -1 : picked.index, true); };
  map.onDrag = moveItem;
  map.onDrop = function (picked, where) { moveItem(picked, where); changed(false); };
  map.onTap = onTap;

  list.addEventListener('click', onListClick);
  $('edCommand').addEventListener('change', onCommandChange);
  Object.keys(inputs).forEach(function (key) { inputs[key].addEventListener('input', onFieldInput(key)); });

  $('planZoomIn').addEventListener('click', function () { map.zoomTo(map.zoom + 0.5); });
  $('planZoomOut').addEventListener('click', function () { map.zoomTo(map.zoom - 0.5); });
  $('planCenter').addEventListener('click', function () { if (!fitFence()) { X.toast('home is not known yet', false); } });
  $('planFit').addEventListener('click', fitPlan);
  $('btnPlanAdd').addEventListener('click', function () { mode = 'add'; renderHint(); });
  $('btnPlanCorners').addEventListener('click', function () { mode = 'corners'; corners = []; renderHint(); map.invalidate(); });
  $('btnSurveyBox').addEventListener('click', surveyDefaultBox);
  $('btnSurveyGen').addEventListener('click', surveyFromCorners);

  $('btnPlanUpload').addEventListener('click', upload);
  $('btnPlanDownload').addEventListener('click', download);
  $('btnPlanClear').addEventListener('click', clearPlan);
  $('btnPlanImport').addEventListener('click', function () { $('planFile').click(); });
  $('planFile').addEventListener('change', onFile);
  $('btnPlanExport').addEventListener('click', exportFile);

  $('btnAddTakeoff').addEventListener('click', function () {
    addItem({ command: 'TAKEOFF', alt_m: limits().takeoff_alt_m }, 0);
  });
  $('btnAddSpeed').addEventListener('click', function () {
    addItem({ command: 'DO_CHANGE_SPEED', speed_ms: Math.min(2, limits().max_speed_ms) }, selected >= 0 ? selected + 1 : appendIndex());
  });
  $('btnAddRtl').addEventListener('click', function () { addItem({ command: 'RTL' }); });
  $('btnAddLand').addEventListener('click', function () { addItem({ command: 'LAND' }); });

  // START MISSION flies the mission stored on the vehicle, so a plan that was
  // edited after the last upload must be uploaded first.
  X.slideGuards.plan_mission = function () {
    var state = X.getState();
    if (items.length && state && matchesVehicle(state.mission) === false) {
      return 'the plan differs from the vehicle mission: press UPLOAD first';
    }
    return true;
  };

  X.onState(function (state) {
    renderVehicle(state);
    if (!shown) { return; }
    if (!map.hasView) { fitFence(); }
    if (X.currentTab() === 'plan') { map.invalidate(); }
  });

  X.registerTab('plan', {
    show: function () {
      map.resize();
      if (!shown) {
        shown = true;
        if (!fitFence()) { map.hasView = false; }
        if (items.length) { validateNow(); }
      }
      map.invalidate();
    }
  });

  restore();
  renderHint();
  renderList();
  renderSummary();

  X.plan = {
    map: map,
    getItems: function () { return items.map(clean); },
    setItems: function (next) { return setItems(next); },
    getReport: function () { return report; },
    select: function (index) { select(index, true); },
    validate: validateNow,
    surveyDefaultBox: surveyDefaultBox,
    upload: upload,
    download: download,
    fit: fitPlan
  };
})();
