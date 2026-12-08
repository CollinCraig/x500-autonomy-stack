/* SYSTEM tab of the X500 field console: preflight checklist, RC input bars
   with the motor kill switch, the parameter inspector with guarded writes,
   the STATUSTEXT console and the offline map cache status.

   Test hooks:
     window.x500.system.loadParams()          reload the parameter table
     window.x500.system.setDiffOnly(true)     ALL or PROFILE DIFF ONLY
     window.x500.system.getParams()           last parameter table answer */

(function () {
  'use strict';

  var X = window.x500;
  var $ = X.$;

  var MAX_ROWS = 300;
  var SEVERITY = ['EMERG', 'ALERT', 'CRIT', 'ERROR', 'WARN', 'NOTICE', 'INFO', 'DEBUG'];

  var table = null;          // last answer of /api/params
  var diffOnly = true;
  var editing = '';          // parameter name with an open edit row
  var editValue = '';
  var loadSeq = 0;
  var searchTimer = null;
  var autoRefreshed = false;
  var profileSet = false;
  var armed = null;
  var shown = false;
  var preflightKey = '';
  var statusKey = '';
  var clearedSeq = -1;
  var tilesLoaded = false;

  var ui = {
    table: $('paramTable'), note: $('paramNote'), search: $('paramSearch'), profile: $('paramProfile'),
    lock: $('paramLock'), msg: $('paramMsg'), preflight: $('preflightList'), status: $('stList'),
    filter: $('stFilter')
  };

  // Preflight ---------------------------------------------------------------

  function renderPreflight(state) {
    var pre = state.preflight;
    if (!pre) { return; }
    var key = JSON.stringify(pre.items) + pre.status;
    if (key === preflightKey) { return; }
    preflightKey = key;
    var chip = $('preflightSummary');
    chip.textContent = pre.summary || String(pre.status).toUpperCase();
    X.setLevel(chip, pre.status || 'idle');
    ui.preflight.innerHTML = (pre.items || []).map(function (item) {
      return '<li data-level="' + X.esc(item.status) + '" data-check="' + X.esc(item.id) + '"><span class="light"></span>' +
        '<span class="light-text"><span class="light-label">' + X.esc(String(item.label).toUpperCase()) + '</span>' +
        '<span class="light-detail">' + X.esc(item.detail || '') + '</span></span></li>';
    }).join('');
  }

  // RC ----------------------------------------------------------------------

  function renderRc(state) {
    var rc = state.rc;
    if (!rc) { return; }
    var channels = rc.channels || [];
    var kill = rc.kill_switch || {};
    for (var i = 0; i < channels.length; i++) {
      var ch = channels[i];
      var row = document.querySelector('.rc-row[data-ch="' + ch.ch + '"]');
      if (!row) { continue; }
      var label = ch.role === 'kill' ? 'Kill Switch / E-Stop' : (ch.role === 'mode' ? 'Flight Mode' : ch.label);
      X.setText(row.querySelector('.rc-name'), label);
      row.querySelector('.rc-fill').style.width = (rc.valid ? ch.pct : 0) + '%';
      X.setText(row.querySelector('.rc-pwm'), rc.valid && ch.pwm ? String(ch.pwm) : '----');
      if (row.getAttribute('data-role') !== ch.role) { row.setAttribute('data-role', ch.role); }
      var active = ch.role === 'kill' && kill.active ? 'true' : 'false';
      if (row.getAttribute('data-active') !== active) { row.setAttribute('data-active', active); }
    }
    var chip = $('rcKill');
    var text = kill.state || 'NO SIGNAL';            // SAFE, KILL ACTIVE or NO SIGNAL
    chip.textContent = text;
    X.setLevel(chip, text === 'SAFE' ? 'ok' : (text === 'KILL ACTIVE' ? 'bad' : 'idle'));
    var killText = $('rcKillText');
    killText.textContent = text + (kill.channel ? '  CH' + kill.channel : '');
    X.setLevel(killText, text === 'SAFE' ? 'ok' : (text === 'KILL ACTIVE' ? 'bad' : 'idle'));
    var sw = rc.mode_switch || {};
    X.setText('rcMode', 'POS ' + (sw.position || '-') + '/' + (sw.positions || 6) + (sw.mode ? '  ' + sw.mode : ''));
  }

  // STATUSTEXT --------------------------------------------------------------

  function renderStatus(state, force) {
    var lines = state.statustext || [];
    var last = lines.length ? lines[lines.length - 1].seq : -1;
    var limit = Number(ui.filter.value);
    var key = last + ':' + lines.length + ':' + limit + ':' + clearedSeq;
    if (!force && key === statusKey) { return; }
    statusKey = key;
    var rows = [];
    for (var i = lines.length - 1; i >= 0; i--) {
      var line = lines[i];
      if (line.seq <= clearedSeq || line.severity > limit) { continue; }
      var level = line.severity <= 3 ? 'bad' : (line.severity === 4 ? 'warn' : 'info');
      rows.push('<li data-level="' + level + '" data-source="' + X.esc(line.source || '') + '"><span class="st-t">' + X.num(line.t, 1) +
        '</span><span class="st-sev">' + (SEVERITY[line.severity] || line.severity) + '</span><span class="st-text">' + X.esc(line.text) + '</span></li>');
    }
    ui.status.innerHTML = rows.join('') || '<li class="st-empty"><span></span><span></span><span class="st-text">no messages at this severity</span></li>';
    X.setText('stNote', rows.length + (rows.length === 1 ? ' line' : ' lines'));
  }

  // Parameters --------------------------------------------------------------

  function fmt(value) {
    if (value === null || value === undefined) { return '--'; }
    var n = Number(value);
    if (!isFinite(n)) { return String(value); }
    return String(Number(n.toFixed(6)));
  }

  function message(text, bad) {
    ui.msg.textContent = text;
    X.setLevel(ui.msg, bad ? 'bad' : 'ok');
    ui.msg.classList.toggle('hidden', !text);
  }

  function isLocked() {
    return armed === true || !!(table && table.locked && armed !== false);
  }

  function rowHtml(p, locked) {
    var sub = p.blocked ? (p.blocked_reason || 'protected') :
      (p.source || '') + (p.min !== null && p.min !== undefined && p.max !== null && p.max !== undefined ? '  range ' + fmt(p.min) + ' .. ' + fmt(p.max) : '');
    var action;
    if (p.blocked) {
      action = '<span class="p-lock" title="' + X.esc(p.blocked_reason || '') + '">PROTECTED</span>';
    } else if (p.missing) {
      action = '<span class="p-lock">NOT READ</span>';
    } else if (locked) {
      action = '<span class="p-lock">LOCKED</span>';
    } else if (p.editable === false) {
      action = '<span class="p-lock">READ ONLY</span>';
    } else {
      action = '<button class="btn btn-ghost" type="button" data-act="edit">' + (editing === p.name ? 'CLOSE' : 'EDIT') + '</button>';
    }
    var html = '<div class="param-row" data-name="' + X.esc(p.name) + '" data-diff="' + (p.diff ? 'true' : 'false') +
      '" data-missing="' + (p.missing ? 'true' : 'false') + '" data-blocked="' + (p.blocked ? 'true' : 'false') + '">' +
      '<span class="p-name"><b>' + X.esc(p.name) + '</b><i>' + X.esc(sub) + '</i></span>' +
      '<span class="p-val">' + (p.missing ? 'MISSING' : fmt(p.value)) + '</span>' +
      '<span class="p-exp">' + (p.expected === null || p.expected === undefined ? '-' : fmt(p.expected)) + '</span>' + action + '</div>';
    if (editing === p.name && !locked && !p.blocked) {
      var range = p.min !== null && p.min !== undefined && p.max !== null && p.max !== undefined ? ' (' + fmt(p.min) + ' .. ' + fmt(p.max) + ')' : '';
      html += '<div class="param-edit" data-name="' + X.esc(p.name) + '">' +
        '<label class="field"><span>NEW VALUE FOR ' + X.esc(p.name) + X.esc(range) + '</span>' +
        '<input class="param-input" type="number" inputmode="decimal" step="any" value="' + X.esc(editValue) + '"></label>' +
        '<button class="btn btn-go" type="button" data-act="save">SAVE</button>' +
        '<button class="btn btn-ghost" type="button" data-act="cancel">CANCEL</button></div>';
    }
    return html;
  }

  function renderParams() {
    var locked = isLocked();
    ui.lock.classList.toggle('hidden', !locked);
    X.setPressed($('btnParamAll'), !diffOnly);
    X.setPressed($('btnParamDiff'), diffOnly);
    if (!table) { return; }
    var rows = table.params || [];
    if (locked) { editing = ''; }
    var note = table.count + ' of ' + (table.expected_count || '?') + ' read' + (table.complete ? '' : ' (incomplete)') + ', ' +
      table.diff_count + ' differ, ' + table.missing_count + ' missing';
    X.setText(ui.note, note);
    if (!rows.length) {
      var why;
      if (!table.count) {
        why = 'No parameters have been read from the vehicle yet. Press REFRESH.';
      } else if (diffOnly) {
        why = 'No differences: the vehicle matches ' + table.profile + (ui.search.value ? ' for this search.' : '.');
      } else {
        why = 'No parameter matches this search.';
      }
      ui.table.innerHTML = '<div class="param-empty">' + X.esc(why) + '</div>';
      return;
    }
    var html = [];
    for (var i = 0; i < rows.length && i < MAX_ROWS; i++) { html.push(rowHtml(rows[i], locked)); }
    if (rows.length > MAX_ROWS) {
      html.push('<div class="param-empty">Showing ' + MAX_ROWS + ' of ' + rows.length + ' parameters. Use SEARCH to narrow the list.</div>');
    }
    ui.table.innerHTML = html.join('');
  }

  function loadParams() {
    var ticket = ++loadSeq;
    var query = '/api/params?profile=' + encodeURIComponent(ui.profile.value) + '&diff_only=' + (diffOnly ? 'true' : 'false') +
      '&q=' + encodeURIComponent(ui.search.value.trim());
    return X.api('GET', query).then(function (result) {
      if (ticket !== loadSeq) { return table; }
      if (!result.ok || !Array.isArray(result.body.params)) {
        message(X.errorText(result), true);
        return table;
      }
      table = result.body;
      renderParams();
      // First visit: read the table from the vehicle when nothing is cached.
      if (!table.count && !autoRefreshed) {
        autoRefreshed = true;
        return refreshParams();
      }
      return table;
    });
  }

  function refreshParams() {
    var button = $('btnParamRefresh');
    autoRefreshed = true;
    button.classList.add('busy');
    X.setText(ui.note, 'reading the parameter table from the vehicle ...');
    return X.api('POST', '/api/params/refresh').then(function (result) {
      button.classList.remove('busy');
      if (result.ok && result.body.ok !== false) {
        message('OK: read ' + (result.body.count !== undefined ? result.body.count + ' parameters' : 'the parameter table') + ' from the vehicle', false);
      } else {
        message(X.errorText(result), true);
      }
      return loadParams();
    });
  }

  function saveParam(name, raw) {
    var value = Number(raw);
    if (raw === '' || !isFinite(value)) {
      message('INVALID_VALUE: enter a number for ' + name, true);
      return Promise.resolve(null);
    }
    return X.api('POST', '/api/params/set', { name: name, value: value }).then(function (result) {
      var body = result.body;
      if (result.ok && body.ok) {
        message('OK: ' + name + ' = ' + fmt(body.value) + ' (was ' + fmt(body.previous) + ')' + (body.verified ? ', verified by readback' : ''), false);
        X.toast('OK  ' + name + ' = ' + fmt(body.value), true);
        editing = '';
      } else {
        // 409 ARMED, 403 BLOCKED, 400 OUT_OF_RANGE, 404 UNKNOWN_PARAM, 502, 504.
        message(X.errorText(result), true);
        X.toast('REFUSED  ' + X.errorText(result), false);
      }
      loadParams();
      return body;
    });
  }

  function onTableClick(event) {
    var act = event.target.getAttribute('data-act');
    if (!act) { return; }
    var holder = event.target.closest('[data-name]');
    if (!holder) { return; }
    var name = holder.getAttribute('data-name');
    if (act === 'edit') {
      if (editing === name) {
        editing = '';
      } else {
        editing = name;
        var current = (table.params || []).filter(function (p) { return p.name === name; })[0];
        editValue = current ? fmt(current.value) : '';
      }
      renderParams();
      var input = ui.table.querySelector('.param-input');
      if (input && editing) { input.focus(); input.select(); }
    } else if (act === 'cancel') {
      editing = '';
      renderParams();
    } else if (act === 'save') {
      saveParam(name, holder.querySelector('.param-input').value);
    }
  }

  function setDiffOnly(on) {
    diffOnly = !!on;
    editing = '';
    return loadParams();
  }

  // Offline map cache -----------------------------------------------------

  function loadTiles() {
    tilesLoaded = true;
    return X.api('GET', '/api/tiles/status').then(function (result) {
      var el = $('tileStatus');
      if (!result.ok) {
        el.textContent = 'cache status unavailable: ' + X.errorText(result);
        return null;
      }
      var body = result.body;
      var zooms = body.zoom_levels || [];
      el.textContent = (body.tiles || 0) + ' cached tiles, ' + X.num((body.bytes || 0) / 1024, 0) + ' kB' +
        (zooms.length ? ', zoom ' + zooms[0] + ' to ' + zooms[zooms.length - 1] : '') +
        '. Uncached areas use generated grid tiles. Imagery source: ' +
        (body.upstream_configured ? 'configured, CACHE AREA on the FLY map stores the visible area.' : 'not configured, the map works fully offline.');
      return body;
    });
  }

  // Wiring ------------------------------------------------------------------

  ui.table.addEventListener('click', onTableClick);
  ui.table.addEventListener('input', function (event) {
    if (event.target.classList.contains('param-input')) { editValue = event.target.value; }
  });
  ui.search.addEventListener('input', function () {
    if (searchTimer) { clearTimeout(searchTimer); }
    searchTimer = setTimeout(loadParams, 250);
  });
  $('btnParamAll').addEventListener('click', function () { setDiffOnly(false); });
  $('btnParamDiff').addEventListener('click', function () { setDiffOnly(true); });
  ui.profile.addEventListener('change', function () { profileSet = true; editing = ''; loadParams(); });
  $('btnParamRefresh').addEventListener('click', refreshParams);
  $('btnProfileUse').addEventListener('click', function () {
    X.runCommand('set_battery_profile', { profile: ui.profile.value }, $('btnProfileUse')).then(function () { loadParams(); });
  });
  ui.filter.addEventListener('change', function () {
    var state = X.getState();
    if (state) { renderStatus(state, true); }
  });
  $('btnStClear').addEventListener('click', function () {
    var state = X.getState();
    var lines = (state && state.statustext) || [];
    clearedSeq = lines.length ? lines[lines.length - 1].seq : clearedSeq;
    if (state) { renderStatus(state, true); }
  });
  $('btnTileStatus').addEventListener('click', loadTiles);

  X.onState(function (state) {
    // The selector follows the active battery profile until the operator picks one.
    var active = state.battery_profile && state.battery_profile.name;
    if (!profileSet && active && ui.profile.value !== active) {
      ui.profile.value = active;
      if (shown) { loadParams(); }
    }
    var nowArmed = !!state.vehicle.armed;
    if (nowArmed !== armed) {
      armed = nowArmed;
      renderParams();
    }
    if (X.currentTab() !== 'system') { return; }
    renderPreflight(state);
    renderRc(state);
    renderStatus(state, false);
  });

  X.registerTab('system', {
    show: function () {
      var state = X.getState();
      if (state) {
        renderPreflight(state);
        renderRc(state);
        renderStatus(state, true);
      }
      if (!shown) {
        shown = true;
        loadParams();
      }
      if (!tilesLoaded) { loadTiles(); }
    }
  });

  X.system = {
    loadParams: loadParams,
    refreshParams: refreshParams,
    setDiffOnly: setDiffOnly,
    getParams: function () { return table; },
    loadTiles: loadTiles
  };
})();
