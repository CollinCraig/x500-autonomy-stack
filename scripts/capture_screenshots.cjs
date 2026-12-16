#!/usr/bin/env node
/* Capture one screenshot per tab of the X500 field console.

   The script drives a running console (bench vehicle or SITL) through its
   documented test hooks, so every tab is in a meaningful state:

     FLY     vehicle in the air, breadcrumb trail, uploaded mission route
     PLAN    survey grid of the default test box, validated
     SYSTEM  parameter table read from the vehicle, profile diff view
     LOGS    one log open with health cards, sparklines and the replay map

   Usage:
     X500_CONSOLE_TOKEN=<token> x500-console --demo-sim --demo-log --host 127.0.0.1 --port 8080 &
     X500_CONSOLE_TOKEN=<token> NODE_PATH=<folder with playwright> node scripts/capture_screenshots.cjs --out docs/img

   Options:
     --url URL       console address (default: 127.0.0.1 port 8080)
     --token TOKEN   console token (default: X500_CONSOLE_TOKEN)
     --out DIR       output folder (default: screenshots)
     --width N       viewport width in CSS px (default 1180)
     --height N      viewport height in CSS px (default 820)
     --scale N       device scale factor (default 1)
     --portrait      also write portrait variants with a -portrait suffix
     --flight-s N    seconds of flight to record before the FLY shot (default 12)

   Output: v2-tab-fly.png, v2-tab-plan.png, v2-tab-system.png, v2-tab-logs.png.
   Playwright is found through NODE_PATH; nothing is installed or downloaded.
   The exit code is 1 when the page raised a script error or a step failed. */

'use strict';

const fs = require('fs');
const path = require('path');

const TABS = ['fly', 'plan', 'system', 'logs'];

function parseArgs(argv) {
  const options = {
    url: 'http://127.0.0.1:8080', out: 'screenshots', width: 1180, height: 820, scale: 1, portrait: false, flightS: 12,
    token: process.env.X500_CONSOLE_TOKEN || ''
  };
  for (let i = 0; i < argv.length; i++) {
    const arg = argv[i];
    const value = () => {
      i += 1;
      if (i >= argv.length) { throw new Error('missing value for ' + arg); }
      return argv[i];
    };
    const number = () => {
      const n = Number(value());
      if (!Number.isFinite(n) || n <= 0) { throw new Error('invalid number for ' + arg); }
      return n;
    };
    if (arg === '--url') { options.url = value().replace(/\/+$/, ''); }
    else if (arg === '--out') { options.out = value(); }
    else if (arg === '--token') { options.token = value(); }
    else if (arg === '--width') { options.width = Math.round(number()); }
    else if (arg === '--height') { options.height = Math.round(number()); }
    else if (arg === '--scale') { options.scale = number(); }
    else if (arg === '--flight-s') { options.flightS = number(); }
    else if (arg === '--portrait') { options.portrait = true; }
    else if (arg === '--help' || arg === '-h') { options.help = true; }
    else { throw new Error('unknown option: ' + arg); }
  }
  return options;
}

function usage() {
  const text = fs.readFileSync(__filename, 'utf8');
  return text.slice(text.indexOf('/*') + 3, text.indexOf('*/')).replace(/^ {3}/gm, '');
}

function loadPlaywright() {
  try {
    return require('playwright');
  } catch (err) {
    throw new Error('playwright was not found. Set NODE_PATH to a node_modules folder that contains it.');
  }
}

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

async function main() {
  const options = parseArgs(process.argv.slice(2));
  if (options.help) {
    process.stdout.write(usage() + '\n');
    return 0;
  }
  const { chromium } = loadPlaywright();
  fs.mkdirSync(options.out, { recursive: true });

  const problems = [];      // script errors raised by the page: these fail the run
  const notes = [];         // things worth knowing that do not fail the run
  const written = [];
  const browser = await chromium.launch();
  try {
    const context = await browser.newContext({
      viewport: { width: options.width, height: options.height },
      deviceScaleFactor: options.scale
    });
    const page = await context.newPage();
    page.on('pageerror', (error) => { problems.push('page error: ' + (error.stack || error.message)); });
    page.on('console', (message) => {
      if (message.type() !== 'error') { return; }
      const text = message.text();
      // A refused request (HTTP 400 for a rejected target, for example) is
      // logged by the browser itself and is not a script error.
      if (/Failed to load resource/.test(text)) { notes.push('console: ' + text); } else { problems.push('console error: ' + text); }
    });

    // Wait for a condition evaluated in the page.
    const until = (fn, arg, timeout) => page.waitForFunction(fn, arg, { timeout: timeout || 30000, polling: 200 });
    const state = () => page.evaluate(() => window.x500.getState());

    // The MJPEG stream never finishes, so the load event is not awaited.
    // Opening /?token=... once sets the console cookie and redirects to /.
    const entry = options.url + '/' + (options.token ? '?token=' + encodeURIComponent(options.token) : '');
    await page.goto(entry, { waitUntil: 'domcontentloaded', timeout: 30000 });
    // A freshly started headless browser can take over a minute for its first canvas paint.
    await until(
      () => window.x500 && window.x500.getState() && window.x500.plan && window.x500.system && window.x500.logs,
      null,
      180000
    );
    // Start from an empty editor, whatever an earlier run left in storage.
    await page.evaluate(() => { try { window.localStorage.clear(); } catch (err) { /* optional */ } });

    // A vehicle in the air. The bench vehicle takes off by itself.
    let snap = await state();
    if (!(snap.vehicle.alt_rel_m > 2) && snap.sim.commands) {
      await page.evaluate(() => window.x500.send('takeoff', {}));
    }
    try {
      await until(() => window.x500.getState().vehicle.alt_rel_m > 2, null, 60000);
    } catch (err) {
      notes.push('the vehicle is not airborne: the FLY tab shows it on the ground');
    }

    // PLAN: survey grid of the default test box, validated and uploaded.
    await page.evaluate(() => window.x500.setTab('plan'));
    await page.evaluate(() => window.x500.plan.setItems([]));
    const survey = await page.evaluate(() => window.x500.plan.surveyDefaultBox());
    if (!survey || !Array.isArray(survey.items) || !survey.items.length) {
      throw new Error('the survey grid was refused: ' + JSON.stringify(survey));
    }
    await until(() => { const r = window.x500.plan.getReport(); return !!(r && r.validation); });
    const report = await page.evaluate(() => window.x500.plan.getReport());
    if (!report.validation.ok) { notes.push('the default test box mission is not valid: ' + JSON.stringify(report.validation.errors)); }
    const upload = await page.evaluate(() => window.x500.plan.upload());
    if (!upload || !upload.ok) {
      notes.push('mission upload refused: ' + JSON.stringify(upload));
    } else {
      await until(() => { const m = window.x500.getState().mission; return m && m.mission_count > 0 && !m.busy; }, null, 20000)
        .catch(() => notes.push('the uploaded mission did not appear in the telemetry'));
    }

    // FLY: start the mission so the vehicle leaves a trail along the route.
    await page.evaluate(() => window.x500.setTab('fly'));
    // The companion refuses the start while a takeoff is still climbing.
    let start = null;
    for (let attempt = 0; attempt < 15; attempt++) {
      start = await page.evaluate(() => window.x500.confirmSlide('mission'));
      if (start && start.ok) { break; }
      await sleep(2000);
    }
    if (!start || !start.ok) { notes.push('START MISSION refused: ' + JSON.stringify(start)); }
    await sleep(options.flightS * 1000);
    await page.evaluate(() => {
      const pfd = document.getElementById('btnPfd');
      if (pfd.getAttribute('aria-pressed') !== 'true') { pfd.click(); }
    });
    snap = await state();
    notes.push('FLY: mode ' + snap.vehicle.mode + ', armed ' + snap.vehicle.armed + ', alt ' + snap.vehicle.alt_rel_m.toFixed(1) +
      ' m, trail ' + snap.trail.length + ' points, mission ' + snap.mission.mission_count + ' items, active ' + snap.mission.active);

    // SYSTEM: the parameter table read from the vehicle, profile diff view.
    await page.evaluate(() => window.x500.setTab('system'));
    await until(() => { const t = window.x500.system.getParams(); return !!(t && t.count > 0); }, null, 60000)
      .catch(() => notes.push('the parameter table was not read from the vehicle'));
    await page.evaluate(() => window.x500.system.setDiffOnly(true));
    const table = await page.evaluate(() => window.x500.system.getParams());
    if (table) { notes.push('SYSTEM: ' + table.count + ' parameters read, ' + table.diff_count + ' differ from ' + table.profile); }

    // LOGS: open a finished log, or write a demo log when there is none.
    await page.evaluate(() => window.x500.setTab('logs'));
    const logs = await page.evaluate(() => window.x500.logs.refresh());
    const finished = (logs || []).filter((log) => !log.active);
    if (finished.length) {
      await page.evaluate((id) => window.x500.logs.select(id), finished[0].id);
    } else {
      await page.evaluate(() => window.x500.logs.demo());
    }
    await until(() => !!window.x500.logs.getReport(), null, 30000);
    await page.evaluate(() => window.x500.logs.seek(0.42));
    const log = await page.evaluate(() => { const r = window.x500.logs.getReport(); return { name: r.name, overall: r.health.overall }; });
    notes.push('LOGS: ' + log.name + ', overall ' + log.overall);

    // One screenshot per tab, then the portrait set.
    const shoot = async (suffix) => {
      for (const tab of TABS) {
        await page.evaluate((name) => window.x500.setTab(name), tab);
        if (tab === 'plan') { await page.evaluate(() => { window.x500.plan.fit(); window.x500.plan.select(2); }); }
        // Let the layout settle, the map tiles load and the last toast fade.
        await sleep(900);
        await until(() => document.getElementById('toast').classList.contains('hidden'), null, 8000).catch(() => {});
        await page.evaluate(() => new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(resolve))));
        const file = path.join(options.out, 'v2-tab-' + tab + suffix + '.png');
        await page.screenshot({ path: file });
        written.push(file);
      }
    };
    await shoot('');
    if (options.portrait) {
      await page.setViewportSize({ width: options.height, height: options.width });
      await sleep(600);
      await shoot('-portrait');
    }
  } catch (error) {
    // Report the failed step together with any script error that caused it.
    problems.push('step failed: ' + (error && error.stack ? error.stack : error));
  } finally {
    await browser.close();
  }

  written.forEach((file) => process.stdout.write('wrote ' + file + '\n'));
  notes.forEach((note) => process.stdout.write('note: ' + note + '\n'));
  if (problems.length) {
    problems.forEach((problem) => process.stderr.write('ERROR ' + problem + '\n'));
    process.stderr.write('FAILED: ' + problems.length + ' error(s)\n');
    return 1;
  }
  return 0;
}

main().then((code) => { process.exitCode = code; }).catch((error) => {
  process.stderr.write('FAILED: ' + (error && error.stack ? error.stack : error) + '\n');
  process.exitCode = 1;
});
