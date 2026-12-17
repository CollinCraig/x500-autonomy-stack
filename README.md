# X500 V2 Onboard Autonomy Stack and iPad Field Console

[![CI](https://github.com/CollinCraig/x500-autonomy-stack/actions/workflows/ci.yml/badge.svg)](https://github.com/CollinCraig/x500-autonomy-stack/actions/workflows/ci.yml)

Companion-computer autonomy for a Holybro X500 V2 quadcopter, so far run only
in simulation. It is written for a Raspberry Pi 5 on TELEM2 of a Pixhawk 6C
(ArduCopter): the Pi watches the ground through a downward global shutter
camera, plans, and sends setpoints in GUIDED mode. The same Pi serves an
offline web console for an iPad: live video, a map with tap-to-fly, a mission
planner, a parameter inspector and a flight log viewer. No internet needed in
the field.

![X500 autonomy stack overview: safety envelope and SITL scenarios](docs/assets/x500-autonomy-preview.png)

## Status

The airframe is unflown. Everything below ran in simulation, on a software
model or in a browser, not on the X500 V2. The carrier PCBs are not powered on
yet and hardware bring-up is pending.

| What | Where it has run |
| --- | --- |
| Controllers, safety envelope, MAVLink link, EKF source switching | Live ArduCopter SITL, one recorded run |
| Missions, GoTo, parameter read and guarded write | Live ArduCopter SITL |
| Console server and HTTP/WebSocket API | API tests and a real server process on the bench vehicle |
| Console pages | Headless Chromium at iPad size, driven by script hooks. Not yet on an iPad |
| Vision pipeline | SITL, on a synthetic camera rendered from simulator truth |
| Pi 5 camera, Hailo-8 detector, deploy files, parameter overlay | Written for the airframe, not yet run on it |
| Latency harness | Offline mode, plus a protocol check against real mavguard-rs on a PC. No hardware latency measured |
| Flight on the X500 V2 | Not flown |

"Bench vehicle" in this repo means the built-in kinematic model
(`--demo-sim`), not hardware on a bench. The full per-layer table is in
[docs/REFERENCE.md](docs/REFERENCE.md#status).

## What it does

Three autonomous manoeuvres, so far exercised in SITL only:

1. **Safe landing zone landing.** Picks a clear, flat pad from the camera and
   the rangefinder and commands the descent. If a hazard shows up on the pad,
   it aborts, climbs, replans to an offset pad and lands there.
2. **GPS-denied return.** Switches the EKF from GPS (source set 1) to optical
   flow and lidar (source set 2), commands the way home on flow dead reckoning
   at low altitude, searches for the home pad visually and lands on it. If no
   pad lock comes within the search timeout, it lands on the flow estimate
   instead.
3. **Tap-to-inspect orbit.** Tap a point in the video. The companion commands
   a nose-in orbit around it and saves eight tagged frames, one every 45
   degrees.

And a four-tab ground station for the everyday work around those flights:

- **FLY:** video with overlays, a flight display, a map with the geofence and
  mission route, and a "Fly Here" tap that checks the fence and altitude
  limits before anything is sent.
- **PLAN:** a mission editor with survey grids, validation, time and battery
  estimates, upload with readback, and QGC WPL import and export.
- **SYSTEM:** preflight checklist, the full parameter table with a diff
  against the airframe overlay, guarded writes, RC channels and the offline
  tile cache.
- **LOGS:** recorded sessions and DataFlash logs with a health report, time
  series and a track replay.

![FLY tab of the field console](docs/v2-tab-fly.png)

*FLY tab at 1180 x 820 (iPad landscape), captured from the bench vehicle in
headless Chromium. Not a flight, and not an iPad. The other three tabs are in
[the reference](docs/REFERENCE.md#field-console).*

## How it works

```mermaid
flowchart LR
    FC["Pixhawk 6C<br/>ArduCopter, EKF3"] <-->|"TELEM2, MAVLink 2"| ROUTER["mavlink-router"]
    ROUTER <--> LINK["mavlink_client"]
    CAM["OV9281 camera"] --> DET["detector<br/>Hailo-8 or OpenCV"] --> ORCH
    LINK --> ORCH["orchestrator<br/>20 Hz loop"]
    ORCH --> CTRL["controllers"] --> SAFE["safety envelope"] -->|"setpoints"| LINK
    ORCH --> WEB["console server :8080"] <-->|"Wi-Fi"| IPAD["iPad"]
```

One loop tick, in order: drain telemetry and step the mission and parameter
transfers, take operator commands, evaluate the safety envelope and act on it,
capture and process a camera frame when one is due, step the active
controller, send its filtered setpoint, then record events and publish a
snapshot to the console.

Controllers never touch the link. They return a setpoint plus requested
actions, and the envelope decides what reaches the autopilot. Mission
transfers and parameter reads and writes are state machines on the same loop,
so one thread owns the link and a transfer can't interleave with a setpoint.
Missions fly in the autopilot's AUTO mode. The companion uploads, reads back,
starts and supervises them.

Wiring, adapters and fallbacks, and the full architecture diagram are in
[docs/REFERENCE.md](docs/REFERENCE.md#architecture).

## Safety guarantees

The pilot's transmitter always wins. The envelope rules, in priority order:

1. **Heartbeat watchdog.** A silent link disengages autonomy.
2. **Pilot override.** Any flight mode the companion didn't request latches
   `YIELDED_TO_PILOT`. Setpoints stop and stay stopped until the vehicle is
   back in GUIDED and the operator taps RE-ENGAGE. The companion never
   switches back to GUIDED by itself.
3. **Battery.** Low voltage commands RTL, critical voltage commands LAND.
4. **Geofence.** 50 m around home. Leaving it commands RTL.
5. **Altitude.** 0.8 m floor, 30 m ceiling. Climbing more than 2 m past the
   ceiling stops the active manoeuvre with a HOLD.

The companion acts on the battery and the fence only while it is engaged:
flying a manoeuvre, or holding, returning or supervising a mission it started.
Once the pilot has taken over, while idle, or after a link loss (unless a
previously issued unconfirmed RTL/LAND request is still pending and retries or
escalates to LAND after heartbeat recovery), it commands nothing and the
autopilot's own failsafes cover the battery and the fence. When the EKF is not
on GPS or there is no 3D GPS fix, RTL can't navigate home, so the companion
commands LAND instead.

Limits work in two layers. GoTo targets and mission items past 48 m (the fence
less a 2 m margin, loiter radius included) are refused before anything is sent,
never moved; the 0.8 to 30 m altitude band is enforced on GoTo targets and on
TAKEOFF, WAYPOINT and both LOITER mission commands (LAND and RTL validate at
0 m, and ROI items are exempt from both checks since the camera may look
outside the fence without the vehicle flying there). Every controller setpoint
is then clamped into the same 48 m radius and 0.8 to 30 m band, along with
speed and climb rate limits.

The companion also guards its own faults. Each tick runs the safety envelope
before it captures a camera frame, so that tick's RTL or LAND request goes out
first. Capture is synchronous, though: a camera driver that blocks stalls the
loop, and the next safety check waits until it returns. Three camera faults in
a row (an exception, or a frame that is due and does not come) stop a visual
manoeuvre with a HOLD. That covers a failing camera, not a pad that can't be
found: the GPS-denied return searches for the home pad and, with no lock after
20 s by default, descends on the optical flow estimate, carrying its drift
into the landing. Safety RTL and LAND are resent until the vehicle reports
them, with a LAND fallback. NaN and infinity never pass the envelope, and a
stale position blocks setpoints, arm and takeoff. The autopilot's own fence
and failsafes stay enabled underneath.

The console is treated as a control interface, not a status page. It binds to
`127.0.0.1` unless `--host` says otherwise, and every route except the static
shell needs the console token. Cross-origin requests and DNS rebinding are
refused, and failsafe, fence and arming parameters are read-only from the
console apart from a few tuning values. Details:
[fault handling](docs/REFERENCE.md#safety-and-fault-handling) and
[security model](docs/REFERENCE.md#security-model).

## Quickstart

Requires Python 3.10 or later.

```
python -m venv .venv
. .venv/bin/activate
pip install -e ".[dev]"
```

Run the console against the built-in bench vehicle. No hardware needed:

```
x500-console --demo-sim --demo-log
```

Open the URL it prints (`http://localhost:8080/?token=...`). The bench vehicle
takes off and every control works against it: missions in AUTO, GoTo,
parameter reads and writes. `--demo-log` writes one synthetic flight session
for the LOGS tab. The bench vehicle is a kinematic model for previews and fast
tests, not a flight dynamics model.

Run the tests:

```
pytest                                     # unit and API suite
pytest tests/smoke -m smoke                # starts the real console server process
python scripts/audit_repo.py               # publication audit
```

Run the live SITL suite (build SITL from an ArduPilot checkout first). Each
test starts its own simulator and stops it when the test ends:

```
export ARDUPILOT_HOME=/path/to/ardupilot
pytest tests/sitl -m sitl                  # live end-to-end suite
```

To fly SITL manually, start a simulator in one terminal and leave it running,
then connect the console to it from a second terminal:

```
$ARDUPILOT_HOME/build/sitl/bin/arducopter --model x --speedup 1 -w \
    --defaults $ARDUPILOT_HOME/Tools/autotest/default_params/copter.parm,params/sitl_x500_autonomy.parm \
    --home -35.363261,149.165230,584,0

x500-console --connect tcp:127.0.0.1:5760 --sitl
```

On the Pi 5, follow [`deploy/pi5-field-setup.md`](deploy/pi5-field-setup.md).
The systemd service runs:

```
x500-console --connect udpin:127.0.0.1:14551 \
    --host 0.0.0.0 --port 8080 \
    --token-file /var/lib/x500/console-token \
    --camera auto --detector auto \
    --battery lipo
```

It binds every interface so the iPad can reach it on the field network. The
token file is created on first start (mode 0600) and kept across restarts.
Read it once with `sudo cat /var/lib/x500/console-token`.

All console options, the screenshot script, the SITL launch line and the
latency harness commands are in [docs/REFERENCE.md](docs/REFERENCE.md#quickstart).

## Verification

**Live ArduCopter SITL.** One recorded run on 2026-12-08 (ArduCopter
V4.8.0-dev, stock quad-X frame at real time speed, not a tuned X500 V2 model)
covered the hazard abort on the landing pad, the GPS-kill flow return, the
orbit, an RC override mid-orbit, a mission in AUTO, GoTo targets outside the
fence and guarded parameter writes. All passed. The camera in that run is
synthetic, rendered from simulator truth, so it says nothing about the
detector on real imagery. The measured results are in
[docs/RESULTS.md](docs/RESULTS.md) and
[`docs/sitl-verification-summary.json`](docs/sitl-verification-summary.json).

That SITL run predates the latency harness (2026-12-14) and the control loop
and console hardening of 2026-12-16. Those changes are covered by the unit
suite and have not been re-run in SITL yet.

**Unit and API suite.** `pytest` runs the scenarios on the bench vehicle
with a stepped clock. It tests the logic, not flight behaviour. On Windows a
few tests are skipped because they need a POSIX shell or the real binlog-rs
tool. Counts per run are in [docs/RESULTS.md](docs/RESULTS.md).

**Not verified yet:** any flight; the OV9281 and Hailo-8 on the Pi 5; the
detector on real imagery; the deploy files and parameter overlays on real
hardware; the console on an iPad with real touch input; any hardware latency.
The full list, per-test tables and known limitations are in
[docs/REFERENCE.md](docs/REFERENCE.md#verification).

## Reference

[docs/REFERENCE.md](docs/REFERENCE.md) has everything this page leaves out:

- [Hardware interface](docs/REFERENCE.md#hardware-interface): every port, baud rate and adapter fallback
- [Field console](docs/REFERENCE.md#field-console): all four tabs, offline maps, battery profiles
- [API](docs/REFERENCE.md#api) and the OpenAPI contract in [`docs/ipad-api-schema.json`](docs/ipad-api-schema.json)
- [Security model](docs/REFERENCE.md#security-model)
- [Vision-to-safety latency harness](docs/REFERENCE.md#vision-to-safety-latency-harness): stages, exit codes, example output
- [Verification](docs/REFERENCE.md#verification): every SITL table, what SITL can't show, known limitations
- [Results](docs/RESULTS.md): headline SITL numbers and test suite counts
- [Safety and fault handling](docs/REFERENCE.md#safety-and-fault-handling)
- [Repository layout](docs/REFERENCE.md#repository-layout)

Related: [mavguard-rs](https://github.com/CollinCraig/mavguard-rs), the MAVLink
safety supervisor the latency harness runs through in bench mode.

## Before you fly

This software commands a real aircraft. Before any flight with autonomy
engaged, complete the manual maiden sequence, pass the optical flow log check,
fly in an open area and keep a pilot on the transmitter.

## License

MIT. See [LICENSE](LICENSE).
