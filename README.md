# X500 V2 Onboard Autonomy Stack and iPad Field Console

[![CI](https://github.com/CollinCraig/x500-autonomy-stack/actions/workflows/ci.yml/badge.svg)](https://github.com/CollinCraig/x500-autonomy-stack/actions/workflows/ci.yml)

Companion-computer autonomy for a Holybro X500 V2 quadcopter. A Raspberry Pi 5
on TELEM2 of a Pixhawk 6C (ArduCopter) watches the ground through a downward
global shutter camera, plans, and flies the vehicle in GUIDED mode. The same Pi
serves an offline web console for an iPad: live video, a map with tap-to-fly, a
mission planner, a parameter inspector and a flight log viewer. No internet
needed in the field.

![X500 autonomy stack overview: safety envelope and SITL results](docs/assets/x500-autonomy-preview.png)

## Status

The airframe has not flown yet. The carrier PCBs are in transit and hardware
bring-up is pending.

| What | Where it has run |
| --- | --- |
| Controllers, safety envelope, MAVLink link, EKF source switching | Live ArduCopter SITL, 10 of 10 tests passed |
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

Three autonomous manoeuvres:

1. **Safe landing zone landing.** Picks a clear, flat pad from the camera and
   the rangefinder and descends. If a hazard shows up on the pad, it aborts,
   climbs, replans to an offset pad and lands there.
2. **GPS-denied return.** Switches the EKF from GPS (source set 1) to optical
   flow and lidar (source set 2), flies home on flow dead reckoning at low
   altitude, finds the home pad visually and lands on it.
3. **Tap-to-inspect orbit.** Tap a point in the video. The vehicle flies a
   nose-in orbit around it and saves eight tagged frames, one every 45 degrees.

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

One loop tick, in order: drain telemetry, run perception on the newest frame,
evaluate the safety envelope, step the active controller, send its filtered
setpoint, record events and publish a snapshot to the console.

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
3. **Battery.** Low voltage commands RTL, critical voltage commands a landing.
4. **Geofence.** 50 m around home. Leaving it commands RTL. GoTo targets and
   mission items past 48 m are refused before anything is sent.
5. **Altitude.** Targets are clamped to 0.8 to 30 m. Targets outside that band
   are refused.

The companion also guards its own faults. Safety checks run before the camera
is read, so a stuck camera can't delay an RTL. Three camera faults in a row
stop a visual manoeuvre with a HOLD, so a visual landing never descends blind.
Safety RTL and LAND are resent until the vehicle reports them, with a LAND
fallback. NaN and infinity never pass the envelope, and a stale position
blocks setpoints, arm and takeoff. The autopilot's own fence and failsafes
stay enabled underneath.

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

Fly it in ArduCopter SITL (build SITL from an ArduPilot checkout first):

```
export ARDUPILOT_HOME=/path/to/ardupilot
pytest tests/sitl -m sitl                  # live end-to-end suite
x500-console --connect tcp:127.0.0.1:5760 --sitl
```

On the Pi 5, follow [`deploy/pi5-field-setup.md`](deploy/pi5-field-setup.md).
The service runs:

```
x500-console --connect udpin:127.0.0.1:14551 --camera auto --detector auto
```

All console options, the screenshot script, the SITL launch line and the
latency harness commands are in [docs/REFERENCE.md](docs/REFERENCE.md#quickstart).

## Verification

**Live ArduCopter SITL: 10 of 10 passed.** One run on 2026-12-08, ArduCopter
V4.8.0-dev, stock quad-X frame at real time speed, synthetic camera. Every
number was measured on the wire or from simulator truth and written to
[`docs/sitl-verification-summary.json`](docs/sitl-verification-summary.json).

| Test | Headline result |
| --- | --- |
| Hazard on the landing pad | Abort 0.16 s after injection (0.22 s when only the camera sees it), relanded 0.02 m from the new pad |
| GPS kill, flow return | 20.76 m home with no GPS fix, 0.06 m touchdown error, 39.8 s kill to touchdown |
| Tap-to-inspect orbit | 4.00 m commanded, 4.22 m mean, 8 of 8 frames with the target in view |
| RC override mid-orbit | Yielded 0.225 s after the switch flip, 0 setpoints in the next 10 s |
| Mission upload and AUTO | 8 items, readback identical, landed 0.01 m from home |
| GoTo outside the fence | 4 bad targets refused, 0 setpoints sent |
| Guarded parameter write | Safe write confirmed by readback, protected and armed writes refused with 0 `PARAM_SET` |

That SITL run predates the latency harness (2026-12-14) and the control loop
and console hardening of 2026-12-16. Those changes are covered by the unit
suite and have not been re-run in SITL yet.

**Unit and API suite: 1,507 passed, 13 skipped** on 2026-12-16 (Windows,
Python 3.12). Twelve skips use a shell-script stand-in for binlog-rs that only
runs on POSIX, and one needs the real binlog-rs tool. Scenarios run on the
bench vehicle with a stepped clock. They test the logic, not flight behaviour.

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
