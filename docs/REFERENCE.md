# X500 autonomy stack: reference

The detailed reference behind the [README](../README.md): architecture, hardware
wiring, every console tab and API route, the security model, the latency
harness, the full verification record and the fault handling of the control
loop. Nothing here has flown on the X500 V2 yet. Each section says what was
verified and where.

- [Status](#status)
- [Architecture](#architecture)
- [Hardware interface](#hardware-interface)
- [Field console](#field-console) ([API](#api), [Security model](#security-model))
- [Vision-to-safety latency harness](#vision-to-safety-latency-harness)
- [Quickstart details](#quickstart) (options, tests, screenshots, SITL, Pi 5)
- [Verification](#verification)
- [Repository layout](#repository-layout)
- [Safety and fault handling](#safety-and-fault-handling)

## Status

| Layer | State |
| --- | --- |
| Controllers, safety envelope, MAVLink link, EKF source switching | Verified in live ArduCopter SITL (numbers below) |
| Mission upload, readback and AUTO supervision, GoTo, parameter read and guarded write | Verified in live ArduCopter SITL (numbers below) |
| Field console server and HTTP and WebSocket API | Verified by API tests and by a real server process on the bench vehicle |
| Console pages (FLY, PLAN, SYSTEM, LOGS) | Rendered in headless Chromium through script hooks. Touch gestures and forms not yet exercised in a browser, not yet run on an iPad |
| Flight log reader | Built-in DataFlash reader and the binlog-rs adapter unit tested on synthetic logs. Not yet run on a log from the airframe or with the real binlog-rs tool |
| Battery profiles | Nominal planning values, not measured on either pack |
| Vision pipeline (OpenCV detector, SLZ fusion, home pad tracker) | Verified in SITL on a synthetic camera rendered from simulator truth |
| `PiCameraOV9281Source` (picamera2) | Hardware adapter, not yet run on the Pi 5 |
| `HailoDetectorAdapter` (HailoRT) | Decoders unit tested on synthetic tensors, device path not yet run on a Hailo-8 |
| Parameter overlay, mavlink-router and systemd files, Pi 5 setup guide | Written for the airframe, not yet executed on it |
| Latency harness `x500-latency --mode offline` | Verified by the unit suite and CI. Deterministic on a virtual clock: its latencies come from a seeded model and are not measurements |
| Latency harness `x500-latency --mode bench` (OV9281, Hailo-8, mavguard-rs, Pixhawk 6C) | Protocol checked against a real mavguard-rs process on a development PC with a stand-in autopilot. Not yet run on the Pi 5. No hardware latency has been measured |
| Flight on the X500 V2 | Not flown |

Nothing in this repository has flown on the real airframe yet. See
[Verification](#verification) for exactly what was measured and where.

## Architecture

```mermaid
flowchart LR
    subgraph FC["Pixhawk 6C, ArduCopter"]
        EKF["EKF3<br/>SRC1 GPS, SRC2 flow and lidar"]
        MODES["GUIDED, LAND, RTL<br/>fence and failsafes"]
    end
    GPS["M10 GPS"] -->|"GPS1 / SERIAL3"| EKF
    MTF["MTF-01P flow and lidar"] -->|"GPS2 / SERIAL4"| EKF
    RC["ELRS receiver"] -->|"TELEM3 / SERIAL5"| MODES

    subgraph PI["Raspberry Pi 5 companion"]
        ROUTER["mavlink-router<br/>/dev/ttyAMA0 at 921600"]
        LINK["mavlink_client<br/>telemetry"]
        CAM["camera<br/>OV9281 source"]
        DET["detector<br/>Hailo-8 or OpenCV"]
        FUSION["slz_fusion, home_pad"]
        CTRL["controllers<br/>SLZ landing, GPS-denied return, orbit"]
        SAFE["safety envelope"]
        ORCH["orchestrator<br/>20 Hz loop"]
        GCS["mission protocol, GoTo<br/>parameter inspector, preflight"]
        REC["recorder<br/>events, telemetry, summary card"]
        WEB["console server<br/>HTTP, WebSocket, MJPEG on 8080"]
    end

    FC <-->|"TELEM2 / SERIAL2, MAVLink 2"| ROUTER
    ROUTER <-->|"UDP 14551"| LINK
    LINK --> ORCH
    CAM --> DET --> FUSION --> ORCH
    ORCH --> CTRL --> SAFE -->|"position, velocity, yaw setpoints"| LINK
    ORCH <--> GCS
    ORCH --> REC
    ORCH --> WEB
    WEB <-->|"Wi-Fi, no internet needed"| IPAD["iPad field console"]
```

One loop tick, in order: drain telemetry and step the mission and parameter
transfers, yield if the pilot has changed the flight mode, take operator
commands, evaluate the safety envelope and act on it,
capture and process a camera frame when one is due, step the active
controller, send its filtered setpoint, then record events and publish a
snapshot to the console. Camera capture is synchronous, so a capture that
blocks delays the rest of that tick and every tick after it. Controllers
never touch the link. They return a setpoint plus requested actions, and the
envelope decides what reaches the autopilot.

The ground station functions run on the same loop. Mission transfers and
parameter reads and writes are state machines that the loop steps, so one
thread owns the link and a transfer cannot interleave with a setpoint. An HTTP
request waits for its transfer to finish, and only one transfer runs at a
time. While a transfer is in progress the loop runs faster than 20 Hz.

A mission flies in the autopilot's AUTO mode, not on companion setpoints. The
companion uploads it, reads it back, starts it and then supervises it: it
follows `MISSION_CURRENT`, records the items, and HOLD (or GUIDED selected on
the console) takes the vehicle back to GUIDED and stops it. A flight mode the
companion did not ask for during a mission is a pilot override, as in any other
manoeuvre. AUTO that somebody else started is not supervised.

Safety envelope rules, in priority order:

1. Heartbeat watchdog: a silent link disengages autonomy.
2. Pilot override: a flight mode the companion did not request latches
   `YIELDED_TO_PILOT`. Setpoints stop and stay stopped until the vehicle is
   back in GUIDED and the operator taps RE-ENGAGE. A command still queued
   when the pilot's switch arrives is refused.
3. Battery (4S): low voltage commands RTL, critical voltage commands LAND.
   The two voltages come from the selected battery profile. Fresh reports
   have to stay below them for 3 s (low) or 1 s (critical).
4. Geofence: 50 m radius around home. Leaving it commands RTL.
5. Altitude: a 0.8 m floor and a 30 m ceiling. Climbing more than 2 m past
   the ceiling stops the active manoeuvre with a HOLD. A mission is stopped by
   requesting GUIDED, and if that is refused or not reported within 3 s, by
   RTL or LAND. Only a GUIDED report that arrives after the stop has settled
   counts, not one from before AUTO took effect.

The companion acts on the battery and the fence only while it is engaged:
flying a manoeuvre, or holding, returning or supervising a mission it started.
Once the pilot has taken over (`YIELDED_TO_PILOT`), while idle, or after a link
loss (unless a previously issued unconfirmed RTL/LAND request is still pending
and retries or escalates to LAND after heartbeat recovery), the envelope
commands nothing and the autopilot's own failsafes cover the battery and the
fence. An RTL needs GPS to navigate home, so when the EKF is not on source set
1 or no 3D GPS fix was reported in the last 3 s, the companion commands LAND in
its place.

Limits are applied in two layers:

- **Refused.** GoTo targets and mission items beyond 48 m from home (the
  50 m radius less a 2 m margin; a loiter circle counts its radius, and a
  LAND item with a position counts that position) are refused before anything
  is sent, never moved to a different destination. The 0.8 to 30 m altitude
  band is enforced on GoTo targets and on TAKEOFF, WAYPOINT and both LOITER
  mission commands (LAND and RTL validate at 0 m). ROI items are exempt from
  both checks: the camera may look at a point outside the fence because the
  vehicle does not fly there.
- **Clamped.** Every controller setpoint is clamped into the same 48 m
  radius and 0.8 to 30 m band, and to the speed, climb and descent limits,
  as a second layer behind the controllers. A velocity, alone or as the
  feed-forward of a position target, loses any component that would push the
  vehicle out of the envelope. A global target is replaced by a stop while
  home is not known, because it cannot be checked.

The autopilot's own fence and failsafes stay enabled underneath.

## Hardware interface

| Link | Autopilot side | Companion or sensor side |
| --- | --- | --- |
| Companion MAVLink | TELEM2 (SERIAL2), MAVLink 2, 921600, no flow control | Pi 5 UART0 on GPIO14/15, `/dev/ttyAMA0`, carrier J3, mavlink-router to UDP |
| Optical flow and lidar | GPS2 (SERIAL4), MAVLink 1, 115200 | MicoAir MTF-01P, carrier J5 shunts 3-5 and 4-6, J6 lead |
| GPS and compass | GPS1 (SERIAL3) | M10 GPS |
| RC | TELEM3 (SERIAL5), CRSF | ELRS base profile: CH5 arm, CH6 modes (position 5 RTL, 6 Land), **CH7 MOTOR STOP** (`RC7_OPTION,31`, high stops motors immediately), CH8 EKF source. Verify actual mapping disarmed with props off. |
| Remote ID | CAN1 | DroneCAN module |
| Power | PM02 V3 | 4S pack |
| Camera | none | OV9281 mono global shutter, 110 degree lens, CSI on the Pi 5 |
| Inference | none | AI HAT+ (Hailo-8 or Hailo-8L) on the Pi 5 PCIe port |

The MTF-01P is wired straight to the autopilot so the EKF fuses flow against
its own gyro and arming does not depend on the Pi. The companion reads the
sensor's `DISTANCE_SENSOR` and `OPTICAL_FLOW` messages back over TELEM2.

Software adapters and their fallbacks:

| Interface | Hardware path | Fallback used in SITL and on the bench |
| --- | --- | --- |
| Camera | `PiCameraOV9281Source` (picamera2, 1280 x 800 mono) | `SyntheticOV9281Camera` rendered from the vehicle pose |
| Detector | `HailoDetectorAdapter` (HEF with NMS or mask output) | `OpenCVHazardDetector`, also used when HailoRT or the HEF is missing |
| Vehicle link | pymavlink over UDP from mavlink-router | TCP to ArduCopter SITL, or the in-process bench vehicle |

Autopilot parameters for the airframe are in
[`params/x500_autonomy_ek3_src2.param`](../params/x500_autonomy_ek3_src2.param),
the SITL mirror is [`params/sitl_x500_autonomy.parm`](../params/sitl_x500_autonomy.parm),
and the Pi 5 bring-up is in [`deploy/pi5-field-setup.md`](../deploy/pi5-field-setup.md).

## Field console

A FastAPI server on port 8080 serves a single-page console built for an iPad
held in the field: dark, high contrast, large touch targets, no external
requests. Every asset comes from the Pi, including the map tiles, so it works
on an isolated Wi-Fi link with no internet. The page has four tabs. The top
bar with the link, flight mode, armed state, autonomy state and the `HOLD`
button stays visible on all of them, and so does the telemetry strip (battery,
GPS, navigation source, rangefinder height, ground speed, altitude, heading,
distance from home).

The four screenshots below were captured at 1180 x 820 from the bench vehicle
by [`scripts/capture_screenshots.cjs`](../scripts/capture_screenshots.cjs).

### FLY

![FLY tab](v2-tab-fly.png)

- **Live video** from the downward camera (MJPEG) with overlays: clear landing
  patches, hazard boxes, the chosen pad, the home pad lock and the orbit
  target. A flight display (attitude, speed, altitude, heading) can be
  switched on over it.
- **Map** with the vehicle, a breadcrumb trail, home, the geofence circle and
  the uploaded mission route. A tap opens a "Fly Here" card with the distance
  from home, a height and a speed. The target is checked against the usable
  geofence radius and the altitude limits before anything is sent, and a
  refused target shows the reason.
- **Slide-to-confirm** for everything that moves the vehicle or changes its
  state: arm, takeoff, start mission, `SAFE LAND`, `GPS-KILL TEST`, RTL.
  `TAP-TO-ORBIT` and `HOLD` stay one tap. `INJECT HAZARD ABORT` is offered
  only when a simulated world is attached.
- **Flight mode selector** for GUIDED, LOITER, ALT_HOLD, POSHOLD, BRAKE, LAND
  and RTL. Selecting a mode other than GUIDED ends the current manoeuvre.
- **Timeline** of every state change and event, and a **Post-Flight Summary
  Card** that opens on disarm with the measured numbers of the flight.
- **Pilot override banner:** when the transmitter takes over, the console
  shows `YIELDED TO PILOT` and offers RE-ENGAGE only once GUIDED is selected
  again.

The video overlays during a hazard abort, as the first release of the console
drew them: [`docs/console-hazard-abort.png`](console-hazard-abort.png).

### PLAN

![PLAN tab](v2-tab-plan.png)

- **Mission items:** TAKEOFF, WAYPOINT, LOITER_TIME, LOITER_TURNS, ROI,
  DO_CHANGE_SPEED, RTL and LAND. Tap the map to add waypoints, drag a marker
  to move it, reorder and delete in the list, edit the fields of the selected
  item.
- **Survey grid:** lawnmower transects over a polygon tapped on the map or
  over a default test box around home, with spacing, direction and height.
- **Validation** on every change: each change is checked against the applicable
  geofence, altitude and mission structure rules. A LOITER_TURNS without a
  radius counts as the autopilot's default 10 m circle, in the fence check and in
  the estimates. The bottom bar shows the item count, the path length, and a
  flight time and battery use estimate for each battery profile.
- **Upload** validates again on the server, writes the mission to the
  autopilot and reads it back. A mission that does not validate is never
  sent. **Download** reads the vehicle's mission into the editor. Altitudes
  above sea level are converted to heights above home, and converted and
  checked again when home moves. The companion's own home counts for that, not
  the one the vehicle or a file stores with the mission. A pending or running
  mission that a moved home makes invalid is stopped like any other safety stop. An altitude in another frame (terrain) is
  shown as `CMD_<id>` and does not validate. After an upload, `VERIFIED`
  means that the readback matches what was sent and passes the same limits by
  itself, both at the current home. A moved home repeats the comparison, and
  without a home nothing is `VERIFIED`. The limits are exact for a plan and for
  an imported file. Only values read back from the vehicle are allowed the
  rounding of the wire format (1 mm in height, 1 cm in position). After a download there is nothing to compare with: `VERIFIED` then
  means only that the mission read from the vehicle passes those limits. An
  item the autopilot returns as a legacy float `MISSION_ITEM` is compared with a
  wider tolerance (2e-5 degrees) and checked at the coordinates received, so a
  waypoint within about 1 m of the fence limit can be refused then. One
  mission operation runs at a time, its readback included.
- **Import and export** of QGC WPL 110 files.
- **Start mission** is a slide. Switching to AUTO executes whatever mission is
  currently onboard the autopilot. Before commanding AUTO, the server checks
  the mission the console last uploaded or downloaded as cached on the Pi. A
  transfer that starts to change the vehicle's mission empties that cache
  until it succeeds, and what the vehicle returned is what gets cached. Start
  is refused when there is no cached mission, when that cached mission does
  not validate, when the vehicle has since reported a different item count, or
  when the vehicle is on the ground and the first item is not TAKEOFF. The
  console also blocks Start when its editor comparison detects unsaved
  differences against that cached mission; note that the comparison checks
  command, coordinates and altitude on the loaded snapshot rather than loiter
  radius, turns, speed, timing or truncated snapshots. The server does not
  require the upload readback to have matched: the status line shows VERIFIED
  or NOT VERIFIED, and checking it is the operator's job.

### SYSTEM

![SYSTEM tab](v2-tab-system.png)

- **Preflight checklist:** MAVLink link, EKF, GPS, optical flow and lidar,
  battery against the selected profile, geofence and the pilot yield latch.
  The checklist is a display. It does not block a command.
- **Parameter inspector:** the full table read from the autopilot, searchable,
  with the expected value from the airframe overlay and the battery profile
  next to each live value and a "differences only" view.
- **Guarded writes:** a parameter can be written only while disarmed. Frame,
  arming, failsafe, fence, EKF enable and system identity parameters are on a
  blocklist and cannot be written from the console at all. Values are range
  checked, and a write counts only when the autopilot reports the new value
  back.
- **Battery profile** selector (locked while armed), **RC channels** with the
  flight mode switch position, the **status text console** with the
  autopilot's messages, and the **offline tile cache** with a prefetch form.

### LOGS

![LOGS tab](v2-tab-logs.png)

- **Log list:** sessions recorded by the companion and ArduPilot DataFlash
  `.bin` logs from the folders given with `--logs-dir`.
- **Health report:** duration, maximum height, distance, vibration, battery
  minimum and sag, EKF peak and landing error, each with PASS, WARN or FAIL.
  The thresholds are screening values for a quick look after a flight, not
  airworthiness criteria.
- **Time series** of altitude, battery voltage, EKF variance and vibration,
  and a **replay** of the track on the map with a scrubber.
- DataFlash logs are read with the binlog-rs command line tool when
  `--binlog`, `X500_BINLOG_RS` or the `PATH` provides it, and with the
  built-in reader (pymavlink) otherwise. The report says which one was used.
  The list shows a DataFlash verdict only once the log has been opened with the
  battery profile that is selected now.

### Offline map

A tile request is answered from the on-disk cache when a raster tile is there
and otherwise with a tile the server draws itself: a dark grid with latitude
and longitude labels and a scale bar, which is enough to fly a small site by
coordinates. Imagery only enters the cache when the operator asks for it: a
prefetch of a bounding box from the tile URL template configured with
`--tile-upstream` (or `X500_TILE_UPSTREAM`), done once before going to the
field. A tile that is cut off (shorter than its `Content-Length`) or sent
compressed counts as failed and is not cached. A prefetch request cannot name a
URL of its own. Without a template the
server never opens an outbound connection, and the browser never does.

### Battery profiles

Two 4S packs are described in
[`battery_profiles.py`](../src/x500_companion/battery_profiles.py): a Zeee LiPo
(`battery_zeee_lipo`, the default) and an Auline Li-ion
(`battery_auline_liion`). A profile sets the low and critical voltages of the
safety envelope, the values the parameter inspector expects, and the planning
figures behind the mission time estimate. Select it with `--battery lipo` or
`--battery liion`, or in the SYSTEM tab while disarmed. The matching autopilot
overlays are [`params/battery_zeee_lipo.param`](../params/battery_zeee_lipo.param)
and [`params/battery_auline_liion.param`](../params/battery_auline_liion.param),
generated by `scripts/make_battery_params.py`. Capacity, current and cruise
speed are nominal values. None of them has been measured on the airframe.

### API

| Area | Endpoints |
| --- | --- |
| State | `GET /api/state`, `GET /api/summary`, `GET /api/events`, `GET /api/health`, WebSocket `/ws` (state at 10 Hz, commands) |
| Video | `GET /video.mjpg`, `GET /api/frame.jpg` |
| Commands | `GET /api/commands`, `POST /api/command/{name}`, `POST /api/command/goto` |
| Mission | `GET /api/mission`, `POST /api/mission/validate`, `/upload`, `/download`, `/clear`, `/current`, `/start`, `/survey`, `/import`, `/export` |
| Parameters | `GET /api/params`, `POST /api/params/refresh`, `POST /api/params/set`, `PUT /api/params/{name}`, `GET /api/battery/profiles` |
| Map tiles | `GET /api/tiles/{z}/{x}/{y}`, `GET /api/tiles/status`, `POST /api/tiles/prefetch` |
| Logs | `GET /api/logs`, `GET /api/logs/{log_id}`, `POST /api/logs/demo` |

Commands are whitelisted and their parameters validated before they reach the
control loop. A request that fails validation gets an HTTP 4xx answer with
`ok: false`, a `code` and a `message`: a GoTo target outside the geofence is
400 `GEOFENCE`, a parameter write while armed is 409 `ARMED`, a protected
parameter is 403 `BLOCKED`. A command the vehicle state does not allow gets
200 with `ok: false` and the reason. A measured number that is not finite is
sent as `null`, and so is `vehicle.truth` when there is no simulator.

Every route except the static shell needs the console token (see
[Security model](#security-model)): send it as `Authorization: Bearer <token>`
or `X-X500-Token`, or open `/?token=<token>` once in the browser. A
state-changing request also needs `X-X500-CSRF: 1` and
`Content-Type: application/json`.

The complete contract is in
[`docs/ipad-api-schema.json`](ipad-api-schema.json): an OpenAPI 3.1
document of every route, the schema of the state snapshot, and the WebSocket
messages under `x-websocket`. It is generated from the running application by
`python scripts/export_api_schema.py`, and a unit test fails when the file and
the code disagree. The running server gives the route part of it at
`/api/openapi.json`.

### Security model

The console can arm the vehicle, change its flight mode and write
parameters, so it is treated as a control interface, not a status page.

- **Trust boundary.** Only a client that holds the console token is trusted.
  The field Wi-Fi is not: any device on it, and any web page open in a browser
  that can reach the Pi, is assumed hostile.
- **Bind address.** `x500-console` listens on `127.0.0.1` unless `--host`
  says otherwise. The systemd unit opens it to the field network with
  `--host 0.0.0.0`, together with a token file.
- **Token.** Every route except the static shell (CSS, JS, icons, manifest,
  service worker) needs the token, including `/ws`, `/video.mjpg` and the map
  tiles. It comes from `--token`, `X500_CONSOLE_TOKEN` or `--token-file`
  (created with a random token and mode 0600 if missing; the service uses
  `/var/lib/x500/console-token`). Without any of them a random token is
  generated at start. The start-up line prints the console URL with the
  token. Opening it once sets an `HttpOnly`, `SameSite=Strict` cookie and
  redirects to `/`, so the bundled console and the home screen app need
  nothing else; a page opened without it shows a sign-in form.
- **Cross-site requests.** An `Origin` that is not the console itself (same
  scheme, host and port as the request) is refused with 403, for HTTP and for
  the WebSocket handshake, so an `https` page cannot drive an `http` console
  on the same host or the reverse. The scheme is the one the server sees;
  `X-Forwarded-Proto` is only honoured from reverse proxies named with
  `--forwarded-allow-ips`. State-changing requests need
  `X-X500-CSRF: 1` and `Content-Type: application/json`, which a cross-site
  form or `text/plain` request cannot send without a CORS preflight, and the
  console answers none.
- **DNS rebinding.** The `Host` header must be an IP address, `localhost`,
  this machine's host name (also with `.local`), or a name given with
  `--allowed-host` or `X500_ALLOWED_HOSTS`. Anything else is refused with
  400.
- **Outbound requests.** The console only downloads map tiles from the
  template the operator configured at start; a request cannot name a URL.
- **Parameters.** Writes are refused while armed, and failsafe, fence,
  arming, RC, GPS, EKF, scripting and avoidance parameters are read-only from
  the console, except the few tuning values with a safe window
  (`FENCE_RADIUS`, `FENCE_ALT_MAX`, `FENCE_MARGIN`, `FS_EKF_THRESH`,
  `EK3_FLOW_DELAY`).
- **MAVLink.** Telemetry is accepted only from the autopilot the companion
  connected to (its system and component id). Heartbeats from a ground
  station or a second vehicle on the routed link cannot move the mode, the
  armed state or the link watchdog.

Plain HTTP sends the token in clear on the field network. Use `--tls-cert`
and `--tls-key` where that matters; the cookie is then marked `Secure`.

### Command answers and mavguard-rs

A command the console sends to the autopilot reads `ok: true` only when the
vehicle confirms it. ARM, TAKEOFF and a mode change other than RTL or LAND
wait up to 2 s for the `COMMAND_ACK`: `ACCEPTED` is a success, `DENIED`,
`FAILED` or any other result comes back as `ok: false` with code
`COMMAND_<RESULT>`, and no answer at all as `NO_ACK`. START MISSION answers
once the vehicle reports AUTO; a `DENIED` start ends the supervision at once,
without retries or an AUTO mode request. RTL and LAND keep their own follow-up
and alarm. The WebSocket answers each command on its own, so a HOLD sent
while ARM waits for its answer is not held up.

Behind [mavguard-rs](https://github.com/CollinCraig/mavguard-rs), the guard
answers a refused command with `COMMAND_ACK DENIED`, so ARM and START MISSION
come back as refusals even without further setup. With
`--mavguard-config` pointing at the TOML file the guard runs with (for example
`config/x500_v2.toml`), the console refuses up front, sends nothing, and
reports the guard's own reason code with `"blocked_by": "mavguard-rs"`:

| Action | Shipped policy | Answer |
| --- | --- | --- |
| ARM | `allow_arm = false` | `ok: false`, `arm_not_allowed`: arm with the RC switch |
| START MISSION | `MISSION_START` is permanently blocked | `ok: false`, `dangerous_command_blocked` |
| Mode change | only `allowed_modes` (LOITER, RTL, LAND, BRAKE) | `ok: false`, `mode_not_allowed` for GUIDED and the others |
| Mission upload, clear, set current | mission writes are never forwarded | HTTP 403, `message_not_allowed` |
| Parameter write | `allow_param_set = false` | HTTP 403, `param_set_disabled` (or `param_not_allowlisted`) |

`GET /api/health` carries the declared policy as `guard` (`null` without
`--mavguard-config`), so a ground station can tell which buttons can work.

### iPad installation

Add to Home Screen from Safari gives a full screen app. Browsers only register
a service worker in a secure context, so the offline shell cache needs HTTPS
(`--tls-cert`, `--tls-key`). Over plain HTTP the console still runs full
screen and loads everything from the Pi.

## Vision-to-safety latency harness

`x500-latency` runs the path from a camera frame to a guarded MAVLink decision
as one loop and times every stage of it:

```
frame source  ->  detector  ->  target policy  ->  guard boundary  ->  decision
 t_capture        t_infer       t_policy           t_mavguard_rtt
                  |------------------ t_process ----------------|
|------------------------------ t_total ------------------------|
```

| Stage | Bench mode on the Pi 5 | Offline mode |
| --- | --- | --- |
| Frame source | `PiCameraOV9281Source` (picamera2) | Seeded synthetic frames, or a replay of recorded frames (`--replay`) |
| Detector | `HailoDetectorAdapter` (HailoRT) | Threshold detector for the synthetic frames, recorded detections (`--detections`) or the OpenCV detector |
| Target policy | Best clear patch to a body-frame velocity setpoint, or a hold | The same code |
| Guard boundary | [mavguard-rs](https://github.com/CollinCraig/mavguard-rs) on `tcp:127.0.0.1:5770` with the Pixhawk 6C behind it | An in-process model with the same speed limits. It is not the Rust policy |
| Clock | Monotonic clock of the Pi | Virtual clock driven by a seeded latency model |

**The offline numbers are not measurements.** Offline mode exists so that CI
can check the pipeline logic and the instrumentation arithmetic bit for bit.
Its stage latencies are draws from a placeholder model in
[`pipeline/clock.py`](../src/x500_companion/pipeline/clock.py). They say nothing
about the Raspberry Pi 5, the Hailo-8, mavguard-rs or the Pixhawk 6C. Bench
mode has not been run on the hardware yet, so this repository contains no
hardware latency figure. Every report carries a `provenance` block, and its
`measured_on_hardware` field is true only when the host is a Raspberry Pi, the
frame source was the OV9281 through picamera2, the detector was the Hailo-8
through HailoRT and the guard link saw a mavguard-rs heartbeat with an
autopilot behind it.

### Commands

```
x500-latency selftest                 # known-answer checks of the harness, no hardware
x500-latency --mode offline           # deterministic run, the same numbers on every machine
x500-latency --mode offline --json    # the same report as one JSON document
```

Live run on the Raspberry Pi 5, vehicle on the bench, disarmed, propellers off:

```
x500-latency --mode bench --hef /path/to/model.hef --frames 1000 --json --out bench-latency.json
```

Before that command: mavguard-rs must be running and own the TELEM2 UART
(stop `mavlink-router` and the `x500-autonomy` service first, see
[`deploy/pi5-field-setup.md`](../deploy/pi5-field-setup.md) section 10). Bench
mode never falls back to a stand-in by itself. A missing camera, HailoRT,
HEF, guard or autopilot ends the run with its own exit status.

| Exit status | Meaning |
| --- | --- |
| 0 | Run complete, every check passed |
| 1 | A check failed: a `--budget STAGE=MS` p99 limit, `--max-dropped N`, or a selftest check |
| 2 | Usage error |
| 3 | Hardware unavailable: camera, HailoRT, Hailo device or HEF |
| 4 | Guard unavailable: no link, no autopilot heartbeat, or no mavguard heartbeat |
| 5 | Safety refusal: the autopilot reported armed at any time during the run, even if it is disarmed again |
| 6 | Run incomplete: the source stalled, the run was interrupted, or no frame was processed |

Useful options: `--fps`, `--frames`, `--duration`, `--seed`, `--histograms`
(text histograms per stage), `--budget total=50 --budget mavguard_rtt=5` and
`--max-dropped 0` to turn the run into a pass or fail gate, `--probe-only` to
send no setpoints in bench mode, `--connect-timeout` (above 0 and at most
600 s) for the wait for the autopilot heartbeat, and `--camera synthetic
--detector opencv` for a partial bench that exercises only the guard link. A partial bench is
labelled as one and never sets `measured_on_hardware`.

### What is measured

- **Per stage:** count, minimum, mean, p50, p95, p99 and maximum in
  milliseconds, plus a histogram with fixed bucket edges from 0.05 ms to 1 s.
  Percentiles use the nearest-rank method on the stored samples, so a
  reported p99 is a latency that was observed.
- **`t_capture`** includes waiting for the next sensor frame, so at a steady
  frame rate `t_total` approaches a multiple of the frame period.
  **`t_process`** is the work after the frame is in hand.
- **`t_mavguard_rtt`** in bench mode is a real round trip. After each
  setpoint the harness sends a read-only probe, `MAV_CMD_REQUEST_MESSAGE`,
  which mavguard-rs forwards to the autopilot in every supervisor state, and
  stops the clock on the `COMMAND_ACK`: companion, guard, serial link,
  autopilot and back.
- **Dropped frames** in four separate counts: frames the camera produced
  while the pipeline was busy (from sequence numbers offline, estimated from
  frame timestamps with picamera2), reads that returned no frame, guard round
  trips that timed out, and cycles whose `t_process` exceeded one frame
  period.

What the wire cannot show: mavguard-rs does not acknowledge setpoints. Its
verdict on each setpoint goes to its audit ring, not back to the sender. The
bench report therefore gives the probe result and the supervisor state from
the guard's heartbeat (`ACTIVE`, `YIELDED_TO_PILOT` and so on), and does not
claim a per-setpoint verdict. With the vehicle disarmed on the bench the guard
is expected to hold the setpoints back, which is the point of running it
there.

Bench mode refuses to start when the autopilot heartbeat shows the armed flag
and stops at once if it appears during the run.

### Example offline output

This is the text report of
`x500-latency --mode offline --fps 90 --guard-timeout-every 50`. The frame
rate is set high and every 50th guard reply is dropped on purpose so that the
drop counters and the tail of the histograms have something to show. The
numbers come from the seeded model and are the same on every machine.

```
x500-latency 2.0.0  mode=offline  clock=virtual

SYNTHETIC LATENCY MODEL, NOT A HARDWARE MEASUREMENT
Offline run on a virtual clock. Every latency is a draw from a seeded synthetic model. Not a measurement of the Raspberry Pi 5, the Hailo-8, mavguard-rs or the Pixhawk 6C.

  frame_source  synthetic  stand-in
  detector      mock       stand-in
  guard         model      stand-in

frames   processed 300 of 300 (frame_count_reached)
dropped  total 246: capture gaps 240 (sequence), empty reads 0, guard timeouts 6
         deadline misses 42 (t_process longer than one frame period)
actions  hold 34, track 266
verdicts allow 294, timeout 6
guard    ACTIVE 300

latency in milliseconds
stage               count        min       mean        p50        p95        p99        max
-------------------------------------------------------------------------------------------
t_capture             300      0.467      5.209      1.591     11.535     11.621     11.668
t_infer               300      8.015      9.252      9.033      9.936     21.211     21.964
t_policy              300      0.150      0.174      0.175      0.196      0.199      0.200
t_mavguard_rtt        294      0.903      1.262      1.177      1.483      7.072      7.329
t_process             300      9.179     15.663     10.428     11.375    271.384    272.122
t_total               300      9.795     20.872     12.297     22.536    272.843    282.713

status ok (exit 0)
```

The JSON report (`--json`, schema `x500.pipeline.latency/1`) holds the same
statistics with the histogram buckets, the `provenance` block, the run
configuration, the decision counts, the checks, the first five frames with
their stage times in nanoseconds, and two SHA-256 digests (decisions and, on
the virtual clock, timing) that make two runs comparable at a glance.

## Quickstart

Requires Python 3.10 or later.

```
python -m venv .venv
. .venv/bin/activate
pip install -e ".[dev]"
```

### Bench demo, no hardware

```
x500-console --demo-sim --demo-log
```

Open the URL it prints (`http://localhost:8080/?token=...`) in a browser. The
built-in bench vehicle takes off and every console control works against it: it
answers the mission and parameter protocols, flies an uploaded mission in AUTO
and accepts GoTo targets. `--demo-log` writes one synthetic flight session so
the LOGS tab has something to show. The bench vehicle is a kinematic model for
previewing the console and for fast unit tests. It is not a flight dynamics
model.

Options of the ground station:

| Option | Purpose |
| --- | --- |
| `--battery lipo` or `--battery liion` | Battery profile: failsafe voltages and planning figures |
| `--sessions-root DIR` | Folder of recorded sessions shown in the LOGS tab |
| `--logs-dir DIR` | Folder with DataFlash `.bin` logs for the LOGS tab, repeatable |
| `--binlog PATH` | binlog-rs command line tool for DataFlash logs |
| `--tile-cache DIR` | Offline map tile cache |
| `--tile-upstream TEMPLATE` | Tile URL template with `{z}`, `{x}`, `{y}` for prefetching. Without it no tile is ever fetched |
| `--demo-log` | Write a synthetic flight session at startup |
| `--host ADDRESS` | Bind address, default `127.0.0.1`. Use `0.0.0.0` on the field network |
| `--token TOKEN` / `--token-file PATH` | Console token, at least 16 characters, or the file that holds it (created if missing). Default: `X500_CONSOLE_TOKEN`, else a random token |
| `--allowed-host NAME` | Extra DNS name the console answers to, repeatable |

### Tests

```
pytest                                     # unit and API suite
pytest tests/smoke -m smoke                # starts the real console server process
x500-latency selftest                      # known-answer checks of the latency harness
x500-latency --mode offline                # deterministic pipeline run, synthetic latencies
python scripts/audit_repo.py               # publication audit
python scripts/export_api_schema.py --check    # docs/ipad-api-schema.json matches the code
python scripts/make_battery_params.py --check  # params/battery_*.param match the profiles
```

### Screenshots

The four tab screenshots are made by a Node script that drives a running
console through its script hooks. It needs a `node_modules` folder with
Playwright and its Chromium, and installs nothing itself:

```
export X500_CONSOLE_TOKEN=$(python3 -c "import secrets; print(secrets.token_urlsafe(24))")
x500-console --demo-sim --demo-log --host 127.0.0.1 --port 8080 &
NODE_PATH=/path/to/node_modules node scripts/capture_screenshots.cjs --out docs
```

### ArduCopter SITL

Build ArduCopter SITL from an ArduPilot checkout (`./waf configure --board
sitl` then `./waf copter`) and point `ARDUPILOT_HOME` at that checkout.

Run the live end-to-end suite. Each test starts its own simulator at real
time speed and flies a complete scenario:

```
export ARDUPILOT_HOME=/path/to/ardupilot
pytest tests/sitl -m sitl
```

Fly it by hand from the console:

```
$ARDUPILOT_HOME/build/sitl/bin/arducopter --model x --speedup 1 -w \
    --defaults $ARDUPILOT_HOME/Tools/autotest/default_params/copter.parm,params/sitl_x500_autonomy.parm \
    --home -35.363261,149.165230,584,0

x500-console --connect tcp:127.0.0.1:5760 --sitl
```

`--sitl` attaches the synthetic camera and enables the simulation-only
commands (takeoff, hazard injection, simulated GPS loss). The PLAN, SYSTEM
and LOGS tabs work against the simulator as they do against the airframe.

### Raspberry Pi 5

Follow [`deploy/pi5-field-setup.md`](../deploy/pi5-field-setup.md). In short:

```
sudo cp deploy/mavlink-router.conf /etc/mavlink-router/main.conf
sudo cp deploy/x500-autonomy.service /etc/systemd/system/
sudo systemctl enable --now mavlink-router x500-autonomy
```

The systemd service runs:

```
x500-console --connect udpin:127.0.0.1:14551 \
    --host 0.0.0.0 --port 8080 \
    --token-file /var/lib/x500/console-token \
    --camera auto --detector auto \
    --battery lipo
```

`--host 0.0.0.0` binds every interface, so the iPad can reach the console on
the field network and every client needs the token. `--token-file` creates
the token on first start in `/var/lib/x500/console-token` (mode 0600) and
keeps it across restarts; read it once with
`sudo cat /var/lib/x500/console-token`. `--battery lipo` selects the LiPo
battery profile.

`--camera auto` uses the OV9281 through picamera2. `--detector auto` uses the
Hailo-8 when `--hef` names a model and HailoRT can open the device, and the
OpenCV detector otherwise. The reason for a fallback is logged and shown in
the console.

## Verification

Results are kept in three separate groups: what flew in live ArduCopter SITL,
what is covered by the unit and API suite, and what has not been run at all.

### Live ArduCopter SITL: 10 of 10 tests passed

Every number in this section was measured by the test session itself and
written to [`docs/sitl-verification-summary.json`](sitl-verification-summary.json)
(run of 2026-12-08, 1038 s wall time). Tests 1 to 5 are the autonomy
scenarios, tests 6 to 9 are the ground station functions.

Setup:

- Firmware `ArduCopter V4.8.0-dev (44d4d68b)`, built from the ArduPilot
  development branch. The airframe target is 4.7.x. Test 5 checks the
  parameter names against this build.
- Stock SITL quad-X frame (`--model x`) at real time speed, not a tuned X500
  V2 model. Parameters: `copter.parm` plus `params/sitl_x500_autonomy.parm`.
- A fresh simulator per test. The companion stack connects as system 1,
  component 191. A second link plays the pilot and ground station: it arms,
  takes off, flies to the start point and moves the RC switches.
- The camera is synthetic, rendered from simulator ground truth, so EKF drift
  shows up in the image as it would in flight.
- Setpoints, mode requests, mission messages and parameter writes are counted
  on the wire, at the MAVLink send call, not from the controller's own
  bookkeeping.

**Test 1. SLZ landing with a hazard injected during the descent.** Two runs:
an obstacle on the pad centre under the lidar beam, and an obstacle on the pad
edge that only the camera can see. State sequence in both: `APPROACH`,
`EVAL_SLZ`, `DESCEND`, `ABORT_CLIMB`, `REPLAN_OFFSET`, `EVAL_SLZ`, `DESCEND`,
`TOUCHDOWN`, `IDLE`.

| Measurement | Hazard on pad centre | Hazard on pad edge, off the lidar beam |
| --- | --- | --- |
| Abort trigger | range flatness | vision |
| Height when the hazard appeared | 3.58 m | 3.58 m |
| Hazard injected to abort | 0.159 s | 0.224 s |
| Further descent after the abort | 0.22 m | 0.22 m |
| Abort climb (simulator truth) | 4.04 m | 3.59 m |
| Offset from the first pad to the new pad | 4.13 m | 2.55 m |
| Touchdown error to the new pad (truth) | 0.02 m | 0.02 m |
| Touchdown distance from the hazard | 4.25 m | 3.52 m |
| Nearest obstacle at touchdown | 3.07 m | 3.10 m |
| Hazard aborts, replans | 1, 1 | 1, 1 |
| Position setpoints on the wire | 852 | 820 |
| Mode requests from the companion | 1 (LAND at the handoff) | 1 (LAND at the handoff) |

**Test 2. GPS kill, optical flow return, visual home landing.** Start 20.76 m
from home at 4 m. State sequence: `SWITCH_SRC2`, `VERIFY_FLOW`, `RETURN`,
`ACQUIRE_PAD`, `CENTER`, `DESCEND`, `TOUCHDOWN`, `IDLE`, then `RESTORE_GPS`.

| Measurement | Value |
| --- | --- |
| `MAV_CMD_SET_EKF_SOURCE_SET` 2 request to acknowledge | 0.05 s |
| Order of operations | source switch requested, acknowledged, then simulated GPS disabled |
| Time in `VERIFY_FLOW` until flow-only aiding was confirmed | 11.90 s |
| EKF status flags during the return | `0x16f` only (relative position, no absolute position) |
| GPS fix type during the return | 1 (no fix), 0 samples with a usable GPS |
| Peak EKF variance during the return | 0.033 |
| Flow quality during the return | 51 |
| Altitude during the return | 4.00 to 4.01 m |
| Visual home pad lock | yes |
| Flow dead reckoning drift when the pad was locked | 0.48 m |
| Touchdown error to the home pad, simulator truth | 0.06 m |
| Touchdown error in the EKF frame | 0.18 m |
| Degraded-flow holds | 0 |
| GPS kill to touchdown | 39.8 s |
| After landing | GPS restored, EKF back on source set 1 |

**Test 3. Tap-to-inspect orbit.** The tap is computed by projecting a
structure at a known position into the live image. The orbit target resolved
from the tap was less than 0.01 m from the structure.

| Measurement | Value |
| --- | --- |
| Commanded radius, altitude | 4.00 m, 7.80 m |
| Radius, simulator truth | mean 4.22 m, min 4.02 m, max 4.27 m (largest error 0.27 m) |
| Altitude, simulator truth | mean 7.81 m |
| Mean ground speed | 1.37 m/s for 1.2 m/s commanded |
| Orbit duration, progress | 21.3 s, 360.0 degrees |
| Frames saved, with metadata file | 8 of 8, yes |
| Frame positions (degrees of orbit) | 0.0, 45.9, 90.9, 135.4, 180.4, 225.2, 270.8, 316.0 |
| Frames with the target inside the image | 8 of 8 |
| Ground speed in the exit hover | 0.06 m/s |
| Setpoints sent after the exit hover | 0 |
| Flight modes seen | GUIDED only |

**Test 4. Manual RC mode switch override.** During an orbit the pilot link
moves the flight mode switch (channel 6) to Loiter.

| Measurement | Value |
| --- | --- |
| Switch flip to the autopilot reporting LOITER | 0.225 s |
| Switch flip to the companion in `YIELDED_TO_PILOT` | 0.225 s |
| Last setpoint on the wire, after the flip | 0.195 s |
| Setpoints sent before the override | 267 |
| Setpoints in the 10 s after the yield | 0 |
| Mode requests after the yield | 0 |
| Operator command while yielded | refused: "YIELDED_TO_PILOT: re-engage required" |
| Pilot selects GUIDED again (channel 10), 3 s later | still `YIELDED_TO_PILOT`, 0 setpoints, command refused |
| Explicit re-engage, then HOLD | accepted, setpoints resume (30 in 1.5 s) |
| Overrides counted in the flight summary | 1 |

**Test 5. Parameter names.** Of the 48 names in
`params/x500_autonomy_ek3_src2.param`, 47 exist in this ArduCopter build. The
one that does not is `MAV4_OPTIONS`, which belongs to a fourth MAVLink port
that the simulator does not configure. The 18 values the SITL parameter file
mirrors all match.

**Test 6. Mission upload, readback, AUTO flight, RTL.** An 8 item mission
goes through the companion's own API: `TAKEOFF`, `DO_CHANGE_SPEED`,
`WAYPOINT`, `ROI`, `WAYPOINT`, `LOITER_TIME`, `WAYPOINT`, `RTL`. The vehicle
starts disarmed on the ground. The companion arms it, starts the mission and
supervises it to the landing.

| Measurement | Value |
| --- | --- |
| Items on the wire | 9 (the home slot plus 8) |
| Item requests from the autopilot | 9 `MISSION_REQUEST`, 0 `MISSION_REQUEST_INT`, each answered with `MISSION_ITEM_INT` |
| Upload protocol time, retries | 0.10 s, 0 |
| Upload plus readback, wall time | 0.31 s |
| Differences between the mission sent and the readback | none |
| Second, separate download: differences, retries | none, 0 |
| `MISSION_CURRENT` total after the upload | 8, the home slot is not counted |
| Arm attempts by the companion | 1 |
| Mission start request to the autopilot in AUTO | 0.06 s |
| Sent by the companion after the start | 1 `MAV_CMD_MISSION_START`, telemetry rate requests and heartbeats. 0 setpoints, 0 mode requests |
| Flight modes seen | GUIDED, AUTO |
| `MISSION_CURRENT` sequence | 0, 1, 3, 5, 6, 7, 8. The `DO_CHANGE_SPEED` and `ROI` items never become the current item |
| Time in AUTO | 97.4 s |
| Largest distance from home, altitude (simulator truth) | 22.87 m, 15.0 m |
| Closest approach to the fly-to items 3, 5, 6, 7 (truth) | 0.72 m, 0.01 m, 0.02 m, 0.02 m |
| Landing error to home (truth) | 0.01 m |
| End state | landed and disarmed by the autopilot, companion back in `IDLE`, 0 pilot overrides |

**Test 7. GoTo inside and outside the geofence.** The vehicle hovers in
GUIDED. Two targets inside the fence are flown, one through the command
interface and one through `POST /api/command/goto`. Four targets that break a
limit are then sent while every outgoing message is counted.

| Accepted target | Command, 23.32 m from home at 10 m, 3 m/s | HTTP, 18.03 m from home at 8 m, 2 m/s |
| --- | --- | --- |
| Arrival error, horizontal (truth) | 0.18 m | 0.12 m |
| Arrival error, height (truth) | -0.01 m | 0.00 m |
| Flight time | 9.4 s | 21.4 s |
| Largest ground speed | 3.02 m/s | 2.05 m/s |
| Global position setpoints on the wire | 10 | 21 |
| Speed requests on the wire | 1 | 1 |
| Flight modes seen | GUIDED only | GUIDED only |

| Rejected target | Answer |
| --- | --- |
| HTTP, 60 m from home | 400 `GEOFENCE`, limit 48 m |
| Command, 49 m from home, inside the 2 m margin | `GEOFENCE`, limit 48 m |
| HTTP, above the altitude ceiling | 400 `ALTITUDE_CEILING` |
| Command, below the altitude floor | `ALTITUDE_FLOOR` |
| Setpoints sent during the 6.0 s of the four rejections | 0 |
| Everything the companion sent in that window | 6 heartbeats |
| Hover drift in that window (truth) | 0.05 m |
| Afterwards | armed, GUIDED, companion `IDLE`, 4 `GOTO_REJECTED` events recorded |

**Test 8. Parameter read and guarded write.**

| Measurement | Value |
| --- | --- |
| Parameters read | 1460 of 1460 in 0.81 s, 0 gaps re-requested |
| Expected names (airframe overlay plus battery profile) | 52 in this recorded run, including the since-removed CH9 assignment. `MAV4_OPTIONS` was missing on this build |
| Expected values that differ on the simulator | 9: battery arming voltage, fence type, sensor types, serial and stream rate settings. The simulator does not load the airframe overlay |
| Safe write while disarmed | `RTL_ALT_M` 15 to 12, confirmed by the autopilot's readback |
| Same parameter read over the second link | 12.0 |
| Restore | 12 to 15, confirmed, 15.0 over the second link |
| `PARAM_SET` messages for the two writes | 2 |
| Protected parameters `FRAME_CLASS`, `ARMING_SKIPCHK` | 403 `BLOCKED`, 0 `PARAM_SET`, values unchanged |
| Value out of range, unknown name | 400 `OUT_OF_RANGE`, 404 `UNKNOWN_PARAM`, 0 `PARAM_SET` |
| Write while armed and flying (command, HTTP POST, HTTP PUT) | 409 `ARMED` all three, 0 `PARAM_SET` |
| Parameter table while armed | locked, rows not editable |
| Value over the second link after the refused writes | 15.0 |

**Test 9. Mission abort, resume and pilot override in AUTO.** A 6 item
mission is flying when the operator taps HOLD. The mission is started again,
and then the pilot link moves the flight mode switch to Loiter.

| Measurement | Value |
| --- | --- |
| Ground speed and distance from home at the HOLD | 1.94 m/s, 8.05 m |
| HOLD to the autopilot in GUIDED | 0.05 s |
| HOLD to stopped | 1.1 s |
| Largest distance past the abort point (truth) | 1.58 m |
| Settled position from the abort point, ground speed | 0.05 m, 0.03 m/s |
| Drift over the next 3 s | 0.02 m |
| Sent for the abort | 1 mode request (GUIDED), 31 local position setpoints, heartbeats |
| Companion state after the abort | `HOLD`, not yielded |
| Mission item at the abort, after the second start | 3, 3. The autopilot resumes at the interrupted item |
| Switch flip to the autopilot reporting LOITER | 0.242 s |
| Switch flip to the companion in `YIELDED_TO_PILOT` | 0.283 s |
| Sent by the companion between the flip and the yield | nothing |
| Sent in the 8 s after the yield | 8 heartbeats |
| Mission start and HOLD while yielded | both refused |
| Overrides counted | 1 |

Repeatability: the complete suite of ten was run once on the code of
2026-12-08, and that run is the one reported here. The latency harness
(2026-12-14) and the control loop and console hardening (2026-12-16 and
2026-12-22) came later. They are covered by the unit suite and have not been
re-run in SITL. Before the last changes to the mission start supervision and
the parameter readback check, the six autonomy tests (6 of 6) and the four
ground station tests (4 of 4) had each passed as a group on the same day. The
run reported here is the only live run made after those changes. Earlier, for
the first release, the six autonomy tests were run in full three times: two
runs passed 6 of 6, and in one the orbit test lost its TCP links to the
simulator while an unrelated simulator job was running on the same host. The
harness gives each simulator a private instance number and keeps a failure
report since then.

What these SITL results do not show:

- Real X500 V2 dynamics. The simulated frame is the stock quad-X.
- Real optics. The synthetic camera has no lens distortion, motion blur or
  lighting change, so the detector and home pad numbers are a best case.
- A real obstacle under the lidar. The simulated rangefinder cannot see
  obstacles that exist only in the companion's scene, so the companion adds
  them to the range profile itself. The range flatness abort in test 1 depends
  on that overlay. The vision abort does not.
- A real MTF-01P. Flow and range come from the simulator's sensor models.
- A real GPS outage. The loss is the simulator GPS being disabled.
- A real transmitter. The switch moves are `RC_CHANNELS_OVERRIDE` messages
  from the ground-station link.
- A mission with `LOITER_TURNS` or `LAND` items, a survey grid, mission clear
  and set-current. Those ran on the bench vehicle only.
- A slow or lossy telemetry link. The mission and parameter transfers ran over
  a local TCP link with no retries needed. Retries, timeouts and a mission
  start that the autopilot accepts late are covered by unit tests only.

### Unit and API suite

The counts of the last recorded run are in
[RESULTS.md](RESULTS.md#unit-api-and-smoke-suites). On Windows twelve tests
are skipped because they use a shell-script stand-in for the binlog-rs tool,
which only runs on POSIX. One more compares the binlog-rs adapter with the
built-in DataFlash reader and needs the real binlog-rs tool. The suite covers
the first release (geometry, telemetry parsing, the MAVLink client against an
in-memory loopback, every safety rule, the detector, Hailo output decoders,
SLZ fusion, the home pad tracker, each controller's transition table and full
scenarios, the orchestrator, the recorder, the console HTTP and WebSocket API,
the CLI and the publication audit) and the ground station: the mission
protocol with retries and timeouts, validation, WPL files, the survey grid,
time and battery estimates, GoTo, the parameter inspector and its write
guard, battery profiles, RC decoding, the preflight checklist, map tiles and
the tile cache, flight log reports, every new API route with its error codes,
the API schema file, and the structure of the console pages (every asset
local, no external address, element ids that the scripts use). The tests of
the latency harness are described under [Latency harness](#latency-harness)
below.

Scenarios run on the kinematic bench vehicle with a stepped clock. They test
the logic. They are not evidence of flight behaviour.

`pytest tests/smoke -m smoke` adds 15 tests, all passed, that start the real
console server process and drive it over real sockets: page and assets, a
request without the token refused, MJPEG, WebSocket commands, HOLD and SAFE
LAND, and for the ground station a parameter read, diff and write, a survey
planned, uploaded and verified, arm and takeoff, the parameter lock while
armed, a GoTo inside the fence and a rejection outside it, a mission started
and aborted with HOLD, the WebSocket state, and the session files staying in
the session folder.

The four screenshots in this file come from one run of
`scripts/capture_screenshots.cjs` against the bench vehicle. That run drove
the pages through their script hooks (survey grid, validation, upload,
mission start, parameter table, log report) with no script error, and the
images were inspected by eye.

### Latency harness

What has been checked, and on what:

- **Unit suite.** The clocks and the
  seeded latency model, nearest-rank percentiles and histogram bucket edges
  against hand-worked values, the synthetic and replay frame sources, the
  stand-in detectors, the target policy geometry, the guard model, the
  pipeline loop (sample accounting, the four drop counters, stop reasons),
  the report and its provenance rules, the command line with every exit
  status, and the selftest. A known-answer test pins the SHA-256 digests of a
  120 frame reference run. The pinned values were reproduced on Linux with
  Python 3.10 and on Windows with Python 3.12.
- **Guard link against a protocol double.** Part of those tests exercise the
  guard link and bench mode, nearly all of them over a real TCP socket
  against a small server that speaks MAVLink 2 like mavguard-rs with an
  autopilot behind it: heartbeats, the probe and its `COMMAND_ACK`, lost and
  late replies, the armed refusal and a dropped connection. One of them
  drives picamera2 and HailoRT stub modules to check the call sequence and
  the report labels. The double and the stubs are not devices.
- **Guard link against real mavguard-rs, on a development PC.**
  `tests/integration` holds one opt-in test (`MAVGUARD_BIN=/path/to/mavguard
  pytest tests/integration -m mavguard`). It starts a real mavguard-rs
  process whose flight controller endpoint is the autopilot double, and runs
  `x500-latency --mode bench` through it with the stand-in camera and
  detector. It passed against mavguard-rs commit `69b74f6` built on the
  development PC: 100 of 100 probes forwarded and acknowledged, the guard
  heartbeat decoded as `YIELDED_TO_PILOT`, and none of the 100 setpoints
  reached the autopilot double. This confirms that the harness and the guard
  agree on the protocol. It is not a latency measurement and its timings are
  not recorded here: the host was a PC and the autopilot was a double.
- **Not run:** bench mode on the Raspberry Pi 5 with the OV9281, the Hailo-8
  and the Pixhawk 6C. No latency in this repository was measured on that
  hardware.

### Not yet verified

- Any flight on the X500 V2.
- `PiCameraOV9281Source` on a Pi 5 with the OV9281.
- `HailoDetectorAdapter` on a Hailo-8 or Hailo-8L with a real HEF. No hazard
  model has been trained or compiled for this stack.
- The OpenCV detector on real downward imagery, and the 110 degree lens
  calibration that the ground projection needs.
- `x500-latency --mode bench` on the Pi 5. Every stage latency of the real
  pipeline (capture, Hailo-8 inference, policy, mavguard-rs round trip) is
  still unmeasured.
- `deploy/` files and the Pi 5 setup guide on the companion computer.
- `params/x500_autonomy_ek3_src2.param` and the two battery overlays on the
  Pixhawk 6C.
- The console on an iPad over the field Wi-Fi link, including Add to Home
  Screen and the offline cache over HTTPS. The pages were rendered in headless
  desktop Chromium at tablet size only.
- Touch and keyboard interaction in a browser. The screenshot run uses script
  hooks. Nobody has yet dragged a slide control or a waypoint marker, tapped
  the map for "Fly Here", typed into the item editor or the parameter form,
  picked a file for import, or scrubbed the replay in a real browser.
- The flight log reader on a DataFlash log from the airframe, and the
  binlog-rs adapter with the real tool. Both were tested on synthetic logs
  and a stand-in for the tool.
- Tile prefetch from a real tile server. It was tested against a local
  stand-in.
- Battery profile figures. Capacity, current and cruise speed are nominal, so
  the mission time and battery estimates are planning aids, not measurements.

### Known limitations

- A GoTo with a speed sends `DO_CHANGE_SPEED`, and the autopilot keeps that
  speed for later GUIDED flight until another speed is set.
- The mission editor knows eight commands. A mission downloaded from the
  vehicle that contains another command is shown but cannot be validated or
  uploaded again.
- At 1180 x 820 the right column of the SYSTEM tab scrolls, and in portrait
  the tabs are scrolling pages.
- Event records keep seven decimals for latitude and longitude fields.
  Coordinates stored inside a list are rounded to four decimals.

## Repository layout

```
src/x500_companion/
    mavlink_client.py, telemetry.py    link, vehicle state, setpoints, commands
    safety.py                          safety envelope
    perception/                        camera sources, detectors, SLZ fusion, home pad tracker
    controllers/                       slz_landing, gps_denied_return, standoff_orbit, goto
    mission.py                         mission items, validation, WPL files, survey grid, mission protocol
    linkops.py                         one link transfer at a time, shared by missions and parameters
    param_inspector.py                 parameter table, profile diff, guarded writes
    battery_profiles.py                the two 4S packs: failsafe voltages and planning figures
    preflight.py, rc.py                preflight checklist, RC channel decoding
    orchestrator.py, recorder.py       control loop, events, telemetry log, summary card
    tiles.py, flightlog.py             offline map tiles, session and DataFlash log reports
    console/                           FastAPI server, API models and schema, the offline PWA
    sim/                               synthetic world, MAVLink loopback, bench vehicle
    pipeline/                          x500-latency: frame source, detector, policy, guard link,
                                       per-stage latency histograms, offline and bench modes
    cli.py                             x500-console, python -m x500_companion
params/                                ArduCopter overlay for the airframe, its SITL mirror, battery overlays
deploy/                                mavlink-router, systemd unit, Pi 5 setup guide
tests/unit/                            unit and API suite
tests/smoke/                           real server process on the bench vehicle
tests/integration/                     opt-in: latency harness through a real mavguard-rs binary
tests/sitl/                            live ArduCopter SITL end-to-end suite
docs/                                  SITL verification summary, API schema, console screenshots
llms.txt                               project summary, quickstart, API and verification links
scripts/                               publication audit, API schema export, battery overlays,
                                       screenshot capture, icon generator
```

## Safety and fault handling

This software commands a real aircraft. Before any flight with autonomy
engaged: complete the manual maiden sequence, pass the optical flow log check,
fly in an open area, and keep a pilot on the transmitter. The flight mode
switch overrides the companion at any time, and the companion never switches
the vehicle back to GUIDED by itself.

The companion also guards its own faults:

- Each tick drains operator commands and runs the safety envelope before it
  captures a camera frame, so that tick's RTL or LAND mode command goes out
  before any capture and a ceiling HOLD state transition runs before capture
  (its HOLD position setpoint is sent afterward in the tick). Capture is
  synchronous on the loop thread, though: a camera driver that blocks stalls
  the loop, and the next safety check waits until the capture returns. The
  autopilot's own failsafes are the backstop for that case. Three camera faults
  in a row (an exception, a model output with NaN or infinity, or a frame that
  is due and does not come: no camera, an unplugged cable) stop a vision manoeuvre (safe landing, orbit, and the
  visual home landing of the GPS-denied return) with a HOLD.
- Safe landing needs a working rangefinder. A pad counts as flat only with at
  least 6 separate rangefinder reports in the last 1.5 s; a cached reading is
  never counted twice. The rangefinder is checked once more when the descent is
  authorized: clear frames from before a silence do not count. Without those
  reports the vehicle stays at the evaluation height,
  never descends, and ends in `SLZ_FAILED` and HOLD. The command itself is
  accepted, because the rangefinder can be out of range at the start height.
  Plain `LAND` does not use this check and stays available as the fallback.
- A sensor that goes silent keeps its last good numbers, so age is checked too.
  In flight a rangefinder or optical flow report older than 1 s, or an EKF
  report older than 1.5 s, counts as lost. `sensor_timeout_s` (1.5 s) can make
  these limits shorter, never longer. If the rangefinder goes silent in the
  descent, the vehicle stops within about 1 s and ends in `SLZ_FAILED` and
  HOLD; use `LAND` to finish. A report outside the sensor limits stops the
  descent at once in the same way. The GPS-denied return enters its degraded
  hold (`FLOW_STALE`, `RANGE_OUT_OF_ENVELOPE`, `EKF_STALE`), and it needs new
  EKF reports to be verified or to resume. A rangefinder that keeps sending one
  stuck value is not detected.
- The preflight checklist turns red when a rangefinder, flow or EKF report is
  older than `sensor_timeout_s`, or a GPS or battery report is older than 3 s.
- A HOLD given while the position is stale is reported as pending. The vehicle
  gets a zero velocity every 0.5 s, because GUIDED would fly on to its last
  target. The hold itself is taken where the vehicle has stopped, with the
  first valid position (`HOLD_SENT`). Use `LAND` or the pilot's transmitter if
  the vehicle does not stop.
- Manoeuvres, a GoTo and a mission start are refused with `HOME_UNKNOWN` until
  both the home position and the EKF origin have arrived.
- A failing camera and a pad that cannot be found are handled differently.
  With camera frames arriving but no home pad lock within `lock_timeout_s`
  (20 s by default), the GPS-denied return raises `NO_VISUAL_LOCK` and
  descends on the optical flow position estimate, so the landing carries the
  accumulated flow drift. It does not refuse to land without a visual lock.
  A pad that was seen but not centred within 15 s is different: the vehicle
  searches for it once more (`CENTER_TIMEOUT`), and holds when the second
  attempt fails too (`CENTER_FAILED`). It never descends beside a pad it saw.
- Five failed ticks in a row (a tick that raises) abort to FAULT and, when
  the companion is in control, request RTL (LAND without GPS). A tick that
  blocks instead of raising is not counted.
- An RTL or LAND from the safety envelope is resent every second until the
  vehicle reports it. A refused or unconfirmed RTL falls back to LAND after
  3 s, or at the next resend once the last 3D GPS fix is older than 3 s, and a mode that is still not reported after 10 requests raises
  `SAFETY_MODE_UNCONFIRMED` on the console banner. Operator RTL and LAND are
  resent and alarmed the same way, without the LAND fallback. When the
  envelope calls for RTL while an operator RTL is flying or pending, it takes
  the RTL over, LAND fallback included.
- Safety outranks the console. While a safety RTL or LAND is pending or in
  force, every console mode change (GUIDED, LOITER and the rest), HOLD,
  re-engage, arm, takeoff, GPS restore and new manoeuvre is refused, so its
  LAND fallback and alarm stay active; only an operator LAND may replace a
  safety RTL. Only the pilot's transmitter switch ends a safety mode. A late
  report of a mode the companion requested earlier (an RTL that LAND has
  replaced) is not taken for the pilot, so the LAND is kept. The stop of a
  mission by the envelope is protected the same way until GUIDED is confirmed:
  HOLD answers ok and changes nothing, an operator RTL or LAND replaces the stop
  and is followed up as a safety request, and a stop still pending when the link
  is lost becomes RTL or LAND.
- Requests can arrive late, each copy by itself. A mission start is sent up to
  a few times, so after its abort every copy is expected for 10 s: each AUTO
  report that one of them explains is stopped again. An RTL or LAND in progress,
  the operator's included, is requested again instead. A copy that is answered
  DENIED ends the run, and the other copies stay expected. A start that is given
  up after about 5.5 s and still arrives is supervised again only when the same
  mission is still known on the vehicle and still valid. After an upload, a clear
  or any other change it is stopped. The same can happen once per copy to an AUTO the pilot selects in those
  10 s. A GUIDED the companion requested shortly before a safety RTL or LAND does
  not end it for 4 s after the first confirmation. A pilot who wants the vehicle
  in that time selects another mode, such as LOITER, which wins at once.
- A mode the operator requests while the pilot has control is retried for at
  most 4 s, then dropped.
- GUIDED selected on the console during a mission or an operator RTL ends it
  the way HOLD ends a mission: GUIDED is requested, then the vehicle holds
  under supervision. HOLD answers `mission abort pending` until then. After any
  abort of a mission, by HOLD or by another mode, no manoeuvre, mission start or
  re-engage is accepted until a new heartbeat shows the vehicle out of AUTO (for
  a start that was not confirmed, one from at least 1.5 s after the abort). A
  second command does not shorten that. A command the loop has not taken up before the request
  times out is withdrawn, so it cannot run later. HOLD, RTL and LAND stay
  queued.
- The camera is projected onto the ground only with an attitude report at most
  1 s old. Without one an orbit or a safe landing does not start, a running
  safe landing holds (`ATTITUDE_LOST`), the GPS-denied return enters its
  degraded hold (`ATTITUDE_STALE`), and the home pad is not located. An orbit
  frame is still saved, with `attitude_rad` and `target_px` set to null.
- A GPS restore needs 3 s of GPS reports that
  keep coming and starts over when they stop before the switch is confirmed.
- Disarm needs the autopilot's own landing report (`EXTENDED_SYS_STATE`, at most
  3 s old). Height, speed, climb rate or a rangefinder reading that contradicts
  it refuses the disarm.
- A position lost in the last metre of a landing does not interrupt it: LAND
  needs no position and is followed up until the vehicle is down.
- The battery is tracked while the pilot flies, so a re-engage sees its real
  state. The voltage comes from `SYS_STATUS`, and from `BATTERY_STATUS` while
  that has none. A single low report followed by silence commands nothing.
  Selecting another battery profile clears the latches that the old thresholds
  set.
- Logging never delays a failsafe. Every safety mode request, the loop
  failsafe's included, is sent before its event is recorded, and a full or
  failing SD card is counted and shown on the console instead of stopping
  the loop.
- NaN and infinity never pass the envelope: a non-finite setpoint becomes a
  stop, and non-finite telemetry is dropped. The position is trusted only
  while it is fresh (at most 2 s old, aged apart from the heartbeat) and its
  last report was not dropped as non-finite; otherwise it is
  `POSITION_INVALID`: no new manoeuvre, and the console refuses arm and
  takeoff. A running manoeuvre stops with the pending HOLD described above.
