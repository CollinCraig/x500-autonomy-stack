# X500 V2 Onboard Autonomy Stack and iPad Field Console

Companion-computer autonomy for a Holybro X500 V2 quadcopter: a Pixhawk 6C
running ArduCopter, with a Raspberry Pi 5 on TELEM2 that plans, watches the
ground through a downward global shutter camera and flies the vehicle in
GUIDED mode. An offline web console on an iPad gives the operator one-tap
control and a live view of what the vehicle sees and decides.

The stack does three things:

1. **Safe landing zone (SLZ) landing.** Picks a clear, flat pad from the
   camera and the rangefinder, descends, and if a hazard appears on the pad it
   aborts, climbs, replans to an offset pad and lands there.
2. **GPS-denied return.** Switches the EKF from GPS (source set 1) to optical
   flow and lidar (source set 2), flies home on flow dead reckoning at low
   altitude, finds the home pad visually and lands on it.
3. **Tap-to-inspect orbit.** The operator taps a point in the video. The
   vehicle flies a nose-in standoff orbit around it and saves eight tagged
   frames, one every 45 degrees.

A hard safety envelope sits between every controller and the autopilot, and
the pilot's transmitter always wins: any flight mode change the companion did
not ask for stops the setpoint stream until the operator re-engages.

![Field console during a hazard abort](docs/console-hazard-abort.png)

*Field console during a hazard abort. Captured from the built-in bench vehicle
(`--demo-sim`), not from a flight.*

## Status

| Layer | State |
| --- | --- |
| Controllers, safety envelope, MAVLink link, EKF source switching | Verified in live ArduCopter SITL (numbers below) |
| Field console server and PWA | Verified by API tests and by a real server process on the bench vehicle |
| Vision pipeline (OpenCV detector, SLZ fusion, home pad tracker) | Verified in SITL on a synthetic camera rendered from simulator truth |
| `PiCameraOV9281Source` (picamera2) | Hardware adapter, not yet run on the Pi 5 |
| `HailoDetectorAdapter` (HailoRT) | Decoders unit tested on synthetic tensors, device path not yet run on a Hailo-8 |
| Parameter overlay, mavlink-router and systemd files, Pi 5 setup guide | Written for the airframe, not yet executed on it |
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
        REC["recorder<br/>events, summary card"]
        WEB["console server<br/>HTTP, WebSocket, MJPEG on 8080"]
    end

    FC <-->|"TELEM2 / SERIAL2, MAVLink 2"| ROUTER
    ROUTER <-->|"UDP 14551"| LINK
    LINK --> ORCH
    CAM --> DET --> FUSION --> ORCH
    ORCH --> CTRL --> SAFE -->|"position, velocity, yaw setpoints"| LINK
    ORCH --> REC
    ORCH --> WEB
    WEB <-->|"Wi-Fi, no internet needed"| IPAD["iPad field console"]
```

One loop tick, in order: drain telemetry, run perception on the newest frame,
evaluate the safety envelope, step the active controller, send its filtered
setpoint, record events and publish a snapshot to the console. Controllers
never touch the link. They return a setpoint plus requested actions, and the
envelope decides what reaches the autopilot.

Safety envelope rules, in priority order:

1. Heartbeat watchdog: a silent link disengages autonomy.
2. Pilot override: a flight mode the companion did not request latches
   `YIELDED_TO_PILOT`. Setpoints stop and stay stopped until the vehicle is
   back in GUIDED and the operator taps RE-ENGAGE.
3. Battery (4S): low voltage commands RTL, critical voltage commands a landing.
4. Geofence: 50 m radius around home. Leaving it commands RTL.
5. Altitude: targets are clamped between a 0.8 m floor and a 30 m ceiling.

The autopilot's own fence and failsafes stay enabled underneath.

## Hardware interface

| Link | Autopilot side | Companion or sensor side |
| --- | --- | --- |
| Companion MAVLink | TELEM2 (SERIAL2), MAVLink 2, 921600, no flow control | Pi 5 UART0 on GPIO14/15, `/dev/ttyAMA0`, carrier J3, mavlink-router to UDP |
| Optical flow and lidar | GPS2 (SERIAL4), MAVLink 1, 115200 | MicoAir MTF-01P, carrier J5 shunts 3-5 and 4-6, J6 lead |
| GPS and compass | GPS1 (SERIAL3) | M10 GPS |
| RC | TELEM3 (SERIAL5), CRSF | ELRS receiver: CH5 arm, CH6 flight modes, CH7 RTL, CH8 Land |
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
[`params/x500_autonomy_ek3_src2.param`](params/x500_autonomy_ek3_src2.param),
the SITL mirror is [`params/sitl_x500_autonomy.parm`](params/sitl_x500_autonomy.parm),
and the Pi 5 bring-up is in [`deploy/pi5-field-setup.md`](deploy/pi5-field-setup.md).

## Field console

A FastAPI server on port 8080 serves a single-page console built for an iPad
held in the field: dark, high contrast, large touch targets, no external
requests. Every asset comes from the Pi, so it works on an isolated Wi-Fi
link with no internet.

- **Live video** from the downward camera (MJPEG) with overlays: clear landing
  patches, hazard boxes, the chosen pad, the home pad lock and the orbit
  target.
- **One-tap controls:** `SAFE LAND`, `GPS-KILL TEST`, `TAP-TO-ORBIT`, and
  always-visible `HOLD` and `RTL`. `INJECT HAZARD ABORT` is offered only when
  a simulated world is attached.
- **State at a glance:** link, flight mode, armed state, autonomy state,
  navigation source (GPS or flow), EKF variances, rangefinder altitude, 4S
  voltage and a geofence radar that also accepts a tap as an orbit target.
- **Timeline** of every state change and event, and a **Post-Flight Summary
  Card** that opens on disarm with the measured numbers of the flight.
- **Pilot override banner:** when the transmitter takes over, the console
  shows `YIELDED TO PILOT` and offers RE-ENGAGE only once GUIDED is selected
  again.

Interfaces: `GET /api/state`, `GET /api/summary`, `GET /api/events`,
`POST /api/command/{name}`, `GET /video.mjpg`, `GET /api/frame.jpg` and a
WebSocket at `/ws` that pushes state at 10 Hz and accepts commands. Commands
are whitelisted and their parameters validated before they reach the control
loop.

Add to Home Screen from Safari gives a full screen app. Browsers only register
a service worker in a secure context, so the offline shell cache needs HTTPS
(`--tls-cert`, `--tls-key`). Over plain HTTP the console still runs full
screen and loads everything from the Pi.

## Quickstart

Requires Python 3.10 or later.

```
python -m venv .venv
. .venv/bin/activate
pip install -e ".[dev]"
```

### Bench demo, no hardware

```
x500-console --demo-sim
```

Open port 8080 of the machine in a browser. The built-in bench vehicle takes
off and every console control works against it. The bench vehicle is a
kinematic model for previewing the console and for fast unit tests. It is not
a flight dynamics model.

### Tests

```
pytest                         # unit and API suite
pytest tests/smoke -m smoke    # starts the real console server process
python scripts/audit_repo.py   # publication audit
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
commands (takeoff, hazard injection, simulated GPS loss).

### Raspberry Pi 5

Follow [`deploy/pi5-field-setup.md`](deploy/pi5-field-setup.md). In short:

```
sudo cp deploy/mavlink-router.conf /etc/mavlink-router/main.conf
sudo cp deploy/x500-autonomy.service /etc/systemd/system/
sudo systemctl enable --now mavlink-router x500-autonomy
```

The service runs:

```
x500-console --connect udpin:127.0.0.1:14551 --camera auto --detector auto
```

`--camera auto` uses the OV9281 through picamera2. `--detector auto` uses the
Hailo-8 when `--hef` names a model and HailoRT can open the device, and the
OpenCV detector otherwise. The reason for a fallback is logged and shown in
the console.

## Verification

Results are kept in three separate groups: what flew in live ArduCopter SITL,
what is covered by the unit and API suite, and what has not been run at all.

### Live ArduCopter SITL: 6 of 6 tests passed

Every number in this section was measured by the test session itself and
written to [`docs/sitl-verification-summary.json`](docs/sitl-verification-summary.json)
(run of 2026-12-08, 583 s wall time).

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
- Setpoints and mode requests are counted on the wire, at the MAVLink send
  call, not from the controller's own bookkeeping.

**Test 1. SLZ landing with a hazard injected during the descent.** Two runs:
an obstacle on the pad centre under the lidar beam, and an obstacle on the pad
edge that only the camera can see. State sequence in both: `APPROACH`,
`EVAL_SLZ`, `DESCEND`, `ABORT_CLIMB`, `REPLAN_OFFSET`, `EVAL_SLZ`, `DESCEND`,
`TOUCHDOWN`, `IDLE`.

| Measurement | Hazard on pad centre | Hazard on pad edge, off the lidar beam |
| --- | --- | --- |
| Abort trigger | range flatness | vision |
| Height when the hazard appeared | 3.56 m | 3.57 m |
| Hazard injected to abort | 0.180 s | 0.275 s |
| Further descent after the abort | 0.22 m | 0.24 m |
| Abort climb (simulator truth) | 4.09 m | 3.62 m |
| Offset from the first pad to the new pad | 3.96 m | 2.54 m |
| Touchdown error to the new pad (truth) | 0.02 m | 0.03 m |
| Touchdown distance from the hazard | 3.93 m | 3.50 m |
| Nearest obstacle at touchdown | 3.10 m | 3.08 m |
| Hazard aborts, replans | 1, 1 | 1, 1 |
| Position setpoints on the wire | 851 | 822 |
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
| Altitude during the return | 4.00 to 4.02 m |
| Visual home pad lock | yes |
| Flow dead reckoning drift when the pad was locked | 0.49 m |
| Touchdown error to the home pad, simulator truth | 0.06 m |
| Touchdown error in the EKF frame | 0.22 m |
| Degraded-flow holds | 0 |
| GPS kill to touchdown | 39.6 s |
| After landing | GPS restored, EKF back on source set 1 |

**Test 3. Tap-to-inspect orbit.** The tap is computed by projecting a
structure at a known position into the live image. The orbit target resolved
from the tap was 0.01 m from the structure.

| Measurement | Value |
| --- | --- |
| Commanded radius, altitude | 4.00 m, 7.80 m |
| Radius, simulator truth | mean 4.21 m, min 4.02 m, max 4.27 m (largest error 0.27 m) |
| Altitude, simulator truth | mean 7.81 m |
| Mean ground speed | 1.34 m/s for 1.2 m/s commanded |
| Orbit duration, progress | 21.7 s, 360.3 degrees |
| Frames saved, with metadata file | 8 of 8, yes |
| Frame positions (degrees of orbit) | 0.0, 45.9, 90.2, 135.9, 180.2, 225.2, 270.3, 315.8 |
| Frames with the target inside the image | 8 of 8 |
| Ground speed in the exit hover | 0.05 m/s |
| Setpoints sent after the exit hover | 0 |
| Flight modes seen | GUIDED only |

**Test 4. Manual RC mode switch override.** During an orbit the pilot link
moves the flight mode switch (channel 6) to Loiter.

| Measurement | Value |
| --- | --- |
| Switch flip to the autopilot reporting LOITER | 0.262 s |
| Switch flip to the companion in `YIELDED_TO_PILOT` | 0.283 s |
| Last setpoint on the wire, after the flip | 0.200 s |
| Setpoints sent before the override | 263 |
| Setpoints in the 10 s after the yield | 0 |
| Mode requests after the yield | 0 |
| Operator command while yielded | refused: "YIELDED_TO_PILOT: re-engage required" |
| Pilot selects GUIDED again (channel 10), 3 s later | still `YIELDED_TO_PILOT`, 0 setpoints, command refused |
| Explicit re-engage, then HOLD | accepted, setpoints resume (31 in 1.5 s) |
| Overrides counted in the flight summary | 1 |

**Test 5. Parameter names.** Of the 48 names in
`params/x500_autonomy_ek3_src2.param`, 47 exist in this ArduCopter build. The
one that does not is `MAV4_OPTIONS`, which belongs to a fourth MAVLink port
that the simulator does not configure. The 18 values the SITL parameter file
mirrors all match.

Repeatability: the suite was run in full three times on the final controller
code. Two runs passed 6 of 6, including the one reported here. In one run the
orbit test lost its TCP links to the simulator while an unrelated simulator
job was running on the same host. The cause was not recovered because the
logs had been rotated. The harness now gives each simulator a private instance
number and keeps a failure report, and the run reported here was made with it.
Each of the six tests has also passed when run on its own.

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

### Unit and API suite: 411 tests passed

`pytest` runs 411 tests in about six and a half minutes: geometry, telemetry
parsing, the MAVLink client against an in-memory loopback, every safety rule,
the detector, Hailo output decoders, SLZ fusion, the home pad tracker, each
controller's transition table and full scenarios, the orchestrator, the
recorder, the console HTTP and WebSocket API, the CLI and the publication
audit. Controller scenarios run on the kinematic bench vehicle with a stepped
clock. They test the logic. They are not evidence of flight behaviour.

`pytest tests/smoke -m smoke` adds 5 tests that start the real console
server process and drive it over real sockets (page and assets, MJPEG,
WebSocket commands, HOLD and SAFE LAND over HTTP on the bench vehicle).

The `x500-console --connect ... --sitl` path from the quickstart was also
exercised by hand against the simulator: takeoff, video frame, HOLD, land and
disarm through the HTTP API.

### Not yet verified

- Any flight on the X500 V2.
- `PiCameraOV9281Source` on a Pi 5 with the OV9281.
- `HailoDetectorAdapter` on a Hailo-8 or Hailo-8L with a real HEF. No hazard
  model has been trained or compiled for this stack.
- The OpenCV detector on real downward imagery, and the 110 degree lens
  calibration that the ground projection needs.
- `deploy/` files and the Pi 5 setup guide on the companion computer.
- `params/x500_autonomy_ek3_src2.param` on the Pixhawk 6C.
- The console on an iPad over the field Wi-Fi link. The page was rendered in
  desktop Chrome at tablet size only.

## Repository layout

```
src/x500_companion/
    mavlink_client.py, telemetry.py    link, vehicle state, setpoints, commands
    safety.py                          safety envelope
    perception/                        camera sources, detectors, SLZ fusion, home pad tracker
    controllers/                       slz_landing, gps_denied_return, standoff_orbit
    orchestrator.py, recorder.py       control loop, events, summary card
    console/                           FastAPI server and the offline PWA
    sim/                               synthetic world, MAVLink loopback, bench vehicle
    cli.py                             x500-console, python -m x500_companion
params/                                ArduCopter overlay for the airframe and its SITL mirror
deploy/                                mavlink-router, systemd unit, Pi 5 setup guide
tests/unit/                            unit and API suite
tests/smoke/                           real server process on the bench vehicle
tests/sitl/                            live ArduCopter SITL end-to-end suite
docs/                                  SITL verification summary, console screenshot
scripts/                               publication audit, icon generator
```

## Safety

This software commands a real aircraft. Before any flight with autonomy
engaged: complete the manual maiden sequence, pass the optical flow log check,
fly in an open area, and keep a pilot on the transmitter. The flight mode
switch overrides the companion at any time, and the companion never switches
the vehicle back to GUIDED by itself.

## License

MIT. See [LICENSE](LICENSE).
