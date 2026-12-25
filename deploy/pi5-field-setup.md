# Raspberry Pi 5 field setup

Bring-up procedure for the companion computer on the Holybro X500 V2 with the
Rev 1.1 carrier. It installs the autonomy stack as a service and makes the
field console reachable from an iPad.

**Status: this procedure has not been executed on the airframe yet.** The
software paths it starts are verified in ArduCopter SITL (see the README). The
hardware adapters (`PiCameraOV9281Source`, `HailoDetectorAdapter`) are written
against the vendor APIs and are untested on the device. Treat every step as a
checklist item to confirm, not as a known-good recipe.

## 1. Hardware interface

| Link | Pixhawk 6C | Carrier Rev 1.1 | Pi 5 / sensor |
| --- | --- | --- | --- |
| Companion MAVLink | TELEM2 (SERIAL2), MAVLink 2, 921600, no flow control | J3 (JST-GH 6p, straight cable, pin 1 wire pulled at the Pixhawk end) | UART0 on GPIO14/15, `/dev/ttyAMA0` |
| MTF-01P lidar and flow | GPS2 (SERIAL4), MAVLink 1, 115200 | J4 from the sensor, J5 shunts **3-5 and 4-6**, J6 lead to GPS2 | Not routed through the Pi |
| OV9281 global shutter camera | none | none | CSI, CAM/DISP 0 |
| AI HAT+ (Hailo-8 or Hailo-8L) | none | none | PCIe FFC |
| M10 GPS and compass | GPS1 (SERIAL3) | none | none |
| ELRS receiver | TELEM3 (SERIAL5), CRSF | none | none |
| Remote ID | CAN1 (DroneCAN) | none | none |

The MTF-01P goes straight to the autopilot. The companion only reads its
`DISTANCE_SENSOR` and `OPTICAL_FLOW` messages back over TELEM2. That keeps the
flow data paired with the gyro inside the EKF and keeps arming independent of
the Pi.

J5 takes 2-pin shunts only. Positions 3-5 and 4-6 route the sensor to J6 and
the Pixhawk. Positions 1-3 and 2-4 would route it to Pi UART2, which this
stack does not use.

**CH7 = MOTOR STOP. High stops the motors immediately. Never use CH7 for RTL.**
Label the transmitter before use. The bring-up file sets `RC7_OPTION,31`.
It puts RTL and Land on CH6 (flight mode positions 5 and 6), arm on CH5
and EKF source selection on CH8. The autonomy overlay adds CH10 (GUIDED).

These are file settings. With props off and the vehicle disarmed, verify
the actual transmitter channels and autopilot readback before proceeding.
Check that only CH8 has option 90. An older overlay may have left
`RC9_OPTION,90` in place. Loading this overlay does not clear it.
Stop on any mismatch. Pack capacities also disagree between profiles.
Verify the pack label before using any capacity setting.

## 2. Operating system

Raspberry Pi OS (64-bit, Bookworm or later). Then:

```
sudo raspi-config nonint do_serial_hw 0      # enable the UART hardware
sudo raspi-config nonint do_serial_cons 1    # no login console on the UART
```

Check that `/boot/firmware/cmdline.txt` has no `console=serial0,115200` entry.
A console on UART0 corrupts the MAVLink stream.

## 3. /boot/firmware/config.txt

```
[all]
# UART0 on GPIO14/15 -> /dev/ttyAMA0 -> carrier J3 -> Pixhawk TELEM2
dtparam=uart0=on
# The Pi is powered through the header: allow the 1.6 A USB limit
usb_max_current_enable=1
# AI HAT+ (Hailo-8): enable PCIe and force Gen 3
dtparam=pciex1
dtparam=pciex1_gen=3
# OV9281 on CAM/DISP 0. Use plain dtoverlay=ov9281 for CAM/DISP 1
camera_auto_detect=0
dtoverlay=ov9281,cam0
```

Bootloader EEPROM (the carrier supplies 5 V through the header, so the Pi
cannot negotiate the supply current itself):

```
sudo rpi-eeprom-update
sudo -E rpi-eeprom-config --edit
# add this line, save, then reboot:
PSU_MAX_CURRENT=5000
```

## 4. Packages

```
sudo apt update
sudo apt install -y python3-venv python3-picamera2 rpicam-apps hailo-all git
```

`hailo-all` is the package name on current Raspberry Pi OS images. Adjust it to
what the installed release provides. Build and install `mavlink-router` from
its upstream repository, then:

```
sudo mkdir -p /etc/mavlink-router
sudo cp deploy/mavlink-router.conf /etc/mavlink-router/main.conf
sudo systemctl enable --now mavlink-router
```

## 5. Install the stack

```
sudo useradd --system --create-home --groups video,dialout x500
sudo mkdir -p /opt/x500-autonomy-stack
sudo chown x500:x500 /opt/x500-autonomy-stack
sudo -u x500 git clone <repository url> /opt/x500-autonomy-stack
cd /opt/x500-autonomy-stack
# --system-site-packages lets the venv see the apt-installed picamera2 and hailo_platform
sudo -u x500 python3 -m venv --system-site-packages .venv
sudo -u x500 .venv/bin/pip install .
sudo cp deploy/x500-autonomy.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now x500-autonomy
```

To use a Hailo model, add `--detector hailo --hef /path/to/model.hef` (and
`--hef-format mask` for a segmentation network) to `ExecStart`. Without a HEF,
or if HailoRT cannot open the device, the stack logs the reason and runs the
OpenCV detector. For the 4S Li-ion pack use `--battery liion`.

## 6. Autopilot parameters

1. Load the bring-up parameter file and complete the maiden sequence
   (Stabilize, AltHold, Loiter, RTL).
2. Fly the flow log check: `OF.flowX` follows `OF.bodyX`, `OF.flowY` follows
   `OF.bodyY`, the rangefinder tracks the barometer below 10 m.
3. Props off. Load `params/x500_autonomy_ek3_src2.param`, write, reboot, load
   again.
4. Measure and add `RNGFND1_GNDCLR`, `RNGFND1_POS_*` and `FLOW_POS_*`.

Names in that file are for ArduCopter 4.7.x. On 4.5 and 4.6:

| 4.7.x | 4.5 / 4.6 |
| --- | --- |
| `RNGFND1_MAX,12.0` | `RNGFND1_MAX_CM,1200` |
| `RNGFND1_MIN,0.08` | `RNGFND1_MIN_CM,8` |
| `RNGFND1_GNDCLR` (m) | `RNGFND1_GNDCLEAR` (cm) |
| `MAV3_EXT_STAT`, `MAV3_EXTRA3` | `SR2_EXT_STAT`, `SR2_EXTRA3` |
| `MAV4_OPTIONS,2` with `SERIAL4_OPTIONS,0` | `SERIAL4_OPTIONS,1024` |

With `FLOW_TYPE,5` and `RNGFND1_TYPE,10` set, an unpowered carrier or a wrong
J5 shunt blocks arming. That is intended.

## 7. Verification commands

```
# Power and thermals
rpi-eeprom-config | grep PSU_MAX_CURRENT
vcgencmd get_config usb_max_current_enable
vcgencmd get_throttled
vcgencmd pmic_read_adc EXT5V_V
vcgencmd measure_temp

# UART0 (stop the router first; fit one shunt across carrier J7 pins 1 and 2 for the loopback)
ls -l /dev/ttyAMA0 /dev/serial0
sudo systemctl stop mavlink-router
stty -F /dev/ttyAMA0 921600 raw -echo
(sleep 0.3; printf 'X500\n' > /dev/ttyAMA0) & timeout 2 head -c 5 /dev/ttyAMA0
sudo systemctl start mavlink-router

# Hailo-8
lspci | grep -i hailo
hailortcli fw-control identify

# Camera
rpicam-hello --list-cameras
rpicam-hello -t 5000

# Services
systemctl status mavlink-router --no-pager
systemctl status x500-autonomy --no-pager
TOKEN=$(sudo cat /var/lib/x500/console-token)
curl -s -H "Authorization: Bearer $TOKEN" localhost:8080/api/health
curl -s -H "Authorization: Bearer $TOKEN" localhost:8080/api/state | python3 -m json.tool | head -40
```

Acceptance for the companion, with the autopilot powered. **Propellers off for
every step.** Being disarmed does not make the console inert: some commands
still act, and ARM can start the motors.

1. `/api/state` shows `connected: true`, the flight mode, a valid rangefinder
   range and a non-zero flow quality over texture.
2. The console video shows the downward camera and the detector tag names the
   active backend.
3. Switch to GUIDED from the transmitter (CH10), then back with CH6. The
   console must show no autonomy state change while idle.
4. Select GUIDED again. With the vehicle disarmed these must be refused, and
   nothing is sent to the autopilot:

   | Command | Expected answer |
   | --- | --- |
   | TAKEOFF | `vehicle is disarmed, arm first` |
   | SAFE LAND, GPS-KILL TEST, TAP-TO-ORBIT, FLY HERE | `vehicle is disarmed`. A FLY HERE target outside the limits is refused for that first |
   | START MISSION | Slide disabled without a mission. Otherwise `vehicle is disarmed`, unless the mission is refused first (`no mission known on the vehicle`, `mission is not valid`) |
   | DISARM | `already disarmed` |
   | SIM TAKEOFF, SIM LAND, INJECT HAZARD ABORT, CLEAR HAZARDS | Buttons disabled: `only available in simulation` |

   Outside GUIDED the flight commands are refused as well, with
   `flight mode is <mode>` as the reason.
5. These act on a disarmed vehicle. Use them only on purpose, and check the
   result:

   | Command | What it does while disarmed |
   | --- | --- |
   | ARM | Requests arming, see step 6 |
   | RTL, SET MODE | Request the mode at once, in any flight mode. Put the mode back with the transmitter before arming |
   | HOLD | In GUIDED: answers `holding position` and the state becomes HOLD. Leaving GUIDED then shows `YIELDED TO PILOT`. Refused in other modes |
   | RE-ENGAGE | In GUIDED: clears HOLD and the yield latch. Refused in other modes |
   | GPS RESTORE | Selects EKF source set 1 once the GPS has a steady 3D fix |
   | UPLOAD | Replaces the mission on the autopilot, if the plan is valid and home is known |
   | CLEAR (PLAN tab) | Empties the editor. With an empty editor it erases the mission on the autopilot |
   | Parameter write | Changes the autopilot. Writes are open only while disarmed; protected names and values out of range are refused |
   | USE PROFILE | Changes the companion's battery thresholds, only while disarmed |

6. ARM check. **Propellers off**, vehicle secured, hands and tools clear, the
   transmitter in hand and ready to disarm (CH5). With the flight battery
   connected an accepted ARM spins the motors.
   - Outside GUIDED, slide ARM: it must be refused with `arming from the
     console needs GUIDED`, and the vehicle stays disarmed.
   - In GUIDED the console also refuses without a heartbeat, after a pilot
     yield, during a safety RTL or LAND, or without a valid position
     (`POSITION_INVALID`, usual indoors). Otherwise it **sends the arming
     request**. A red preflight checklist does not stop it.
   - The autopilot then decides. `ARM refused` with a `COMMAND_ACK` result
     means that it did not arm, usually because of its own arming checks: read
     the reason in the status text console. `ARM accepted by the autopilot`
     means that the vehicle **is armed**: tap nothing but DISARM, at once, and
     confirm that the top bar shows `DISARMED`. If it does not, disarm with
     the transmitter.
   - `no COMMAND_ACK came back` or a time-out does not prove a refusal. Treat
     the vehicle as armed until the top bar and the motors say otherwise.

Behind mavguard-rs with `--mavguard-config` and its shipped policy (section
10), the console also refuses ARM (`arm_not_allowed`), START MISSION, SET MODE
GUIDED, mission upload and clear, and parameter writes, with `blocked by
mavguard-rs` as the reason. RTL, LAND, LOITER and BRAKE still act while
disarmed. The guard does not cover the transmitter: CH5 still arms.

## 8. iPad field console

1. Put the iPad on the same network as the Pi. In the field the simplest way
   is a hotspot on the Pi:
   `sudo nmcli device wifi hotspot ssid X500-FIELD password <choose-a-passphrase>`
2. Read the console token once on the Pi: `sudo cat /var/lib/x500/console-token`.
   Open Safari at `http://<pi address>:8080/?token=<token>`. The console sets
   a cookie and drops the token from the address. The API, the video stream
   and the WebSocket all need the token, as a bearer header, the
   `X-X500-Token` header, the `token` query parameter or that cookie; the
   page itself shows a sign-in form without it. Only the static console
   shell (CSS, JS, icons, manifest and service worker) is public, and it
   carries no telemetry or control. See "Security model" in
   docs/REFERENCE.md.
3. Share, then **Add to Home Screen**. The console then opens full screen
   with no browser chrome, in landscape or portrait. If the home screen app
   shows the sign-in form, enter the token there once.

The console makes no external requests. Every asset is served by the Pi, so it
works with no internet uplink.

Service worker note: browsers register a service worker only in a secure
context. Over plain HTTP the home screen app still runs full screen and loads
everything from the Pi, but the shell is not cached on the iPad, so the page
needs the Pi to be reachable when it opens. To get the cached shell, serve
HTTPS with a certificate the iPad trusts:

```
x500-console --connect udpin:127.0.0.1:14551 --tls-cert cert.pem --tls-key key.pem
```

## 9. First flight with autonomy

Fly these only after the maiden sequence and the flow log check, in an open
area, with the pilot holding the transmitter:

1. Hover in Loiter at 6 m. Switch CH10 to GUIDED. Tap **HOLD**. Confirm the
   vehicle holds.
2. Flip CH6. The console must show `YIELDED TO PILOT` within a fraction of a
   second and stay there until GUIDED is selected and **RE-ENGAGE** is tapped.
3. Then, one at a time: **TAP-TO-ORBIT** on a ground target, **SAFE LAND**,
   and last **GPS-KILL TEST** (flow return on EKF source set 2 with the real
   GPS still fitted).

The pilot's mode switch always wins. The companion never changes the flight
mode back to GUIDED by itself.

## 10. Latency bench with mavguard-rs

`x500-latency --mode bench` times the path from an OV9281 frame through the
Hailo-8 and mavguard-rs to the Pixhawk 6C and back. It has not been run on
this hardware yet. The first run on the airframe produces the first measured
numbers.

Conditions: vehicle on the bench, **disarmed, propellers off**, autopilot
powered. The harness refuses to start when the autopilot reports armed and
stops if it becomes armed.

mavguard-rs has to own the TELEM2 UART for this run, so the router and the
autonomy service are stopped first. The service also holds the camera.

```
sudo systemctl stop x500-autonomy mavlink-router

# mavguard-rs with its shipped configuration: /dev/ttyAMA0 at 921600 on the
# autopilot side, tcp-listen on 127.0.0.1 port 5770 for companions
mavguard --config config/x500_v2.toml --check
sudo mavguard --config config/x500_v2.toml &

cd /opt/x500-autonomy-stack
.venv/bin/x500-latency selftest
.venv/bin/x500-latency --mode bench --hef /path/to/model.hef --frames 1000 --json --out bench-latency.json
```

Any HEF with an NMS output works for timing (`--hef-format mask` for a
segmentation network). No hazard model has been trained for this stack, so
the detections of a stock model mean nothing here. Only the stage times do.

Read the result before trusting it:

- `provenance.measured_on_hardware` must be `true`, and `provenance.host.board`
  should name the Raspberry Pi 5.
- `decisions.guard_states` shows the mavguard-rs supervisor state during the
  run. Disarmed on the bench it is expected to be `YIELDED_TO_PILOT` or
  `AWAITING_VEHICLE`, in which the guard holds setpoints back and still
  forwards the read-only probe that `t_mavguard_rtt` is measured with.
- `dropped_frames` and the exit status: 3 means a device is missing, 4 means
  the guard or the autopilot did not answer, 5 means the autopilot was armed.

To check one stage at a time, replace the others with stand-ins. The report
then says "Partial bench run" and never claims a hardware measurement:

```
.venv/bin/x500-latency --mode bench --camera synthetic --detector opencv --frames 200   # guard link only
```

To run the field console behind the guard as well, point it at the guard's
companion port and at the same configuration file. The console then refuses
what the guard would refuse (ARM, START MISSION, GUIDED and AUTO, mission and
parameter writes) with the guard's reason code instead of sending it:

```
.venv/bin/x500-console --connect tcp:127.0.0.1:5770 --mavguard-config /path/to/mavguard-rs/config/x500_v2.toml \
    --host 0.0.0.0 --token-file /var/lib/x500/console-token
```

Arm with the RC switch and start a mission with the AUTO switch. HOLD, RTL,
LAND and disarm go through the guard.

Afterwards stop mavguard-rs and start the services again:

```
sudo pkill mavguard
sudo systemctl start mavlink-router x500-autonomy
```
