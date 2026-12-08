"""Live ArduCopter SITL harness for the end-to-end tests.

Each test gets a fresh `arducopter` process, the real companion stack on the
SERIAL0 link (system 1, component 191) and a separate ground-station link on
SERIAL1 that plays the pilot: it arms, takes off, flies to a start point and
moves the flight mode switch through RC overrides.

The simulator binary comes from ARDUPILOT_HOME:

    export ARDUPILOT_HOME=/path/to/ardupilot     # with build/sitl/bin/arducopter
    pytest tests/sitl -m sitl

What SITL does and does not provide here:

* Flight dynamics, EKF3, GUIDED, LAND, fence and failsafe logic are the real
  ArduCopter code. The airframe is the stock SITL quad-X, not a tuned X500.
* The camera is synthetic. It is rendered from the simulator ground truth
  (SIM_STATE), so EKF drift shows up in the image exactly as it would in flight.
* The simulated rangefinder cannot see obstacles that exist only in the
  companion-side scene, so the companion adds them to the range profile itself
  (StackConfig.range_profile_overlay).
"""

from __future__ import annotations

import math
import os
import random
import socket
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable

os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402

from x500_companion.config import StackConfig  # noqa: E402
from x500_companion.mavlink_client import MavlinkClient  # noqa: E402
from x500_companion.orchestrator import Orchestrator  # noqa: E402
from x500_companion.perception.camera import SyntheticOV9281Camera, telemetry_pose_provider  # noqa: E402
from x500_companion.sim.world import GroundWorld  # noqa: E402
from x500_companion.telemetry import MODE_NUMBERS  # noqa: E402

M = mavutil.mavlink
ROOT = Path(__file__).resolve().parents[1]
SITL_PARM = ROOT / "params" / "sitl_x500_autonomy.parm"
HOME = "-35.363261,149.165230,584,0"
RC_IGNORE = 65535


def ardupilot_home() -> Path | None:
    value = os.environ.get("ARDUPILOT_HOME")
    if not value:
        return None
    home = Path(value)
    return home if (home / "build" / "sitl" / "bin" / "arducopter").exists() else None


def free_instance(first: int = 30, last: int = 120) -> int:
    """A SITL instance number whose ports nobody else on this machine uses.

    ArduPilot derives every port from the instance: the serial TCP ports start
    at 5760 + 10 * instance and the RC input UDP port is 5501 + 10 * instance.
    A private instance keeps this rig apart from any other simulator that is
    running on the same host.
    """
    span = last - first
    offset = random.randrange(span)
    for step in range(span):
        instance = first + (offset + step) % span
        base = 5760 + 10 * instance
        try:
            for port in (base, base + 2, base + 3):
                with socket.socket() as sock:
                    sock.bind(("127.0.0.1", port))
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.bind(("0.0.0.0", 5501 + 10 * instance))
        except OSError:
            continue
        return instance
    raise RuntimeError("no free SITL instance")


class SitlProcess:
    def __init__(self, workdir: Path, speedup: int = 1) -> None:
        home = ardupilot_home()
        if home is None:
            raise RuntimeError("ARDUPILOT_HOME does not point at an ArduPilot tree with a SITL build")
        self.workdir = Path(workdir)
        self.workdir.mkdir(parents=True, exist_ok=True)
        self.instance = free_instance()
        self.base_port = 5760 + 10 * self.instance
        defaults = "%s,%s" % (home / "Tools" / "autotest" / "default_params" / "copter.parm", SITL_PARM)
        self.command = [
            str(home / "build" / "sitl" / "bin" / "arducopter"),
            "--model", "x",
            "--speedup", str(speedup),
            "-w",
            "--defaults", defaults,
            "--home", HOME,
            "-I", str(self.instance),
        ]
        self.log_path = self.workdir / "sitl.log"
        self._log = open(self.log_path, "w")
        self.proc = subprocess.Popen(self.command, cwd=self.workdir, stdout=self._log, stderr=subprocess.STDOUT)

    @property
    def companion_uri(self) -> str:
        return "tcp:127.0.0.1:%d" % self.base_port

    @property
    def pilot_uri(self) -> str:
        return "tcp:127.0.0.1:%d" % (self.base_port + 2)

    def stop(self) -> None:
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self._log.close()

    def exit_status(self) -> str:
        code = self.proc.poll()
        return "running" if code is None else "exited with status %d" % code

    def log_tail(self, chars: int = 1500) -> str:
        try:
            return self.log_path.read_text(errors="replace")[-chars:]
        except OSError:
            return ""


class PilotLink:
    """Ground station on SERIAL1 acting as the pilot (system 255)."""

    def __init__(self, uri: str) -> None:
        self.conn = mavutil.mavlink_connection(uri, source_system=255, source_component=M.MAV_COMP_ID_MISSIONPLANNER)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._rc: dict[int, int] | None = None
        self.mode_number = -1
        self.armed = False
        self.texts: list[str] = []
        self.acks: list[tuple[int, int]] = []
        self.params: dict[str, float] = {}
        self._thread = threading.Thread(target=self._run, name="sitl-pilot", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        last_beat = 0.0
        last_rc = 0.0
        while not self._stop.is_set():
            now = time.monotonic()
            with self._lock:
                if now - last_beat >= 1.0:
                    last_beat = now
                    self.conn.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                if self._rc is not None and now - last_rc >= 0.2:
                    last_rc = now
                    self._send_rc()
            msg = self.conn.recv_match(blocking=True, timeout=0.05)
            while msg is not None:
                kind = msg.get_type()
                if kind == "HEARTBEAT" and msg.get_srcComponent() == 1 and msg.autopilot != M.MAV_AUTOPILOT_INVALID:
                    self.mode_number = int(msg.custom_mode)
                    self.armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
                elif kind == "STATUSTEXT":
                    self.texts.append(str(msg.text))
                elif kind == "COMMAND_ACK":
                    self.acks.append((int(msg.command), int(msg.result)))
                elif kind == "PARAM_VALUE":
                    self.params[str(msg.param_id)] = float(msg.param_value)
                msg = self.conn.recv_match(blocking=False)

    def _send_rc(self) -> None:
        assert self._rc is not None
        channels = [self._rc.get(i, RC_IGNORE) for i in range(1, 19)]
        self.conn.mav.rc_channels_override_send(1, 1, *channels)

    def _command(self, command: int, *params: float) -> None:
        padded = list(params) + [0.0] * (7 - len(params))
        with self._lock:
            self.conn.mav.command_long_send(1, 1, command, 0, *padded)

    # Pilot actions ------------------------------------------------------

    def set_mode(self, name: str) -> None:
        self._command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MODE_NUMBERS[name])

    def arm(self) -> None:
        self._command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    def takeoff(self, alt_m: float) -> None:
        self._command(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt_m)

    def goto_local(self, north: float, east: float, down: float) -> None:
        """A ground station fly-to in GUIDED (local NED position target)."""
        with self._lock:
            self.conn.mav.set_position_target_local_ned_send(
                0, 1, 1, M.MAV_FRAME_LOCAL_NED, 0x0DF8, north, east, down, 0, 0, 0, 0, 0, 0, 0, 0
            )

    def rc_override(self, **channels: int) -> None:
        """Hold RC overrides, e.g. rc_override(ch3=1500, ch6=1900). Re-sent at 5 Hz."""
        values = {int(key[2:]): int(value) for key, value in channels.items()}
        with self._lock:
            merged = dict(self._rc or {})
            merged.update(values)
            self._rc = merged
            self._send_rc()

    def param_read(self, name: str) -> None:
        with self._lock:
            self.conn.mav.param_request_read_send(1, 1, name.encode("ascii"), -1)

    def request_banner(self) -> None:
        self._command(M.MAV_CMD_DO_SEND_BANNER)

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)
        self.conn.close()


class WireCounter:
    """Counts what the companion actually writes to the MAVLink link."""

    def __init__(self, client: MavlinkClient) -> None:
        self.setpoints = 0
        self.mode_requests = 0
        self.last_setpoint_t = -1.0
        # Every message type the companion sent. COMMAND_LONG is split by command id.
        self.counts: dict[str, int] = {}
        client.connection.mav.set_send_callback(self._on_send)

    def snapshot(self) -> dict[str, int]:
        return dict(self.counts)

    def since(self, snapshot: dict[str, int]) -> dict[str, int]:
        """Messages sent since snapshot(), by type. Types with no new message are left out."""
        now = dict(self.counts)
        return {key: now[key] - snapshot.get(key, 0) for key in sorted(now) if now[key] != snapshot.get(key, 0)}

    def _on_send(self, msg: Any, *args: Any, **kwargs: Any) -> None:
        kind = msg.get_type()
        key = "COMMAND_LONG:%d" % msg.command if kind == "COMMAND_LONG" else kind
        self.counts[key] = self.counts.get(key, 0) + 1
        if kind == "SET_POSITION_TARGET_LOCAL_NED":
            self.setpoints += 1
            self.last_setpoint_t = time.monotonic()
        elif kind == "COMMAND_LONG" and msg.command == M.MAV_CMD_DO_SET_MODE:
            self.mode_requests += 1


class SitlRig:
    """SITL process, companion stack and pilot link for one test."""

    def __init__(self, workdir: Path) -> None:
        self.workdir = Path(workdir)
        self.sitl = SitlProcess(self.workdir / "sitl")
        self.client: MavlinkClient | None = None
        self.pilot: PilotLink | None = None
        self.orch: Orchestrator | None = None
        self.wire: WireCounter | None = None
        self.world = GroundWorld()
        self.banner: list[str] = []
        try:
            time.sleep(1.0)
            self.client = MavlinkClient(self.sitl.companion_uri)
            self.client.connect(timeout_s=60.0)
            self.wire = WireCounter(self.client)
            self.pilot = PilotLink(self.sitl.pilot_uri)
            config = StackConfig(sim_commands=True, range_profile_overlay=True)
            camera = SyntheticOV9281Camera(self.world, telemetry_pose_provider(lambda: self.client.state), config.camera)
            self.orch = Orchestrator(
                self.client, camera, config=config, world=self.world, session_dir=self.workdir / "session"
            )
            self.orch.start()
        except Exception:
            self.close()
            raise

    # Helpers ------------------------------------------------------------

    @property
    def state(self):
        return self.orch.state

    def describe(self) -> str:
        s = self.state
        events = [e["kind"] for e in list(self.orch.recorder.events)[-8:]]
        return "autonomy=%s mode=%s armed=%s alt=%.2f local=(%.1f, %.1f) events=%s" % (
            self.orch.autonomy_state, s.mode, s.armed, s.alt_rel_home_m, s.north, s.east, events,
        )

    def wait(self, condition: Callable[[], bool], timeout_s: float, what: str, tick: Callable[[], None] | None = None) -> float:
        """Poll until condition() holds. Returns the elapsed seconds."""
        start = time.monotonic()
        while time.monotonic() - start < timeout_s:
            if self.sitl.proc.poll() is not None:
                raise AssertionError(
                    "SITL %s while waiting for %s: %s" % (self.sitl.exit_status(), what, self.sitl.log_tail())
                )
            if tick is not None:
                tick()
            if condition():
                return time.monotonic() - start
            time.sleep(0.02)
        raise AssertionError("timed out after %.0f s waiting for %s (%s)" % (timeout_s, what, self.describe()))

    def events(self, kind: str) -> list[dict[str, Any]]:
        return [e for e in list(self.orch.recorder.events) if e["kind"] == kind]

    def sequence(self) -> list[str]:
        return [entry["to"] for entry in self.orch.recorder.transitions]

    def truth(self) -> tuple[float, float, float]:
        """Simulator ground truth: north, east from home and height above home."""
        s = self.state
        return s.truth_north, s.truth_east, s.truth_alt_m

    def firmware_banner(self) -> str:
        self.pilot.request_banner()
        time.sleep(1.5)
        for text in self.pilot.texts:
            if text.startswith("ArduCopter"):
                return text
        return ""

    def wait_ready(self, timeout_s: float = 120.0) -> None:
        """Wait until the EKF has an absolute position, home is set and the GPS is good."""
        s = self.state
        self.wait(lambda: s.home_known and s.ekf_pos_abs and s.truth_known and s.gps_ok, timeout_s, "EKF and GPS ready")

    def pilot_param(self, name: str, timeout_s: float = 10.0) -> float:
        """Read one parameter on the pilot link, independently of the companion."""
        self.pilot.params.pop(name, None)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.pilot.param_read(name)
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                if name in self.pilot.params:
                    return self.pilot.params[name]
                time.sleep(0.02)
        raise AssertionError("pilot link got no PARAM_VALUE for %s" % name)

    def takeoff(self, alt_m: float) -> None:
        """The pilot link arms in GUIDED and takes off. The companion stays idle."""
        s = self.state
        self.wait(lambda: s.home_known and s.ekf_pos_abs and s.truth_known and s.gps_ok, 120.0, "EKF and GPS ready")
        deadline = time.monotonic() + 90.0
        while not self.state.armed:
            if time.monotonic() > deadline:
                raise AssertionError("vehicle did not arm: %s" % self.pilot.texts[-6:])
            if self.state.mode != "GUIDED":
                self.pilot.set_mode("GUIDED")
            else:
                self.pilot.arm()
            time.sleep(1.0)
        self.pilot.takeoff(alt_m)
        self.wait(lambda: self.state.alt_rel_home_m > alt_m - 0.4, 60.0, "takeoff to %.0f m" % alt_m)
        time.sleep(2.0)

    def fly_to(self, north: float, east: float, alt_m: float, tolerance_m: float = 0.6) -> None:
        """Ground-station fly-to before the companion is asked to do anything."""
        s = self.state
        target_down = s.home_down - alt_m

        def resend() -> None:
            self.pilot.goto_local(north, east, target_down)
            time.sleep(0.3)

        self.wait(
            lambda: math.hypot(s.north - north, s.east - east) < tolerance_m
            and abs(s.alt_rel_home_m - alt_m) < 0.5
            and s.ground_speed_ms < 0.3,
            90.0,
            "fly-to (%.0f, %.0f)" % (north, east),
            tick=resend,
        )

    def land_and_disarm(self) -> None:
        if self.state.armed:
            self.pilot.set_mode("LAND")
            self.wait(lambda: not self.state.armed, 90.0, "final landing")

    def close(self) -> None:
        # Each step is isolated: a link that already dropped must not hide the
        # failure that caused it, and the simulator must always be stopped.
        for part in (self.orch and self.orch.stop, self.pilot and self.pilot.close, self.client and self.client.close):
            if part:
                try:
                    part()
                except Exception:  # noqa: BLE001
                    pass
        self.sitl.stop()

    def failure_report(self) -> str:
        """State of the rig for a failed test, kept with the session output."""
        lines = ["simulator: %s (instance %d)" % (self.sitl.exit_status(), self.sitl.instance)]
        try:
            lines.append("rig: " + self.describe())
            lines.append("transitions: %s" % self.sequence())
            lines.append("last events: %s" % [e["kind"] for e in list(self.orch.recorder.events)[-25:]])
            lines.append("pilot status texts: %s" % self.pilot.texts[-12:])
        except Exception as exc:  # noqa: BLE001
            lines.append("rig state unavailable: %r" % exc)
        lines.append("simulator log tail:")
        lines.append(self.sitl.log_tail(4000))
        return "\n".join(lines)
