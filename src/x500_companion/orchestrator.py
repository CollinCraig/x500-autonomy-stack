"""Deterministic control loop that ties the stack together.

One tick does, in order:

1. drain MAVLink telemetry and step the mission and parameter protocols,
2. execute queued operator commands,
3. evaluate the safety envelope, apply its verdict and follow up any safety
   mode request (RTL or LAND) until the vehicle reports the mode,
4. read a camera frame and run perception (hazards, SLZ fusion, home pad),
5. step the active controller and send its filtered output,
6. record events and publish a snapshot for the field console.

Perception runs after commands and the envelope, and every stage that only
gathers information is isolated: an exception there is logged (rate
limited) and the tick carries on. A failing camera, detector or protocol step
can therefore never keep the console HOLD and RTL buttons or the geofence,
battery and link checks from running. If the tick itself keeps failing, the
loop failsafe in _run takes over.

Logging never stands between a decision and the link. Every safety path sends
its mode request first and records the event afterwards, and every event goes
through _event, which counts a recorder fault (a full SD card, a closed file)
instead of raising it.

Safety precedence: the pilot outranks the safety envelope, and the envelope
outranks the console operator. A safety RTL or LAND (envelope, RTL fallback,
loop failsafe) is never replaced or downgraded from the console: an operator
RTL or LAND of the same mode is a no-op, and every other console mode change
(GUIDED, LOITER, ALT_HOLD, POSHOLD, BRAKE), HOLD, re-engage, takeoff, arm or
new manoeuvre is refused while it is pending or in force. Only an operator
LAND may replace a safety RTL, and it is then followed up as a safety request.
Only the pilot's transmitter cancels a safety RTL or LAND: a flight mode the
vehicle reports that the companion did not request. A late report of a mode
the companion requested earlier in the same safety episode (an RTL that LAND
has since replaced) is the companion's own command, not the pilot's. A mode
the operator requests while the pilot has control is retried within
MODE_CHANGE_GRACE_S and then dropped.

A mission the envelope stops is protected the same way. Until GUIDED is
confirmed or RTL or LAND has replaced it, no console command cancels the stop:
an operator RTL or LAND escalates it, HOLD changes nothing, and everything else
is refused.

No console command starts a manoeuvre, arms or takes off on a position the
envelope would call POSITION_INVALID (rejected, non-finite or stale).

Controllers never reach the link directly. Operator commands are queued and
executed inside the tick, so the loop stays single-threaded and repeatable.

The ground station functions sit on the same loop. The mission and parameter
protocols are stepped here, so their transfers share the one thread that owns
the link. The blocking calls (mission_upload, mission_download, param_write
and friends) are made from API threads and wait for the loop to finish the
transfer.

Supervisor states: IDLE, HOLD, RTL, FAULT and YIELDED_TO_PILOT from v1, plus
MISSION while the vehicle flies an AUTO mission the companion started.
"""

from __future__ import annotations

import math
import queue
import struct
import threading
import time
from collections import deque
from dataclasses import replace
from pathlib import Path
from typing import Any, Callable

import cv2

from .battery_profiles import PROFILES, BatteryProfile, get_profile, profile_for_safety
from .config import StackConfig
from .controllers.base import Action, ControlContext, ControlOutput, Controller
from .controllers.goto import GotoController
from .controllers.gps_denied_return import GpsDeniedReturnController
from .controllers.slz_landing import SLZLandingController
from .controllers.standoff_orbit import OrbitPlanError, StandoffOrbitController
from .geometry import CameraPose, ground_to_pixel
from .linkops import GuardBlocked, LinkOpError, SerialGate
from .mavlink_client import MavlinkClient
from .mission import (
    HomePoint,
    MissionItem,
    WireItem,
    MissionProtocol,
    from_wire,
    items_match,
    mission_metrics,
    to_wire,
    validate_mission,
    with_home_altitude,
)
from .param_inspector import ParamInspector
from .perception.camera import CameraFrame, CameraSource
from .perception.detector import DetectionResult, HazardDetector, OpenCVHazardDetector
from .perception.home_pad import HomePadLock, HomePadTracker
from .perception.slz_fusion import SLZFusionEngine, SLZSolution
from .preflight import preflight_report
from .rc import RcConfig, decode_rc
from .recorder import FlightRecorder
from .safety import SafetyAction, SafetyEnvelope, SafetyVerdict, Setpoint, position_valid
from .telemetry import VehicleState

HOLD_SETPOINT_S = 1.5
# A hold without a trusted position sends a zero velocity, repeated at this interval.
HOLD_STOP_RESEND_S = 0.5
SIM_COMMANDS = frozenset({"takeoff", "inject_hazard", "clear_hazards", "land_now"})
# Flight modes the operator may select from the console.
OPERATOR_MODES = frozenset({"GUIDED", "LOITER", "ALT_HOLD", "POSHOLD", "BRAKE", "LAND", "RTL"})
# Commands that stay queued when submit() gives up waiting for the loop.
STOPPING_COMMANDS = frozenset({"hold", "rtl", "land_now"})
# Modes an AUTO mission may be in by itself.
MISSION_MODES = frozenset({"AUTO"})
MISSION_START_GRACE_S = 6.0
# After a start is given up, a late switch to AUTO is still taken under supervision for this long.
MISSION_LATE_START_S = 10.0
MODE_CHANGE_GRACE_S = 4.0
# A failing tick stage is logged at most this often.
STAGE_ERROR_LOG_S = 2.0
# Consecutive perception faults before a vision-dependent manoeuvre is stopped
# (Controller.vision_dependent: the SLZ landing, the orbit and the visual home
# landing of the GPS-denied return).
PERCEPTION_FAULT_ABORT = 3
# Consecutive control loop exceptions before the loop failsafe takes over.
LOOP_FAILSAFE_ERRORS = 5
# Safety mode requests (RTL, LAND): resend period, how long RTL may stay
# unconfirmed before LAND replaces it, and the attempts before the alarm.
SAFETY_MODE_RESEND_S = 1.0
SAFETY_RTL_CONFIRM_S = 3.0
SAFETY_MODE_MAX_ATTEMPTS = 10
# Flight modes that satisfy a safety mode request.
SAFETY_MODE_CONFIRMS = {"RTL": frozenset({"RTL", "LAND"}), "LAND": frozenset({"LAND"})}
MAV_CMD_DO_SET_MODE = 176
MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_MISSION_START = 300
MAV_CMD_COMPONENT_ARM_DISARM = 400
# MAV_RESULT values that are not a refusal: ACCEPTED and IN_PROGRESS.
_MODE_ACK_OK = frozenset({0, 5})
MAV_RESULT_DENIED = 2
MAV_RESULT_NAMES = {
    0: "ACCEPTED",
    1: "TEMPORARILY_REJECTED",
    2: "DENIED",
    3: "UNSUPPORTED",
    4: "FAILED",
    5: "IN_PROGRESS",
    6: "CANCELLED",
}
# How long submit() waits for the COMMAND_ACK of ARM, TAKEOFF and a mode
# change. ArduCopter and mavguard-rs both answer at once; no answer at all is
# reported as NO_ACK, never as a success.
COMMAND_ACK_WAIT_S = 2.0
# After an abort of a mission start that was not confirmed yet: only a GUIDED
# report received later than this (one heartbeat period and a margin) is trusted.
MISSION_ABORT_SETTLE_S = 1.5
LEGACY_READBACK_TOLERANCE_DEG = 2e-5
# How long a mission operation waits for the one before it (an upload and its readback).
MISSION_QUEUE_TIMEOUT_S = 90.0
# Disarm: the most a landed vehicle may show in height, ground speed and vertical speed.
LANDED_MAX_HEIGHT_M = 0.5
LANDED_MAX_SPEED_MS = 0.5
LANDED_MAX_VERTICAL_MS = 0.3
SNAPSHOT_TRAIL_POINTS = 300
SNAPSHOT_MISSION_ITEMS = 150
SNAPSHOT_LOG_LINES = 80
CONSOLE_LOG_MAX = 300
# MAV_SEVERITY of companion events in the status text console (default 6, INFO).
_EVENT_SEVERITY = {
    "LINK_LOST": 2,
    "SAFETY_LAND": 2,
    "LOOP_ERROR": 2,
    "LOOP_FAILSAFE": 2,
    "SAFETY_MODE_UNCONFIRMED": 2,
    "SAFETY_MODE_FALLBACK": 2,
    "STAGE_ERROR": 3,
    "RECORDER_ERROR": 3,
    "PERCEPTION_FAULT": 3,
    "SAFETY_MODE_RETRY": 4,
    "HAZARD_ABORT": 3,
    "SLZ_FAILED": 3,
    "ATTITUDE_LOST": 3,
    "CENTER_FAILED": 3,
    "CENTER_TIMEOUT": 4,
    "DEGRADED_FLOW": 3,
    "PILOT_OVERRIDE": 4,
    "SAFETY_RTL": 4,
    "SAFETY_HOLD": 4,
    "SAFETY_CLAMP": 4,
    "GOTO_TIMEOUT": 4,
    "GOTO_REJECTED": 4,
    "MISSION_REJECTED": 4,
    "MISSION_ABORT": 4,
    "PARAM_REJECTED": 4,
}
# Events that are too frequent for the status text console.
_QUIET_EVENTS = frozenset({"ORBIT_FRAME"})


def _as_on_the_wire(entry: WireItem) -> WireItem:
    """An item in the numbers the link carries (float32). current only marks the item being flown."""
    names = ("z", "param1", "param2", "param3", "param4")
    values = {name: struct.unpack("<f", struct.pack("<f", getattr(entry, name)))[0] for name in names}
    return replace(entry, current=0, **values)


class Orchestrator:
    def __init__(
        self,
        client: MavlinkClient,
        camera: CameraSource,
        *,
        config: StackConfig | None = None,
        world: Any | None = None,
        detector: HazardDetector | None = None,
        detector_note: str = "",
        session_dir: Path | str | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.config = config or StackConfig()
        self.client = client
        self.camera = camera
        self.world = world
        self.clock = clock
        self.detector: HazardDetector = detector or OpenCVHazardDetector()
        self.detector_note = detector_note or "%s detector" % self.detector.name
        self.session_dir = Path(session_dir) if session_dir else None
        self.intrinsics = camera.intrinsics
        self.safety = SafetyEnvelope(self.config.safety)
        self.fusion = SLZFusionEngine(self.intrinsics, self.config.slz, self.config.safety)
        self.tracker = HomePadTracker(self.intrinsics)
        self.recorder = FlightRecorder(self.session_dir)
        self.slz = SLZLandingController(self.config.slz)
        self.gps_denied = GpsDeniedReturnController(self.config.gps_denied)
        self.orbit = StandoffOrbitController(self.config.orbit)
        self.goto = GotoController(self.config.goto)
        self.battery_profile: BatteryProfile = profile_for_safety(self.config.safety)
        self.rc_config = RcConfig()
        self.console_log: deque[dict[str, Any]] = deque(maxlen=CONSOLE_LOG_MAX)
        self._log_seq = 0
        self.recorder.event_listeners.append(self._on_recorder_event)
        self.mission = MissionProtocol(client, clock, waiter=self.wait_event)
        # One mission operation at a time, from its first message to the cache
        # update, so the result of an older one never lands on a newer one.
        self._mission_gate = SerialGate("mission operation", MISSION_QUEUE_TIMEOUT_S)
        self.params = ParamInspector(client, clock, waiter=self.wait_event)
        client.listeners.append(self.mission.handle)
        client.listeners.append(self.params.handle)
        client.listeners.append(self._on_link_message)
        # What the companion knows about the mission stored on the vehicle.
        self.vehicle_mission: list[MissionItem] | None = None
        self.vehicle_mission_home: HomePoint | None = None
        self.vehicle_mission_source = ""
        self.vehicle_mission_verified = False
        self.mission_revision = 0
        self._vehicle_mission_matched = False
        # What an upload sent, as it went over the wire, and the position tolerance of
        # each item read back. None for a download: there is nothing to compare with.
        self._vehicle_mission_request: tuple[list[MissionItem], list[float]] | None = None
        # The cached mission exactly as the vehicle holds it, home left out: what a
        # late start is compared with (see _late_start_refused).
        self._vehicle_mission_wire: list[WireItem] | None = None
        # A download is running: whether the cache is still right is not known yet.
        self._mission_downloading = False
        # The home the cached mission was last converted and validated for.
        self._vehicle_mission_checked: HomePoint | None = None
        self._mission: dict[str, Any] | None = None
        self._mode_grace: tuple[frozenset[str], float] = (frozenset(), -1.0)
        self._hold_wait_guided = False
        self._hold_wait_min_t = -1e9
        self._guided_request_t = -1e9
        # When the safety envelope stopped a mission: GUIDED must then be
        # confirmed, or RTL or LAND follows. None for an operator abort.
        self._hold_wait_safety_t: float | None = None
        # A mission was aborted, and a heartbeat after this time has yet to show
        # the vehicle out of AUTO. No command clears it: see _track_starts.
        self._abort_min_t: float | None = None
        # The RTL or LAND the operator asked for, until the vehicle has landed or
        # left it. A late mission start does not end it (see _stop_late_auto).
        self._operator_mode = ""
        # Send times of the mission starts (START and its AUTO retries) that no
        # AUTO report has used up yet: each of them may still arrive.
        self._starts_sent: list[tuple[float, int]] = []
        self._mission_seq = 0
        # AUTO is reported from a start that no run follows any more.
        self._late_auto = False
        self._last_mode = ""
        # Stepped tests and scripts set this to advance the simulated vehicle
        # while a blocking link operation waits (see wait_event).
        self.idle_pump: Callable[[], None] | None = None
        self.active: Controller | None = None
        self.supervisor = "IDLE"
        self.fault_reason = ""
        self.height_m = 0.0
        self.range_agl_m = 0.0
        self.last_frame: CameraFrame | None = None
        self.last_detection: DetectionResult | None = None
        self.last_solution: SLZSolution | None = None
        self.last_lock: HomePadLock | None = None
        self.last_lock_t = -1.0
        self.last_verdict = SafetyVerdict(False, SafetyAction.NONE, ())
        self.tick_count = 0
        self._lock = threading.RLock()
        self._commands: "queue.Queue[tuple[str, dict[str, Any], threading.Event, dict[str, Any]]]" = queue.Queue()
        # Decides between a command that starts and one submit() withdraws.
        self._claim_lock = threading.Lock()
        self._last_tick_t: float | None = None
        self._last_frame_t = -1e9
        self._last_heartbeat_t = -1e9
        self._last_stream_request_t = -1e9
        self._hold_until = -1.0
        # None in a HOLD: the position was not trusted yet, the vehicle is only stopped.
        self._hold_target: tuple[float, float, float, float | None] | None = None
        self._stop_sent_t = -1e9
        self._takeoff: dict[str, Any] | None = None
        self._save_pending = False
        self._note_times: dict[str, float] = {}
        self._jpeg: bytes = b""
        self._jpeg_seq = 0
        self._snapshot: dict[str, Any] = {}
        self._run_thread: threading.Thread | None = None
        self._stop = threading.Event()
        self.pre_tick_hooks: list[Callable[[float], None]] = []
        # Stage isolation and the loop failsafe.
        self.stage_errors: dict[str, int] = {}
        self._stage_error_t: dict[str, float] = {}
        self.perception_faults = 0
        # Due frames the camera did not return (camera.read() gave None).
        self.missing_frames = 0
        # Camera faults in a row: exceptions and missing frames alike.
        self._perception_fault_run = 0
        self._loop_errors = 0
        self._loop_failsafe_active = False
        # The safety mode request being followed up: mode, the mode the
        # vehicle was in, the reason, first and last send time, attempts.
        self._safety_mode: dict[str, Any] | None = None
        self.safety_mode_alarm = ""
        # The RTL or LAND a safety request put in force. It outlives the
        # request (which ends when the mode is reported) until the vehicle
        # lands or leaves that mode on the pilot's command.
        self._safety_latch = ""
        self._latch_reason = ""
        # The modes the companion requested in the latched safety episode,
        # with the last time each was sent (see _step_safety_latch).
        self._latch_sent: dict[str, float] = {}
        # When the vehicle reported the latched mode (see _step_safety_latch).
        self._latch_confirmed_t = -1.0
        # The same for its first report, which a repeated request does not move.
        self._latch_first_t = -1.0
        # Recorder faults that _event absorbed, and when one was last shown.
        self.recorder_errors = 0
        self._recorder_error_t = -1e9

    # Frames -------------------------------------------------------------

    @property
    def state(self) -> VehicleState:
        return self.client.state

    def local_to_world(self, north: float, east: float) -> tuple[float, float]:
        """Local EKF frame to the home-relative world frame of the scene."""
        s = self.state
        if s.truth_known:
            return s.truth_north + (north - s.north), s.truth_east + (east - s.east)
        return north - s.home_north, east - s.home_east

    def world_to_local(self, north: float, east: float) -> tuple[float, float]:
        s = self.state
        if s.truth_known:
            return s.north + (north - s.truth_north), s.east + (east - s.truth_east)
        return north + s.home_north, east + s.home_east

    @property
    def autonomy_state(self) -> str:
        if self.safety.yielded:
            return "YIELDED_TO_PILOT"
        if self.active is not None and self.active.active:
            return self.active.state
        return self.supervisor

    def _engaged(self) -> bool:
        if self.active is not None and self.active.active and self.active.commands_vehicle:
            return True
        return self.supervisor in ("HOLD", "RTL", "MISSION")

    def _expected_modes(self) -> frozenset[str]:
        # AUTO from a late start is the companion's own, see _stop_late_auto.
        late = frozenset({"AUTO"}) if self._late_auto else frozenset()
        # A controller that only supervises (GPS restore) does not decide the
        # flight mode: a mission or an RTL under it keeps its own.
        if self.active is not None and self.active.active and self.active.commands_vehicle:
            return self.active.expected_modes() | late
        modes, until = self._mode_grace
        # A mode change the companion requested takes a moment to be reported.
        extra = late | (modes if self._last_tick_t is not None and self._last_tick_t < until else frozenset())
        if self.supervisor == "RTL":
            return frozenset({"GUIDED", "RTL", "LAND"}) | extra
        if self.supervisor == "MISSION":
            return MISSION_MODES | extra
        return frozenset({"GUIDED"}) | extra

    # Link operations ----------------------------------------------------

    @property
    def loop_running(self) -> bool:
        return self._run_thread is not None and self._run_thread.is_alive()

    @property
    def link_busy(self) -> bool:
        return self.mission.busy or self.params.busy

    def wait_event(self, event: threading.Event, timeout_s: float) -> bool:
        """Wait for a link operation that the control loop is advancing.

        With the loop thread running this blocks on the event. Without it
        (stepped tests and scripts) the caller drives the loop itself: through
        idle_pump when one is set, which also advances a simulated vehicle, or
        by ticking directly.
        """
        if self.loop_running:
            return event.wait(timeout_s)
        start = self.clock()
        real_deadline = time.monotonic() + timeout_s + 5.0
        while not event.is_set():
            if self.clock() - start > timeout_s or time.monotonic() > real_deadline:
                break
            if self.idle_pump is not None:
                self.idle_pump()
            else:
                self.tick()
                time.sleep(0.002)
        return event.is_set()

    def _on_link_message(self, msg: Any, now: float) -> None:
        if msg.get_type() != "STATUSTEXT":
            return
        text = msg.text if isinstance(msg.text, str) else bytes(msg.text).decode("ascii", "replace")
        self._log(int(msg.severity), text.rstrip("\x00"), "autopilot", self.recorder._rel(now))

    def _on_recorder_event(self, record: dict[str, Any]) -> None:
        kind = record["kind"]
        if kind in _QUIET_EVENTS:
            return
        severity = _EVENT_SEVERITY.get(kind, 6)
        if kind == "COMMAND" and record["data"].get("ok") is False:
            severity = 4
        self._log(severity, "%s: %s" % (kind, record["message"]), "companion", record["t"])

    def _log(self, severity: int, text: str, source: str, rel_t: float) -> None:
        self._log_seq += 1
        self.console_log.append(
            {"seq": self._log_seq, "t": round(rel_t, 2), "severity": int(severity), "text": text, "source": source}
        )

    # Main loop ----------------------------------------------------------

    def tick(self, now: float | None = None) -> None:
        with self._lock:
            now = self.clock() if now is None else now
            dt = 0.0 if self._last_tick_t is None else max(0.0, now - self._last_tick_t)
            self._last_tick_t = now
            self.tick_count += 1
            for hook in list(self.pre_tick_hooks):
                self._guarded("pre_tick_hook", now, hook, now)
            self._guarded("link_poll", now, self.client.poll)
            self._guarded("mission_starts", now, self._track_starts, now)
            self._guarded("mission_protocol", now, self.mission.step, now)
            self._guarded("param_protocol", now, self.params.step, now)
            self._guarded("housekeeping", now, self._housekeeping, now)
            state = self.state
            state.age_sensors(now, self.config.safety.sensor_timeout_s)
            self._guarded("height", now, self._update_height, state, now)
            self._guarded("mission_home", now, self._refresh_vehicle_mission)
            # Operator commands and the safety envelope run before perception,
            # so a camera or detector fault cannot hold them up. The pilot
            # comes before both: see _pilot_took_over.
            self._drain_commands(now, refuse=self._pilot_took_over(state, now))
            self._guarded("takeoff", now, self._step_takeoff, now)
            self._guarded("mission", now, self._step_mission, now)
            self._guarded("hold_wait", now, self._step_hold_wait, now)
            verdict = self.safety.evaluate(
                state, now, engaged=self._engaged(), expected_modes=self._expected_modes()
            )
            self.last_verdict = verdict
            self._apply_verdict(verdict, now)
            self._step_safety_mode(now)
            frame = self._perceive_guarded(state, now)
            self._control(verdict, frame, now, dt)
            # The recorder comes after every decision of the tick, and a
            # recorder fault (a full SD card) is logged, never raised.
            self._guarded("recorder", now, self._record, state, now)
            # So does the console snapshot: a display fault is not a control
            # fault and must not trip the loop failsafe.
            self._guarded("publish", now, self._publish, now)

    def _pilot_took_over(self, state: VehicleState, now: float) -> bool:
        """True on the tick in which the pilot's mode change arrived.

        Judged before the queued commands run. A queued GUIDED would
        otherwise count the pilot's mode as one the vehicle is just leaving,
        and take the vehicle back.
        """
        if self.safety.yielded:
            return False
        verdict = self.safety.evaluate(state, now, engaged=self._engaged(), expected_modes=self._expected_modes())
        if not verdict.yielded:
            return False
        self.last_verdict = verdict
        self._apply_verdict(verdict, now)
        return True

    def _record(self, state: VehicleState, now: float) -> None:
        reason = self.active.reason if self.active is not None else self.fault_reason
        name = self.active.name if self.active is not None else None
        self.recorder.update(now, state, self.autonomy_state, name, reason)
        self.recorder.sample(now, state, self.autonomy_state)
        if self._save_pending:
            # Saved after the recorder has logged the final transition.
            self._save_pending = False
            self.recorder.save(state, self.client.setpoints_sent, self.safety.clamp_count)

    def _event(self, now: float, kind: str, message: str, data: dict[str, Any] | None = None) -> None:
        """Record an event without ever raising.

        The recorder writes to the SD card. A full card or a closed file must
        never hold up a mode request or a failsafe, so a recorder fault here is
        counted and shown in the console log (rate limited), and the caller
        carries on.
        """
        try:
            self.recorder.event(now, kind, message, data)
        except Exception as exc:  # never let logging block the control path
            self.recorder_errors += 1
            if now - self._recorder_error_t >= STAGE_ERROR_LOG_S:
                self._recorder_error_t = now
                try:
                    self._log(3, "RECORDER_ERROR: %s not recorded: %s" % (kind, exc), "companion", self.recorder._rel(now))
                except Exception:
                    pass

    def _guarded(self, stage: str, now: float, fn: Callable[..., Any], *args: Any) -> Any:
        """Run one tick stage. An exception is logged and the tick goes on."""
        try:
            return fn(*args)
        except Exception as exc:  # isolate the stage, keep the safety path running
            self._stage_error(stage, now, exc)
            return None

    def _stage_error(self, stage: str, now: float, exc: BaseException) -> None:
        count = self.stage_errors.get(stage, 0) + 1
        self.stage_errors[stage] = count
        if now - self._stage_error_t.get(stage, -1e9) >= STAGE_ERROR_LOG_S:
            self._stage_error_t[stage] = now
            kind = "PERCEPTION_FAULT" if stage == "perception" else "STAGE_ERROR"
            self._event(now, kind, "%s failed: %s" % (stage, exc), {"stage": stage, "count": count})

    def _perceive_guarded(self, state: VehicleState, now: float) -> CameraFrame | None:
        """Perception with fault isolation. A fault returns no frame.

        A camera fault is an exception anywhere in perception, or a frame that
        is due and does not come (camera.read() returns None: no camera
        attached, an unplugged CSI cable, a stalled driver). Both count
        towards the same run: PERCEPTION_FAULT_ABORT faults in a row stop any
        manoeuvre that needs the camera in its current state
        (Controller.vision_dependent), the visual home landing of the
        GPS-denied return included, with HOLD. A missing frame never lets a
        visual landing descend blind on NO_VISUAL_LOCK.
        """
        period = 1.0 / max(self.config.camera.fps, 0.1)
        if now - self._last_frame_t < period - 1e-3:
            return None  # not due yet: no fault
        try:
            frame = self._perceive(state, now)
        except Exception as exc:  # camera, detector, fusion or encoder fault
            self.perception_faults += 1
            self._perception_fault(now, exc)
            return None
        if frame is None:
            self.missing_frames += 1
            self._perception_fault(now, None)
            return None
        self._perception_fault_run = 0
        return frame

    def _perception_fault(self, now: float, exc: BaseException | None) -> None:
        """Count one camera fault (exc None: the camera returned no frame) and
        stop a vision-dependent manoeuvre after PERCEPTION_FAULT_ABORT in a row."""
        # Try again at the camera rate, not at the loop rate.
        self._last_frame_t = now
        self._perception_fault_run += 1
        active = self.active
        vision = active is not None and active.active and active.vision_dependent()
        stop = vision and self._perception_fault_run >= PERCEPTION_FAULT_ABORT
        reason = "PERCEPTION_FAULT"
        if stop:
            # Stop first, log after: logging can never hold up the HOLD.
            self._abort_active("HOLD", now, reason)
            self._enter_hold(now, reason)
        if exc is not None:
            self._stage_error("perception", now, exc)
        elif vision:
            # Without a camera at all (NullCamera) every frame is missing: that
            # is only reported while a manoeuvre needs the camera.
            self._stage_error("perception", now, RuntimeError("camera returned no frame"))
        if stop:
            what = "camera or detector failing" if exc is not None else "camera returned no frame"
            self._event(now, "SAFETY_HOLD", "%s, vision manoeuvre stopped" % what, {"reasons": [reason]})

    def _housekeeping(self, now: float) -> None:
        if now - self._last_heartbeat_t >= 1.0:
            self._last_heartbeat_t = now
            self.client.send_heartbeat()
        s = self.state
        stale = s.local_t < 0.0 or now - s.local_t > 2.0 or s.ekf_t < 0.0 or s.attitude_t < 0.0
        stale = stale or not (s.home_known and s.origin_known)
        interval = 3.0 if stale else 30.0
        if s.connected and now - self._last_stream_request_t >= interval:
            self._last_stream_request_t = now
            self.client.request_streams(include_sim=True)

    def _update_height(self, state: VehicleState, now: float) -> None:
        agl_override = None
        if self.config.range_profile_overlay and self.world is not None and state.range_valid:
            wn, we = self.local_to_world(state.north, state.east)
            agl_override = max(0.05, state.agl_m - self.world.height_at(wn, we))
        self.range_agl_m = state.agl_m if agl_override is None else agl_override
        self.height_m = self.fusion.update_range(state, now, agl_override)

    def _perceive(self, state: VehicleState, now: float) -> CameraFrame | None:
        """Read and process one frame. Called when a frame is due; None means
        the camera returned no frame (see _perceive_guarded)."""
        frame = self.camera.read()
        if frame is None:
            return None
        self._last_frame_t = now
        self.last_frame = frame
        detection = self.detector.detect(frame.image, self.fusion.patch_px(self.height_m))
        detection.frame_seq = frame.seq
        detection.timestamp = now
        self.last_detection = detection
        self.last_solution = self.fusion.update(detection, state, now, self.height_m)
        lock = None
        if state.attitude_fresh(now):  # an old attitude puts the pad in the wrong place
            lock = self.tracker.locate(frame.image, self.height_m, state.roll, state.pitch, state.yaw, now)
        self.last_lock = lock
        if lock is not None:
            self.last_lock_t = now
        ok, encoded = cv2.imencode(".jpg", frame.image, [cv2.IMWRITE_JPEG_QUALITY, self.config.camera.jpeg_quality])
        if ok:
            self._jpeg = encoded.tobytes()
            self._jpeg_seq = frame.seq
        return frame

    def _context(self, now: float, dt: float, frame: CameraFrame | None) -> ControlContext:
        return ControlContext(
            now=now,
            dt=dt,
            state=self.state,
            intrinsics=self.intrinsics,
            safety=self.config.safety,
            fusion=self.fusion,
            height_m=self.height_m,
            frame=frame,
            last_frame=self.last_frame,
            slz=self.last_solution,
            slz_fresh=frame is not None,
            home_lock=self.last_lock if frame is not None else None,
            sim_mode=self.config.sim_commands,
        )

    # Safety -------------------------------------------------------------

    def _abort_active(self, forced_state: str, now: float, reason: str) -> None:
        if self.active is not None:
            if self.active.active:
                self.active.force(forced_state, now, reason)
                self._save_pending = True
            self.active = None
        self._hold_until = -1.0
        self._takeoff = None
        run = self._mission
        if run is not None and "late_until" not in run:
            self._abort_min_t = now if run["started"] else now + MISSION_ABORT_SETTLE_S
        self._mission = None
        self._hold_wait_guided = False
        self._hold_wait_safety_t = None

    def _apply_verdict(self, verdict: SafetyVerdict, now: float) -> None:
        state = self.state
        action = verdict.action
        if action == SafetyAction.YIELD:
            if self.supervisor != "YIELDED_TO_PILOT":
                self._abort_active("YIELDED_TO_PILOT", now, "pilot selected %s" % state.mode)
                self.supervisor = "YIELDED_TO_PILOT"
                self.fault_reason = "pilot selected %s" % state.mode
                self.recorder.override_count += 1
                age = None if self.client.last_setpoint_t < 0 else round(now - self.client.last_setpoint_t, 3)
                self._event(
                    now,
                    "PILOT_OVERRIDE",
                    "flight mode left GUIDED, autonomy yielded",
                    {"mode": state.mode, "last_setpoint_age_s": age, "setpoints_sent": self.client.setpoints_sent},
                )
        elif action == SafetyAction.DISENGAGE:
            if self.supervisor != "FAULT":
                if self._safety_stop_pending():
                    # Not confirmed and now lost with the link: followed up once it is back.
                    self._replace_safety_stop(self._safety_fallback_mode(now), now, "link lost")
                self._abort_active("FAULT", now, "link lost")
                self.supervisor = "FAULT"
                self.fault_reason = "LINK_LOST"
                self.recorder.link_losses += 1
                self._event(now, "LINK_LOST", "autopilot heartbeat timed out, autonomy disengaged")
        elif action == SafetyAction.LAND:
            reasons = ",".join(verdict.reasons)
            # The mode request goes out first: nothing after it can hold it up.
            self._request_safety_mode("LAND", now, reasons)
            self._abort_active("FAULT", now, reasons)
            self.supervisor = "FAULT"
            self.fault_reason = reasons
            self._event(now, "SAFETY_LAND", "safety envelope commanded LAND", {"reasons": verdict.reasons})
        elif action == SafetyAction.RTL:
            if self.supervisor != "RTL" or self._operator_rtl_in_progress():
                reasons = ",".join(verdict.reasons)
                # Without a GPS position RTL cannot navigate. Land instead.
                if self._safety_fallback_mode(now) == "LAND":
                    self._request_safety_mode("LAND", now, reasons)
                    self._abort_active("RTL", now, reasons)
                    self.supervisor = "FAULT"
                    self.fault_reason = reasons + " (GPS-denied: LAND)"
                    self._event(now, "SAFETY_LAND", "safety envelope commanded LAND", {"reasons": verdict.reasons})
                else:
                    self._request_safety_mode("RTL", now, reasons)
                    self._abort_active("RTL", now, reasons)
                    self.supervisor = "RTL"
                    self.fault_reason = reasons
                    self._event(now, "SAFETY_RTL", "safety envelope commanded RTL", {"reasons": verdict.reasons})
        elif action == SafetyAction.HOLD:
            self._apply_hold_verdict(verdict, now)
        if self.supervisor == "RTL" and not state.armed and state.last_heartbeat_t >= 0:
            self.supervisor = "IDLE"

    def _apply_hold_verdict(self, verdict: SafetyVerdict, now: float) -> None:
        """Stop whatever the companion is flying, by the way out of its flight mode."""
        reasons = ",".join(verdict.reasons)
        active = self.active
        flying = active is not None and active.active and active.commands_vehicle
        if self.supervisor == "MISSION":
            # AUTO flies on by itself: it stops only when the mode changes.
            self._take_back_to_guided(now, reasons)
            self._event(now, "SAFETY_HOLD", "safety envelope stopped the AUTO mission", {"reasons": verdict.reasons})
        elif flying and "LAND" in active.expected_modes():
            # The last metre belongs to LAND, which needs no position. A hold
            # would take that mode for a pilot override: see the landing through.
            self._request_safety_mode("LAND", now, reasons)
            self._abort_active("FAULT", now, reasons)
            self.supervisor = "FAULT"
            self.fault_reason = reasons
            self._event(now, "SAFETY_LAND", "safety envelope completes the landing", {"reasons": verdict.reasons})
        elif flying:
            self._abort_active("HOLD", now, reasons)
            self._enter_hold(now, reasons)
            self._event(now, "SAFETY_HOLD", "safety envelope commanded HOLD", {"reasons": verdict.reasons})
        elif self._hold_wait_guided and self._hold_wait_safety_t is None:
            # An operator abort that GUIDED has not confirmed yet: now it must follow.
            self._hold_wait_safety_t = now
            self._mode_grace = (self._mode_grace[0], now + MODE_CHANGE_GRACE_S)
        # A GPS restore alone flies nothing: an RTL or a hold under it goes on.

    def _operator_rtl_in_progress(self) -> bool:
        """True while the RTL being flown or requested is the operator's.

        An operator RTL has no LAND fallback and the console may cancel it. A
        safety RTL verdict takes it over. An RTL the pilot has since left (the
        vehicle is back in GUIDED with no request pending) is the pilot's
        decision and is not requested again.
        """
        if self._safety_mode_in_force():
            return False
        return self._safety_mode is not None or self.state.mode == "RTL"

    def _request_mode(self, name: str, now: float) -> None:
        """Request a flight mode and tolerate the current one until the change is reported.

        Without the grace the mode the vehicle is still in (AUTO during a
        mission, or a mode the operator chose) would look like a pilot
        override on the next tick. A different mode is still an override at
        once, and so is the old mode once the grace has run out.
        """
        self._mode_grace = (frozenset({self.state.mode}), now + MODE_CHANGE_GRACE_S)
        if name == "GUIDED":
            self._send_guided(now)
        else:
            self.client.set_mode(name)

    def _send_guided(self, now: float) -> None:
        """Request GUIDED and remember when: it may arrive after a later RTL or LAND."""
        self._guided_request_t = now
        self.client.set_mode("GUIDED")

    # Safety mode requests --------------------------------------------

    def _request_safety_mode(self, name: str, now: float, reason: str, operator: bool = False) -> None:
        """Request RTL or LAND and follow it up until the vehicle reports it.

        A single COMMAND_LONG can be lost or refused. _step_safety_mode
        resends it every SAFETY_MODE_RESEND_S, reads the COMMAND_ACK and
        raises SAFETY_MODE_UNCONFIRMED when the mode never changes.

        A request from the safety envelope (operator=False) also falls back
        from RTL to LAND, and keeps the mode it left in the expected set
        while it retries, so the wait is not taken for a pilot override. It
        latches the mode (see _safety_mode_in_force), so no operator request
        can replace or downgrade it. An operator request is resent and
        alarmed only: the operator chose the mode, and when the vehicle does
        not follow, the companion stands down after the normal grace as
        before. One made while the pilot has control is retried only within
        MODE_CHANGE_GRACE_S.

        A request that replaces one the vehicle has not reported yet (an RTL
        escalated to LAND, by the RTL fallback or by an operator LAND) carries
        the earlier request's modes along: that command may still be in
        flight, and a late report of it is the companion's own request, never
        a pilot override (see _step_safety_mode). The same goes for the AUTO
        of a mission start that may still arrive (see _track_starts) and for a
        GUIDED requested within MODE_CHANGE_GRACE_S or not confirmed yet.

        Nothing is logged here. The request is stored in memory first, so a
        send that raises is still resent by _step_safety_mode, and the mode
        command goes out before the caller does anything else.
        """
        mode = self.state.mode
        prior = self._safety_mode
        # Every mode the companion has requested in this safety episode, with
        # the last time it was sent, and the modes a report of which is not a
        # pilot override while this request is pending: those, and the mode
        # the vehicle is in now. A mode it was in before an earlier request
        # of this episode is not carried along: the vehicle has left it, and
        # a return to it is the pilot's (see _step_safety_mode).
        sent: dict[str, float] = {}
        if prior is not None:
            sent.update(prior["sent"])
        elif self._safety_latch:
            sent.update(self._latch_sent)
        if "GUIDED" in sent and not self._guided_grace_active(now, sent["GUIDED"]):
            sent.pop("GUIDED", None)
        if self._start_in_flight(now) or self._late_auto:
            sent["AUTO"] = now
        if self._hold_wait_guided or now - self._guided_request_t <= MODE_CHANGE_GRACE_S:
            sent["GUIDED"] = self._guided_request_t
        sent[name] = now
        tolerated = {mode} | set(sent)
        self._safety_mode = {
            "mode": name,
            "from_mode": mode,
            "left_from": False,
            "tolerated": tolerated,
            "sent": sent,
            "reason": reason,
            "first_t": now,
            "t_sent": now,
            "attempts": 1,
            "alarm": False,
            "operator": operator,
            "yielded": self.safety.yielded,
        }
        self.safety_mode_alarm = ""
        if not operator:
            if self._safety_latch != name:
                self._latch_first_t = -1.0
            self._safety_latch = name
            self._latch_reason = reason
        self._operator_mode = name if operator else ""
        self._mode_grace = (frozenset(tolerated), now + MODE_CHANGE_GRACE_S)
        self.client.set_mode(name)

    def _clear_safety_mode(self, release_latch: bool = True) -> None:
        """Stop following up the mode request. release_latch=False keeps a
        confirmed safety mode in force (see _safety_mode_in_force), and the
        operator's RTL or LAND in mind."""
        self._safety_mode = None
        self.safety_mode_alarm = ""
        if release_latch:
            self._operator_mode = ""
            self._release_latch()

    def _release_latch(self) -> None:
        self._safety_latch = ""
        self._latch_sent = {}
        self._latch_confirmed_t = -1.0
        self._latch_first_t = -1.0

    def _safety_mode_in_force(self) -> str:
        """The safety RTL or LAND in force, or "".

        In force means requested by the safety envelope, the RTL fallback or
        the loop failsafe, and either still being followed up or reported by
        the vehicle and not yet ended (landed, or left on the pilot's
        command).
        """
        request = self._safety_mode
        if request is not None and not request["operator"]:
            return str(request["mode"])
        return self._safety_latch

    def _safety_stop_pending(self) -> bool:
        """True while a mission the safety envelope stopped may still fly on in AUTO."""
        return self._hold_wait_guided and self._hold_wait_safety_t is not None

    def _guided_grace_active(self, now: float, sent_t: float) -> bool:
        """True while a companion GUIDED sent at sent_t is still within its grace window."""
        since = self._latch_first_t if self._latch_first_t >= 0.0 else sent_t
        return now - max(sent_t, since) <= MODE_CHANGE_GRACE_S

    def _start_in_flight(self, now: float) -> bool:
        """True while a mission start the companion sent may still turn into AUTO."""
        return any(now - sent_t <= MISSION_LATE_START_S for sent_t, _ in self._starts_sent)

    def _track_starts(self, now: float) -> None:
        """Match AUTO reports with the mission starts that were sent.

        A start is sent up to a few times, and on a slow link every copy can
        arrive by itself, also after the first one was already stopped. So each
        change to AUTO uses up one start only, and the others are expected for
        MISSION_LATE_START_S. AUTO without a start left is the pilot's.

        A heartbeat from after an abort that shows another mode confirms it.
        """
        mode, before = self.state.mode, self._last_mode
        if self._abort_min_t is not None and mode != "AUTO" and self.state.last_heartbeat_t > self._abort_min_t:
            self._abort_min_t = None
        self._last_mode = mode
        self._starts_sent = [(sent_t, rid) for sent_t, rid in self._starts_sent if now - sent_t <= MISSION_LATE_START_S]
        if mode != "AUTO":
            self._late_auto = False
        elif before != "AUTO" and self._starts_sent:
            self._starts_sent.pop(0)
            self._late_auto = self._mission is None

    def _safety_reason(self) -> str:
        request = self._safety_mode
        if request is not None and not request["operator"]:
            return str(request["reason"])
        return self.fault_reason

    def _operator_safety_mode(self, name: str, now: float) -> dict[str, Any] | None:
        """Safety precedence for an operator RTL or LAND.

        A safety RTL or LAND outranks the console. An operator request never
        replaces it, so its LAND fallback, its resends and its alarm stay
        active: the same mode is already being flown and followed up, and an
        RTL never downgrades a safety LAND. Only an operator LAND may replace
        a safety RTL, because LAND is the safer of the two, and it is then
        taken over as a safety request. Either one ends a safety stop that
        GUIDED has not confirmed, as a safety request too. Returns the command
        result when the safety mode decides the outcome, None when no safety
        mode is in force.
        """
        in_force = self._safety_mode_in_force()
        if not in_force:
            if not self._safety_stop_pending():
                return None
            reason = self.fault_reason
            mode = "LAND" if name == "LAND" else self._safety_fallback_mode(now)
            self._replace_safety_stop(mode, now, "operator %s" % name)
            return {"ok": True, "message": "%s commanded, it replaces the safety stop of the mission (%s)" % (mode, reason)}
        reason = self._safety_reason()
        if name == in_force:
            return {"ok": True, "message": "%s is already commanded by the safety envelope (%s)" % (name, reason)}
        if in_force == "LAND":
            return {"ok": False, "message": "safety LAND in progress (%s): %s refused" % (reason, name)}
        self._request_safety_mode("LAND", now, "%s, operator LAND" % reason)
        return {"ok": True, "message": "LAND commanded, it replaces the safety RTL (%s)" % reason}

    def _refuse_during_safety_mode(self, what: str) -> dict[str, Any] | None:
        """A refusal while a safety RTL or LAND is in force or a safety stop is pending, else None."""
        in_force = self._safety_mode_in_force()
        if not in_force:
            if self._safety_stop_pending():
                return {
                    "ok": False,
                    "message": "the safety stop of the mission is not confirmed yet (%s): %s refused, "
                    "the pilot can take over with the transmitter" % (self.fault_reason, what),
                }
            return None
        return {
            "ok": False,
            "message": "safety %s in progress (%s): %s refused, the pilot can take over with the transmitter"
            % (in_force, self._safety_reason(), what),
        }

    def _refuse_without_position(self, what: str, now: float) -> dict[str, Any] | None:
        """A refusal while the local position is invalid or stale, else None.

        The same test as the envelope's POSITION_INVALID: a rejected
        non-finite report, or no accepted report for position_timeout_s.
        """
        if position_valid(self.state, now, self.config.safety.position_timeout_s):
            return None
        return {"ok": False, "message": "POSITION_INVALID: position is not valid or stale, %s refused" % what}

    def _mode_refused_since(self, t: float) -> bool:
        """True when the autopilot refused a DO_SET_MODE sent at or after t."""
        return any(
            ack_t > t and command == MAV_CMD_DO_SET_MODE and result not in _MODE_ACK_OK
            for ack_t, command, result in list(self.client.acks)
        )

    def _step_safety_mode(self, now: float) -> None:
        """Follow up the pending RTL or LAND request.

        Every branch that commands the vehicle does so before it updates the
        bookkeeping or logs anything, and _event never raises, so a recorder
        fault cannot hold up a resend or the LAND fallback.
        """
        request = self._safety_mode
        s = self.state
        if request is None:
            self._step_safety_latch(now)
            return
        name = request["mode"]
        attempts = request["attempts"]
        if s.mode != "AUTO" and not self._start_in_flight(now):
            # Every mission start has arrived or is too old: AUTO again is the pilot's.
            request["sent"].pop("AUTO", None)
        if s.mode in SAFETY_MODE_CONFIRMS[name]:
            # Reported: the follow-up ends, a safety mode stays in force.
            if not request["operator"]:
                self._latch_sent = dict(request["sent"])
                self._latch_confirmed_t = now
                if self._latch_first_t < 0.0:
                    self._latch_first_t = now
            self._clear_safety_mode(release_latch=False)
            if attempts > 1 or request["alarm"]:
                self._event(
                    now,
                    "SAFETY_MODE_CONFIRMED",
                    "%s confirmed after %d requests" % (name, attempts),
                    {"mode": s.mode, "attempts": attempts},
                )
            return
        if s.last_heartbeat_t >= 0.0 and not s.armed:
            # Disarmed: there is nothing left to return or land.
            self._clear_safety_mode()
            return
        if s.mode != request["from_mode"]:
            request["left_from"] = True
        guided_t = request["sent"].get("GUIDED")
        if guided_t is not None and not self._guided_grace_active(now, guided_t):
            request["sent"].pop("GUIDED", None)
            if request["from_mode"] != "GUIDED" or request["left_from"]:
                request["tolerated"] = request["tolerated"] - {"GUIDED"}
                modes, until = self._mode_grace
                self._mode_grace = (modes - {"GUIDED"}, until)
        if s.mode not in request["tolerated"]:
            # The vehicle went to a mode the companion did not ask for: the
            # pilot has taken over, and the companion never fights the pilot.
            # The vehicle still in the mode it was in, or in a mode the
            # companion requested earlier in this episode (a delayed RTL
            # that LAND has replaced), is not an override: the request is
            # resent until the vehicle reports it.
            self._clear_safety_mode()
            self._event(
                now, "SAFETY_MODE_OVERRIDDEN", "%s request dropped, pilot selected %s" % (name, s.mode), {"mode": s.mode}
            )
            return
        # The mode the vehicle was in when the request went out (AUTO during a
        # mission) is tolerated only until the vehicle leaves it. Once it has
        # (to a delayed RTL, say), going back to it is the pilot's choice.
        left = request["tolerated"] - set(request["sent"]) - {s.mode}
        if left:
            request["tolerated"] = request["tolerated"] - left
            modes, until = self._mode_grace
            self._mode_grace = (modes - left, until)
        if self.safety.yielded and not request["yielded"]:
            # The companion stood down after the request: it no longer commands the vehicle.
            self._clear_safety_mode()
            self._event(now, "SAFETY_MODE_OVERRIDDEN", "%s request dropped, yielded to the pilot" % name, {"mode": s.mode})
            return
        operator = request["operator"]
        if operator and request["yielded"] and now - request["first_t"] >= MODE_CHANGE_GRACE_S:
            # Requested while the pilot had control: retried within the mode
            # change grace, never after it. The pilot keeps the vehicle.
            self._clear_safety_mode()
            self._event(
                now,
                "SAFETY_MODE_OVERRIDDEN",
                "%s not reported within %.0f s while yielded, request dropped, the pilot keeps control"
                % (name, MODE_CHANGE_GRACE_S),
                {"mode": s.mode, "attempts": attempts},
            )
            return
        if s.heartbeat_age(now) > self.config.safety.heartbeat_timeout_s:
            # Nothing can be confirmed without a heartbeat. Resume when it is back.
            return
        refused = self._mode_refused_since(request["first_t"])
        if name == "RTL" and not operator and (refused or now - request["first_t"] >= SAFETY_RTL_CONFIRM_S):
            self._rtl_to_land(
                now,
                request["reason"],
                "refused by the autopilot" if refused else "not confirmed within %.0f s" % SAFETY_RTL_CONFIRM_S,
            )
            return
        due = now - request["t_sent"] >= SAFETY_MODE_RESEND_S
        if due and name == "RTL" and not operator and self._safety_fallback_mode(now) == "LAND":
            self._rtl_to_land(now, request["reason"], "without GPS navigation")
            return
        if due:
            request["t_sent"] = now
            request["attempts"] = attempts + 1
            request["sent"][name] = now
            if not operator:
                self._mode_grace = (frozenset(request["tolerated"]), now + MODE_CHANGE_GRACE_S)
            self.client.set_mode(name)
        if refused and not request["alarm"]:
            self._raise_mode_alarm(request, now, "refused by the autopilot")
        elif due and attempts >= SAFETY_MODE_MAX_ATTEMPTS and not request["alarm"]:
            self._raise_mode_alarm(request, now, "not confirmed after %d requests" % attempts)
        if due and request["attempts"] <= 3:
            self._event(
                now, "SAFETY_MODE_RETRY", "%s not reported yet, request %d" % (name, request["attempts"]), {"mode": s.mode}
            )

    def _rtl_to_land(self, now: float, reason: str, why: str) -> None:
        """Replace a safety RTL that is not flown, or cannot navigate, with LAND."""
        # LAND goes out first. Nothing below can hold it up.
        self._request_safety_mode("LAND", now, reason)
        self._abort_active("FAULT", now, reason)
        self.supervisor = "FAULT"
        self.fault_reason = "%s (RTL %s: LAND)" % (reason, why)
        self._event(now, "SAFETY_MODE_FALLBACK", "RTL %s, LAND requested" % why, {"reason": reason})

    def _step_safety_latch(self, now: float) -> None:
        """End a confirmed safety mode once the vehicle has landed or left it.

        With no request pending, a vehicle outside the latched mode was put
        there by the pilot with the transmitter, which outranks the safety
        envelope. The console cannot do it: every console mode change other
        than a LAND escalation is refused while a safety mode is in force.

        One exception: a mode the companion itself requested earlier in this
        episode (an RTL that LAND replaced, arriving after LAND was
        confirmed), reported within MODE_CHANGE_GRACE_S of its last send or
        of the confirmation of the latched mode, whichever is later, is that
        late command and not the pilot. The latched mode is then requested
        again. The grace runs from the confirmation too because a command
        held back on the link is delivered after the ones sent before it, and
        those include every send of the earlier mode.

        GUIDED is also a mode the pilot takes over with, so its grace runs from
        the first confirmation only: requesting the latched mode again does not
        extend it. AUTO is late when a mission start is left for it.
        """
        latch = self._safety_latch
        if not latch:
            return
        s = self.state
        landed = s.last_heartbeat_t >= 0.0 and not s.armed
        if not landed and s.mode in SAFETY_MODE_CONFIRMS[latch]:
            return
        if s.mode == "AUTO":
            late = self._late_auto
        else:
            sent_t = self._latch_sent.get(s.mode)
            since = self._latch_first_t if s.mode == "GUIDED" else self._latch_confirmed_t
            late = sent_t is not None and now - max(sent_t, since) <= MODE_CHANGE_GRACE_S
        if not landed and late:
            if latch == "RTL" and self._safety_fallback_mode(now) == "LAND":
                self._rtl_to_land(now, self._latch_reason, "without GPS navigation")
                return
            # The request goes out first. Nothing below can hold it up.
            self._request_safety_mode(latch, now, self._latch_reason)
            self._event(
                now,
                "SAFETY_MODE_RETRY",
                "late %s report after %s was confirmed, %s requested again" % (s.mode, latch, latch),
                {"mode": s.mode},
            )
            return
        self._release_latch()

    def _raise_mode_alarm(self, request: dict[str, Any], now: float, why: str) -> None:
        request["alarm"] = True
        self.safety_mode_alarm = "%s %s: vehicle still in %s" % (request["mode"], why, self.state.mode)
        self._event(
            now,
            "SAFETY_MODE_UNCONFIRMED",
            self.safety_mode_alarm,
            {"mode": request["mode"], "attempts": request["attempts"], "vehicle_mode": self.state.mode},
        )

    def _safety_fallback_mode(self, now: float) -> str:
        """RTL when it can navigate (source set 1 and a fresh GPS fix), else LAND."""
        s = self.state
        return "RTL" if s.ekf_source_set == 1 and s.gps_usable(now) else "LAND"

    def _enter_hold(self, now: float, reason: str) -> None:
        s = self.state
        self.supervisor = "HOLD"
        self.fault_reason = reason
        # A target from an old position would move the vehicle, and without a new
        # one GUIDED flies on to the last: _step_hold stops it until a position is back.
        fresh = position_valid(s, now, self.config.safety.position_timeout_s)
        yaw = s.yaw if s.attitude_fresh(now) else None
        self._hold_target = (s.north, s.east, s.down, yaw) if fresh else None
        self._hold_until = now + HOLD_SETPOINT_S
        self._stop_sent_t = -1e9

    # Control ------------------------------------------------------------

    def _control(self, verdict: SafetyVerdict, frame: CameraFrame | None, now: float, dt: float) -> None:
        controller = self.active
        if controller is not None and controller.active:
            flying = controller.commands_vehicle
            if flying and not verdict.allow_setpoints:
                return
            out = controller.step(self._context(now, dt, frame))
            self._apply_output(out, now, send_setpoint=flying and verdict.allow_setpoints)
            if not controller.active:
                self._on_controller_finished(controller, now)
            if flying:
                return
        self._step_hold(verdict, now)

    def _step_hold(self, verdict: SafetyVerdict, now: float) -> None:
        """Send the HOLD: a position target for HOLD_SETPOINT_S, then nothing.

        GUIDED flies to its last position target however old it is, so a hold
        that has no trusted position stops the vehicle with a zero velocity,
        which needs none. That is repeated until a position is back and shows
        where the vehicle has stopped: the hold target is taken there. A hold
        whose target has already gone out is not touched.
        """
        if self.supervisor != "HOLD" or self._hold_wait_guided or self.state.reported_on_ground(now):
            return
        if verdict.position_invalid:
            if now < self._hold_until:
                # Taken just before the reports stopped: it was old, or never sent.
                self._hold_target = None
            if self._hold_target is None and now - self._stop_sent_t >= HOLD_STOP_RESEND_S:
                self._stop_sent_t = now
                self._send(Setpoint.velocity(0.0, 0.0, 0.0), now)
            return
        if not verdict.allow_setpoints:
            return
        pending = self._hold_target is None
        if pending:
            self._enter_hold(now, self.fault_reason)
        if self._hold_target is not None and now < self._hold_until:
            north, east, down, yaw = self._hold_target
            self._send(Setpoint.position(north, east, down, yaw), now)
            if pending:
                self._event(now, "HOLD_SENT", "position is valid again, holding where the vehicle has stopped")

    def _on_controller_finished(self, controller: Controller, now: float) -> None:
        self.active = None
        if controller.state == "HOLD":
            self._enter_hold(now, controller.reason)
        elif controller.commands_vehicle:
            # A supervise-only controller leaves the supervisor as it was.
            self.supervisor = "IDLE"
            self.fault_reason = ""
        self._save_pending = True

    def _apply_output(self, out: ControlOutput, now: float, send_setpoint: bool) -> None:
        for event in out.events:
            self._event(now, event.kind, event.message, event.data)
        for action in out.actions:
            self._apply_action(action, now)
        if out.setpoint is not None and send_setpoint:
            self._send(out.setpoint, now)

    def _apply_action(self, action: Action, now: float) -> None:
        if action.kind == "set_mode":
            self.client.set_mode(str(action.value))
            self._event(now, "MODE_REQUEST", "companion requested %s" % action.value)
        elif action.kind == "set_ekf_source":
            self.client.set_ekf_source_set(int(action.value))
            self._event(now, "EKF_SOURCE_REQUEST", "requested EKF source set %d" % action.value)
        elif action.kind == "sim_gps":
            if self.config.sim_commands:
                enable = bool(action.value)
                # Current SITL name first, then the pre-4.6 name.
                self.client.param_set("SIM_GPS1_ENABLE", 1.0 if enable else 0.0)
                self.client.param_set("SIM_GPS_DISABLE", 0.0 if enable else 1.0)
                self._event(now, "SIM_GPS", "simulated GPS %s" % ("enabled" if enable else "disabled"))
            else:
                self._event(now, "SIM_GPS_IGNORED", "simulated GPS control is disabled outside simulation")
        elif action.kind == "change_speed":
            speed = min(float(action.value), self.config.safety.max_horizontal_speed_ms)
            self.client.change_speed(speed)
            self._event(now, "SPEED_REQUEST", "requested %.1f m/s" % speed)

    def _send(self, setpoint: Setpoint, now: float) -> None:
        filtered, notes = self.safety.filter_setpoint(setpoint, self.state, now)
        for note in notes:
            if now - self._note_times.get(note, -1e9) >= 2.0:
                self._note_times[note] = now
                self._event(now, "SAFETY_CLAMP", note)
        if filtered.kind == "global":
            self.client.send_position_target_global(filtered.lat, filtered.lon, filtered.alt_m, filtered.yaw)
        elif filtered.kind == "position":
            self.client.send_position_target(filtered.north, filtered.east, filtered.down, filtered.yaw)
        elif filtered.kind == "velocity":
            self.client.send_velocity_target(filtered.vn, filtered.ve, filtered.vd, filtered.yaw)
        else:
            self.client.send_posvel_target(
                filtered.north, filtered.east, filtered.down, filtered.vn, filtered.ve, filtered.vd, filtered.yaw
            )

    # Commands -----------------------------------------------------------

    def submit(self, name: str, timeout_s: float = 1.5, **params: Any) -> dict[str, Any]:
        """Queue an operator command and wait for the loop to execute it.

        A command the loop has not taken up in time is withdrawn, so a stalled
        loop cannot arm or start a manoeuvre long after the operator was told
        it failed. HOLD, RTL and LAND stay queued: they only make things safer.
        """
        done = threading.Event()
        result: dict[str, Any] = {}
        self._commands.put((name, params, done, result))
        if self._run_thread is None or not self._run_thread.is_alive():
            with self._lock:
                self._drain_commands(self.clock())
        if not done.wait(timeout_s):
            if name in STOPPING_COMMANDS or str(params.get("mode", "")).upper() in SAFETY_MODE_CONFIRMS:
                return {"ok": False, "message": "the control loop is not responding: %s stays queued" % name}
            with self._claim_lock:
                if "_taken" not in result:
                    result["_withdrawn"] = True
                    return {"ok": False, "message": "command timed out in the control loop and was withdrawn"}
            # The loop took it up at the last moment: report what it did.
            if not done.wait(timeout_s):
                return {"ok": False, "message": "command timed out in the control loop"}
        result.pop("_taken", None)
        confirm = result.pop("_confirm", None)
        if confirm is not None and result.get("ok"):
            result = self._confirm(result, confirm)
        return result

    # Confirmation of sent commands (API threads) ------------------------
    #
    # A command the console sends to the autopilot is only reported as a
    # success when the vehicle says so. Through mavguard-rs a refused ARM or
    # MISSION_START is answered with COMMAND_ACK DENIED: that answer, a FAILED
    # arming check or no answer at all comes back as ok false.

    def _wait_for(self, probe: Callable[[], Any], timeout_s: float) -> Any:
        """Wait until probe() returns something other than None, like wait_event."""
        value = probe()
        if value is not None:
            return value
        if self.loop_running:
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                time.sleep(0.02)
                value = probe()
                if value is not None:
                    return value
            return None
        start = self.clock()
        real_deadline = time.monotonic() + timeout_s + 5.0
        while self.clock() - start <= timeout_s and time.monotonic() <= real_deadline:
            if self.idle_pump is not None:
                self.idle_pump()
            else:
                self.tick()
                time.sleep(0.002)
            value = probe()
            if value is not None:
                return value
        return None

    def _ack_since(self, command: int, since: float) -> int | None:
        """The result of the first COMMAND_ACK for command polled after since, or None.

        A tick polls the link before it runs commands, so an ack polled in the
        same tick as the command (ack_t == since) answers an earlier one.
        """
        for ack_t, acked, result in list(self.client.acks):
            if acked == command and ack_t > since:
                return result
        return None

    def _confirm(self, result: dict[str, Any], confirm: dict[str, Any]) -> dict[str, Any]:
        if "run" in confirm:
            return self._confirm_mission_start(result, confirm)
        command, since, label = confirm["command"], confirm["since"], confirm["label"]

        def probe() -> int | None:
            with self._lock:
                return self._ack_since(command, since)

        ack = self._wait_for(probe, COMMAND_ACK_WAIT_S)
        if ack is None:
            outcome = {
                "ok": False,
                "code": "NO_ACK",
                "ack": None,
                "message": "%s sent, but no COMMAND_ACK came back within %.1f s: check the vehicle state "
                "before trying again" % (label, COMMAND_ACK_WAIT_S),
            }
        elif ack in _MODE_ACK_OK:
            outcome = {"ok": True, "code": "OK", "ack": MAV_RESULT_NAMES[ack], "message": "%s accepted by the autopilot" % label}
        else:
            name = MAV_RESULT_NAMES.get(ack, str(ack))
            hint = confirm.get("hint", "")
            if ack == MAV_RESULT_DENIED:
                message = "%s refused: the link answered COMMAND_ACK DENIED (mavguard-rs policy or the autopilot)" % label
            else:
                message = "%s refused by the autopilot: COMMAND_ACK %s" % (label, name)
            outcome = {
                "ok": False,
                "code": "COMMAND_" + name,
                "ack": name,
                "message": message + (". " + hint if hint else ""),
            }
        self._note("COMMAND_ACK", outcome["message"], {"ok": outcome["ok"], "ack": outcome["ack"], "command": command})
        merged = {key: value for key, value in result.items() if key != "message"}
        merged.update(outcome)
        return merged

    def _confirm_mission_start(self, result: dict[str, Any], confirm: dict[str, Any]) -> dict[str, Any]:
        """A mission start is a success once the vehicle reports AUTO, not when it is queued."""
        run = confirm["run"]

        def probe() -> dict[str, Any] | None:
            with self._lock:
                if run.get("started"):
                    return {"ok": True, "code": "OK", "message": "mission started: the vehicle is in AUTO (%d items)" % result.get("items", 0)}
                if self._mission is not run or "late_until" in run or self.supervisor != "MISSION":
                    denied = run.get("denied")
                    reason = self.fault_reason or "the vehicle did not enter AUTO"
                    return {
                        "ok": False,
                        "code": "COMMAND_DENIED" if denied else "MISSION_REJECTED",
                        "ack": denied,
                        "message": "START MISSION refused: %s" % reason,
                    }
                return None

        outcome = self._wait_for(probe, MISSION_START_GRACE_S + 1.0)
        if outcome is None:
            outcome = {
                "ok": False,
                "code": "MISSION_START_UNCONFIRMED",
                "message": "mission start sent, but the vehicle has not reported AUTO yet: watch the FLY tab",
            }
        merged = {key: value for key, value in result.items() if key != "message"}
        merged.update(outcome)
        return merged

    def _drain_commands(self, now: float, refuse: bool = False) -> None:
        """Run the queued commands. refuse: the pilot has just taken over, and
        the operator gave these before the console could show it."""
        while True:
            try:
                name, params, done, result = self._commands.get_nowait()
            except queue.Empty:
                return
            with self._claim_lock:
                if "_withdrawn" in result:
                    continue
                result["_taken"] = True
            if refuse:
                message = "YIELDED_TO_PILOT: the pilot has just selected %s, %s was not sent" % (self.state.mode, name)
                result.update({"ok": False, "code": "YIELDED_TO_PILOT", "message": message})
                self._event(now, "COMMAND", "%s: %s" % (name, message), {"ok": False})
                done.set()
                continue
            try:
                result.update(self._execute(name, now, params))
            except Exception as exc:  # keep the control loop alive
                result.update({"ok": False, "message": "command failed: %s" % exc})
            done.set()

    def command(self, name: str, now: float | None = None, **params: Any) -> dict[str, Any]:
        """Execute an operator command. Call from the loop thread or a test.

        This does not wait for the vehicle: a sent ARM, TAKEOFF, mode change or
        mission start reads ok here as soon as it is sent. The console goes
        through submit(), which also waits for the COMMAND_ACK (or AUTO) and
        reports a refusal as ok false.
        """
        result = self._execute(name, now, params)
        result.pop("_confirm", None)
        return result

    def _execute(self, name: str, now: float | None, params: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            now = self.clock() if now is None else now
            handler = getattr(self, "_cmd_" + name, None)
            if handler is None:
                return {"ok": False, "message": "unknown command: %s" % name}
            if name in SIM_COMMANDS and not self.config.sim_commands:
                return {"ok": False, "message": "%s is only available in simulation" % name}
            result = handler(now, **params)
            self._event(now, "COMMAND", "%s: %s" % (name, result.get("message", "")), {"ok": result.get("ok")})
            return result

    def _abort_unconfirmed(self) -> bool:
        """True until the vehicle is known to have left a mission that was aborted."""
        return self._hold_wait_guided or self._abort_min_t is not None

    def _can_start(self, now: float, replacing: Controller | None = None) -> tuple[bool, str]:
        """The checks every manoeuvre has to pass. replacing: the one the new one takes over from."""
        if self.active is not None and self.active.active and self.active is not replacing:
            return False, "busy: %s is %s (HOLD first)" % (self.active.name, self.active.state)
        if self._takeoff is not None:
            return False, "takeoff in progress"
        if self.supervisor == "MISSION":
            return False, "busy: AUTO mission in progress (HOLD first)"
        if self.supervisor == "FAULT":
            return False, "FAULT (%s): re-engage required" % self.fault_reason
        in_force = self._safety_mode_in_force()
        if in_force:
            return False, "safety %s in progress (%s)" % (in_force, self._safety_reason())
        if self._abort_unconfirmed():
            return False, "the abort of the mission is not confirmed yet"
        if not (self.state.home_known and self.state.origin_known):
            # Until both are known home is taken as the EKF origin, so the fence
            # and every return to home would be centred on the wrong point.
            return False, "HOME_UNKNOWN: home or the EKF origin has not been received"
        return self.safety.can_start(self.state, now)

    def _activate(self, controller: Controller) -> None:
        self.active = controller
        self.supervisor = "IDLE"
        self.fault_reason = ""
        self._hold_until = -1.0

    def _cmd_safe_land(self, now: float, north: float | None = None, east: float | None = None) -> dict[str, Any]:
        ok, why = self._can_start(now)
        if not ok:
            return {"ok": False, "message": why}
        if not self.state.attitude_fresh(now):
            return {"ok": False, "message": "no recent attitude report, safe landing refused"}
        self.slz.start(self._context(now, 0.0, None), north, east)
        self._activate(self.slz)
        if self.slz.site_clamped:
            return {"ok": True, "message": "safe landing started (site moved inside the geofence)"}
        return {"ok": True, "message": "safe landing started"}

    def _cmd_gps_kill(self, now: float, simulate: bool | None = None) -> dict[str, Any]:
        ok, why = self._can_start(now)
        if not ok:
            return {"ok": False, "message": why}
        ctx = self._context(now, 0.0, None)
        reasons = [r for r in self.gps_denied.degraded_reasons(ctx) if r != "EKF_POSITION_LOST"]
        if reasons:
            return {"ok": False, "message": "not ready for flow navigation: %s" % ",".join(reasons)}
        sim = self.config.sim_commands if simulate is None else (simulate and self.config.sim_commands)
        self.gps_denied.start(ctx, simulate_gps_kill=sim)
        self._activate(self.gps_denied)
        label = "GPS-kill test started (simulated GPS loss)" if sim else "GPS-denied return started (EK3_SRC2)"
        return {"ok": True, "message": label}

    def _cmd_gps_restore(self, now: float) -> dict[str, Any]:
        # The restore supervisor expects GUIDED only: started during a safety
        # RTL or LAND it would make the safety mode look like a pilot override.
        refused = self._refuse_during_safety_mode("GPS restore")
        if refused is not None:
            return refused
        if self.active is not None and self.active.active:
            return {"ok": False, "message": "busy: %s is %s (HOLD first)" % (self.active.name, self.active.state)}
        self.gps_denied.start_restore(self._context(now, 0.0, None), simulate=self.config.sim_commands)
        self.active = self.gps_denied
        return {"ok": True, "message": "GPS restore started"}

    def _cmd_orbit(
        self,
        now: float,
        u: float | None = None,
        v: float | None = None,
        north: float | None = None,
        east: float | None = None,
        radius_m: float | None = None,
        speed_ms: float | None = None,
    ) -> dict[str, Any]:
        ok, why = self._can_start(now)
        if not ok:
            return {"ok": False, "message": why}
        ctx = self._context(now, 0.0, None)
        s = self.state
        if not s.attitude_fresh(now):
            return {"ok": False, "message": "no recent attitude report, orbit refused"}
        try:
            if u is not None and v is not None:
                target = self.orbit.target_from_pixel(ctx, float(u), float(v))
                source = "tap"
            elif north is not None and east is not None:
                target = (float(north), float(east))
                source = "coordinates"
            elif self.world is not None:
                target = self.world_to_local(*self.world.inspection_target_ne)
                source = "default inspection target"
            else:
                target = (s.north + 8.0 * math.cos(s.yaw), s.east + 8.0 * math.sin(s.yaw))
                source = "default offset"
            directory = (self.session_dir or Path("sessions") / "unsaved") / ("orbit_%d" % int(now * 10))
            plan = self.orbit.start(ctx, target[0], target[1], directory, radius_m, speed_ms)
        except OrbitPlanError as exc:
            return {"ok": False, "message": str(exc)}
        self._activate(self.orbit)
        return {
            "ok": True,
            "message": "orbit started around %s (%.1f, %.1f)" % (source, target[0], target[1]),
            "target": [round(target[0], 2), round(target[1], 2)],
            "radius_m": round(plan.radius_m, 2),
            "alt_agl_m": round(plan.alt_agl_m, 2),
        }

    def _cmd_hold(self, now: float) -> dict[str, Any]:
        s = self.state
        if self.safety.yielded:
            return {"ok": False, "message": "YIELDED_TO_PILOT: the pilot has control"}
        if self._hold_wait_guided:
            # A second HOLD must not end the wait: AUTO may still be reported.
            return {"ok": True, "message": "already stopping (%s), GUIDED requested" % self.fault_reason}
        # A HOLD would cancel a safety RTL or LAND that is not reported yet.
        refused = self._refuse_during_safety_mode("HOLD")
        if refused is not None:
            return refused
        if self.supervisor == "MISSION" or (self._abort_min_t is not None and self.supervisor != "FAULT"):
            # Also after an abort by another mode that the vehicle has not left AUTO for.
            self._take_back_to_guided(now)
            message = "mission abort pending: GUIDED requested, not confirmed yet"
            if position_valid(s, now, self.config.safety.position_timeout_s):
                return {"ok": True, "message": message + ". The hold starts when the vehicle reports it"}
            return {
                "ok": True,
                "message": message + ", and the position is not valid. "
                "Use LAND or the pilot's transmitter if the vehicle does not stop",
            }
        if s.mode != "GUIDED":
            return {"ok": False, "message": "flight mode is %s, HOLD needs GUIDED" % s.mode}
        self._abort_active("HOLD", now, "operator HOLD")
        self._clear_safety_mode()
        self._enter_hold(now, "operator HOLD")
        if not position_valid(s, now, self.config.safety.position_timeout_s):
            return {
                "ok": True,
                "message": "HOLD pending: position is not valid, a stop is sent until it is. "
                "Use LAND or the pilot's transmitter if the vehicle does not stop",
            }
        return {"ok": True, "message": "holding position"}

    def _take_back_to_guided(self, now: float, safety_reason: str = "") -> None:
        """The operator takes the vehicle out of a mode the companion put it in.

        That is AUTO (a mission), RTL, or the LAND of a touchdown. GUIDED is
        requested and the position hold starts once the vehicle reports it.
        While the start of that mode is not confirmed the vehicle may still
        report GUIDED and switch a moment later, so the abort is the same in
        both cases and the hold waits for the start to settle.

        With safety_reason the safety envelope stops a mission the same way.
        The vehicle must then follow: _step_hold_wait falls back to RTL or
        LAND when GUIDED is refused or not reported, and until then no console
        command cancels the stop (_refuse_during_safety_mode).
        """
        s = self.state
        mission = self.supervisor == "MISSION"
        aborted = mission or self._abort_min_t is not None
        leaving = {s.mode} | ({"AUTO"} if aborted else {"RTL"} if self.supervisor == "RTL" else set())
        confirmed = bool((self._mission or {}).get("started")) if mission else s.mode != "GUIDED"
        self._clear_safety_mode()
        self._abort_active("HOLD", now, safety_reason or "operator ABORT")
        self.supervisor = "HOLD"
        self.fault_reason = safety_reason or (
            "operator ABORT of the AUTO mission" if aborted else "operator selected GUIDED"
        )
        self._hold_wait_guided = True
        self._hold_wait_safety_t = now if safety_reason else None
        self._hold_wait_min_t = now if confirmed else now + MISSION_ABORT_SETTLE_S
        self._hold_target = None
        self._mode_grace = (frozenset(leaving), now + MODE_CHANGE_GRACE_S)
        self._send_guided(now)
        if mission:
            who = "safety envelope" if safety_reason else "operator"
            self._event(now, "MISSION_ABORT", "%s aborted the AUTO mission, GUIDED requested" % who, {"mode": s.mode})

    def _step_hold_wait(self, now: float) -> None:
        """After such an abort: start the position hold once GUIDED is reported.

        Only a heartbeat received after the settle time counts. An older one
        still says GUIDED while the vehicle is already on its way to AUTO.
        """
        s = self.state
        if self._late_auto and self._hold_wait_safety_t is None:
            self._stop_late_auto(now)
        if self._operator_mode and self._safety_mode is None:
            if self.safety.yielded or not s.armed or s.mode not in SAFETY_MODE_CONFIRMS[self._operator_mode]:
                self._operator_mode = ""  # landed, or left on somebody's command
        if not self._hold_wait_guided:
            return
        if self.supervisor != "HOLD":
            self._hold_wait_guided = False
            self._hold_wait_safety_t = None
            return
        stopped_t = self._hold_wait_safety_t
        if s.mode == "GUIDED" and s.last_heartbeat_t > self._hold_wait_min_t:
            self._hold_wait_guided = False
            self._hold_wait_safety_t = None
            self._enter_hold(now, self.fault_reason)
        elif stopped_t is not None and (
            now - stopped_t >= SAFETY_RTL_CONFIRM_S or (s.mode != "GUIDED" and self._mode_refused_since(stopped_t))
        ):
            self._replace_safety_stop(self._safety_fallback_mode(now), now, "GUIDED not confirmed")
        elif now - self._guided_request_t >= 1.0 and now < self._mode_grace[1]:
            self._send_guided(now)

    def _stop_late_auto(self, now: float) -> None:
        """AUTO from a start that was aborted: nobody asked for it any more.

        It is stopped like a safety stop, whatever the companion was doing in
        the meantime. An operator RTL or LAND goes on. A safety RTL or LAND
        follows up by itself, and after a fault or a pilot override the
        companion no longer commands the vehicle.
        """
        if self._safety_mode is not None or self._safety_latch:
            return
        self._late_auto = False
        if self.safety.yielded or not self.state.armed:
            return
        mode = self._operator_mode or ("RTL" if self.supervisor == "RTL" else "")
        if mode:
            self._request_safety_mode(mode, now, self.fault_reason or "operator %s" % mode, operator=True)
            self._event(
                now, "MISSION_ABORT", "AUTO reported after the abort of its start, %s requested again" % mode, {"mode": "AUTO"}
            )
            return
        if self.supervisor in ("FAULT", "YIELDED_TO_PILOT"):
            return
        if self.active is not None and self.active.active and self.active.commands_vehicle:
            self._abort_active("HOLD", now, "late mission start")
        if self.supervisor != "HOLD":
            self.supervisor = "HOLD"
            self.fault_reason = "late start of an aborted mission"
        self._hold_wait_guided = True
        self._hold_wait_safety_t = now
        self._hold_wait_min_t = now
        self._hold_target = None
        self._mode_grace = (frozenset({"AUTO"}), now + MODE_CHANGE_GRACE_S)
        self._send_guided(now)
        self._event(now, "MISSION_ABORT", "AUTO reported after the abort of its start, GUIDED requested again", {"mode": "AUTO"})

    def _replace_safety_stop(self, mode: str, now: float, why: str) -> None:
        """End a safety stop that GUIDED has not confirmed with RTL or LAND."""
        reason = self.fault_reason
        # The mode request goes out first. Nothing below can hold it up.
        self._request_safety_mode(mode, now, reason)
        self._abort_active("FAULT", now, reason)
        self.supervisor = "RTL" if mode == "RTL" else "FAULT"
        self.fault_reason = "%s (%s: %s)" % (reason, why, mode)
        self._event(now, "SAFETY_MODE_FALLBACK", "safety stop, %s: %s requested" % (why, mode), {"reason": reason})

    # Ground station commands --------------------------------------------

    def _home_point(self) -> HomePoint | None:
        s = self.state
        if not s.home_known:
            return None
        return HomePoint(s.home_lat, s.home_lon, s.home_alt_m)

    def _cmd_goto(
        self,
        now: float,
        lat: float | None = None,
        lon: float | None = None,
        alt_m: float | None = None,
        speed_ms: float | None = None,
        yaw_deg: float | None = None,
    ) -> dict[str, Any]:
        cfg = self.config
        if lat is None or lon is None:
            return {"ok": False, "code": "INVALID_COORDINATE", "message": "goto needs lat and lon", "rejected": True}
        alt = float(cfg.goto.default_alt_m if alt_m is None else alt_m)
        # 1. The envelope: refuse the target before anything touches the link.
        check = self.safety.check_target(float(lat), float(lon), alt, self.state)
        if not check.ok:
            self._event(
                now, "GOTO_REJECTED", check.message, {"code": check.code, "lat": lat, "lon": lon, "alt_m": alt}
            )
            return {**check.to_dict(), "rejected": True}
        speed = cfg.safety.max_horizontal_speed_ms if speed_ms is None else float(speed_ms)
        if not (0.2 <= speed <= cfg.safety.max_horizontal_speed_ms):
            message = "speed must be between 0.2 and %.1f m/s" % cfg.safety.max_horizontal_speed_ms
            return {"ok": False, "code": "SPEED_LIMIT", "message": message, "rejected": True}
        if yaw_deg is not None and not (-360.0 <= float(yaw_deg) <= 360.0):
            message = "yaw must be between -360 and 360 degrees"
            return {"ok": False, "code": "INVALID_YAW", "message": message, "rejected": True}
        # 2. Authority: the pilot latch, the link, GUIDED and the armed state.
        if self.safety.yielded:
            return {"ok": False, "code": "YIELDED_TO_PILOT", "message": "YIELDED_TO_PILOT: the pilot has control"}
        # A new tap replaces the current GoTo target, but only once it is
        # accepted: a refused one leaves the running GoTo under supervision.
        replacing = self.active is self.goto and self.goto.active
        ok, why = self._can_start(now, replacing=self.goto if replacing else None)
        if not ok:
            return {"ok": False, "code": "REFUSED", "message": why}
        if replacing:
            self._abort_active("IDLE", now, "new GoTo target")
        yaw = None if yaw_deg is None else math.radians(float(yaw_deg))
        self.goto.start(self._context(now, 0.0, None), float(lat), float(lon), alt, speed, yaw)
        self._activate(self.goto)
        return {
            "ok": True,
            "code": "OK",
            "message": "GoTo started: %.1f m from home at %.1f m" % (check.distance_home_m, alt),
            "target": {"lat": round(float(lat), 7), "lon": round(float(lon), 7), "alt_m": round(alt, 2)},
            "distance_home_m": round(check.distance_home_m, 2),
            "speed_ms": round(speed, 2),
        }

    def _cmd_arm(self, now: float) -> dict[str, Any]:
        s = self.state
        if self.config.guard is not None:
            refused = self.config.guard.refuse_arm()
            if refused is not None:
                return refused
        if self.safety.yielded:
            return {"ok": False, "message": "YIELDED_TO_PILOT: the pilot has control"}
        refused = self._refuse_during_safety_mode("arm")
        if refused is not None:
            return refused
        if s.heartbeat_age(now) > self.config.safety.heartbeat_timeout_s:
            return {"ok": False, "message": "no autopilot heartbeat"}
        if s.armed:
            return {"ok": False, "message": "already armed"}
        if s.mode != "GUIDED":
            return {"ok": False, "message": "flight mode is %s, arming from the console needs GUIDED" % s.mode}
        refused = self._refuse_without_position("arm", now)
        if refused is not None:
            return refused
        self.client.arm(True)
        return {
            "ok": True,
            "message": "arm requested (the autopilot runs its own arming checks)",
            "_confirm": {
                "command": MAV_CMD_COMPONENT_ARM_DISARM,
                "since": now,
                "label": "ARM",
                "hint": "The motors are not armed. Arm with the RC switch",
            },
        }

    def _cmd_disarm(self, now: float) -> dict[str, Any]:
        s = self.state
        if not s.armed:
            return {"ok": False, "message": "already disarmed"}
        # The altitude below comes from the local position: a stale or
        # rejected one can still read 0 m while the vehicle climbs.
        refused = self._refuse_without_position("disarm", now)
        if refused is not None:
            return refused
        # Below home height (a slope, a roof start) is airborne just as well.
        moving = s.ground_speed_ms > LANDED_MAX_SPEED_MS or abs(s.vd) > LANDED_MAX_VERTICAL_MS
        # The range counts even beyond the sensor's window, where range_valid is false.
        high = s.range_recent(now) and s.range_m > LANDED_MAX_HEIGHT_M
        if abs(s.alt_rel_home_m) > LANDED_MAX_HEIGHT_M or moving or high:
            return {"ok": False, "message": "vehicle is airborne, disarm is only allowed on the ground"}
        # Nothing above proves a landing: the height drifts and the lidar may be
        # silent. The autopilot's own landing detector has to say so.
        if not s.reported_on_ground(now):
            return {"ok": False, "message": "the autopilot does not report the vehicle as landed, disarm refused"}
        if not self._hold_wait_guided:
            # The stop of a mission stays on watch until the vehicle reports it.
            self._abort_active("IDLE", now, "operator disarm")
        self.client.arm(False)
        return {"ok": True, "message": "disarm requested"}

    def _cmd_guided_takeoff(self, now: float, alt_m: float | None = None) -> dict[str, Any]:
        s = self.state
        cfg = self.config.safety
        alt = float(self.config.takeoff_alt_m if alt_m is None else alt_m)
        if not (cfg.alt_floor_m <= alt <= cfg.alt_ceiling_m):
            message = "takeoff altitude must be between %.1f and %.1f m" % (cfg.alt_floor_m, cfg.alt_ceiling_m)
            return {"ok": False, "message": message}
        if self.safety.yielded:
            return {"ok": False, "message": "YIELDED_TO_PILOT: the pilot has control"}
        # A takeoff would climb away from a safety RTL or LAND in progress.
        refused = self._refuse_during_safety_mode("takeoff")
        if refused is not None:
            return refused
        if self._abort_unconfirmed():
            return {"ok": False, "message": "the abort of the mission is not confirmed yet"}
        if self.active is not None and self.active.active:
            return {"ok": False, "message": "busy: %s is %s (HOLD first)" % (self.active.name, self.active.state)}
        if s.heartbeat_age(now) > cfg.heartbeat_timeout_s:
            return {"ok": False, "message": "no autopilot heartbeat"}
        if s.mode != "GUIDED":
            return {"ok": False, "message": "flight mode is %s, takeoff needs GUIDED" % s.mode}
        if not s.armed:
            return {"ok": False, "message": "vehicle is disarmed, arm first"}
        if s.alt_rel_home_m > 1.0:
            return {"ok": False, "message": "already airborne"}
        refused = self._refuse_without_position("takeoff", now)
        if refused is not None:
            return refused
        if self.config.guard is not None:
            refused = self.config.guard.refuse_takeoff()
            if refused is not None:
                return refused
        self.client.takeoff(alt)
        return {
            "ok": True,
            "message": "takeoff to %.1f m requested" % alt,
            "_confirm": {"command": MAV_CMD_NAV_TAKEOFF, "since": now, "label": "TAKEOFF to %.1f m" % alt},
        }

    def _cmd_set_mode(self, now: float, mode: str | None = None) -> dict[str, Any]:
        name = str(mode or "").upper()
        if name not in OPERATOR_MODES:
            return {"ok": False, "message": "mode must be one of %s" % ", ".join(sorted(OPERATOR_MODES))}
        if self.state.heartbeat_age(now) > self.config.safety.heartbeat_timeout_s:
            return {"ok": False, "message": "no autopilot heartbeat"}
        if self.config.guard is not None:
            refused = self.config.guard.refuse_mode(name)
            if refused is not None:
                return refused
        if name in SAFETY_MODE_CONFIRMS:
            # An operator RTL or LAND never replaces a safety RTL or LAND.
            decided = self._operator_safety_mode(name, now)
            if decided is not None:
                return decided
        else:
            # GUIDED, LOITER and the other modes would cancel a safety RTL or
            # LAND. Only the pilot's transmitter switch may do that.
            refused = self._refuse_during_safety_mode(name)
            if refused is not None:
                return refused
        if name != "GUIDED":
            # Leaving GUIDED from the console ends any manoeuvre, like the transmitter switch.
            self._abort_active("IDLE", now, "operator selected %s" % name)
            if not self.safety.yielded and self.supervisor != "FAULT":
                self.supervisor = "RTL" if name == "RTL" else "IDLE"
                self.fault_reason = "operator selected %s" % name if name == "RTL" else ""
        if name in SAFETY_MODE_CONFIRMS:
            # RTL and LAND are followed up until the vehicle reports them.
            self._request_safety_mode(name, now, "operator selected %s" % name, operator=True)
        else:
            flying = self.active is not None and self.active.active and self.active.commands_vehicle
            taken_out = self.supervisor in ("MISSION", "RTL") or (flying and self.state.mode != "GUIDED")
            if name == "GUIDED" and self._hold_wait_guided:
                self._send_guided(now)  # requested already: the wait for it goes on
            elif name == "GUIDED" and taken_out and not self.safety.yielded:
                self._take_back_to_guided(now)
            else:
                self._clear_safety_mode()
                self._request_mode(name, now)
            # RTL and LAND have their own follow-up and alarm. Every other
            # mode is reported as set only when the autopilot accepts it.
            return {
                "ok": True,
                "message": "%s requested" % name,
                "_confirm": {"command": MAV_CMD_DO_SET_MODE, "since": now, "label": name},
            }
        return {"ok": True, "message": "%s requested" % name}

    def _cmd_set_battery_profile(self, now: float, profile: str | None = None) -> dict[str, Any]:
        try:
            chosen = get_profile(profile)
        except KeyError as exc:
            return {"ok": False, "message": str(exc.args[0])}
        if self.state.armed:
            return {"ok": False, "message": "battery profile is locked while the vehicle is ARMED"}
        safety = replace(self.config.safety, batt_low_v=chosen.low_v, batt_critical_v=chosen.critical_v)
        self.config = replace(self.config, safety=safety)
        self.safety.config = safety
        # A pack judged by the wrong thresholds must not stay latched as empty.
        self.safety.reset_battery()
        self.fusion.safety = safety
        self.battery_profile = chosen
        return {"ok": True, "message": "battery profile: %s" % chosen.label, "profile": chosen.name}

    def _cmd_mission_start(self, now: float) -> dict[str, Any]:
        s = self.state
        if self.config.guard is not None:
            # MAV_CMD_MISSION_START is on mavguard-rs's permanent block list.
            return self.config.guard.refuse_mission_start()
        self._refresh_vehicle_mission()
        items = self.vehicle_mission
        if not items:
            message = "no mission known on the vehicle: upload or download one first"
            return {"ok": False, "code": "NO_MISSION", "message": message}
        validation = validate_mission(items, self._home_point(), self.config.safety)
        if not validation.ok:
            first = validation.errors[0]
            return {
                "ok": False,
                "code": first["code"],
                "message": "mission is not valid: %s" % first["message"],
                "validation": validation.to_dict(),
            }
        if self._vehicle_count_differs(items):
            message = "the vehicle reports %d mission items, expected %d: download the mission first" % (
                s.mission_total,
                len(items),
            )
            return {"ok": False, "code": "MISSION_CHANGED", "message": message}
        ok, why = self._can_start(now)
        if not ok:
            return {"ok": False, "code": "YIELDED_TO_PILOT" if self.safety.yielded else "REFUSED", "message": why}
        if s.alt_rel_home_m < 1.0 and items[0].command != "TAKEOFF":
            message = "the vehicle is on the ground and the mission does not start with TAKEOFF"
            return {"ok": False, "code": "NO_TAKEOFF", "message": message}
        self._mission_seq += 1
        self._mission = {
            "id": self._mission_seq,
            "t0": now,
            "last_request": -1e9,
            "requests": 0,
            "started": False,
            "auto_t": now,
            "seq": -1,
            "reached": s.mission_reached_count,
            "revision": self.mission_revision,
            "wire": self._vehicle_mission_wire,
        }
        self.supervisor = "MISSION"
        self.fault_reason = ""
        self._hold_until = -1.0
        self._mode_grace = (frozenset({"GUIDED", s.mode}), now + MISSION_START_GRACE_S)
        self._event(now, "MISSION_START", "AUTO mission start requested", {"items": len(items)})
        return {
            "ok": True,
            "code": "OK",
            "message": "mission start requested (%d items)" % len(items),
            "items": len(items),
            "_confirm": {"run": self._mission},
        }

    def _vehicle_count_differs(self, items: list[MissionItem]) -> bool:
        # MISSION_CURRENT.total leaves out the home slot, so it equals the item count.
        s = self.state
        return s.mission_t >= 0.0 and s.mission_total >= 0 and s.mission_total != len(items)

    def _late_start_refused(self, run: dict[str, Any]) -> str:
        """Why a start that was given up may not fly on now that it has arrived, or "".

        It was accepted for one mission. Only that one, still known and still
        valid, is taken under supervision again. It has to be the same item by
        item as the vehicle holds it: an altitude in another frame is the same
        height only until home moves.
        """
        if self._mission_downloading:
            return "the mission on the vehicle is being read"
        self._refresh_vehicle_mission()
        items, home = self.vehicle_mission, self._home_point()
        if not items or home is None:
            return "the mission on the vehicle is not known any more"
        # AUTO needs a mission, so a count of 0 is from before it and says nothing.
        recounted = self.state.mission_total > 0 and self._vehicle_count_differs(items)
        if recounted or run["wire"] is None or run["wire"] != self._vehicle_mission_wire:
            return "the mission on the vehicle has changed since"
        checked = validate_mission(items, home, self.config.safety)
        return "" if checked.ok else "mission is no longer valid: %s" % checked.errors[0]["message"]

    def _step_mission(self, now: float) -> None:
        """Supervise an AUTO mission the companion started."""
        run = self._mission
        if run is None:
            return
        s = self.state
        if "late_until" in run:
            # The start was given up. A mission that still starts must not fly unsupervised.
            idle = self.supervisor == "IDLE" and not self.safety.yielded
            if now > run["late_until"] or not idle or (self.active is not None and self.active.active):
                self._mission = None
            elif s.mode == "AUTO" and s.armed:
                refused = self._late_start_refused(run)
                if refused:
                    # Nobody started this mission: _step_hold_wait stops it in this tick.
                    self._mission = None
                    self._late_auto = True
                    self._event(now, "MISSION_REJECTED", "vehicle entered AUTO late, stopped: %s" % refused, {"mode": s.mode})
                    return
                del run["late_until"]
                run["resumed"] = True
                run["started"] = True
                run["auto_t"] = now
                self.supervisor = "MISSION"
                self.fault_reason = ""
                self._event(
                    now,
                    "MISSION_ACTIVE",
                    "vehicle entered AUTO late, mission supervision resumed",
                    {"latency_s": round(now - run["t0"], 2)},
                )
            return
        if self.supervisor != "MISSION":
            self._mission = None
            return
        if run["revision"] != self.mission_revision:
            run["revision"] = self.mission_revision
            if self._stop_invalid_mission(run, now):
                return
        if not run["started"]:
            denied = self._ack_since(MAV_CMD_MISSION_START, run["t0"])
            if denied == MAV_RESULT_DENIED and s.mode != "AUTO":
                # mavguard-rs blocks MISSION_START and answers DENIED. Retrying
                # or falling back to an AUTO mode request cannot change that.
                run["denied"] = MAV_RESULT_NAMES[denied]
                self._mission = None
                self._retire_denied_start(int(run["id"]))
                self.supervisor = "IDLE"
                self.fault_reason = "mission start refused: the link answered COMMAND_ACK DENIED (mavguard-rs policy or the autopilot)"
                self._event(now, "MISSION_REJECTED", self.fault_reason, {"mode": s.mode, "ack": run["denied"]})
                return
            if s.mode == "AUTO":
                run["started"] = True
                run["auto_t"] = now
                self._event(
                    now, "MISSION_ACTIVE", "vehicle is in AUTO", {"latency_s": round(now - run["t0"], 2)}
                )
            elif now - run["t0"] > MISSION_START_GRACE_S - 0.5:
                # As long as _track_starts expects its last copy.
                run["late_until"] = run["last_request"] + MISSION_LATE_START_S
                self.supervisor = "IDLE"
                self.fault_reason = "mission start was not accepted by the autopilot"
                self._event(now, "MISSION_REJECTED", self.fault_reason, {"mode": s.mode})
            elif now - run["last_request"] >= 1.0:
                run["last_request"] = now
                run["requests"] += 1
                self._starts_sent.append((now, int(run["id"])))
                if run["requests"] <= 2:
                    self.client.mission_start()
                else:
                    # Some firmware only starts a mission from a mode change.
                    self.client.set_mode("AUTO")
            return
        # Sequence 0 is the home slot: the autopilot reports it until the first item is loaded.
        if s.mission_seq != run["seq"] and s.mission_seq >= 1:
            run["seq"] = s.mission_seq
            self._event(
                now,
                "MISSION_ITEM",
                "mission item %d active" % s.mission_seq,
                {"seq": s.mission_seq, "total": s.mission_total},
            )
        fresh = s.mission_reached_count - run["reached"]
        if fresh > 0:
            # Several items can be reported between two ticks: log each one.
            run["reached"] = s.mission_reached_count
            for seq in list(s.mission_reached_log)[-fresh:]:
                self._event(now, "MISSION_ITEM_REACHED", "mission item %d reached" % seq, {"seq": seq})
        if not s.armed:
            self._finish_mission(now, "landed and disarmed")
        elif s.mission_state == "COMPLETE" and s.mission_t - run["auto_t"] > 2.0:
            # Reported in this run: the last mission's COMPLETE stays in the state
            # until the next MISSION_CURRENT.
            self._finish_mission(now, "mission complete")

    def _retire_denied_start(self, run_id: int) -> None:
        """One copy of this start was answered DENIED. The others may still arrive.

        The answer does not say which copy it is for, so the newest one stays
        expected: that covers every copy that can still be on its way.
        """
        for index, (_, rid) in enumerate(self._starts_sent):
            if rid == run_id:
                del self._starts_sent[index]
                return

    def _stop_invalid_mission(self, run: dict[str, Any], now: float) -> bool:
        """The cached mission has changed (home moved, or a download): stop a run it no longer allows.

        A run resumed from a late start also has to be the mission it was started for.
        """
        checked = validate_mission(self.vehicle_mission or [], self._home_point(), self.config.safety)
        if not checked.ok:
            code, reason = checked.errors[0]["code"], "mission is no longer valid: %s" % checked.errors[0]["message"]
        elif "resumed" in run and run["wire"] != self._vehicle_mission_wire:
            code, reason = "MISSION_CHANGED", "the mission on the vehicle has changed since its start"
        else:
            return False
        if run["started"] or run["requests"] > 0:
            # AUTO is flown or on its way: GUIDED has to be confirmed, or RTL or LAND follows.
            self._take_back_to_guided(now, reason)
        else:
            self._mission = None
            self.supervisor = "IDLE"
            self.fault_reason = reason
        self._event(now, "MISSION_REJECTED", reason, {"code": code, "mode": self.state.mode})
        return True

    def _finish_mission(self, now: float, reason: str) -> None:
        run = self._mission or {}
        self._mission = None
        self.supervisor = "IDLE"
        self.fault_reason = ""
        self._save_pending = True
        self._event(
            now,
            "MISSION_COMPLETE",
            "AUTO mission finished: %s" % reason,
            {
                "duration_s": round(now - run.get("t0", now), 1),
                "last_seq": run.get("seq"),
                "dist_home_m": round(self.state.dist_home_m, 2),
            },
        )

    # Blocking ground station operations (API threads) -------------------

    def _note(self, kind: str, message: str, data: dict[str, Any] | None = None) -> None:
        with self._lock:
            self._event(self.clock(), kind, message, data)

    def mission_validate(self, items: list[MissionItem]) -> dict[str, Any]:
        """Validation and planning metrics for a mission against the current home."""
        with self._lock:
            home = self._home_point()
        return self._mission_report(items, home)

    def _mission_report(self, items: list[MissionItem], home: HomePoint | None) -> dict[str, Any]:
        safety = self.config.safety
        validation = validate_mission(items, home, safety)
        return {
            "validation": validation.to_dict(),
            "metrics": mission_metrics(items, home, safety),
            "home": home.to_dict() if home else None,
        }

    def mission_at_home(self, items: list[MissionItem]) -> list[MissionItem]:
        """The items with every altitude above sea level as its height above the current home."""
        with self._lock:
            home = self._home_point()
        return items if home is None else with_home_altitude(items, home.alt_m)

    def _forget_vehicle_mission(self) -> None:
        """Call with the lock held, before a transfer that changes the stored mission.

        A transfer that fails half way leaves the vehicle with an unknown
        mission. START MISSION is refused until an upload or a download succeeds.
        A start that was given up and still arrives would fly whatever is there
        by then, so it is no longer taken under supervision but stopped.
        """
        if self._mission is not None and "late_until" in self._mission:
            self._mission = None
        if self.vehicle_mission is not None:
            self.mission_revision += 1
        self._vehicle_mission_request = None
        self._vehicle_mission_wire = None
        self.vehicle_mission = None
        self.vehicle_mission_source = ""
        self.vehicle_mission_verified = False

    def _store_vehicle_mission(
        self,
        items: list[MissionItem],
        wire: list[WireItem],
        home: HomePoint | None,
        source: str,
        matched: bool,
        request: tuple[list[MissionItem], list[float]] | None = None,
    ) -> None:
        """Call with the lock held. Cache what the vehicle holds.

        matched: it was read back. VERIFIED also takes a readback that passes
        the checks for the current home and, after an upload, still is what was
        sent (request) at that home. wire: the mission in its wire form.
        """
        revision = self.mission_revision + 1
        self.vehicle_mission = items
        self._vehicle_mission_wire = [_as_on_the_wire(entry) for entry in wire[1:]]
        self.vehicle_mission_home = home
        self.vehicle_mission_source = source
        self._vehicle_mission_matched = matched
        self._vehicle_mission_request = request
        self.vehicle_mission_verified = False
        self._vehicle_mission_checked = None
        self._refresh_vehicle_mission()
        self.mission_revision = revision

    def _refresh_vehicle_mission(self) -> None:
        """Call with the lock held. Check the cached mission again when home has moved.

        An item the vehicle holds as an altitude above sea level has another
        height above home then, and that height is what the limits apply to and
        what an upload is compared with. Without a home nothing is verified.
        """
        home = self._home_point()
        if self.vehicle_mission is None or home == self._vehicle_mission_checked:
            return
        if home is None:
            self._vehicle_mission_checked = None
            self.vehicle_mission_verified = False
            self.mission_revision += 1
            return
        self._vehicle_mission_checked = home
        self.vehicle_mission = with_home_altitude(self.vehicle_mission, home.alt_m)
        valid = not self.vehicle_mission or validate_mission(self.vehicle_mission, home, self.config.safety).ok
        self.vehicle_mission_verified = self._vehicle_mission_matched and valid and not self._readback_differences(home)
        self.mission_revision += 1

    def _readback_differences(self, home: HomePoint) -> list[str]:
        """Call with the lock held. How the cached mission differs from the upload, both at this home."""
        if self._vehicle_mission_request is None:
            return []
        items, tolerances = self._vehicle_mission_request
        stored = with_home_altitude(self.vehicle_mission or [], home.alt_m)
        return items_match(with_home_altitude(items, home.alt_m), stored, tolerances)

    def mission_upload(self, items: list[MissionItem], verify: bool = True) -> dict[str, Any]:
        """Validate, upload and read back a mission. Raises LinkOpError on a link failure."""
        return self._mission_gate.run(lambda: self._mission_upload(items, verify))

    def _mission_upload(self, items: list[MissionItem], verify: bool) -> dict[str, Any]:
        if self.config.guard is not None:
            refused = self.config.guard.refuse_mission_write("mission upload")
            self._note("MISSION_REJECTED", refused["message"], {"code": refused["code"]})
            return refused
        # Checked and encoded for the same home, also when it moves in between.
        with self._lock:
            home = self._home_point()
        report = self._mission_report(items, home)
        validation = report["validation"]
        if not validation["ok"]:
            first = validation["errors"][0]
            self._note(
                "MISSION_REJECTED",
                "mission failed validation: %s" % first["message"],
                {"errors": len(validation["errors"]), "code": first["code"]},
            )
            return {"ok": False, "code": "VALIDATION", "message": "mission failed validation", **report}
        with self._lock:
            if self.supervisor == "MISSION":
                return {"ok": False, "code": "BUSY", "message": "an AUTO mission is running: HOLD first", **report}
            if home is None:
                return {"ok": False, "code": "HOME_UNKNOWN", "message": "home position is not known", **report}
            self._forget_vehicle_mission()
        wire = to_wire(items, home)
        result = self.mission.upload(wire)
        upload_op = dict(self.mission.last_op)
        # The vehicle got heights above home, also for a plan above sea level.
        _, sent = from_wire(wire)
        stored, wire_back = sent, wire
        request = None
        if verify:
            wire_back = self.mission.download()
            # What START MISSION validates is what the vehicle reports, never the plan.
            _, stored = from_wire(wire_back)
            # An item read back as a legacy float item carries float32 degrees (about 1.5 m).
            tolerances = [LEGACY_READBACK_TOLERANCE_DEG if entry.legacy else 0.0 for entry in wire_back[1:]]
            request = (sent, tolerances)
        with self._lock:
            self._store_vehicle_mission(stored, wire_back, home, "upload", verify, request)
            # The vehicle may convert with another home than the companion does.
            differences = self._readback_differences(self._home_point() or home)
            # The readback has to stand on its own, however close it is to the plan.
            checked = validate_mission(self.vehicle_mission or [], self._home_point(), self.config.safety)
            ok = not differences and checked.ok
            verified = self.vehicle_mission_verified
            # The item count in the last MISSION_CURRENT is from before the upload.
            # Forget it until the autopilot reports again, so a start right after
            # an upload is not refused as MISSION_CHANGED.
            self.state.mission_t = -1.0
        if differences:
            code, suffix = "READBACK_MISMATCH", ", readback differs"
        elif not checked.ok:
            code, suffix = "READBACK_INVALID", ", stored mission is not valid: %s" % checked.errors[0]["message"]
        else:
            code, suffix = "OK", ", readback verified" if verify else ""
        if not checked.ok:
            report["validation"] = checked.to_dict()
        self._note(
            "MISSION_UPLOAD",
            "mission uploaded: %d items%s" % (len(items), suffix),
            {"items": len(items), "verified": verified, "differences": differences[:5]},
        )
        return {
            "ok": ok,
            "code": code,
            "message": "uploaded %d items%s" % (len(items), suffix),
            "count": len(items),
            "wire_count": result["count"],
            "verified": verified,
            "differences": differences,
            "protocol": upload_op,
            **report,
        }

    def mission_download(self) -> dict[str, Any]:
        """Read the mission stored on the vehicle. Raises LinkOpError on a link failure."""
        return self._mission_gate.run(self._mission_download)

    def _mission_download(self) -> dict[str, Any]:
        with self._lock:
            self._mission_downloading = True
        try:
            wire = self.mission.download()
            home, items = from_wire(wire)
            with self._lock:
                self._store_vehicle_mission(items, wire, home, "download", True)
                items = list(self.vehicle_mission or [])
        except Exception:
            # What the vehicle holds is not known any more, so no late start flies it.
            # The items stay: a mission in flight is still checked against them.
            with self._lock:
                self._vehicle_mission_wire = None
                self._vehicle_mission_matched = False
                self.vehicle_mission_verified = False
                self.mission_revision += 1
            raise
        finally:
            with self._lock:
                self._mission_downloading = False
        report = self.mission_validate(items)
        self._note("MISSION_DOWNLOAD", "mission downloaded: %d items" % len(items), {"items": len(items)})
        return {
            "ok": True,
            "code": "OK",
            "message": "downloaded %d items" % len(items),
            "count": len(items),
            "items": [item.to_dict(seq) for seq, item in enumerate(items, start=1)],
            "vehicle_home": home.to_dict() if home else None,
            "protocol": dict(self.mission.last_op),
            **report,
        }

    def mission_clear(self) -> dict[str, Any]:
        return self._mission_gate.run(self._mission_clear)

    def _mission_clear(self) -> dict[str, Any]:
        if self.config.guard is not None:
            refused = self.config.guard.refuse_mission_write("mission clear")
            self._note("MISSION_REJECTED", refused["message"], {"code": refused["code"]})
            return refused
        with self._lock:
            if self.supervisor == "MISSION":
                return {"ok": False, "code": "BUSY", "message": "an AUTO mission is running: HOLD first"}
            self._forget_vehicle_mission()
        self.mission.clear()
        with self._lock:
            self._store_vehicle_mission([], [], self.vehicle_mission_home, "clear", True)
        self._note("MISSION_CLEAR", "mission cleared on the vehicle")
        return {"ok": True, "code": "OK", "message": "mission cleared", "protocol": dict(self.mission.last_op)}

    def mission_set_current(self, seq: int) -> dict[str, Any]:
        return self._mission_gate.run(lambda: self._mission_set_current(seq))

    def _mission_set_current(self, seq: int) -> dict[str, Any]:
        if self.config.guard is not None:
            refused = self.config.guard.refuse_mission_write("set current mission item")
            self._note("MISSION_REJECTED", refused["message"], {"code": refused["code"]})
            return refused
        with self._lock:
            count = len(self.vehicle_mission or [])
        if seq < 1 or (count and seq > count):
            limit = "%d" % count if count else "the mission length"
            return {"ok": False, "code": "INVALID_SEQUENCE", "message": "sequence must be between 1 and %s" % limit}
        result = self.mission.set_current(seq)
        self._note("MISSION_SET_CURRENT", "current mission item set to %d" % seq, {"seq": seq})
        return {"ok": True, "code": "OK", "message": "current mission item is %d" % seq, "result": result}

    def mission_status(self) -> dict[str, Any]:
        """The mission the companion believes is on the vehicle, with its checks."""
        with self._lock:
            self._refresh_vehicle_mission()
            items = list(self.vehicle_mission) if self.vehicle_mission is not None else None
            home = self._home_point() or self.vehicle_mission_home
            s = self.state
            base: dict[str, Any] = {
                "known": items is not None,
                "source": self.vehicle_mission_source,
                "verified": self.vehicle_mission_verified,
                "revision": self.mission_revision,
                "current_seq": s.mission_seq,
                "vehicle_count": s.mission_total,
                "state": s.mission_state,
                "active": self.supervisor == "MISSION",
                "busy": self.mission.busy,
                "home": home.to_dict() if home else None,
                "last_op": dict(self.mission.last_op),
            }
        items = items or []
        base["count"] = len(items)
        base["items"] = [item.to_dict(seq) for seq, item in enumerate(items, start=1)]
        if items:
            report = self.mission_validate(items)
            base["validation"] = report["validation"]
            base["metrics"] = report["metrics"]
        else:
            base["validation"] = None
            base["metrics"] = None
        return base

    def params_refresh(self) -> dict[str, Any]:
        """Read the whole parameter table. Raises LinkOpError on a link failure."""
        result = self.params.refresh()
        self._note("PARAMS_READ", "read %d parameters from the vehicle" % result["count"], result)
        return result

    def param_write(self, name: str, value: Any) -> dict[str, Any]:
        """Guarded parameter write. Raises ParamWriteRejected when it is refused."""
        if self.config.guard is not None:
            refused = self.config.guard.refuse_param_write(name)
            if refused is not None:
                self._note("PARAM_REJECTED", "%s: %s" % (name, refused["message"]), {"name": name, "code": refused["code"]})
                raise GuardBlocked(refused)
        try:
            result = self.params.write(name, value, armed_check=lambda: self.state.armed)
        except LinkOpError as exc:
            self._note("PARAM_REJECTED", "%s: %s" % (name, exc.message), {"name": name, "code": exc.code})
            raise
        previous = "unknown" if result["previous"] is None else "%g" % result["previous"]
        self._note("PARAM_SET", "%s set to %g (was %s)" % (name, result["value"], previous), result)
        return {"ok": True, "code": "OK", "message": "%s = %g, readback verified" % (name, result["value"]), **result}

    def param_table(
        self, profile: str | None = None, query: str | None = None, diff_only: bool = False
    ) -> dict[str, Any]:
        """The parameter inspector view. Raises KeyError for an unknown profile."""
        chosen = profile or self.battery_profile.name
        table = self.params.table(chosen, query, diff_only, armed=self.state.armed)
        table["active_profile"] = self.battery_profile.name
        return table

    def _cmd_rtl(self, now: float) -> dict[str, Any]:
        if self.state.heartbeat_age(now) > self.config.safety.heartbeat_timeout_s:
            return {"ok": False, "message": "no autopilot heartbeat"}
        # An operator RTL never replaces a safety RTL or LAND.
        decided = self._operator_safety_mode("RTL", now)
        if decided is not None:
            return decided
        self._abort_active("RTL", now, "operator RTL")
        self._request_safety_mode("RTL", now, "operator RTL", operator=True)
        if not self.safety.yielded:
            self.supervisor = "RTL"
            self.fault_reason = "operator RTL"
        return {"ok": True, "message": "RTL commanded"}

    def _cmd_engage(self, now: float) -> dict[str, Any]:
        # Re-engaging would cancel a safety RTL or LAND, pending or reported.
        refused = self._refuse_during_safety_mode("re-engage")
        if refused is not None:
            return refused
        if self.supervisor == "MISSION":
            return {"ok": False, "message": "an AUTO mission is in progress (HOLD first)"}
        if self._abort_unconfirmed():
            return {"ok": False, "message": "the abort of the mission is not confirmed yet"}
        ok, why = self.safety.request_engage(self.state, now)
        if ok:
            self._clear_safety_mode()
            self.supervisor = "IDLE"
            self.fault_reason = ""
        return {"ok": ok, "message": "autonomy re-engaged" if ok else why}

    def _cmd_inject_hazard(
        self,
        now: float,
        north: float | None = None,
        east: float | None = None,
        size_m: float = 0.9,
        height_m: float = 0.5,
    ) -> dict[str, Any]:
        if self.world is None:
            return {"ok": False, "message": "no synthetic world attached"}
        s = self.state
        if north is None or east is None:
            if self.active is self.slz and self.slz.pad is not None:
                base = self.local_to_world(*self.slz.pad)
            else:
                base = self.local_to_world(s.north, s.east)
            north, east = base[0] + 0.25, base[1] + 0.15
        obstacle = self.world.inject_obstacle(float(north), float(east), float(size_m), float(height_m))
        self._event(now, "HAZARD_INJECTED", "obstacle placed in the scene", obstacle.to_dict())
        return {"ok": True, "message": "hazard injected at (%.1f, %.1f)" % (north, east), "obstacle": obstacle.to_dict()}

    def _cmd_clear_hazards(self, now: float) -> dict[str, Any]:
        if self.world is None:
            return {"ok": False, "message": "no synthetic world attached"}
        return {"ok": True, "message": "removed %d injected hazards" % self.world.clear_dynamic()}

    def _cmd_takeoff(self, now: float, alt_m: float | None = None) -> dict[str, Any]:
        # The sequence would select GUIDED, arm and climb.
        refused = self._refuse_during_safety_mode("takeoff")
        if refused is not None:
            return refused
        if self._abort_unconfirmed():
            return {"ok": False, "message": "the abort of the mission is not confirmed yet"}
        if self.active is not None and self.active.active:
            return {"ok": False, "message": "busy"}
        if self.state.armed and self.state.alt_rel_home_m > 1.0:
            return {"ok": False, "message": "already airborne"}
        self._takeoff = {"alt": float(alt_m or self.config.takeoff_alt_m), "last": -1e9, "t0": now}
        return {"ok": True, "message": "simulation takeoff started"}

    def _cmd_land_now(self, now: float) -> dict[str, Any]:
        decided = self._operator_safety_mode("LAND", now)
        if decided is not None:
            return decided
        self._abort_active("IDLE", now, "operator LAND")
        self._request_safety_mode("LAND", now, "operator LAND", operator=True)
        if not self.safety.yielded and self.supervisor != "FAULT":
            # A LAND sent while yielded or latched in FAULT keeps that latch.
            self.supervisor = "IDLE"
        return {"ok": True, "message": "LAND commanded"}

    def _step_takeoff(self, now: float) -> None:
        """The simulation takeoff sequence: GUIDED, arm, take off.

        It never fights a safety RTL or LAND, and it arms and takes off only
        on a valid, fresh position: until then it waits (the demo starts it
        before the first telemetry arrives).
        """
        seq = self._takeoff
        if seq is None:
            return
        s = self.state
        if self._safety_mode_in_force():
            self._takeoff = None
            return
        if now - seq["t0"] > 40.0 or (s.armed and s.alt_rel_home_m >= 0.85 * seq["alt"]):
            self._takeoff = None
            return
        if now - seq["last"] < 1.0:
            return
        seq["last"] = now
        if s.mode != "GUIDED":
            self.client.set_mode("GUIDED")
        elif not position_valid(s, now, self.config.safety.position_timeout_s):
            return
        elif not s.armed:
            self.client.arm(True)
        elif s.alt_rel_home_m < 0.5:
            self.client.takeoff(seq["alt"])

    # Console data -------------------------------------------------------

    def latest_jpeg(self) -> tuple[bytes, int]:
        with self._lock:
            return self._jpeg, self._jpeg_seq

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return self._snapshot

    def summary(self) -> dict[str, Any]:
        with self._lock:
            return self.recorder.summary_card(self.state, self.client.setpoints_sent, self.safety.clamp_count)

    def _publish(self, now: float) -> None:
        s = self.state
        intr = self.intrinsics
        w, h = float(intr.width), float(intr.height)
        solution = self.last_solution
        detection = self.last_detection
        pose = CameraPose(s.north, s.east, max(self.height_m, 0.05), s.roll, s.pitch, s.yaw)
        pad_radius = self.config.slz.pad_diameter_m / 2.0

        def project(north: float, east: float, radius_m: float) -> dict[str, float] | None:
            if not s.attitude_fresh(now):
                return None
            pix = ground_to_pixel(intr, pose, north, east)
            if pix is None:
                return None
            return {
                "u": round(pix[0] / w, 4),
                "v": round(pix[1] / h, 4),
                "r": round(radius_m * intr.fx / max(self.height_m, 0.05) / w, 4),
            }

        overlay: dict[str, Any] = {"hazards": [], "candidates": [], "target": None, "home_lock": None, "orbit_target": None}
        if detection is not None:
            overlay["hazards"] = [
                [round(b.x / w, 4), round(b.y / h, 4), round(b.w / w, 4), round(b.h / h, 4)] for b in detection.hazards[:24]
            ]
        if solution is not None:
            overlay["candidates"] = [
                [round(c.u / w, 4), round(c.v / h, 4), round(c.size_px / w, 4), round(c.size_px / h, 4), round(c.score, 2)]
                for c in solution.candidates[:10]
            ]
        lock = self.last_lock if now - self.last_lock_t < 0.5 else None
        if lock is not None:
            overlay["home_lock"] = {
                "u": round(lock.u / w, 4),
                "v": round(lock.v / h, 4),
                "r": round(0.5 * lock.size_px / w, 4),
                "score": round(lock.score, 2),
            }

        radar: dict[str, Any] = {
            "vehicle": [round(s.north - s.home_north, 2), round(s.east - s.home_east, 2)],
            "yaw": round(s.yaw, 3),
            "fence_radius_m": self.config.safety.geofence_radius_m,
            "orbit": None,
            "pad": None,
            "aborted_pad": None,
            "hazards": [],
        }
        if solution is not None:
            radar["hazards"] = [
                [round(t.north - s.home_north, 2), round(t.east - s.home_east, 2), round(t.radius_m, 2)]
                for t in solution.hazards[:30]
            ]
        detail: dict[str, Any] = {}
        controller = self.active
        if controller is not None:
            detail = controller.detail()
        if controller is self.slz or self.slz.pad is not None:
            if self.slz.pad is not None:
                radar["pad"] = [round(self.slz.pad[0] - s.home_north, 2), round(self.slz.pad[1] - s.home_east, 2)]
                if controller is self.slz:
                    overlay["target"] = project(self.slz.pad[0], self.slz.pad[1], pad_radius)
            if self.slz.aborted_pad is not None:
                radar["aborted_pad"] = [
                    round(self.slz.aborted_pad[0] - s.home_north, 2),
                    round(self.slz.aborted_pad[1] - s.home_east, 2),
                ]
        if controller is self.gps_denied and self.gps_denied.pad_est is not None:
            overlay["target"] = project(self.gps_denied.pad_est[0], self.gps_denied.pad_est[1], 0.75)
        if self.orbit.plan is not None and (controller is self.orbit or self.orbit.completed):
            plan = self.orbit.plan
            radar["orbit"] = {
                "target": [round(plan.target_north - s.home_north, 2), round(plan.target_east - s.home_east, 2)],
                "radius_m": round(plan.radius_m, 2),
                "progress_deg": round(self.orbit.progress_deg, 1),
            }
            if controller is self.orbit:
                overlay["orbit_target"] = project(plan.target_north, plan.target_east, 0.6)

        verdict = self.last_verdict
        rc = decode_rc(s.rc_channels, self.client.params, self.rc_config, valid=s.rc_fresh(now))
        profile = self.battery_profile
        preflight = preflight_report(
            s,
            now,
            self.config.safety,
            profile,
            yielded=self.safety.yielded,
            yield_mode=self.safety.yield_mode,
            link_lost_latched=self.safety.link_lost,
            rc=rc,
            gps_denied=self.config.gps_denied,
        )
        mission_items = self.vehicle_mission or []
        goto_target = None
        if controller is self.goto and self.goto.target is not None:
            goto_target = {"lat": self.goto.target[0], "lon": self.goto.target[1], "alt_m": self.goto.target[2]}
        trail = list(s.trail)
        if len(trail) > SNAPSHOT_TRAIL_POINTS:
            stride = len(trail) / float(SNAPSHOT_TRAIL_POINTS)
            trail = [trail[int(i * stride)] for i in range(SNAPSHOT_TRAIL_POINTS - 1)] + [trail[-1]]
        self._snapshot = {
            "t": round(now, 3),
            "tick": self.tick_count,
            "frame_seq": self._jpeg_seq,
            "autonomy": {
                "state": self.autonomy_state,
                "controller": controller.name if controller is not None else None,
                "detail": _plain(detail),
                "yielded": self.safety.yielded,
                "yield_mode": self.safety.yield_mode,
                "fault_reason": self.fault_reason,
                "engaged": self._engaged(),
            },
            "vehicle": s.to_dict(now),
            "safety": {
                "reasons": list(verdict.reasons),
                "battery_low": verdict.battery_low,
                "battery_critical": verdict.battery_critical,
                "geofence_breach": verdict.geofence_breach,
                "link_lost": verdict.link_lost,
                "alt_ceiling_m": self.config.safety.alt_ceiling_m,
                "geofence_radius_m": self.config.safety.geofence_radius_m,
                "batt_low_v": self.config.safety.batt_low_v,
                "batt_critical_v": self.config.safety.batt_critical_v,
                "clamps": self.safety.clamp_count,
                "setpoints_sent": self.client.setpoints_sent,
                "mode_request": self._safety_mode["mode"] if self._safety_mode else "",
                "mode_request_attempts": self._safety_mode["attempts"] if self._safety_mode else 0,
                "mode_alarm": self.safety_mode_alarm,
            },
            "perception": {
                "backend": detection.backend if detection is not None else self.detector.name,
                "detector_note": self.detector_note,
                "latency_ms": round(detection.latency_ms, 1) if detection is not None else None,
                "height_m": round(self.height_m, 2),
                "range_agl_m": round(self.range_agl_m, 2),
                "range_variance_m2": round(self.fusion.flatness.variance_m2, 5),
                "range_variance_limit_m2": self.config.slz.range_variance_limit_m2,
                "flat_ok": self.fusion.flat_now(s, now),
                "hazard_count": len(detection.hazards) if detection is not None else 0,
                "candidate_count": len(solution.candidates) if solution is not None else 0,
                "home_lock": lock is not None,
                "home_lock_score": round(self.tracker.last_score, 2),
            },
            "overlay": overlay,
            "radar": radar,
            "events": list(self.recorder.events)[-40:],
            "trail": [list(point) for point in trail],
            "statustext": list(self.console_log)[-SNAPSHOT_LOG_LINES:],
            "rc": rc,
            "preflight": preflight,
            "battery_profile": {
                "name": profile.name,
                "label": profile.label,
                "chemistry": profile.chemistry,
                "cells": profile.cells,
                "full_v": profile.full_v,
                "low_v": profile.low_v,
                "critical_v": profile.critical_v,
                "profiles": sorted(PROFILES),
            },
            "mission": {
                "known": self.vehicle_mission is not None,
                "revision": self.mission_revision,
                "source": self.vehicle_mission_source,
                "verified": self.vehicle_mission_verified,
                "active": self.supervisor == "MISSION",
                "busy": self.mission.busy,
                "mission_current_seq": s.mission_seq,
                "mission_count": len(mission_items) if self.vehicle_mission is not None else max(s.mission_total, 0),
                "vehicle_count": s.mission_total,
                "mission_state": s.mission_state,
                "reached_seq": s.mission_reached_seq,
                "mission_items": [
                    [seq, item.command, round(item.lat, 7), round(item.lon, 7), round(item.alt_m, 1)]
                    for seq, item in enumerate(mission_items[:SNAPSHOT_MISSION_ITEMS], start=1)
                ],
                "truncated": len(mission_items) > SNAPSHOT_MISSION_ITEMS,
            },
            "goto": goto_target,
            "params": self.params.summary(),
            "limits": {
                "alt_floor_m": self.config.safety.alt_floor_m,
                "alt_ceiling_m": self.config.safety.alt_ceiling_m,
                "geofence_radius_m": self.config.safety.geofence_radius_m,
                "geofence_limit_m": self.safety.fence_limit_m(),
                "max_speed_ms": self.config.safety.max_horizontal_speed_ms,
                "goto_default_alt_m": self.config.goto.default_alt_m,
                "takeoff_alt_m": self.config.takeoff_alt_m,
                "operator_modes": sorted(OPERATOR_MODES),
            },
            "sim": {
                "commands": self.config.sim_commands,
                "world": self.world is not None,
                "injected_hazards": len(self.world.dynamic_obstacles()) if self.world is not None else 0,
            },
        }

    # Background thread --------------------------------------------------

    def start(self) -> None:
        if self._run_thread is not None and self._run_thread.is_alive():
            return
        self._stop.clear()
        self._run_thread = threading.Thread(target=self._run, name="x500-autonomy-loop", daemon=True)
        self._run_thread.start()

    def _run(self) -> None:
        normal = 1.0 / self.config.loop_rate_hz
        fast = 1.0 / max(self.config.transfer_rate_hz, self.config.loop_rate_hz)
        next_t = time.monotonic()
        while not self._stop.is_set():
            try:
                self.tick()
                self._loop_errors = 0
                self._loop_failsafe_active = False
            except Exception as exc:  # never let the loop die silently
                self._on_loop_error(exc)
            # A mission or parameter transfer is a chain of request and response
            # pairs. Run the loop faster while one is in progress.
            next_t += fast if self.link_busy else normal
            delay = next_t - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                next_t = time.monotonic()

    def _on_loop_error(self, exc: BaseException) -> None:
        """Count a failed tick. After LOOP_FAILSAFE_ERRORS in a row, run the loop failsafe.

        From the LOOP_FAILSAFE_ERRORS-th error on, the failsafe (its RTL or
        LAND request, resends and the LAND fallback) runs before LOOP_ERROR
        is recorded: a recorder write that blocks on a stalled SD card can
        never delay the mode command.
        """
        self._loop_errors += 1
        now = self.clock()
        if self._loop_errors >= LOOP_FAILSAFE_ERRORS:
            self._loop_failsafe(now, exc)
        self._event(now, "LOOP_ERROR", "control loop error: %s" % exc, {"consecutive": self._loop_errors})

    def _loop_failsafe(self, now: float, exc: BaseException) -> None:
        """Minimal failsafe for a control loop that keeps failing.

        Uses as little of the stack as possible: if the companion was
        commanding or supervising the vehicle, request RTL (or LAND without
        GPS) directly, stop every manoeuvre and latch FAULT. The mode request
        goes out before anything else, keeps a safety RTL or LAND that is
        already in force, and is followed up on every failed tick, because
        tick() cannot do it. The follow-up (resend, LAND fallback) also runs
        before anything is recorded. Each step is isolated, so neither a
        broken controller nor a failing recorder can stop the next one.
        """
        with self._lock:
            first = not self._loop_failsafe_active
            engaged = True
            reason = "LOOP_FAULT: %s" % exc
            if first:
                self._loop_failsafe_active = True
                try:
                    engaged = self._engaged()
                except Exception:
                    engaged = True
                try:
                    if (
                        engaged
                        and self.supervisor != "FAULT"
                        and not self.safety.yielded
                        and self.state.armed
                        and not self._safety_mode_in_force()
                    ):
                        self._request_safety_mode(self._safety_fallback_mode(now), now, reason)
                except Exception:
                    pass
            # A safety mode already pending is resent or falls back to LAND
            # here, still before any recorder call.
            try:
                self._step_safety_mode(now)
            except Exception:
                pass
            if first:
                try:
                    self._abort_active("FAULT", now, "control loop failing")
                except Exception:
                    self.active = None
                self.supervisor = "FAULT"
                self.fault_reason = reason
                self._event(
                    now, "LOOP_FAILSAFE", "control loop failed %d times in a row" % self._loop_errors, {"engaged": engaged}
                )

    def stop(self) -> None:
        self._stop.set()
        if self._run_thread is not None:
            self._run_thread.join(timeout=3.0)
        self.recorder.save(self.state, self.client.setpoints_sent, self.safety.clamp_count)
        self.recorder.close()


def _plain(value: Any) -> Any:
    if isinstance(value, dict):
        return {k: _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, float):
        return round(value, 3)
    return value
