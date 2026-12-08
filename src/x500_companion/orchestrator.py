"""Deterministic control loop that ties the stack together.

One tick does, in order:

1. drain MAVLink telemetry,
2. read a camera frame and run perception (hazards, SLZ fusion, home pad),
3. evaluate the safety envelope and apply its verdict,
4. step the active controller and send its filtered output,
5. record events and publish a snapshot for the field console.

Controllers never reach the link directly. Operator commands are queued and
executed inside the tick, so the loop stays single-threaded and repeatable.
"""

from __future__ import annotations

import math
import queue
import threading
import time
from pathlib import Path
from typing import Any, Callable

import cv2

from .config import StackConfig
from .controllers.base import Action, ControlContext, ControlOutput, Controller
from .controllers.gps_denied_return import GpsDeniedReturnController
from .controllers.slz_landing import SLZLandingController
from .controllers.standoff_orbit import OrbitPlanError, StandoffOrbitController
from .geometry import CameraPose, ground_to_pixel
from .mavlink_client import MavlinkClient
from .perception.camera import CameraFrame, CameraSource
from .perception.detector import DetectionResult, HazardDetector, OpenCVHazardDetector
from .perception.home_pad import HomePadLock, HomePadTracker
from .perception.slz_fusion import SLZFusionEngine, SLZSolution
from .recorder import FlightRecorder
from .safety import SafetyAction, SafetyEnvelope, SafetyVerdict, Setpoint
from .telemetry import VehicleState

HOLD_SETPOINT_S = 1.5
SIM_COMMANDS = frozenset({"takeoff", "inject_hazard", "clear_hazards", "land_now"})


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
        self._last_tick_t: float | None = None
        self._last_frame_t = -1e9
        self._last_heartbeat_t = -1e9
        self._last_stream_request_t = -1e9
        self._hold_until = -1.0
        self._hold_target: tuple[float, float, float, float] | None = None
        self._takeoff: dict[str, Any] | None = None
        self._save_pending = False
        self._note_times: dict[str, float] = {}
        self._jpeg: bytes = b""
        self._jpeg_seq = 0
        self._snapshot: dict[str, Any] = {}
        self._run_thread: threading.Thread | None = None
        self._stop = threading.Event()
        self.pre_tick_hooks: list[Callable[[float], None]] = []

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
        return self.supervisor in ("HOLD", "RTL")

    def _expected_modes(self) -> frozenset[str]:
        if self.active is not None and self.active.active:
            return self.active.expected_modes()
        if self.supervisor == "RTL":
            return frozenset({"GUIDED", "RTL", "LAND"})
        return frozenset({"GUIDED"})

    # Main loop ----------------------------------------------------------

    def tick(self, now: float | None = None) -> None:
        with self._lock:
            now = self.clock() if now is None else now
            dt = 0.0 if self._last_tick_t is None else max(0.0, now - self._last_tick_t)
            self._last_tick_t = now
            self.tick_count += 1
            for hook in self.pre_tick_hooks:
                hook(now)
            self.client.poll()
            self._housekeeping(now)
            state = self.state
            self._update_height(state, now)
            frame = self._perceive(state, now)
            self._drain_commands(now)
            self._step_takeoff(now)
            verdict = self.safety.evaluate(
                state, now, engaged=self._engaged(), expected_modes=self._expected_modes()
            )
            self.last_verdict = verdict
            self._apply_verdict(verdict, now)
            self._control(verdict, frame, now, dt)
            reason = self.active.reason if self.active is not None else self.fault_reason
            name = self.active.name if self.active is not None else None
            self.recorder.update(now, state, self.autonomy_state, name, reason)
            if self._save_pending:
                # Saved after the recorder has logged the final transition.
                self._save_pending = False
                self.recorder.save(state, self.client.setpoints_sent, self.safety.clamp_count)
            self._publish(now)

    def _housekeeping(self, now: float) -> None:
        if now - self._last_heartbeat_t >= 1.0:
            self._last_heartbeat_t = now
            self.client.send_heartbeat()
        s = self.state
        stale = s.local_t < 0.0 or now - s.local_t > 2.0 or s.ekf_t < 0.0 or s.attitude_t < 0.0 or not s.home_known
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
        period = 1.0 / max(self.config.camera.fps, 0.1)
        if now - self._last_frame_t < period - 1e-3:
            return None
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
                self.recorder.event(
                    now,
                    "PILOT_OVERRIDE",
                    "flight mode left GUIDED, autonomy yielded",
                    {"mode": state.mode, "last_setpoint_age_s": age, "setpoints_sent": self.client.setpoints_sent},
                )
        elif action == SafetyAction.DISENGAGE:
            if self.supervisor != "FAULT":
                self._abort_active("FAULT", now, "link lost")
                self.supervisor = "FAULT"
                self.fault_reason = "LINK_LOST"
                self.recorder.link_losses += 1
                self.recorder.event(now, "LINK_LOST", "autopilot heartbeat timed out, autonomy disengaged")
        elif action == SafetyAction.LAND:
            self._abort_active("FAULT", now, ",".join(verdict.reasons))
            self.client.set_mode("LAND")
            self.supervisor = "FAULT"
            self.fault_reason = ",".join(verdict.reasons)
            self.recorder.event(now, "SAFETY_LAND", "safety envelope commanded LAND", {"reasons": verdict.reasons})
        elif action == SafetyAction.RTL:
            if self.supervisor != "RTL":
                self._abort_active("RTL", now, ",".join(verdict.reasons))
                # Without a GPS position RTL cannot navigate. Land instead.
                if state.ekf_source_set != 1 or not state.gps_ok:
                    self.client.set_mode("LAND")
                    self.supervisor = "FAULT"
                    self.fault_reason = ",".join(verdict.reasons) + " (GPS-denied: LAND)"
                    self.recorder.event(now, "SAFETY_LAND", "safety envelope commanded LAND", {"reasons": verdict.reasons})
                else:
                    self.client.set_mode("RTL")
                    self.supervisor = "RTL"
                    self.fault_reason = ",".join(verdict.reasons)
                    self.recorder.event(now, "SAFETY_RTL", "safety envelope commanded RTL", {"reasons": verdict.reasons})
        elif action == SafetyAction.HOLD:
            if self.active is not None and self.active.active:
                self._abort_active("HOLD", now, ",".join(verdict.reasons))
                self._enter_hold(now, ",".join(verdict.reasons))
                self.recorder.event(now, "SAFETY_HOLD", "safety envelope commanded HOLD", {"reasons": verdict.reasons})
        if self.supervisor == "RTL" and not state.armed and state.last_heartbeat_t >= 0:
            self.supervisor = "IDLE"

    def _enter_hold(self, now: float, reason: str) -> None:
        s = self.state
        self.supervisor = "HOLD"
        self.fault_reason = reason
        self._hold_target = (s.north, s.east, s.down, s.yaw)
        self._hold_until = now + HOLD_SETPOINT_S

    # Control ------------------------------------------------------------

    def _control(self, verdict: SafetyVerdict, frame: CameraFrame | None, now: float, dt: float) -> None:
        controller = self.active
        if controller is not None and controller.active:
            if controller.commands_vehicle and not verdict.allow_setpoints:
                return
            out = controller.step(self._context(now, dt, frame))
            self._apply_output(out, now, send_setpoint=controller.commands_vehicle and verdict.allow_setpoints)
            if not controller.active:
                self._on_controller_finished(controller, now)
            return
        if self.supervisor == "HOLD" and verdict.allow_setpoints and now < self._hold_until and self._hold_target:
            north, east, down, yaw = self._hold_target
            self._send(Setpoint.position(north, east, down, yaw), now)

    def _on_controller_finished(self, controller: Controller, now: float) -> None:
        self.active = None
        if controller.state == "HOLD":
            self._enter_hold(now, controller.reason)
        else:
            self.supervisor = "IDLE"
            self.fault_reason = ""
        self._save_pending = True

    def _apply_output(self, out: ControlOutput, now: float, send_setpoint: bool) -> None:
        for event in out.events:
            self.recorder.event(now, event.kind, event.message, event.data)
        for action in out.actions:
            self._apply_action(action, now)
        if out.setpoint is not None and send_setpoint:
            self._send(out.setpoint, now)

    def _apply_action(self, action: Action, now: float) -> None:
        if action.kind == "set_mode":
            self.client.set_mode(str(action.value))
            self.recorder.event(now, "MODE_REQUEST", "companion requested %s" % action.value)
        elif action.kind == "set_ekf_source":
            self.client.set_ekf_source_set(int(action.value))
            self.recorder.event(now, "EKF_SOURCE_REQUEST", "requested EKF source set %d" % action.value)
        elif action.kind == "sim_gps":
            if self.config.sim_commands:
                enable = bool(action.value)
                # Current SITL name first, then the pre-4.6 name.
                self.client.param_set("SIM_GPS1_ENABLE", 1.0 if enable else 0.0)
                self.client.param_set("SIM_GPS_DISABLE", 0.0 if enable else 1.0)
                self.recorder.event(now, "SIM_GPS", "simulated GPS %s" % ("enabled" if enable else "disabled"))
            else:
                self.recorder.event(now, "SIM_GPS_IGNORED", "simulated GPS control is disabled outside simulation")

    def _send(self, setpoint: Setpoint, now: float) -> None:
        filtered, notes = self.safety.filter_setpoint(setpoint, self.state)
        for note in notes:
            if now - self._note_times.get(note, -1e9) >= 2.0:
                self._note_times[note] = now
                self.recorder.event(now, "SAFETY_CLAMP", note)
        if filtered.kind == "position":
            self.client.send_position_target(filtered.north, filtered.east, filtered.down, filtered.yaw)
        elif filtered.kind == "velocity":
            self.client.send_velocity_target(filtered.vn, filtered.ve, filtered.vd, filtered.yaw)
        else:
            self.client.send_posvel_target(
                filtered.north, filtered.east, filtered.down, filtered.vn, filtered.ve, filtered.vd, filtered.yaw
            )

    # Commands -----------------------------------------------------------

    def submit(self, name: str, timeout_s: float = 1.5, **params: Any) -> dict[str, Any]:
        """Queue an operator command and wait for the loop to execute it."""
        done = threading.Event()
        result: dict[str, Any] = {}
        self._commands.put((name, params, done, result))
        if self._run_thread is None or not self._run_thread.is_alive():
            with self._lock:
                self._drain_commands(self.clock())
        if not done.wait(timeout_s):
            return {"ok": False, "message": "command timed out in the control loop"}
        return result

    def _drain_commands(self, now: float) -> None:
        while True:
            try:
                name, params, done, result = self._commands.get_nowait()
            except queue.Empty:
                return
            try:
                result.update(self.command(name, now=now, **params))
            except Exception as exc:  # keep the control loop alive
                result.update({"ok": False, "message": "command failed: %s" % exc})
            done.set()

    def command(self, name: str, now: float | None = None, **params: Any) -> dict[str, Any]:
        """Execute an operator command. Call from the loop thread or a test."""
        with self._lock:
            now = self.clock() if now is None else now
            handler = getattr(self, "_cmd_" + name, None)
            if handler is None:
                return {"ok": False, "message": "unknown command: %s" % name}
            if name in SIM_COMMANDS and not self.config.sim_commands:
                return {"ok": False, "message": "%s is only available in simulation" % name}
            result = handler(now, **params)
            self.recorder.event(now, "COMMAND", "%s: %s" % (name, result.get("message", "")), {"ok": result.get("ok")})
            return result

    def _can_start(self, now: float) -> tuple[bool, str]:
        if self.active is not None and self.active.active:
            return False, "busy: %s is %s (HOLD first)" % (self.active.name, self.active.state)
        if self._takeoff is not None:
            return False, "takeoff in progress"
        if self.supervisor == "FAULT":
            return False, "FAULT (%s): re-engage required" % self.fault_reason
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
            return {"ok": False, "message": "MTF-01P not ready for flow navigation: %s" % ",".join(reasons)}
        sim = self.config.sim_commands if simulate is None else (simulate and self.config.sim_commands)
        self.gps_denied.start(ctx, simulate_gps_kill=sim)
        self._activate(self.gps_denied)
        label = "GPS-kill test started (simulated GPS loss)" if sim else "GPS-denied return started (EK3_SRC2)"
        return {"ok": True, "message": label}

    def _cmd_gps_restore(self, now: float) -> dict[str, Any]:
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
        if s.mode != "GUIDED":
            return {"ok": False, "message": "flight mode is %s, HOLD needs GUIDED" % s.mode}
        self._abort_active("HOLD", now, "operator HOLD")
        self._enter_hold(now, "operator HOLD")
        return {"ok": True, "message": "holding position"}

    def _cmd_rtl(self, now: float) -> dict[str, Any]:
        if self.state.heartbeat_age(now) > self.config.safety.heartbeat_timeout_s:
            return {"ok": False, "message": "no autopilot heartbeat"}
        self._abort_active("RTL", now, "operator RTL")
        self.client.set_mode("RTL")
        if not self.safety.yielded:
            self.supervisor = "RTL"
            self.fault_reason = "operator RTL"
        return {"ok": True, "message": "RTL commanded"}

    def _cmd_engage(self, now: float) -> dict[str, Any]:
        ok, why = self.safety.request_engage(self.state, now)
        if ok:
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
        self.recorder.event(now, "HAZARD_INJECTED", "obstacle placed in the scene", obstacle.to_dict())
        return {"ok": True, "message": "hazard injected at (%.1f, %.1f)" % (north, east), "obstacle": obstacle.to_dict()}

    def _cmd_clear_hazards(self, now: float) -> dict[str, Any]:
        if self.world is None:
            return {"ok": False, "message": "no synthetic world attached"}
        return {"ok": True, "message": "removed %d injected hazards" % self.world.clear_dynamic()}

    def _cmd_takeoff(self, now: float, alt_m: float | None = None) -> dict[str, Any]:
        if self.active is not None and self.active.active:
            return {"ok": False, "message": "busy"}
        if self.state.armed and self.state.alt_rel_home_m > 1.0:
            return {"ok": False, "message": "already airborne"}
        self._takeoff = {"alt": float(alt_m or self.config.takeoff_alt_m), "last": -1e9, "t0": now}
        return {"ok": True, "message": "simulation takeoff started"}

    def _cmd_land_now(self, now: float) -> dict[str, Any]:
        self._abort_active("IDLE", now, "operator LAND")
        self.client.set_mode("LAND")
        self.supervisor = "IDLE"
        return {"ok": True, "message": "LAND commanded"}

    def _step_takeoff(self, now: float) -> None:
        seq = self._takeoff
        if seq is None:
            return
        s = self.state
        if now - seq["t0"] > 40.0 or (s.armed and s.alt_rel_home_m >= 0.85 * seq["alt"]):
            self._takeoff = None
            return
        if now - seq["last"] < 1.0:
            return
        seq["last"] = now
        if s.mode != "GUIDED":
            self.client.set_mode("GUIDED")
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
            },
            "perception": {
                "backend": detection.backend if detection is not None else self.detector.name,
                "detector_note": self.detector_note,
                "latency_ms": round(detection.latency_ms, 1) if detection is not None else None,
                "height_m": round(self.height_m, 2),
                "range_agl_m": round(self.range_agl_m, 2),
                "range_variance_m2": round(self.fusion.flatness.variance_m2, 5),
                "range_variance_limit_m2": self.config.slz.range_variance_limit_m2,
                "flat_ok": self.fusion.flatness.variance_m2 <= self.config.slz.range_variance_limit_m2,
                "hazard_count": len(detection.hazards) if detection is not None else 0,
                "candidate_count": len(solution.candidates) if solution is not None else 0,
                "home_lock": lock is not None,
                "home_lock_score": round(self.tracker.last_score, 2),
            },
            "overlay": overlay,
            "radar": radar,
            "events": list(self.recorder.events)[-40:],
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
        period = 1.0 / self.config.loop_rate_hz
        next_t = time.monotonic()
        while not self._stop.is_set():
            try:
                self.tick()
            except Exception as exc:  # never let the loop die silently
                self.recorder.event(self.clock(), "LOOP_ERROR", "control loop error: %s" % exc)
            next_t += period
            delay = next_t - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                next_t = time.monotonic()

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
