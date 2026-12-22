"""Controller 3: tap-to-inspect standoff orbit.

The operator picks a ground point, either as local NED coordinates or by
tapping the camera view. The controller plans a circle around it, flies a full
nose-in orbit, saves a tagged frame with telemetry metadata at fixed azimuth
steps, and exits to a hover.

    IDLE -> TRANSIT -> ORBIT -> EXIT_HOVER -> IDLE

The orbit height is held with the MTF-01P: it is the larger of a minimum
ground clearance and the height at which the target stays inside the camera
field of view at the chosen radius, capped below the rangefinder limit.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import cv2

from ..config import OrbitConfig, SafetyConfig
from ..geometry import CameraIntrinsics, CameraPose, ground_to_pixel, pixel_to_ground_offset, wrap_pi
from ..safety import Setpoint
from ..telemetry import VehicleState
from .base import ControlContext, ControlOutput, Controller, fly_to


class OrbitPlanError(ValueError):
    """Raised when a safe orbit cannot be planned around the target."""


@dataclass(frozen=True)
class OrbitPlan:
    target_north: float
    target_east: float
    radius_m: float
    alt_agl_m: float
    speed_ms: float
    omega_rad_s: float
    direction: int
    target_in_view: bool
    notes: tuple[str, ...] = ()


def plan_orbit(
    target_north: float,
    target_east: float,
    state: VehicleState,
    intrinsics: CameraIntrinsics,
    cfg: OrbitConfig,
    safety: SafetyConfig,
    radius_m: float | None = None,
    speed_ms: float | None = None,
) -> OrbitPlan:
    """Plan a standoff orbit that stays inside the safety envelope."""
    notes: list[str] = []
    fence = safety.geofence_radius_m - safety.geofence_margin_m
    target_dist = math.hypot(target_north - state.home_north, target_east - state.home_east)
    radius = cfg.radius_m if radius_m is None else radius_m
    if target_dist + radius > fence:
        radius = fence - target_dist
        notes.append("RADIUS_REDUCED_FOR_GEOFENCE")
    if radius < cfg.min_radius_m:
        raise OrbitPlanError("target is too close to the geofence for a safe orbit")
    speed = min(cfg.speed_ms if speed_ms is None else speed_ms, safety.max_horizontal_speed_ms)
    if speed <= 0.0:
        raise OrbitPlanError("orbit speed must be positive")
    # Nose-in: the target sits ahead of the vehicle, along the short image axis.
    half_view = math.radians(intrinsics.vfov_deg / 2.0) * cfg.view_fraction
    view_alt = radius / math.tan(half_view)
    alt = max(cfg.min_clearance_m, view_alt)
    cap = min(cfg.max_alt_agl_m, safety.alt_ceiling_m - 1.0)
    in_view = True
    if alt > cap:
        alt = cap
        in_view = alt >= radius / math.tan(math.radians(intrinsics.vfov_deg / 2.0))
        notes.append("ALTITUDE_CAPPED")
    return OrbitPlan(
        target_north,
        target_east,
        radius,
        alt,
        speed,
        speed / radius,
        1 if cfg.clockwise else -1,
        in_view,
        tuple(notes),
    )


class StandoffOrbitController(Controller):
    name = "standoff_orbit"
    TRANSITIONS = {
        "IDLE": frozenset({"TRANSIT"}),
        "TRANSIT": frozenset({"ORBIT"}),
        "ORBIT": frozenset({"EXIT_HOVER"}),
        "EXIT_HOVER": frozenset({"IDLE"}),
    }

    def __init__(self, config: OrbitConfig | None = None) -> None:
        super().__init__()
        self.cfg = config or OrbitConfig()
        self.plan: OrbitPlan | None = None
        self.session_dir: Path | None = None
        self.frames: list[dict[str, Any]] = []
        self.progress_deg = 0.0
        self._entry_az = 0.0
        self._prev_az = 0.0
        self._cumulative = 0.0
        self._next_capture = 0
        self._radius_samples: list[float] = []
        self._alt_samples: list[float] = []
        self._orbit_start_t = 0.0
        self._exit_ne = (0.0, 0.0)
        self._exit_yaw = 0.0
        self._on_station_since: float | None = None

    # Lifecycle ----------------------------------------------------------

    def vision_dependent(self) -> bool:
        # The orbit exists to capture frames of the target.
        return True

    @staticmethod
    def target_from_pixel(ctx: ControlContext, u_norm: float, v_norm: float) -> tuple[float, float]:
        """Project a tapped normalised image point onto the ground (local NED)."""
        if not (0.0 <= u_norm <= 1.0 and 0.0 <= v_norm <= 1.0):
            raise OrbitPlanError("tap is outside the camera view")
        intr = ctx.intrinsics
        s = ctx.state
        if not s.attitude_fresh(ctx.now):
            raise OrbitPlanError("no recent attitude report, the tap cannot be placed on the ground")
        offset = pixel_to_ground_offset(
            intr, ctx.height_m, s.roll, s.pitch, s.yaw, u_norm * (intr.width - 1), v_norm * (intr.height - 1)
        )
        if offset is None:
            raise OrbitPlanError("tap does not intersect the ground")
        return s.north + offset[0], s.east + offset[1]

    def start(
        self,
        ctx: ControlContext,
        target_north: float,
        target_east: float,
        session_dir: Path | str,
        radius_m: float | None = None,
        speed_ms: float | None = None,
    ) -> OrbitPlan:
        plan = plan_orbit(target_north, target_east, ctx.state, ctx.intrinsics, self.cfg, ctx.safety, radius_m, speed_ms)
        self.__init__(self.cfg)
        self.plan = plan
        self.session_dir = Path(session_dir)
        self.session_dir.mkdir(parents=True, exist_ok=True)
        s = ctx.state
        self._entry_az = math.atan2(s.east - plan.target_east, s.north - plan.target_north)
        self._go("TRANSIT", ctx.now, "orbit requested")
        return plan

    def detail(self) -> dict[str, Any]:
        if self.plan is None:
            return {}
        return {
            "target": (self.plan.target_north, self.plan.target_east),
            "radius_m": self.plan.radius_m,
            "alt_agl_m": self.plan.alt_agl_m,
            "progress_deg": round(self.progress_deg, 1),
            "frames": len(self.frames),
        }

    # Geometry -----------------------------------------------------------

    def _circle_point(self, azimuth: float) -> tuple[float, float]:
        assert self.plan is not None
        return (
            self.plan.target_north + self.plan.radius_m * math.cos(azimuth),
            self.plan.target_east + self.plan.radius_m * math.sin(azimuth),
        )

    def _azimuth(self, state: VehicleState) -> float:
        assert self.plan is not None
        return math.atan2(state.east - self.plan.target_east, state.north - self.plan.target_north)

    # Step ---------------------------------------------------------------

    def step(self, ctx: ControlContext) -> ControlOutput:
        out = ControlOutput()
        handler = getattr(self, "_step_" + self.state.lower(), None)
        if handler is not None:
            handler(ctx, out)
        return out

    def _step_transit(self, ctx: ControlContext, out: ControlOutput) -> None:
        plan = self.plan
        assert plan is not None
        s = ctx.state
        north, east = self._circle_point(self._entry_az)
        yaw = wrap_pi(self._entry_az + math.pi)
        out.setpoint = fly_to(ctx, north, east, ctx.down_for_agl(plan.alt_agl_m), self.cfg.transit_speed_ms, yaw)
        on_station = (
            math.hypot(north - s.north, east - s.east) < self.cfg.arrive_tolerance_m
            and abs(ctx.height_m - plan.alt_agl_m) < 0.3
            and s.ground_speed_ms < 0.5
            and abs(wrap_pi(s.yaw - yaw)) < 0.2
        )
        if not on_station:
            self._on_station_since = None
            return
        if self._on_station_since is None:
            self._on_station_since = ctx.now
        if ctx.now - self._on_station_since >= self.cfg.settle_s:
            self._prev_az = self._azimuth(s)
            self._cumulative = 0.0
            self._orbit_start_t = ctx.now
            out.emit(
                "ORBIT_START",
                "on station, starting the orbit",
                radius_m=round(plan.radius_m, 2),
                alt_agl_m=round(plan.alt_agl_m, 2),
                speed_ms=plan.speed_ms,
            )
            self._go("ORBIT", ctx.now, "on station")

    def _step_orbit(self, ctx: ControlContext, out: ControlOutput) -> None:
        plan = self.plan
        assert plan is not None
        s = ctx.state
        azimuth = self._azimuth(s)
        self._cumulative += wrap_pi(azimuth - self._prev_az)
        self._prev_az = azimuth
        self.progress_deg = math.degrees(plan.direction * self._cumulative)
        radius = math.hypot(s.north - plan.target_north, s.east - plan.target_east)
        self._radius_samples.append(radius)
        self._alt_samples.append(ctx.height_m)

        while self._next_capture * self.cfg.capture_interval_deg <= self.progress_deg and (
            self._next_capture * self.cfg.capture_interval_deg < 360.0
        ):
            self._capture(ctx, out, azimuth, radius)
            self._next_capture += 1

        if self.progress_deg >= 360.0:
            self._exit_ne = self._circle_point(azimuth)
            self._exit_yaw = wrap_pi(azimuth + math.pi)
            out.setpoint = Setpoint.position(
                self._exit_ne[0], self._exit_ne[1], ctx.down_for_agl(plan.alt_agl_m), self._exit_yaw
            )
            self._go("EXIT_HOVER", ctx.now, "orbit complete")
            return

        lead = min(0.6, plan.omega_rad_s * self.cfg.lead_time_s)
        az_cmd = azimuth + plan.direction * lead
        north, east = self._circle_point(az_cmd)
        vn = -math.sin(az_cmd) * plan.speed_ms * plan.direction
        ve = math.cos(az_cmd) * plan.speed_ms * plan.direction
        out.setpoint = Setpoint.posvel(
            north, east, ctx.down_for_agl(plan.alt_agl_m), vn, ve, 0.0, wrap_pi(az_cmd + math.pi)
        )

    def _capture(self, ctx: ControlContext, out: ControlOutput, azimuth: float, radius: float) -> None:
        plan = self.plan
        assert plan is not None and self.session_dir is not None
        frame = ctx.frame or ctx.last_frame
        s = ctx.state
        index = self._next_capture
        bearing_deg = math.degrees(azimuth) % 360.0
        name = "orbit_%02d_az%03d.png" % (index, int(round(bearing_deg)) % 360)
        # A stale attitude would put the target at the wrong pixel: leave it out.
        attitude_ok = s.attitude_fresh(ctx.now)
        target_px = None
        in_view = False
        saved = False
        if frame is not None:
            try:
                saved = bool(cv2.imwrite(str(self.session_dir / name), frame.image))
            except cv2.error:
                saved = False
            pose = CameraPose(s.north, s.east, ctx.height_m, s.roll, s.pitch, s.yaw)
            pix = ground_to_pixel(ctx.intrinsics, pose, plan.target_north, plan.target_east) if attitude_ok else None
            if pix is not None:
                target_px = (round(pix[0], 1), round(pix[1], 1))
                in_view = 0 <= pix[0] < ctx.intrinsics.width and 0 <= pix[1] < ctx.intrinsics.height
        meta = {
            "index": index,
            "file": name if saved else None,
            "frame_seq": frame.seq if frame is not None else None,
            "t": round(ctx.now, 3),
            "progress_deg": round(self.progress_deg, 1),
            "azimuth_deg": round(bearing_deg, 1),
            "radius_m": round(radius, 2),
            "agl_m": round(ctx.height_m, 2),
            "local_ned": [round(s.north, 2), round(s.east, 2), round(s.down, 2)],
            "attitude_rad": [round(s.roll, 4), round(s.pitch, 4), round(s.yaw, 4)] if attitude_ok else None,
            "target_local_ne": [round(plan.target_north, 2), round(plan.target_east, 2)],
            "target_px": target_px,
            "target_in_view": in_view,
            "flight_mode": s.mode,
            "ekf_source_set": s.ekf_source_set,
            "battery_v": round(s.batt_voltage, 2),
            "range_m": round(s.range_m, 2),
        }
        self.frames.append(meta)
        if not self._write_metadata() or (frame is not None and not saved):
            out.emit("ORBIT_SAVE_FAILED", "inspection frame could not be saved, the orbit goes on", index=index)
        out.emit("ORBIT_FRAME", "inspection frame captured", index=index, azimuth_deg=meta["azimuth_deg"], file=meta["file"])

    def _write_metadata(self, summary: dict[str, Any] | None = None) -> bool:
        """Write the metadata file. A full or failing SD card never stops the flight: False then."""
        assert self.plan is not None and self.session_dir is not None
        doc = {"plan": asdict(self.plan), "frames": self.frames, "summary": summary}
        try:
            (self.session_dir / "orbit_metadata.json").write_text(json.dumps(doc, indent=2), encoding="ascii")
        except OSError:
            return False
        return True

    def _step_exit_hover(self, ctx: ControlContext, out: ControlOutput) -> None:
        plan = self.plan
        assert plan is not None
        s = ctx.state
        out.setpoint = Setpoint.position(
            self._exit_ne[0], self._exit_ne[1], ctx.down_for_agl(plan.alt_agl_m), self._exit_yaw
        )
        if self.time_in_state(ctx.now) >= 1.5 and s.ground_speed_ms < self.cfg.exit_speed_ms:
            samples = self._radius_samples or [plan.radius_m]
            alts = self._alt_samples or [plan.alt_agl_m]
            mean_radius = sum(samples) / len(samples)
            self.result = {
                "frames_captured": len(self.frames),
                "radius_cmd_m": round(plan.radius_m, 2),
                "radius_mean_m": round(mean_radius, 2),
                "radius_max_error_m": round(max(abs(r - plan.radius_m) for r in samples), 2),
                "alt_cmd_m": round(plan.alt_agl_m, 2),
                "alt_mean_m": round(sum(alts) / len(alts), 2),
                "orbit_duration_s": round(ctx.now - self._orbit_start_t, 1),
                "exit_speed_ms": round(s.ground_speed_ms, 2),
                "frames_with_target_in_view": sum(1 for f in self.frames if f["target_in_view"]),
                "session_dir": str(self.session_dir),
            }
            if not self._write_metadata(self.result):
                out.emit("ORBIT_SAVE_FAILED", "orbit summary could not be saved", file="orbit_metadata.json")
            out.emit("ORBIT_COMPLETE", "orbit complete, holding position", **self.result)
            self._finish(ctx.now, "hovering")
