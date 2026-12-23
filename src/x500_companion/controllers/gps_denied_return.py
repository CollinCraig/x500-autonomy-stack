"""Controller 2: GPS-kill, optical-flow return and visual home landing.

The supervisor moves the EKF from source set 1 (M10 GPS) to source set 2
(MTF-01P optical flow plus rangefinder), flies home on the flow-only position
estimate, removes the accumulated drift with a visual lock on the home pad,
and lands.

    IDLE -> SWITCH_SRC2 -> VERIFY_FLOW -> RETURN -> ACQUIRE_PAD -> CENTER
         -> DESCEND -> TOUCHDOWN -> IDLE

DEGRADED_HOLD is entered from any flight state when the flow quality, the
rangefinder, the EKF or the attitude stops being trustworthy, which includes
going silent. The vehicle stops. If the sensors recover it resumes, otherwise
it lands where it is. It never keeps navigating on a bad estimate.

CENTER descends only when the vehicle is centred. When that takes too long the
supervisor searches for the pad once more (CENTER_TIMEOUT), and stops with HOLD
if the second attempt fails too (CENTER_FAILED).

The visual landing (ACQUIRE_PAD, CENTER, DESCEND) needs the camera. When the
camera or the pad detector keeps failing there, the supervisor stops the
manoeuvre with HOLD, as it does for the other vision manoeuvres, instead of
descending blind on the drifting flow estimate. The flow return leg does not
need the camera and carries on.

RESTORE_GPS waits for a solid GPS fix and switches back to source set 1. Only
fresh GPS reports count, from the first good fix to the acknowledged switch.

In SITL test mode the supervisor also disables the simulated GPS, after the
source switch has been acknowledged, so the EKF never sits on a dead source.
"""

from __future__ import annotations

import math
from typing import Any

from ..config import GpsDeniedConfig
from ..safety import Setpoint
from .base import Action, ControlContext, ControlOutput, Controller, fly_to

_FLIGHT_STATES = frozenset({"VERIFY_FLOW", "RETURN", "ACQUIRE_PAD", "CENTER", "DESCEND"})
# States of the visual home landing, which need camera frames.
_VISION_STATES = frozenset({"ACQUIRE_PAD", "CENTER", "DESCEND"})
# An EKF report older than this says nothing about the EKF now. The stream runs
# at 4 to 5 Hz, so a healthy link can lose several reports in a row.
EKF_TIMEOUT_S = 1.5
# How long the vehicle may take to centre over the pad.
_CENTER_TIMEOUT_S = 15.0
# A detection further than this from the pad estimate is not the pad.
_PAD_OUTLIER_M = 1.5
# Slow box pattern flown around the home estimate while searching for the pad.
_SEARCH_PATTERN = ((0.0, 0.0), (1.5, 0.0), (1.5, 1.5), (0.0, 1.5), (-1.5, 1.5), (-1.5, 0.0), (-1.5, -1.5), (0.0, -1.5), (1.5, -1.5))


class GpsDeniedReturnController(Controller):
    name = "gps_denied_return"
    TRANSITIONS = {
        "IDLE": frozenset({"SWITCH_SRC2", "RESTORE_GPS"}),
        "SWITCH_SRC2": frozenset({"VERIFY_FLOW", "HOLD"}),
        "VERIFY_FLOW": frozenset({"RETURN", "DEGRADED_HOLD", "HOLD"}),
        "RETURN": frozenset({"ACQUIRE_PAD", "DEGRADED_HOLD"}),
        "ACQUIRE_PAD": frozenset({"CENTER", "DESCEND", "DEGRADED_HOLD", "HOLD"}),
        "CENTER": frozenset({"DESCEND", "ACQUIRE_PAD", "DEGRADED_HOLD", "HOLD"}),
        "DESCEND": frozenset({"TOUCHDOWN", "DEGRADED_HOLD"}),
        "DEGRADED_HOLD": frozenset({"VERIFY_FLOW", "RETURN", "ACQUIRE_PAD", "CENTER", "DESCEND", "TOUCHDOWN"}),
        "TOUCHDOWN": frozenset({"IDLE"}),
        "RESTORE_GPS": frozenset({"IDLE"}),
    }

    def __init__(self, config: GpsDeniedConfig | None = None) -> None:
        super().__init__()
        self.cfg = config or GpsDeniedConfig()
        self.simulate_gps_kill = False
        self.yaw_hold = 0.0
        self.pad_est: tuple[float, float] | None = None
        self.visual_lock = False
        self.degraded_events = 0
        self._hold_ne = (0.0, 0.0)
        self._src_request_t = 0.0
        self._src_attempts = 0
        self._healthy_since: float | None = None
        self._degraded_since: float | None = None
        self._degraded_reasons: tuple[str, ...] = ()
        self._resume_state = "RETURN"
        self._recovered_since: float | None = None
        self._locks: list[tuple[float, float, float]] = []
        self._last_lock_t = -1.0
        self._centered_since: float | None = None
        self._center_timeouts = 0
        self._descend_agl = 0.0
        self._land_requested_t = 0.0
        self._restore_fix_since: float | None = None
        self._restore_switch_sent = False
        self._kill_t = 0.0
        self.drift_m: float | None = None

    # Lifecycle ----------------------------------------------------------

    def start(self, ctx: ControlContext, simulate_gps_kill: bool = False) -> None:
        self.__init__(self.cfg)
        s = ctx.state
        self.simulate_gps_kill = simulate_gps_kill
        self.yaw_hold = s.yaw
        self._hold_ne = (s.north, s.east)
        self._kill_t = ctx.now
        self.commands_vehicle = True
        self._go("SWITCH_SRC2", ctx.now, "GPS-denied return requested")

    def start_restore(self, ctx: ControlContext, simulate: bool = False) -> None:
        self.__init__(self.cfg)
        self.simulate_gps_kill = simulate
        self.commands_vehicle = False
        self._go("RESTORE_GPS", ctx.now, "GPS restore requested")

    def expected_modes(self) -> frozenset[str]:
        if self.state == "TOUCHDOWN":
            return frozenset({"GUIDED", "LAND"})
        return frozenset({"GUIDED"})

    def vision_dependent(self) -> bool:
        return self.state in _VISION_STATES

    def detail(self) -> dict[str, Any]:
        return {
            "pad_est": self.pad_est,
            "visual_lock": self.visual_lock,
            "drift_m": self.drift_m,
            "degraded_reasons": list(self._degraded_reasons),
        }

    # Health -------------------------------------------------------------

    def degraded_reasons(self, ctx: ControlContext) -> tuple[str, ...]:
        s = ctx.state
        cfg = self.cfg
        reasons: list[str] = []
        # A sensor that stopped reporting keeps its last good numbers.
        if s.flow_t >= 0.0 and not s.flow_fresh(ctx.now):
            reasons.append("FLOW_STALE")
        elif s.flow_t < 0.0 or s.flow_quality < cfg.min_flow_quality:
            reasons.append("FLOW_QUALITY_LOW")
        if not s.range_fresh(ctx.now) or s.range_m >= cfg.max_range_m:
            reasons.append("RANGE_OUT_OF_ENVELOPE")
        # The configured limit may be shorter than EKF_TIMEOUT_S, never longer.
        if s.ekf_t < 0.0 or s.ekf_stale or ctx.now - s.ekf_t > EKF_TIMEOUT_S:
            reasons.append("EKF_STALE")
        # The height and the pad offsets are corrected for the tilt.
        if not s.attitude_fresh(ctx.now):
            reasons.append("ATTITUDE_STALE")
        if not s.ekf_has_position:
            reasons.append("EKF_POSITION_LOST")
        if s.ekf_max_variance > cfg.max_ekf_variance:
            reasons.append("EKF_VARIANCE_HIGH")
        return tuple(reasons)

    def _cruise_down(self, ctx: ControlContext) -> float:
        return ctx.down_for_agl(self.cfg.cruise_alt_m)

    # Step ---------------------------------------------------------------

    def step(self, ctx: ControlContext) -> ControlOutput:
        out = ControlOutput()
        if self.state in _FLIGHT_STATES:
            reasons = self.degraded_reasons(ctx)
            if reasons:
                if self._degraded_since is None:
                    self._degraded_since = ctx.now
                if ctx.now - self._degraded_since >= 0.5:
                    self._resume_state = self.state
                    self._degraded_reasons = reasons
                    self._recovered_since = None
                    self.degraded_events += 1
                    out.emit("DEGRADED_FLOW", "navigation degraded, holding", reasons=list(reasons))
                    self._go("DEGRADED_HOLD", ctx.now, ",".join(reasons))
            else:
                self._degraded_since = None
        handler = getattr(self, "_step_" + self.state.lower(), None)
        if handler is not None:
            handler(ctx, out)
        return out

    def _step_switch_src2(self, ctx: ControlContext, out: ControlOutput) -> None:
        cfg = self.cfg
        s = ctx.state
        out.setpoint = Setpoint.position(self._hold_ne[0], self._hold_ne[1], self._cruise_down(ctx), self.yaw_hold)
        if s.ekf_source_set == 2 and s.ekf_source_confirmed:
            latency = ctx.now - self._kill_t
            out.emit("SRC2_ACTIVE", "EKF source set 2 acknowledged", ack_latency_s=round(latency, 3))
            if self.simulate_gps_kill:
                out.actions.append(Action("sim_gps", False))
                out.emit("GPS_KILL", "simulated GPS disabled")
            self._healthy_since = None
            self._go("VERIFY_FLOW", ctx.now, "source set 2 active")
            return
        if self._src_attempts == 0 or ctx.now - self._src_request_t > cfg.src2_ack_timeout_s:
            if self._src_attempts >= 3:
                out.emit("SRC2_FAILED", "EKF source set 2 was not acknowledged")
                self._go("HOLD", ctx.now, "source switch not acknowledged")
                return
            out.actions.append(Action("set_ekf_source", 2))
            self._src_request_t = ctx.now
            self._src_attempts += 1

    def _step_verify_flow(self, ctx: ControlContext, out: ControlOutput) -> None:
        out.setpoint = Setpoint.position(self._hold_ne[0], self._hold_ne[1], self._cruise_down(ctx), self.yaw_hold)
        s = ctx.state
        # The EKF is on flow once it reports a relative position and no longer
        # an absolute one. With the GPS still attached this takes ArduCopter
        # several seconds after the source set switch.
        on_flow = s.ekf_pos_rel and not s.ekf_pos_abs
        gps_gone = (not self.simulate_gps_kill) or not s.gps_ok
        if self.degraded_reasons(ctx) or not on_flow or not gps_gone:
            self._healthy_since = None
            if self.time_in_state(ctx.now) > self.cfg.flow_verify_timeout_s:
                out.emit(
                    "FLOW_NAV_UNCONFIRMED",
                    "EKF did not settle on optical flow, holding",
                    ekf_flags=s.ekf_flags,
                    pos_rel=s.ekf_pos_rel,
                    pos_abs=s.ekf_pos_abs,
                    gps_fix_type=s.gps_fix_type,
                )
                self._go("HOLD", ctx.now, "flow navigation not confirmed")
            return
        if self._healthy_since is None:
            self._healthy_since = ctx.now
        # Up to a report that came in after the settle time: one good report
        # followed by silence proves nothing.
        if s.ekf_t - self._healthy_since >= self.cfg.flow_settle_s:
            out.emit(
                "FLOW_NAV_VERIFIED",
                "EKF healthy on optical flow and rangefinder",
                settle_s=round(self.time_in_state(ctx.now), 2),
                ekf_flags=s.ekf_flags,
                pos_rel=s.ekf_pos_rel,
                pos_abs=s.ekf_pos_abs,
                gps_fix_type=s.gps_fix_type,
                flow_quality=s.flow_quality,
                range_m=round(s.range_m, 2),
                max_variance=round(s.ekf_max_variance, 3),
            )
            self._go("RETURN", ctx.now, "flow navigation verified")

    def _note_lock(self, ctx: ControlContext) -> bool:
        """Accumulate pad detections. True when enough consistent ones exist."""
        lock = ctx.home_lock
        if lock is None:
            return False
        s = ctx.state
        self._last_lock_t = ctx.now
        self._locks.append((ctx.now, s.north + lock.north_offset_m, s.east + lock.east_offset_m))
        self._locks = [entry for entry in self._locks if ctx.now - entry[0] <= 2.0]
        need = self.cfg.lock_frames
        if len(self._locks) < need:
            return False
        recent = self._locks[-need:]
        mean_n = sum(e[1] for e in recent) / need
        mean_e = sum(e[2] for e in recent) / need
        return all(math.hypot(e[1] - mean_n, e[2] - mean_e) < self.cfg.lock_consistency_m for e in recent)

    def _lock_position(self) -> tuple[float, float]:
        recent = self._locks[-self.cfg.lock_frames :]
        return (sum(e[1] for e in recent) / len(recent), sum(e[2] for e in recent) / len(recent))

    def _acquire(self, ctx: ControlContext, out: ControlOutput) -> None:
        s = ctx.state
        self.pad_est = self._lock_position()
        self.visual_lock = True
        self.drift_m = math.hypot(self.pad_est[0] - s.home_north, self.pad_est[1] - s.home_east)
        out.emit(
            "HOME_PAD_LOCK",
            "visual home pad lock acquired",
            pad_north=round(self.pad_est[0], 2),
            pad_east=round(self.pad_est[1], 2),
            drift_m=round(self.drift_m, 2),
            score=round(ctx.home_lock.score, 2) if ctx.home_lock else None,
        )
        self._centered_since = None
        self._go("CENTER", ctx.now, "home pad locked")

    def _step_return(self, ctx: ControlContext, out: ControlOutput) -> None:
        s = ctx.state
        out.setpoint = fly_to(
            ctx, s.home_north, s.home_east, self._cruise_down(ctx), self.cfg.return_speed_ms, self.yaw_hold
        )
        locked = self._note_lock(ctx)
        if locked or s.dist_home_m < self.cfg.home_search_radius_m:
            self._go("ACQUIRE_PAD", ctx.now, "near the home estimate")

    def _step_acquire_pad(self, ctx: ControlContext, out: ControlOutput) -> None:
        s = ctx.state
        elapsed = self.time_in_state(ctx.now)
        if self._note_lock(ctx):
            self._acquire(ctx, out)
            out.setpoint = Setpoint.position(s.north, s.east, self._cruise_down(ctx), self.yaw_hold)
            return
        # Hover over the home estimate first, then walk a slow search box.
        leg = 0 if elapsed < 4.0 else 1 + int((elapsed - 4.0) // 3.0) % (len(_SEARCH_PATTERN) - 1)
        offset = _SEARCH_PATTERN[leg]
        out.setpoint = fly_to(
            ctx, s.home_north + offset[0], s.home_east + offset[1], self._cruise_down(ctx), 1.0, self.yaw_hold
        )
        if elapsed > self.cfg.lock_timeout_s:
            if self._center_timeouts:
                # The pad was seen away from the home estimate: do not land there.
                self._center_failed(ctx, out, "home pad not found again")
                return
            self.pad_est = (s.home_north, s.home_east)
            self.visual_lock = False
            self._descend_agl = ctx.height_m
            out.emit("NO_VISUAL_LOCK", "no home pad lock, landing on the flow position estimate")
            self._go("DESCEND", ctx.now, "no visual lock")

    def _refine_pad(self, ctx: ControlContext) -> None:
        lock = ctx.home_lock
        if lock is None or self.pad_est is None:
            return
        s = ctx.state
        meas = (s.north + lock.north_offset_m, s.east + lock.east_offset_m)
        if math.hypot(meas[0] - self.pad_est[0], meas[1] - self.pad_est[1]) < _PAD_OUTLIER_M:
            self._last_lock_t = ctx.now
            self.pad_est = (
                self.pad_est[0] + 0.3 * (meas[0] - self.pad_est[0]),
                self.pad_est[1] + 0.3 * (meas[1] - self.pad_est[1]),
            )

    def _step_center(self, ctx: ControlContext, out: ControlOutput) -> None:
        s = ctx.state
        self._refine_pad(ctx)
        assert self.pad_est is not None
        out.setpoint = fly_to(ctx, self.pad_est[0], self.pad_est[1], self._cruise_down(ctx), 1.0, self.yaw_hold, switch_m=1.5)
        error = math.hypot(self.pad_est[0] - s.north, self.pad_est[1] - s.east)
        if error < self.cfg.center_tolerance_m and s.ground_speed_ms < 0.3:
            if self._centered_since is None:
                self._centered_since = ctx.now
        else:
            self._centered_since = None
        centred = self._centered_since is not None and ctx.now - self._centered_since >= 1.0
        if centred:
            self._descend_agl = ctx.height_m
            out.emit("CENTERED", "centred over the home pad", error_m=round(error, 2))
            self._go("DESCEND", ctx.now, "centred over the pad")
        elif self.time_in_state(ctx.now) > _CENTER_TIMEOUT_S:
            self._center_timeouts += 1
            if self._center_timeouts > 1:
                self._center_failed(ctx, out, "could not centre over the home pad", error_m=round(error, 2))
                return
            out.emit("CENTER_TIMEOUT", "not centred over the home pad, searching for it again", error_m=round(error, 2))
            self.visual_lock = False
            self._locks = []
            self._go("ACQUIRE_PAD", ctx.now, "centring timed out")

    def _center_failed(self, ctx: ControlContext, out: ControlOutput, why: str, **data: Any) -> None:
        out.emit("CENTER_FAILED", "%s, holding" % why, **data)
        self._go("HOLD", ctx.now, why)

    def _step_descend(self, ctx: ControlContext, out: ControlOutput) -> None:
        cfg = self.cfg
        self._refine_pad(ctx)
        assert self.pad_est is not None
        lock_stale = self.visual_lock and ctx.now - self._last_lock_t > cfg.lock_loss_pause_s
        paused = lock_stale and ctx.height_m > 2.0 and self.time_in_state(ctx.now) < 20.0
        if not paused:
            self._descend_agl = max(cfg.touchdown_handoff_alt_m - 0.15, self._descend_agl - cfg.descent_rate_ms * ctx.dt)
        out.setpoint = Setpoint.position(
            self.pad_est[0], self.pad_est[1], ctx.down_for_agl(self._descend_agl), self.yaw_hold
        )
        if ctx.height_m <= cfg.touchdown_handoff_alt_m:
            out.setpoint = None
            out.actions.append(Action("set_mode", "LAND"))
            self._land_requested_t = ctx.now
            out.emit("TOUCHDOWN_HANDOFF", "handing the final descent to LAND", agl_m=round(ctx.height_m, 2))
            self._go("TOUCHDOWN", ctx.now, "handoff height reached")

    def _step_degraded_hold(self, ctx: ControlContext, out: ControlOutput) -> None:
        cfg = self.cfg
        s = ctx.state
        reasons = self.degraded_reasons(ctx)
        # Stop. A zero velocity target needs no position estimate. If the
        # rangefinder is out of its envelope because the vehicle is too high,
        # come down into it.
        too_high = "RANGE_OUT_OF_ENVELOPE" in reasons and s.alt_rel_home_m > cfg.hold_alt_max_m
        out.setpoint = Setpoint.velocity(0.0, 0.0, 0.5 if too_high else 0.0, self.yaw_hold)
        if not reasons:
            if self._recovered_since is None:
                self._recovered_since = ctx.now
            # Up to an EKF report that came in after the wait, as in VERIFY_FLOW.
            if s.ekf_t - self._recovered_since >= 1.0:
                self._degraded_since = None
                self._hold_ne = (s.north, s.east)
                self._healthy_since = None
                out.emit("FLOW_RECOVERED", "navigation recovered, resuming")
                self._go(self._resume_state, ctx.now, "navigation recovered")
            return
        self._recovered_since = None
        self._degraded_reasons = reasons
        if self.time_in_state(ctx.now) >= cfg.degraded_hold_s:
            out.setpoint = None
            out.actions.append(Action("set_mode", "LAND"))
            self._land_requested_t = ctx.now
            out.emit("DEGRADED_FLOW_LAND", "navigation did not recover, landing in place", reasons=list(reasons))
            self._go("TOUCHDOWN", ctx.now, "degraded navigation, landing in place")

    def _step_touchdown(self, ctx: ControlContext, out: ControlOutput) -> None:
        s = ctx.state
        if not s.armed:
            self.result = {
                "visual_lock": self.visual_lock,
                "drift_m": None if self.drift_m is None else round(self.drift_m, 2),
                "return_error_ekf_m": round(s.dist_home_m, 2),
                "return_error_truth_m": (
                    round(math.hypot(s.truth_north, s.truth_east), 2) if s.truth_known else None
                ),
                "degraded_events": self.degraded_events,
            }
            out.emit("GPS_DENIED_TOUCHDOWN", "landed and disarmed without GPS", **self.result)
            self._finish(ctx.now, "landed")
            return
        if s.mode == "GUIDED" and ctx.now - self._land_requested_t > 1.0:
            out.actions.append(Action("set_mode", "LAND"))
            self._land_requested_t = ctx.now

    def _step_restore_gps(self, ctx: ControlContext, out: ControlOutput) -> None:
        cfg = self.cfg
        s = ctx.state
        if self.time_in_state(ctx.now) < ctx.dt * 1.5 and self.simulate_gps_kill:
            out.actions.append(Action("sim_gps", True))
            out.emit("GPS_RESTORE", "simulated GPS enabled")
        if not s.gps_usable(ctx.now) or s.gps_sats < cfg.restore_min_sats:
            if self._restore_switch_sent:
                out.emit("GPS_RESTORE_WAIT", "GPS fix lost during the restore, waiting for a new one")
            self._restore_fix_since = None
            self._restore_switch_sent = False
            return
        if self._restore_switch_sent:
            if s.ekf_source_set == 1 and s.ekf_source_confirmed:
                out.emit("SRC1_ACTIVE", "EKF source set 1 restored", gps_fix_type=s.gps_fix_type, sats=s.gps_sats)
                self.result = {"restored": True}
                self._finish(ctx.now, "GPS restored")
            elif ctx.now - self._src_request_t > cfg.src2_ack_timeout_s:
                out.actions.append(Action("set_ekf_source", 1))
                self._src_request_t = ctx.now
            return
        if self._restore_fix_since is None:
            self._restore_fix_since = s.gps_t
        # Measured between reports: one good report followed by silence proves nothing.
        if s.gps_t - self._restore_fix_since >= cfg.restore_fix_hold_s:
            out.actions.append(Action("set_ekf_source", 1))
            self._src_request_t = ctx.now
            self._restore_switch_sent = True
