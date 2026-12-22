"""Controller 1: tag-free safe landing zone selection with live hazard abort.

State machine:

    IDLE -> APPROACH -> EVAL_SLZ -> DESCEND -> TOUCHDOWN -> IDLE
                                     |
                                     v  hazard on the pad (vision or range)
                               ABORT_CLIMB -> REPLAN_OFFSET -> EVAL_SLZ -> ...

APPROACH       fly to the requested site (or the selected pad) at the
               evaluation height.
EVAL_SLZ       hover and evaluate. First pass: pick the clear patch nearest
               the site. Second pass: verify the pad under the vehicle is
               clear and flat.
DESCEND        ramp down over the pad while watching it every frame. Without
               current rangefinder reports it stops and holds.
ABORT_CLIMB    stop the descent and climb to the re-evaluation height.
REPLAN_OFFSET  pick the nearest obstacle-free patch inside the geofence and
               translate over it. The new pad is verified in EVAL_SLZ again.
TOUCHDOWN      hand the last metre to the autopilot LAND mode and wait for
               the disarm.

The camera cannot be projected onto the ground without a recent attitude. When
the attitude reports stop before TOUCHDOWN the controller stops with HOLD
(ATTITUDE_LOST) instead of descending without a hazard check.

The supervisor can force HOLD, RTL, YIELDED_TO_PILOT or FAULT at any time.
"""

from __future__ import annotations

import math
from typing import Any

from ..config import SLZConfig
from ..perception.slz_fusion import SLZCandidate
from ..safety import Setpoint
from .base import Action, ControlContext, ControlOutput, Controller, fly_to


class SLZLandingController(Controller):
    name = "slz_landing"
    TRANSITIONS = {
        "IDLE": frozenset({"APPROACH"}),
        "APPROACH": frozenset({"EVAL_SLZ", "HOLD"}),
        "EVAL_SLZ": frozenset({"DESCEND", "APPROACH", "REPLAN_OFFSET", "HOLD"}),
        "DESCEND": frozenset({"ABORT_CLIMB", "TOUCHDOWN", "HOLD"}),
        "ABORT_CLIMB": frozenset({"REPLAN_OFFSET", "HOLD"}),
        "REPLAN_OFFSET": frozenset({"EVAL_SLZ", "HOLD"}),
        "TOUCHDOWN": frozenset({"IDLE"}),
    }

    def __init__(self, config: SLZConfig | None = None) -> None:
        super().__init__()
        self.cfg = config or SLZConfig()
        self.site: tuple[float, float] = (0.0, 0.0)
        self.site_clamped = False
        self.pad: tuple[float, float] | None = None
        self.aborted_pad: tuple[float, float] | None = None
        self.yaw_hold = 0.0
        self.eval_alt = self.cfg.eval_alt_m
        self.aborts: list[dict[str, Any]] = []
        self.replans: list[dict[str, Any]] = []
        self._picks: list[SLZCandidate | None] = []
        self._verify_frames = 0
        self._verify_clear = 0
        self._blocked_frames = 0
        self._hold_ne = (0.0, 0.0)
        self._descend_start_t = 0.0
        self._descend_start_agl = 0.0
        self._abort_agl = 0.0
        self._climb_target = 0.0
        self._replan_translating = False
        self._land_requested_t = 0.0

    # Lifecycle ----------------------------------------------------------

    def start(self, ctx: ControlContext, north: float | None = None, east: float | None = None) -> None:
        s = ctx.state
        self.__init__(self.cfg)
        site_n = s.north if north is None else north
        site_e = s.east if east is None else east
        # Keep the site reachable: a point outside the geofence would be
        # clamped by the safety filter and the approach would never arrive.
        limit = max(0.0, ctx.safety.geofence_radius_m - ctx.safety.geofence_margin_m - self.cfg.pad_diameter_m / 2.0)
        dn, de = site_n - s.home_north, site_e - s.home_east
        dist = math.hypot(dn, de)
        if dist > limit:
            site_n = s.home_north + dn * limit / dist
            site_e = s.home_east + de * limit / dist
            self.site_clamped = True
        self.site = (site_n, site_e)
        self.yaw_hold = s.yaw
        self._go("APPROACH", ctx.now, "safe land requested")

    def expected_modes(self) -> frozenset[str]:
        if self.state == "TOUCHDOWN":
            return frozenset({"GUIDED", "LAND"})
        return frozenset({"GUIDED"})

    def vision_dependent(self) -> bool:
        # The landing site is chosen and re-checked from the camera until the
        # autopilot has the vehicle in LAND for the last metre.
        return self.state != "TOUCHDOWN"

    def detail(self) -> dict[str, Any]:
        return {
            "site": self.site,
            "site_clamped": self.site_clamped,
            "pad": self.pad,
            "aborted_pad": self.aborted_pad,
            "aborts": len(self.aborts),
            "replans": len(self.replans),
        }

    # Helpers ------------------------------------------------------------

    def _reset_eval(self) -> None:
        self._picks = []
        self._verify_frames = 0
        self._verify_clear = 0
        self._blocked_frames = 0

    def _arrived(self, ctx: ControlContext, north: float, east: float, agl: float) -> bool:
        s = ctx.state
        horizontal = math.hypot(north - s.north, east - s.east)
        speed = math.hypot(s.vn, s.ve)
        return (
            horizontal < self.cfg.arrive_horizontal_m
            and abs(ctx.height_m - agl) < self.cfg.arrive_vertical_m
            and speed < self.cfg.arrive_speed_ms
        )

    def _consensus(self) -> tuple[float, float] | None:
        """Agree on one pad from the per-frame picks of an evaluation window."""
        picks = [p for p in self._picks if p is not None]
        if not self._picks or not picks:
            return None
        ref = picks[-1]
        close = [p for p in picks if math.hypot(p.north - ref.north, p.east - ref.east) < 1.0]
        if len(close) / len(self._picks) < self.cfg.candidate_persistence:
            return None
        north = sum(p.north for p in close) / len(close)
        east = sum(p.east for p in close) / len(close)
        return north, east

    # Step ---------------------------------------------------------------

    def step(self, ctx: ControlContext) -> ControlOutput:
        out = ControlOutput()
        if self.active and self.vision_dependent() and not ctx.state.attitude_fresh(ctx.now):
            out.emit("ATTITUDE_LOST", "attitude reports stopped, landing stopped", during=self.state)
            self._go("HOLD", ctx.now, "attitude reports stopped")
            return out
        handler = getattr(self, "_step_" + self.state.lower(), None)
        if handler is not None:
            handler(ctx, out)
        return out

    def _step_approach(self, ctx: ControlContext, out: ControlOutput) -> None:
        north, east = self.pad or self.site
        out.setpoint = fly_to(
            ctx, north, east, ctx.down_for_agl(self.eval_alt), self.cfg.transit_speed_ms, self.yaw_hold
        )
        if self._arrived(ctx, north, east, self.eval_alt):
            self._reset_eval()
            self._go("EVAL_SLZ", ctx.now, "over the pad" if self.pad else "over the site")

    def _step_eval_slz(self, ctx: ControlContext, out: ControlOutput) -> None:
        cfg = self.cfg
        north, east = self.pad or self.site
        out.setpoint = Setpoint.position(north, east, ctx.down_for_agl(self.eval_alt), self.yaw_hold)
        elapsed = self.time_in_state(ctx.now)
        solution = ctx.slz
        if ctx.slz_fresh and solution is not None and solution.valid:
            if self.pad is None:
                self._picks.append(ctx.fusion.nearest_candidate(solution, self.site[0], self.site[1]))
            else:
                self._verify_frames += 1
                blocked = ctx.fusion.pad_blocked(self.pad[0], self.pad[1], ctx.now)
                if blocked is not None:
                    self._blocked_frames += 1
                elif solution.flat_ok:
                    self._verify_clear += 1

        if self.pad is None:
            if elapsed >= cfg.eval_time_s:
                chosen = self._consensus()
                if chosen is not None:
                    self.pad = chosen
                    offset = math.hypot(chosen[0] - self.site[0], chosen[1] - self.site[1])
                    out.emit("SLZ_SELECTED", "landing pad selected", north=chosen[0], east=chosen[1], site_offset_m=offset)
                    here = math.hypot(chosen[0] - ctx.state.north, chosen[1] - ctx.state.east)
                    if here > cfg.arrive_horizontal_m:
                        self._go("APPROACH", ctx.now, "translating over the selected pad")
                    else:
                        self._reset_eval()
                        self._state_t = ctx.now
                    return
            if elapsed >= cfg.eval_timeout_s:
                self._widen_or_hold(ctx, out, "no clear patch near the site")
            return

        if self._blocked_frames >= cfg.hazard_confirm_frames:
            self.aborted_pad = self.pad
            self._hold_ne = (ctx.state.north, ctx.state.east)
            self._climb_target = self.eval_alt
            self._replan_translating = False
            self._reset_eval()
            out.emit("PAD_REJECTED", "pad blocked during verification", north=self.pad[0], east=self.pad[1])
            self._go("REPLAN_OFFSET", ctx.now, "pad blocked during verification")
            return
        # The votes are up to eval_timeout_s old: the rangefinder must also be good now.
        if elapsed >= cfg.eval_time_s and self._verify_frames > 0 and ctx.fusion.flat_now(ctx.state, ctx.now):
            if self._verify_clear / self._verify_frames >= cfg.candidate_persistence:
                self._descend_start_t = ctx.now
                self._descend_start_agl = ctx.height_m
                out.emit("SLZ_VERIFIED", "pad verified clear and flat", north=self.pad[0], east=self.pad[1])
                self._go("DESCEND", ctx.now, "pad verified")
                return
        if elapsed >= cfg.eval_timeout_s:
            self._widen_or_hold(ctx, out, "pad could not be verified")

    def _widen_or_hold(self, ctx: ControlContext, out: ControlOutput, why: str) -> None:
        if self.eval_alt + 2.0 <= self.cfg.max_eval_alt_m and self.pad is None:
            self.eval_alt += 2.0
            out.emit("SLZ_WIDEN", "climbing for a wider view", eval_alt_m=self.eval_alt)
            self._go("APPROACH", ctx.now, why)
        else:
            out.emit("SLZ_FAILED", why)
            self._go("HOLD", ctx.now, why)

    def _step_descend(self, ctx: ControlContext, out: ControlOutput) -> None:
        cfg = self.cfg
        assert self.pad is not None
        elapsed = ctx.now - self._descend_start_t
        agl_cmd = max(cfg.touchdown_handoff_alt_m - 0.15, self._descend_start_agl - cfg.descent_rate_ms * elapsed)
        out.setpoint = Setpoint.position(self.pad[0], self.pad[1], ctx.down_for_agl(agl_cmd), self.yaw_hold)

        trigger: str | None = None
        hazard_data: dict[str, Any] = {}
        if cfg.use_vision_abort:
            hazard = ctx.fusion.pad_blocked(self.pad[0], self.pad[1], ctx.now)
            if hazard is not None:
                trigger = "vision"
                hazard_data = hazard.to_dict()
        variance = ctx.fusion.flatness.variance_m2
        if trigger is None and cfg.use_flatness_abort and variance > cfg.range_variance_limit_m2:
            trigger = "flatness"
        if trigger is not None:
            self._abort(ctx, out, trigger, variance, hazard_data)
            return
        if not ctx.fusion.range_watching(ctx.state, ctx.now):
            # Nothing measures the ground any more. Stop here: the operator can still use plain LAND.
            s = ctx.state
            why = "rangefinder lost in the descent"
            out.setpoint = Setpoint.position(s.north, s.east, s.down, self.yaw_hold)
            out.emit("SLZ_FAILED", why, agl_m=ctx.height_m)
            self._go("HOLD", ctx.now, why)
            return
        if ctx.height_m <= cfg.touchdown_handoff_alt_m:
            out.actions.append(Action("set_mode", "LAND"))
            out.setpoint = None
            self._land_requested_t = ctx.now
            out.emit("TOUCHDOWN_HANDOFF", "handing the final descent to LAND", agl_m=ctx.height_m)
            self._go("TOUCHDOWN", ctx.now, "handoff height reached")

    def _abort(
        self,
        ctx: ControlContext,
        out: ControlOutput,
        trigger: str,
        variance: float,
        hazard: dict[str, Any],
    ) -> None:
        cfg = self.cfg
        s = ctx.state
        self.aborted_pad = self.pad
        self._abort_agl = ctx.height_m
        self._hold_ne = (s.north, s.east)
        self._climb_target = min(max(ctx.height_m + cfg.abort_climb_m, cfg.reeval_alt_m), cfg.max_eval_alt_m)
        self._replan_translating = False
        record = {
            "t": ctx.now,
            "trigger": trigger,
            "abort_agl_m": round(ctx.height_m, 2),
            "range_variance_m2": round(variance, 4),
            "pad": self.pad,
            "hazard": hazard,
        }
        self.aborts.append(record)
        out.emit("HAZARD_ABORT", "hazard on the pad, aborting descent", **record)
        out.setpoint = Setpoint.position(
            self._hold_ne[0], self._hold_ne[1], ctx.down_for_agl(self._climb_target), self.yaw_hold
        )
        self._go("ABORT_CLIMB", ctx.now, "hazard detected by %s" % trigger)

    def _step_abort_climb(self, ctx: ControlContext, out: ControlOutput) -> None:
        out.setpoint = Setpoint.position(
            self._hold_ne[0], self._hold_ne[1], ctx.down_for_agl(self._climb_target), self.yaw_hold
        )
        if ctx.height_m >= self._climb_target - self.cfg.arrive_vertical_m:
            delta = ctx.height_m - self._abort_agl
            self.aborts[-1]["climb_delta_m"] = round(delta, 2)
            self.eval_alt = self._climb_target
            self._reset_eval()
            out.emit("ABORT_CLIMB_DONE", "re-evaluation height reached", climb_delta_m=round(delta, 2), agl_m=ctx.height_m)
            self._go("REPLAN_OFFSET", ctx.now, "re-evaluation height reached")

    def _step_replan_offset(self, ctx: ControlContext, out: ControlOutput) -> None:
        cfg = self.cfg
        down = ctx.down_for_agl(self.eval_alt)
        assert self.aborted_pad is not None
        if self._replan_translating:
            assert self.pad is not None
            out.setpoint = fly_to(ctx, self.pad[0], self.pad[1], down, cfg.transit_speed_ms, self.yaw_hold)
            if self._arrived(ctx, self.pad[0], self.pad[1], self.eval_alt):
                self._reset_eval()
                self._go("EVAL_SLZ", ctx.now, "over the replanned pad")
            return

        out.setpoint = Setpoint.position(self._hold_ne[0], self._hold_ne[1], down, self.yaw_hold)
        solution = ctx.slz
        if ctx.slz_fresh and solution is not None and solution.valid:
            self._picks.append(
                ctx.fusion.nearest_candidate(
                    solution,
                    self.aborted_pad[0],
                    self.aborted_pad[1],
                    cfg.min_replan_offset_m,
                    cfg.max_replan_offset_m,
                )
            )
        elapsed = self.time_in_state(ctx.now)
        if elapsed >= cfg.eval_time_s:
            chosen = self._consensus()
            if chosen is not None:
                if len(self.replans) >= cfg.max_replans:
                    out.emit("SLZ_FAILED", "replan limit reached")
                    self._go("HOLD", ctx.now, "replan limit reached")
                    return
                offset = math.hypot(chosen[0] - self.aborted_pad[0], chosen[1] - self.aborted_pad[1])
                self.pad = chosen
                self._replan_translating = True
                record = {
                    "t": ctx.now,
                    "from": self.aborted_pad,
                    "to": chosen,
                    "offset_m": round(offset, 2),
                }
                self.replans.append(record)
                out.emit("REPLAN_OFFSET", "replanned to a clear patch", **record)
                return
        if elapsed >= cfg.eval_timeout_s:
            if self.eval_alt + 1.5 <= cfg.max_eval_alt_m:
                self.eval_alt += 1.5
                self._reset_eval()
                self._state_t = ctx.now
                out.emit("SLZ_WIDEN", "climbing for a wider view", eval_alt_m=self.eval_alt)
            else:
                out.emit("SLZ_FAILED", "no obstacle-free patch inside the geofence")
                self._go("HOLD", ctx.now, "no obstacle-free patch found")

    def _step_touchdown(self, ctx: ControlContext, out: ControlOutput) -> None:
        s = ctx.state
        if not s.armed:
            pad = self.pad or (s.north, s.east)
            self.result = {
                "touchdown_local": (round(s.north, 2), round(s.east, 2)),
                "pad": pad,
                "pad_error_m": round(math.hypot(s.north - pad[0], s.east - pad[1]), 2),
                "aborts": self.aborts,
                "replans": self.replans,
            }
            out.emit("TOUCHDOWN", "landed and disarmed", **self.result)
            self._finish(ctx.now, "landed")
            return
        # Re-send the mode request if the autopilot has not switched yet.
        if s.mode == "GUIDED" and ctx.now - self._land_requested_t > 1.0:
            out.actions.append(Action("set_mode", "LAND"))
            self._land_requested_t = ctx.now
