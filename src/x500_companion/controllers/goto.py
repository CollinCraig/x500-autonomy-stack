"""Tap-to-GoTo: fly to a latitude, longitude and height above home in GUIDED.

The operator taps a point on the map. The command layer refuses any target
outside the geofence or the altitude limits before this controller starts, so
a started GoTo always has a reachable destination.

    TRANSIT -> IDLE   arrived inside the tolerance
    TRANSIT -> HOLD   timed out

The target goes out as SET_POSITION_TARGET_GLOBAL_INT and is repeated at a low
rate until the vehicle arrives. The autopilot holds the position by itself
after that, so no setpoints are sent once the controller has finished.

Every GoTo first sets the GUIDED speed with DO_CHANGE_SPEED: the requested
speed, or the envelope speed limit when none is given. The autopilot keeps
that speed for later GUIDED and AUTO flight until another speed command.
"""

from __future__ import annotations

import math
from typing import Any

from ..config import GotoConfig
from ..geometry import ne_from_latlon
from ..safety import Setpoint
from .base import Action, ControlContext, ControlOutput, Controller


class GotoController(Controller):
    name = "goto"
    TRANSITIONS = {
        "IDLE": frozenset({"TRANSIT"}),
        "HOLD": frozenset({"TRANSIT"}),
        "RTL": frozenset({"TRANSIT"}),
        "YIELDED_TO_PILOT": frozenset({"TRANSIT"}),
        "FAULT": frozenset({"TRANSIT"}),
        "TRANSIT": frozenset({"IDLE", "HOLD"}),
    }

    def __init__(self, config: GotoConfig | None = None) -> None:
        super().__init__()
        self.config = config or GotoConfig()
        self.target: tuple[float, float, float] | None = None
        self.yaw: float | None = None
        self.speed_ms = 0.0
        self.start_t = 0.0
        self.start_dist_m = 0.0
        self.timeout_s = 0.0
        self.targets_sent = 0
        self._last_send_t = -1e9
        self._speed_pending = False

    def start(
        self,
        ctx: ControlContext,
        lat: float,
        lon: float,
        alt_m: float,
        speed_ms: float,
        yaw: float | None = None,
    ) -> None:
        self.target = (float(lat), float(lon), float(alt_m))
        self.yaw = yaw
        self.speed_ms = float(speed_ms)
        self.start_t = ctx.now
        self.completed = False
        self.result = {}
        self.targets_sent = 0
        self._last_send_t = -1e9
        self._speed_pending = True
        self.start_dist_m = self.distance_m(ctx)[0]
        climb = abs(alt_m - ctx.state.alt_rel_home_m)
        transit = self.start_dist_m / max(self.speed_ms, 0.2) + climb / max(ctx.safety.max_descent_ms, 0.2)
        self.timeout_s = self.config.timeout_factor * transit + self.config.timeout_margin_s
        self._go("TRANSIT", ctx.now, "goto %.7f, %.7f at %.1f m" % (lat, lon, alt_m))

    def distance_m(self, ctx: ControlContext) -> tuple[float, float]:
        """Horizontal and vertical distance from the vehicle to the target."""
        if self.target is None:
            return 0.0, 0.0
        s = ctx.state
        lat, lon = s.latlon
        north, east = ne_from_latlon(self.target[0], self.target[1], lat, lon)
        return math.hypot(north, east), self.target[2] - s.alt_rel_home_m

    def detail(self) -> dict[str, Any]:
        if self.target is None:
            return {}
        return {
            "target_lat": round(self.target[0], 7),
            "target_lon": round(self.target[1], 7),
            "target_alt_m": round(self.target[2], 2),
            "speed_ms": round(self.speed_ms, 2),
            "start_dist_m": round(self.start_dist_m, 2),
            "remaining_m": self.result.get("remaining_m"),
        }

    def step(self, ctx: ControlContext) -> ControlOutput:
        out = ControlOutput()
        if self.state != "TRANSIT" or self.target is None:
            return out
        cfg = self.config
        horizontal, vertical = self.distance_m(ctx)
        self.result["remaining_m"] = round(horizontal, 2)
        elapsed = ctx.now - self.start_t
        arrived = (
            horizontal <= cfg.arrive_horizontal_m
            and abs(vertical) <= cfg.arrive_vertical_m
            and ctx.state.ground_speed_ms <= cfg.arrive_speed_ms
        )
        if arrived and self.targets_sent > 0:
            self.result.update(
                {
                    "arrived": True,
                    "error_horizontal_m": round(horizontal, 2),
                    "error_vertical_m": round(vertical, 2),
                    "duration_s": round(elapsed, 1),
                    "targets_sent": self.targets_sent,
                }
            )
            out.emit("GOTO_ARRIVED", "arrived at the GoTo target", **self.result)
            self._finish(ctx.now, "arrived")
            return out
        if elapsed > self.timeout_s:
            self.result.update({"arrived": False, "error_horizontal_m": round(horizontal, 2), "duration_s": round(elapsed, 1)})
            out.emit("GOTO_TIMEOUT", "GoTo did not arrive in time, holding", **self.result)
            self._go("HOLD", ctx.now, "goto timeout")
            return out
        if self._speed_pending:
            self._speed_pending = False
            out.actions.append(Action("change_speed", self.speed_ms))
        if ctx.now - self._last_send_t >= cfg.resend_s:
            self._last_send_t = ctx.now
            self.targets_sent += 1
            out.setpoint = Setpoint.global_position(self.target[0], self.target[1], self.target[2], self.yaw)
        return out
