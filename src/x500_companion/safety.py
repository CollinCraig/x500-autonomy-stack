"""Hard safety envelope between the autonomy controllers and the autopilot.

Every setpoint a controller produces passes through SafetyEnvelope before it
reaches the MAVLink link. The envelope is independent of the controllers: it
reads only the vehicle state and its own configuration.

Rules, in priority order:

1. Heartbeat watchdog. A silent link disengages autonomy.
2. Pilot override. Any flight mode the companion did not ask for latches
   YIELDED_TO_PILOT. Setpoints stop at once and stay stopped until the operator
   re-engages while the vehicle is back in GUIDED. The companion never fights
   the pilot.
3. Battery. Critical voltage commands a landing, low voltage commands RTL.
4. Geofence. Leaving the radius commands RTL.
5. Altitude. Targets are clamped between the floor and the ceiling.

The autopilot's own fence and failsafes stay enabled underneath this layer.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from enum import Enum

from .config import SafetyConfig
from .telemetry import VehicleState

GUIDED_ONLY = frozenset({"GUIDED"})


class SafetyAction(str, Enum):
    NONE = "NONE"
    HOLD = "HOLD"
    RTL = "RTL"
    LAND = "LAND"
    YIELD = "YIELD"
    DISENGAGE = "DISENGAGE"


@dataclass(frozen=True)
class Setpoint:
    """A GUIDED target in the local NED frame.

    kind is "position", "velocity" or "posvel". yaw is in radians, or None to
    leave the heading to the autopilot.
    """

    kind: str
    north: float = 0.0
    east: float = 0.0
    down: float = 0.0
    vn: float = 0.0
    ve: float = 0.0
    vd: float = 0.0
    yaw: float | None = None

    @classmethod
    def position(cls, north: float, east: float, down: float, yaw: float | None = None) -> "Setpoint":
        return cls("position", north, east, down, yaw=yaw)

    @classmethod
    def velocity(cls, vn: float, ve: float, vd: float, yaw: float | None = None) -> "Setpoint":
        return cls("velocity", vn=vn, ve=ve, vd=vd, yaw=yaw)

    @classmethod
    def posvel(
        cls,
        north: float,
        east: float,
        down: float,
        vn: float,
        ve: float,
        vd: float,
        yaw: float | None = None,
    ) -> "Setpoint":
        return cls("posvel", north, east, down, vn, ve, vd, yaw)


@dataclass(frozen=True)
class SafetyVerdict:
    allow_setpoints: bool
    action: SafetyAction
    reasons: tuple[str, ...]
    link_lost: bool = False
    yielded: bool = False
    battery_low: bool = False
    battery_critical: bool = False
    geofence_breach: bool = False
    ceiling_breach: bool = False


class SafetyEnvelope:
    def __init__(self, config: SafetyConfig | None = None) -> None:
        self.config = config or SafetyConfig()
        self.yielded = False
        self.yield_mode: str | None = None
        self.link_lost = False
        self.battery_low = False
        self.battery_critical = False
        self._low_since: float | None = None
        self._critical_since: float | None = None
        self.clamp_count = 0

    # State evaluation ---------------------------------------------------

    def evaluate(
        self,
        state: VehicleState,
        now: float,
        *,
        engaged: bool,
        expected_modes: frozenset[str] = GUIDED_ONLY,
    ) -> SafetyVerdict:
        """Judge the current vehicle state.

        engaged is True while the companion is commanding the vehicle or
        supervising a manoeuvre it started. expected_modes lists the flight
        modes the companion itself put the vehicle in.
        """
        cfg = self.config
        reasons: list[str] = []
        action = SafetyAction.NONE

        # 1. Heartbeat watchdog.
        if state.heartbeat_age(now) > cfg.heartbeat_timeout_s:
            if engaged or self.link_lost:
                self.link_lost = True
            reasons.append("LINK_LOST")
            return SafetyVerdict(
                False,
                SafetyAction.DISENGAGE if engaged else SafetyAction.NONE,
                tuple(reasons),
                link_lost=True,
                yielded=self.yielded,
                battery_low=self.battery_low,
                battery_critical=self.battery_critical,
            )

        # 2. Pilot override.
        if engaged and not self.yielded and state.mode not in expected_modes:
            self.yielded = True
            self.yield_mode = state.mode
        if self.yielded:
            reasons.append("YIELDED_TO_PILOT")
            return SafetyVerdict(
                False,
                SafetyAction.YIELD,
                tuple(reasons),
                link_lost=self.link_lost,
                yielded=True,
                battery_low=self.battery_low,
                battery_critical=self.battery_critical,
            )
        if self.link_lost:
            reasons.append("LINK_LOST_LATCHED")
            return SafetyVerdict(False, SafetyAction.NONE, tuple(reasons), link_lost=True)

        # 3. Battery.
        self._update_battery(state, now)
        if self.battery_critical:
            reasons.append("BATTERY_CRITICAL")
            action = SafetyAction.LAND
        elif self.battery_low:
            reasons.append("BATTERY_LOW")
            action = SafetyAction.RTL

        # 4. Geofence.
        geofence_breach = state.dist_home_m > cfg.geofence_radius_m
        if geofence_breach:
            reasons.append("GEOFENCE_BREACH")
            if action == SafetyAction.NONE:
                action = SafetyAction.RTL

        # 5. Altitude ceiling.
        ceiling_breach = state.alt_rel_home_m > cfg.alt_ceiling_m + cfg.ceiling_breach_margin_m
        if ceiling_breach:
            reasons.append("ALTITUDE_CEILING_BREACH")
            if action == SafetyAction.NONE:
                action = SafetyAction.HOLD

        if not engaged:
            action = SafetyAction.NONE
        allow = engaged and action in (SafetyAction.NONE, SafetyAction.HOLD)
        return SafetyVerdict(
            allow,
            action,
            tuple(reasons),
            battery_low=self.battery_low,
            battery_critical=self.battery_critical,
            geofence_breach=geofence_breach,
            ceiling_breach=ceiling_breach,
        )

    def _update_battery(self, state: VehicleState, now: float) -> None:
        cfg = self.config
        voltage = state.batt_voltage
        if state.batt_t < 0.0 or voltage < 1.0:
            # No valid reading yet.
            self._low_since = None
            self._critical_since = None
            return
        if voltage < cfg.batt_critical_v:
            if self._critical_since is None:
                self._critical_since = now
            if now - self._critical_since >= cfg.batt_critical_debounce_s:
                self.battery_critical = True
        else:
            self._critical_since = None
        if voltage < cfg.batt_low_v:
            if self._low_since is None:
                self._low_since = now
            if now - self._low_since >= cfg.batt_low_debounce_s:
                self.battery_low = True
        else:
            self._low_since = None

    # Operator re-engage -------------------------------------------------

    def request_engage(self, state: VehicleState, now: float) -> tuple[bool, str]:
        """Explicit operator request to hand authority back to the companion."""
        if state.heartbeat_age(now) > self.config.heartbeat_timeout_s:
            return False, "no autopilot heartbeat"
        if state.mode != "GUIDED":
            return False, "flight mode is %s, switch to GUIDED first" % state.mode
        if self.battery_critical:
            return False, "battery critical"
        self.yielded = False
        self.yield_mode = None
        self.link_lost = False
        return True, "engaged"

    def can_start(self, state: VehicleState, now: float) -> tuple[bool, str]:
        """Check that a new autonomy manoeuvre may begin."""
        if self.yielded:
            return False, "YIELDED_TO_PILOT: re-engage required"
        if self.link_lost:
            return False, "link was lost: re-engage required"
        if state.heartbeat_age(now) > self.config.heartbeat_timeout_s:
            return False, "no autopilot heartbeat"
        if state.mode != "GUIDED":
            return False, "flight mode is %s, autonomy needs GUIDED" % state.mode
        if not state.armed:
            return False, "vehicle is disarmed"
        if self.battery_critical:
            return False, "battery critical"
        if state.dist_home_m > self.config.geofence_radius_m:
            return False, "outside the geofence"
        return True, "ok"

    # Setpoint filter ----------------------------------------------------

    def filter_setpoint(self, sp: Setpoint, state: VehicleState) -> tuple[Setpoint, tuple[str, ...]]:
        """Clamp a setpoint into the envelope. Returns the result and clamp notes."""
        cfg = self.config
        notes: list[str] = []
        out = sp
        fence = max(0.0, cfg.geofence_radius_m - cfg.geofence_margin_m)

        if sp.kind in ("position", "posvel"):
            dn = sp.north - state.home_north
            de = sp.east - state.home_east
            dist = math.hypot(dn, de)
            north, east = sp.north, sp.east
            if dist > fence:
                scale = fence / dist
                north = state.home_north + dn * scale
                east = state.home_east + de * scale
                notes.append("GEOFENCE_CLAMP")
            alt = -(sp.down - state.home_down)
            if alt > cfg.alt_ceiling_m:
                alt = cfg.alt_ceiling_m
                notes.append("CEILING_CLAMP")
            elif alt < cfg.alt_floor_m:
                alt = cfg.alt_floor_m
                notes.append("FLOOR_CLAMP")
            out = replace(out, north=north, east=east, down=state.home_down - alt)

        if sp.kind in ("velocity", "posvel"):
            vn, ve, vd = out.vn, out.ve, out.vd
            speed = math.hypot(vn, ve)
            if speed > cfg.max_horizontal_speed_ms:
                scale = cfg.max_horizontal_speed_ms / speed
                vn, ve = vn * scale, ve * scale
                notes.append("SPEED_CLAMP")
            if vd < -cfg.max_climb_ms:
                vd = -cfg.max_climb_ms
                notes.append("CLIMB_RATE_CLAMP")
            elif vd > cfg.max_descent_ms:
                vd = cfg.max_descent_ms
                notes.append("DESCENT_RATE_CLAMP")
            if sp.kind == "velocity":
                # A pure velocity target has no position to clamp, so remove
                # any component that pushes out of the envelope.
                dn = state.north - state.home_north
                de = state.east - state.home_east
                dist = math.hypot(dn, de)
                if dist >= fence and dist > 1e-6:
                    outward = (vn * dn + ve * de) / dist
                    if outward > 0.0:
                        vn -= outward * dn / dist
                        ve -= outward * de / dist
                        notes.append("GEOFENCE_VELOCITY_CLAMP")
                alt = state.alt_rel_home_m
                if alt >= cfg.alt_ceiling_m and vd < 0.0:
                    vd = 0.0
                    notes.append("CEILING_VELOCITY_CLAMP")
                if alt <= cfg.alt_floor_m and vd > 0.0:
                    vd = 0.0
                    notes.append("FLOOR_VELOCITY_CLAMP")
            out = replace(out, vn=vn, ve=ve, vd=vd)

        if notes:
            self.clamp_count += 1
        return out, tuple(notes)
