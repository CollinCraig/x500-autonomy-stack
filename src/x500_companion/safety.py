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

Non-finite numbers (NaN, infinity) fail closed everywhere: a position that is
not finite is POSITION_INVALID (HOLD, no setpoints), and a setpoint with a
non-finite field is replaced by a zero-velocity hold. A comparison with NaN
is always false, so without these checks NaN would pass every clamp and fence.

A stale position fails closed the same way. The local position is trusted
only while its last report was accepted (telemetry drops NaN reports and
marks the stored fix untrusted) and it is no older than position_timeout_s.
Its age is kept apart from the heartbeat, so a link that still beats while
the position stream stops or turns to NaN is POSITION_INVALID, not a frozen
fix that looks safely inside the fence.

The autopilot's own fence and failsafes stay enabled underneath this layer.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from enum import Enum

from .config import SafetyConfig
from .geometry import latlon_from_ne, ne_from_latlon
from .telemetry import VehicleState

GUIDED_ONLY = frozenset({"GUIDED"})
# Setpoint fields that each kind uses.
_SETPOINT_FIELDS = {
    "position": ("north", "east", "down"),
    "velocity": ("vn", "ve", "vd"),
    "posvel": ("north", "east", "down", "vn", "ve", "vd"),
    "global": ("lat", "lon", "alt_m"),
}


def _finite(*values: object) -> bool:
    return all(
        isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values
    )


def setpoint_finite(sp: "Setpoint") -> bool:
    """True when every field the setpoint kind uses, and the yaw if given, is a finite number."""
    fields = _SETPOINT_FIELDS.get(sp.kind)
    if fields is None:
        return False
    values = [getattr(sp, name) for name in fields]
    if sp.yaw is not None:
        values.append(sp.yaw)
    return _finite(*values)


def position_valid(state: VehicleState, now: float | None = None, max_age_s: float | None = None) -> bool:
    """True when the vehicle position can be trusted.

    The distance from home and the height above home must be finite, the
    latest local position report must not have been rejected as non-finite,
    and, when now and max_age_s are given, the position must be no older
    than max_age_s (the heartbeat does not keep it fresh).
    """
    if state.local_nonfinite:
        return False
    if not _finite(state.dist_home_m, state.alt_rel_home_m):
        return False
    if now is not None and max_age_s is not None and not state.position_age(now) <= max_age_s:
        return False
    return True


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
    # Only for kind "global": latitude, longitude and height above home.
    lat: float = 0.0
    lon: float = 0.0
    alt_m: float = 0.0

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

    @classmethod
    def global_position(cls, lat: float, lon: float, alt_m: float, yaw: float | None = None) -> "Setpoint":
        """A GUIDED fly-to in latitude, longitude and height above home."""
        return cls("global", yaw=yaw, lat=lat, lon=lon, alt_m=alt_m)


@dataclass(frozen=True)
class TargetCheck:
    """Result of checking a fly-to coordinate against the envelope."""

    ok: bool
    code: str = "OK"
    message: str = ""
    distance_home_m: float = 0.0
    limit_m: float = 0.0

    def to_dict(self) -> dict[str, object]:
        return {
            "ok": self.ok,
            "code": self.code,
            "message": self.message,
            "distance_home_m": round(self.distance_home_m, 2),
            "limit_m": round(self.limit_m, 2),
        }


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
    position_invalid: bool = False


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
        # Time of the last battery measurement the debounce has counted.
        self._batt_seen_t: float | None = None
        self.clamp_count = 0
        self.nonfinite_setpoints = 0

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
            # The voltage is as old as the link: its debounce starts again.
            self._low_since = None
            self._critical_since = None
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

        # The battery is tracked whoever flies, so a re-engage sees its real
        # state and a debounce never spans the time the pilot had control.
        self._update_battery(state, now)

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
        if self.battery_critical:
            reasons.append("BATTERY_CRITICAL")
            action = SafetyAction.LAND
        elif self.battery_low:
            reasons.append("BATTERY_LOW")
            action = SafetyAction.RTL

        # A position that is not finite cannot be checked against the fence
        # or the ceiling (every comparison with NaN is false): hold, and send
        # no setpoints that would be computed from it.
        position_invalid = not position_valid(state, now, cfg.position_timeout_s)
        if position_invalid:
            reasons.append("POSITION_INVALID")
            if action == SafetyAction.NONE:
                action = SafetyAction.HOLD

        # 4. Geofence.
        geofence_breach = not position_invalid and state.dist_home_m > cfg.geofence_radius_m
        if geofence_breach:
            reasons.append("GEOFENCE_BREACH")
            if action == SafetyAction.NONE:
                action = SafetyAction.RTL

        # 5. Altitude ceiling.
        ceiling_breach = not position_invalid and state.alt_rel_home_m > cfg.alt_ceiling_m + cfg.ceiling_breach_margin_m
        if ceiling_breach:
            reasons.append("ALTITUDE_CEILING_BREACH")
            if action == SafetyAction.NONE:
                action = SafetyAction.HOLD

        if not engaged:
            action = SafetyAction.NONE
        allow = engaged and action in (SafetyAction.NONE, SafetyAction.HOLD) and not position_invalid
        return SafetyVerdict(
            allow,
            action,
            tuple(reasons),
            battery_low=self.battery_low,
            battery_critical=self.battery_critical,
            geofence_breach=geofence_breach,
            ceiling_breach=ceiling_breach,
            position_invalid=position_invalid,
        )

    def _update_battery(self, state: VehicleState, now: float) -> None:
        """Debounce the battery on measurements, not on the time that passes.

        Both debounces run on the time of the reports, so a single low sample
        never latches however long the stream then stays silent.
        """
        cfg = self.config
        voltage = state.batt_voltage
        if not state.battery_fresh(now) or not _finite(voltage) or voltage < 1.0:
            # No valid reading, or the stream has stopped: the debounce starts again.
            self._low_since = None
            self._critical_since = None
            return
        measured = state.batt_t
        if measured == self._batt_seen_t:
            return  # the same report again
        self._batt_seen_t = measured
        if voltage < cfg.batt_critical_v:
            if self._critical_since is None:
                self._critical_since = measured
            if measured - self._critical_since >= cfg.batt_critical_debounce_s:
                self.battery_critical = True
        else:
            self._critical_since = None
        if voltage < cfg.batt_low_v:
            if self._low_since is None:
                self._low_since = measured
            if measured - self._low_since >= cfg.batt_low_debounce_s:
                self.battery_low = True
        else:
            self._low_since = None

    def reset_battery(self) -> None:
        """Forget the battery latches. Only for a disarmed vehicle whose thresholds changed."""
        self.battery_low = False
        self.battery_critical = False
        self._low_since = None
        self._critical_since = None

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
        if not position_valid(state, now, self.config.position_timeout_s):
            return False, "position is not valid"
        if state.dist_home_m > self.config.geofence_radius_m:
            return False, "outside the geofence"
        return True, "ok"

    # Fly-to target check ------------------------------------------------

    def fence_limit_m(self) -> float:
        return max(0.0, self.config.geofence_radius_m - self.config.geofence_margin_m)

    def check_target(self, lat: float, lon: float, alt_m: float, state: VehicleState) -> TargetCheck:
        """Accept or reject a latitude, longitude and height above home.

        Unlike filter_setpoint this never clamps. An operator who taps a point
        outside the envelope gets a refusal, not a different destination.
        """
        cfg = self.config
        limit = self.fence_limit_m()
        values = (lat, lon, alt_m)
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values):
            return TargetCheck(False, "INVALID_COORDINATE", "latitude, longitude and altitude must be finite numbers", limit_m=limit)
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0) or (lat == 0.0 and lon == 0.0):
            return TargetCheck(False, "INVALID_COORDINATE", "latitude and longitude are not a valid position", limit_m=limit)
        if not state.home_known:
            return TargetCheck(False, "HOME_UNKNOWN", "home position is not known, the geofence cannot be checked", limit_m=limit)
        north, east = ne_from_latlon(lat, lon, state.home_lat, state.home_lon)
        dist = math.hypot(north, east)
        if not math.isfinite(dist):
            return TargetCheck(False, "POSITION_INVALID", "home position is not valid, the geofence cannot be checked", limit_m=limit)
        if dist > limit:
            return TargetCheck(
                False,
                "GEOFENCE",
                "target is %.1f m from home, outside the %.0f m geofence (%.0f m usable inside the margin)"
                % (dist, cfg.geofence_radius_m, limit),
                dist,
                limit,
            )
        if alt_m > cfg.alt_ceiling_m:
            return TargetCheck(
                False, "ALTITUDE_CEILING", "%.1f m is above the %.1f m ceiling" % (alt_m, cfg.alt_ceiling_m), dist, limit
            )
        if alt_m < cfg.alt_floor_m:
            return TargetCheck(
                False, "ALTITUDE_FLOOR", "%.1f m is below the %.1f m floor" % (alt_m, cfg.alt_floor_m), dist, limit
            )
        return TargetCheck(True, distance_home_m=dist, limit_m=limit)

    # Setpoint filter ----------------------------------------------------

    def _nonfinite_hold(self) -> tuple[Setpoint, tuple[str, ...]]:
        self.nonfinite_setpoints += 1
        self.clamp_count += 1
        return Setpoint.velocity(0.0, 0.0, 0.0), ("NONFINITE_SETPOINT",)

    def filter_setpoint(
        self, sp: Setpoint, state: VehicleState, now: float | None = None
    ) -> tuple[Setpoint, tuple[str, ...]]:
        """Clamp a setpoint into the envelope. Returns the result and clamp notes.

        A setpoint with a non-finite field, one measured against a non-finite
        home, or one whose clamped result is not finite, becomes a
        zero-velocity hold with the note NONFINITE_SETPOINT. A global target
        without a known home cannot be fenced and becomes the same hold with
        the note HOME_UNKNOWN_STOP. With now given, a velocity target is also
        stopped when the position is older than position_timeout_s.
        """
        if not setpoint_finite(sp):
            return self._nonfinite_hold()
        if sp.kind == "global":
            if not state.home_known:
                self.clamp_count += 1
                return Setpoint.velocity(0.0, 0.0, 0.0), ("HOME_UNKNOWN_STOP",)
            home = (state.home_lat, state.home_lon)
        else:
            home = (state.home_north, state.home_east, state.home_down)
        if not _finite(*home):
            # Every comparison with a NaN distance is false: no clamp would act.
            return self._nonfinite_hold()
        out, notes = self._clamp_setpoint(sp, state, now)
        if not setpoint_finite(out):
            return self._nonfinite_hold()
        if notes:
            self.clamp_count += 1
        return out, notes

    def _clamp_setpoint(
        self, sp: Setpoint, state: VehicleState, now: float | None = None
    ) -> tuple[Setpoint, tuple[str, ...]]:
        cfg = self.config
        notes: list[str] = []
        out = sp
        fence = max(0.0, cfg.geofence_radius_m - cfg.geofence_margin_m)

        if sp.kind == "global":
            # The command layer has already refused targets outside the envelope.
            # This is the second, independent layer: clamp anything that slips through.
            lat, lon, alt = sp.lat, sp.lon, sp.alt_m
            dn, de = ne_from_latlon(lat, lon, state.home_lat, state.home_lon)
            dist = math.hypot(dn, de)
            if dist > fence:
                scale = fence / dist
                lat, lon = latlon_from_ne(dn * scale, de * scale, state.home_lat, state.home_lon)
                notes.append("GEOFENCE_CLAMP")
            if alt > cfg.alt_ceiling_m:
                alt = cfg.alt_ceiling_m
                notes.append("CEILING_CLAMP")
            elif alt < cfg.alt_floor_m:
                alt = cfg.alt_floor_m
                notes.append("FLOOR_CLAMP")
            out = replace(out, lat=lat, lon=lon, alt_m=alt)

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
            # Remove any component that pushes the vehicle out of the envelope:
            # a velocity target has no position to clamp, and the feed-forward
            # of a posvel target would carry on past its clamped position.
            # Without a trusted position the direction is unknown: stop instead.
            # A target that is a stop already passes as it is.
            if (vn or ve or vd) and not position_valid(state, now, cfg.position_timeout_s):
                vn = ve = vd = 0.0
                notes.append("POSITION_INVALID_STOP")
            dn = state.north - state.home_north
            de = state.east - state.home_east
            dist = math.hypot(dn, de)
            if math.isfinite(dist) and dist >= fence and dist > 1e-6:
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

        return out, tuple(notes)
