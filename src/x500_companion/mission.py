"""Mission planning and the MAVLink mission protocol.

Four layers, each usable on its own:

1. Mission items. MissionItem is the operator-facing form (a command name
   plus the few fields that command uses). WireItem is the MISSION_ITEM_INT
   form. Sequence 0 on the wire is the home position, as ArduPilot expects,
   so operator item 1 is wire sequence 1.
2. Validation. Every mission is checked against the companion geofence radius
   around home and the altitude floor and ceiling before it is uploaded.
3. Files and generators. QGC WPL 110 import and export, and a survey grid
   generator that fills a polygon with lawnmower transects.
4. MissionProtocol. A serialized state machine for upload, download, clear
   and set-current, with timeouts and retries. It is stepped by the control
   loop, so only one thread ever writes to the link.

Protocol summary (GCS on the left, autopilot on the right):

    upload     MISSION_COUNT ->  <- MISSION_REQUEST_INT (or MISSION_REQUEST)
               MISSION_ITEM_INT ->  ... repeated ...  <- MISSION_ACK
    download   MISSION_REQUEST_LIST ->  <- MISSION_COUNT
               MISSION_REQUEST_INT ->  <- MISSION_ITEM_INT  ... repeated ...
               MISSION_ACK ->
    clear      MISSION_CLEAR_ALL ->  <- MISSION_ACK
    current    MISSION_SET_CURRENT ->  <- MISSION_CURRENT
"""

from __future__ import annotations

import math
import threading
from collections import deque
from dataclasses import asdict, dataclass, field, replace
from typing import Any, Callable, Deque, Iterable, Sequence

from .battery_profiles import PROFILES, BatteryProfile
from .config import SafetyConfig
from .geometry import latlon_from_ne, ne_from_latlon
from .linkops import LinkOp, LinkOpError, LinkTimeout, SerialGate, Waiter, event_waiter

# MAV_CMD ids.
CMD_NAV_WAYPOINT = 16
CMD_NAV_LOITER_TURNS = 18
CMD_NAV_LOITER_TIME = 19
CMD_NAV_RETURN_TO_LAUNCH = 20
CMD_NAV_LAND = 21
CMD_NAV_TAKEOFF = 22
CMD_DO_CHANGE_SPEED = 178
CMD_DO_SET_ROI_LOCATION = 195
CMD_DO_SET_ROI = 201
CMD_DO_SET_MISSION_CURRENT = 224

# MAV_FRAME ids.
FRAME_GLOBAL = 0
FRAME_MISSION = 2
FRAME_GLOBAL_RELATIVE_ALT = 3
FRAME_GLOBAL_INT = 5
FRAME_GLOBAL_RELATIVE_ALT_INT = 6
RELATIVE_FRAMES = frozenset({FRAME_GLOBAL_RELATIVE_ALT, FRAME_GLOBAL_RELATIVE_ALT_INT})
ABSOLUTE_FRAMES = frozenset({FRAME_GLOBAL, FRAME_GLOBAL_INT})

# MAV_MISSION_RESULT names.
MISSION_RESULTS: dict[int, str] = {
    0: "ACCEPTED",
    1: "ERROR",
    2: "UNSUPPORTED_FRAME",
    3: "UNSUPPORTED",
    4: "NO_SPACE",
    5: "INVALID",
    6: "INVALID_PARAM1",
    7: "INVALID_PARAM2",
    8: "INVALID_PARAM3",
    9: "INVALID_PARAM4",
    10: "INVALID_PARAM5_X",
    11: "INVALID_PARAM6_Y",
    12: "INVALID_PARAM7",
    13: "INVALID_SEQUENCE",
    14: "DENIED",
    15: "OPERATION_CANCELLED",
}
MISSION_ACCEPTED = 0
MISSION_INVALID_SEQUENCE = 13
MISSION_OPERATION_CANCELLED = 15

COMMAND_IDS: dict[str, int] = {
    "TAKEOFF": CMD_NAV_TAKEOFF,
    "WAYPOINT": CMD_NAV_WAYPOINT,
    "LOITER_TURNS": CMD_NAV_LOITER_TURNS,
    "LOITER_TIME": CMD_NAV_LOITER_TIME,
    "ROI": CMD_DO_SET_ROI_LOCATION,
    "DO_CHANGE_SPEED": CMD_DO_CHANGE_SPEED,
    "RTL": CMD_NAV_RETURN_TO_LAUNCH,
    "LAND": CMD_NAV_LAND,
}
COMMAND_NAMES: dict[int, str] = {number: name for name, number in COMMAND_IDS.items()}
COMMAND_NAMES[CMD_DO_SET_ROI] = "ROI"
SUPPORTED_COMMANDS = tuple(COMMAND_IDS)

# Commands whose latitude and longitude are a place the vehicle flies to.
FLY_TO_COMMANDS = frozenset({"WAYPOINT", "LOITER_TURNS", "LOITER_TIME"})
# Commands that carry a target altitude.
ALTITUDE_COMMANDS = frozenset({"TAKEOFF", "WAYPOINT", "LOITER_TURNS", "LOITER_TIME"})
# Commands with a latitude and longitude that must be a real coordinate.
LOCATION_COMMANDS = frozenset({"WAYPOINT", "LOITER_TURNS", "LOITER_TIME", "ROI"})

MAX_MISSION_ITEMS = 500
MAX_LOITER_RADIUS_M = 255.0
# ArduCopter flies a LOITER_TURNS without a radius at CIRCLE_RADIUS_M (default 10 m).
DEFAULT_CIRCLE_RADIUS_M = 10.0
# ArduPilot stores turns in one byte and times in 16 bits: more is cut short, not refused.
MAX_LOITER_TURNS = 255.0
MAX_WAIT_S = 65535.0
# What a value may gain on the wire (altitude and speed as float32, degrees as 1e-7 steps).
# A plan drawn exactly on a limit must still validate when it is read back. Only a
# value read back from the vehicle gets this (MissionItem.wire_rounded), never a plan.
WIRE_ALT_ROUNDING_M = 0.001
WIRE_POSITION_ROUNDING_M = 0.01
WIRE_SPEED_ROUNDING_MS = 0.001
DEFAULT_ACCEPT_RADIUS_M = 1.0
# Vertical speeds used for time estimates (the SITL and airframe WP_SPD_UP, WP_SPD_DN).
CLIMB_SPEED_MS = 1.5
DESCENT_SPEED_MS = 1.0
LAND_SPEED_MS = 0.5
LAND_FINAL_ALT_M = 2.0


# Items --------------------------------------------------------------------


@dataclass(frozen=True)
class WireItem:
    """One MISSION_ITEM_INT. x and y are degrees times 1e7."""

    seq: int
    frame: int
    command: int
    current: int = 0
    autocontinue: int = 1
    param1: float = 0.0
    param2: float = 0.0
    param3: float = 0.0
    param4: float = 0.0
    x: int = 0
    y: int = 0
    z: float = 0.0
    # Read from a legacy MISSION_ITEM: x and y are rounded float32 degrees.
    legacy: bool = field(default=False, compare=False)

    @property
    def lat(self) -> float:
        return self.x * 1e-7

    @property
    def lon(self) -> float:
        return self.y * 1e-7

    @classmethod
    def from_message(cls, msg: Any) -> "WireItem":
        """Build from a decoded MISSION_ITEM_INT or (legacy) MISSION_ITEM."""
        legacy = msg.get_type() == "MISSION_ITEM"
        if legacy:
            x = int(round(float(msg.x) * 1e7))
            y = int(round(float(msg.y) * 1e7))
        else:
            x, y = int(msg.x), int(msg.y)
        return cls(
            seq=int(msg.seq),
            frame=int(msg.frame),
            command=int(msg.command),
            current=int(msg.current),
            autocontinue=int(msg.autocontinue),
            param1=float(msg.param1),
            param2=float(msg.param2),
            param3=float(msg.param3),
            param4=float(msg.param4),
            x=x,
            y=y,
            z=float(msg.z),
            legacy=legacy,
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class MissionItem:
    """Operator-facing mission item.

    command is one of SUPPORTED_COMMANDS, or "CMD_<id>" for a command read
    from a vehicle that this planner does not edit. Fields a command does not
    use stay at zero. An item whose altitude came in above sea level keeps its
    wire form in raw. That form is what counts: alt_m is its height above the
    home it was last converted for, and every check, estimate and export that
    is given a home converts it again (with_home_altitude). wire_rounded marks
    numbers that went over the wire, where a limit can come back rounded.

        TAKEOFF          alt_m
        WAYPOINT         lat, lon, alt_m, hold_s
        LOITER_TURNS     lat, lon, alt_m, turns, radius_m
        LOITER_TIME      lat, lon, alt_m, time_s
        ROI              lat, lon, alt_m
        DO_CHANGE_SPEED  speed_ms
        RTL              (none)
        LAND             lat, lon (both zero: land where the vehicle is)
    """

    command: str
    lat: float = 0.0
    lon: float = 0.0
    alt_m: float = 0.0
    hold_s: float = 0.0
    radius_m: float = 0.0
    turns: float = 0.0
    time_s: float = 0.0
    speed_ms: float = 0.0
    raw: WireItem | None = None
    wire_rounded: bool = field(default=False, compare=False)

    @property
    def has_location(self) -> bool:
        if self.command in LOCATION_COMMANDS:
            return True
        return self.command == "LAND" and (self.lat != 0.0 or self.lon != 0.0)

    def to_dict(self, seq: int | None = None) -> dict[str, Any]:
        out: dict[str, Any] = {
            "command": self.command,
            "lat": round(self.lat, 7),
            "lon": round(self.lon, 7),
            "alt_m": round(self.alt_m, 2),
            "hold_s": round(self.hold_s, 2),
            "radius_m": round(self.radius_m, 2),
            "turns": round(self.turns, 2),
            "time_s": round(self.time_s, 2),
            "speed_ms": round(self.speed_ms, 2),
        }
        if seq is not None:
            out = {"seq": seq, **out}
        return out

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "MissionItem":
        if not isinstance(data, dict):
            raise ValueError("mission item must be an object")
        command = str(data.get("command", "")).upper()
        if not command:
            raise ValueError("mission item needs a command")
        values: dict[str, float] = {}
        for key in ("lat", "lon", "alt_m", "hold_s", "radius_m", "turns", "time_s", "speed_ms"):
            value = data.get(key, 0.0)
            if value is None:
                value = 0.0
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError("%s must be a number" % key)
            values[key] = float(value)
        return cls(command=command, **values)


@dataclass(frozen=True)
class HomePoint:
    lat: float
    lon: float
    alt_m: float = 0.0

    def to_dict(self) -> dict[str, float]:
        return {"lat": round(self.lat, 7), "lon": round(self.lon, 7), "alt_m": round(self.alt_m, 2)}


def loiter_radius_m(item: MissionItem) -> float:
    """The circle a LOITER_TURNS flies. Without a radius that is the autopilot's default.

    Validation, the estimates and the bench vehicle all use this one.
    """
    return item.radius_m if item.radius_m > 0.0 else DEFAULT_CIRCLE_RADIUS_M


def _e7(value: float) -> int:
    return int(round(value * 1e7))


def item_to_wire(item: MissionItem, seq: int, home_alt_m: float | None = None) -> WireItem:
    """Encode one operator item as a MISSION_ITEM_INT.

    An item that came in above sea level is written as its height above the
    home at home_alt_m, whatever home it was converted for before. Without
    home_alt_m it goes back exactly as it came.
    """
    if home_alt_m is not None:
        item = _at_home_altitude(item, home_alt_m)
    if item.raw is not None and (item.command not in COMMAND_IDS or home_alt_m is None):
        return replace(item.raw, seq=seq, current=0)
    if item.command not in COMMAND_IDS:
        raise ValueError("unsupported mission command: %s" % item.command)
    base = {"seq": seq, "frame": FRAME_GLOBAL_RELATIVE_ALT, "command": COMMAND_IDS[item.command]}
    x, y = _e7(item.lat), _e7(item.lon)
    if item.command == "TAKEOFF":
        return WireItem(**base, z=item.alt_m)
    if item.command == "WAYPOINT":
        return WireItem(**base, param1=item.hold_s, x=x, y=y, z=item.alt_m)
    if item.command == "LOITER_TURNS":
        return WireItem(**base, param1=item.turns, param3=item.radius_m, x=x, y=y, z=item.alt_m)
    if item.command == "LOITER_TIME":
        return WireItem(**base, param1=item.time_s, x=x, y=y, z=item.alt_m)
    if item.command == "ROI":
        return WireItem(**base, x=x, y=y, z=item.alt_m)
    if item.command == "DO_CHANGE_SPEED":
        # param1 1: ground speed. param3 0: leave the throttle alone (ArduPilot convention).
        return WireItem(**base, param1=1.0, param2=item.speed_ms)
    if item.command == "LAND":
        return WireItem(**base, x=x, y=y)
    return WireItem(**base)  # RTL


def item_from_wire(wire: WireItem, home_alt_m: float | None = None) -> MissionItem:
    """Decode a MISSION_ITEM_INT into the operator form.

    Operator altitudes are heights above home. An altitude above sea level is
    converted with home_alt_m. A frame that cannot be converted (terrain) keeps
    the item as CMD_<id>, which validation refuses, so its number is never
    taken for a height above home.
    """
    return replace(_decode(wire, home_alt_m), wire_rounded=True)


def _decode(wire: WireItem, home_alt_m: float | None) -> MissionItem:
    name = COMMAND_NAMES.get(wire.command)
    lat, lon, alt = wire.lat, wire.lon, wire.z
    raw: WireItem | None = None
    if name in ALTITUDE_COMMANDS or name == "ROI":
        if wire.frame in ABSOLUTE_FRAMES and home_alt_m is not None:
            alt -= home_alt_m
            raw = wire
        elif wire.frame not in RELATIVE_FRAMES:
            name = None
    if name is None:
        return MissionItem(command="CMD_%d" % wire.command, lat=lat, lon=lon, alt_m=alt, raw=wire)
    if name == "TAKEOFF":
        return MissionItem(name, alt_m=alt, raw=raw)
    if name == "WAYPOINT":
        return MissionItem(name, lat=lat, lon=lon, alt_m=alt, hold_s=wire.param1, raw=raw)
    if name == "LOITER_TURNS":
        return MissionItem(name, lat=lat, lon=lon, alt_m=alt, turns=wire.param1, radius_m=wire.param3, raw=raw)
    if name == "LOITER_TIME":
        return MissionItem(name, lat=lat, lon=lon, alt_m=alt, time_s=wire.param1, raw=raw)
    if name == "ROI":
        return MissionItem(name, lat=lat, lon=lon, alt_m=alt, raw=raw)
    if name == "DO_CHANGE_SPEED":
        return MissionItem(name, speed_ms=wire.param2)
    if name == "LAND":
        return MissionItem(name, lat=lat, lon=lon)
    return MissionItem(name)


def home_wire_item(home: HomePoint) -> WireItem:
    """Wire sequence 0: the home position in the absolute frame."""
    return WireItem(seq=0, frame=FRAME_GLOBAL, command=CMD_NAV_WAYPOINT, x=_e7(home.lat), y=_e7(home.lon), z=home.alt_m)


def to_wire(items: Sequence[MissionItem], home: HomePoint) -> list[WireItem]:
    """Full wire mission: home at sequence 0, then the operator items from 1."""
    return [home_wire_item(home)] + [item_to_wire(item, index + 1, home.alt_m) for index, item in enumerate(items)]


def from_wire(wire: Sequence[WireItem]) -> tuple[HomePoint | None, list[MissionItem]]:
    """Split a wire mission into its home point and the operator items."""
    if not wire:
        return None, []
    first = wire[0]
    home = HomePoint(first.lat, first.lon, first.z)
    return home, [item_from_wire(entry, home.alt_m) for entry in wire[1:]]


def _at_home_altitude(item: MissionItem, home_alt_m: float) -> MissionItem:
    if item.raw is None or item.raw.frame not in ABSOLUTE_FRAMES:
        return item
    return replace(_decode(item.raw, home_alt_m), wire_rounded=item.wire_rounded)


def with_home_altitude(items: Sequence[MissionItem], home_alt_m: float) -> list[MissionItem]:
    """Convert the altitudes above sea level again for a home at home_alt_m.

    The vehicle flies such an item at the same height above the sea wherever
    home is, so its height above home changes with home.
    """
    return [_at_home_altitude(item, home_alt_m) for item in items]


def items_match(
    a: Sequence[MissionItem], b: Sequence[MissionItem], position_tolerance_deg: float | Sequence[float] = 0.0
) -> list[str]:
    """Compare two missions the way a readback check needs.

    Returns one line per difference. Coordinates must match to 1e-7 degrees
    (the wire resolution), altitudes to 1 cm and the other fields to 1e-3.
    position_tolerance_deg widens the coordinate check for items that came
    through the legacy float messages: one value for all, or one per item. A
    number that is not finite never matches, not even itself.
    """
    differences: list[str] = []
    per_item = None if isinstance(position_tolerance_deg, (int, float)) else position_tolerance_deg
    if len(a) != len(b):
        differences.append("item count %d != %d" % (len(a), len(b)))
    for index, (left, right) in enumerate(zip(a, b), start=1):
        if left.command != right.command:
            differences.append("item %d: command %s != %s" % (index, left.command, right.command))
            continue
        if not (_finite(*_numbers(left)) and _finite(*_numbers(right))):
            differences.append("item %d: a field is not a finite number" % index)
            continue
        if left.has_location or right.has_location:
            tolerance = position_tolerance_deg if per_item is None else per_item[index - 1]
            if tolerance > 0.0:
                moved = max(abs(left.lat - right.lat), abs(left.lon - right.lon)) > tolerance
            else:
                moved = _e7(left.lat) != _e7(right.lat) or _e7(left.lon) != _e7(right.lon)
            if moved:
                differences.append("item %d: position (%.7f, %.7f) != (%.7f, %.7f)" % (index, left.lat, left.lon, right.lat, right.lon))
        if left.command in ALTITUDE_COMMANDS or left.command == "ROI":
            if abs(left.alt_m - right.alt_m) > 0.011:
                differences.append("item %d: altitude %.2f != %.2f" % (index, left.alt_m, right.alt_m))
        for name in ("hold_s", "radius_m", "turns", "time_s", "speed_ms"):
            if abs(getattr(left, name) - getattr(right, name)) > 1e-3:
                differences.append("item %d: %s %.3f != %.3f" % (index, name, getattr(left, name), getattr(right, name)))
    return differences


# Validation ---------------------------------------------------------------


@dataclass
class MissionValidation:
    ok: bool
    errors: list[dict[str, Any]] = field(default_factory=list)
    warnings: list[dict[str, Any]] = field(default_factory=list)

    @property
    def violating_seqs(self) -> list[int]:
        return sorted({e["seq"] for e in self.errors if e.get("seq")})

    def to_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "errors": self.errors,
            "warnings": self.warnings,
            "violating_seqs": self.violating_seqs,
        }


def _finite(*values: float) -> bool:
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)


def _numbers(item: MissionItem) -> tuple[float, ...]:
    return (item.lat, item.lon, item.alt_m, item.hold_s, item.radius_m, item.turns, item.time_s, item.speed_ms)


def fence_limit_m(cfg: SafetyConfig) -> float:
    """Largest distance from home a planned point may have: the fence radius less its margin.

    The safety envelope clamps GUIDED targets to the same distance, so a point
    that passes this check is one the vehicle can actually reach.
    """
    return max(0.0, cfg.geofence_radius_m - cfg.geofence_margin_m)


def distance_from_home_m(lat: float, lon: float, home: HomePoint) -> float:
    north, east = ne_from_latlon(lat, lon, home.lat, home.lon)
    return math.hypot(north, east)


def validate_mission(
    items: Sequence[MissionItem],
    home: HomePoint | None,
    safety: SafetyConfig | None = None,
) -> MissionValidation:
    """Check a mission against the geofence, the altitude limits and command rules.

    Every problem is reported, not just the first, so the planner can mark all
    offending waypoints at once. seq in each entry is the operator sequence
    number (1 for the first item) or 0 for a mission-level problem. An altitude
    above sea level is judged as its height above this home.
    """
    cfg = safety or SafetyConfig()
    if home is not None:
        items = with_home_altitude(items, home.alt_m)
    errors: list[dict[str, Any]] = []
    warnings: list[dict[str, Any]] = []

    def error(seq: int, code: str, message: str, **extra: Any) -> None:
        errors.append({"seq": seq, "code": code, "message": message, **extra})

    if not items:
        error(0, "EMPTY_MISSION", "the mission has no items")
    if len(items) > MAX_MISSION_ITEMS:
        error(0, "TOO_MANY_ITEMS", "%d items, the limit is %d" % (len(items), MAX_MISSION_ITEMS), limit=MAX_MISSION_ITEMS)
    if home is None:
        error(0, "HOME_UNKNOWN", "home position is not known, the geofence cannot be checked")
    elif not _finite(home.lat, home.lon) or not (-90.0 <= home.lat <= 90.0 and -180.0 <= home.lon <= 180.0):
        error(0, "HOME_INVALID", "home position is not a valid coordinate")
        home = None

    for seq, item in enumerate(items, start=1):
        label = "item %d (%s)" % (seq, item.command)
        if item.command not in COMMAND_IDS:
            if item.raw is not None and item.raw.command in COMMAND_NAMES:
                name = COMMAND_NAMES[item.raw.command]
                error(seq, "UNSUPPORTED_FRAME", "item %d (%s): altitude frame %d is not a height above home" % (seq, name, item.raw.frame))
            else:
                error(seq, "UNSUPPORTED_COMMAND", "%s: command is not supported by this planner" % label)
            continue
        if not _finite(*_numbers(item)):
            error(seq, "INVALID_PARAM", "%s: every field must be a finite number" % label)
            continue
        if item.has_location:
            valid = -90.0 <= item.lat <= 90.0 and -180.0 <= item.lon <= 180.0
            if not valid or (item.lat == 0.0 and item.lon == 0.0):
                error(seq, "INVALID_COORDINATE", "%s: latitude and longitude are not a valid position" % label)
            elif home is not None and (item.command in FLY_TO_COMMANDS or item.command == "LAND"):
                dist = distance_from_home_m(item.lat, item.lon, home)
                reach = dist + (loiter_radius_m(item) if item.command == "LOITER_TURNS" else 0.0)
                if reach > fence_limit_m(cfg) + (WIRE_POSITION_ROUNDING_M if item.wire_rounded else 0.0):
                    error(
                        seq,
                        "GEOFENCE",
                        "%s: %.1f m from home, outside the %.0f m geofence (%.0f m usable inside the margin)"
                        % (label, reach, cfg.geofence_radius_m, fence_limit_m(cfg)),
                        distance_m=round(reach, 2),
                        limit_m=fence_limit_m(cfg),
                    )
        if item.command in ALTITUDE_COMMANDS:
            rounding = WIRE_ALT_ROUNDING_M if item.wire_rounded else 0.0
            if item.alt_m > cfg.alt_ceiling_m + rounding:
                error(
                    seq,
                    "ALTITUDE_CEILING",
                    "%s: %.1f m is above the %.1f m ceiling" % (label, item.alt_m, cfg.alt_ceiling_m),
                    alt_m=round(item.alt_m, 2),
                    limit_m=cfg.alt_ceiling_m,
                )
            elif item.alt_m < cfg.alt_floor_m - rounding:
                error(
                    seq,
                    "ALTITUDE_FLOOR",
                    "%s: %.1f m is below the %.1f m floor" % (label, item.alt_m, cfg.alt_floor_m),
                    alt_m=round(item.alt_m, 2),
                    limit_m=cfg.alt_floor_m,
                )
        if item.command == "WAYPOINT" and not 0.0 <= item.hold_s <= MAX_WAIT_S:
            error(seq, "INVALID_PARAM", "%s: hold time must be between 0 and %.0f s" % (label, MAX_WAIT_S))
        if item.command == "LOITER_TURNS":
            if not 0.0 < item.turns <= MAX_LOITER_TURNS:
                error(seq, "INVALID_PARAM", "%s: turns must be greater than zero and at most %.0f" % (label, MAX_LOITER_TURNS))
            if item.radius_m < 0.0 or item.radius_m > MAX_LOITER_RADIUS_M:
                error(seq, "INVALID_PARAM", "%s: radius must be between 0 and %.0f m" % (label, MAX_LOITER_RADIUS_M))
        if item.command == "LOITER_TIME" and not 0.0 < item.time_s <= MAX_WAIT_S:
            error(seq, "INVALID_PARAM", "%s: loiter time must be greater than zero and at most %.0f s" % (label, MAX_WAIT_S))
        if item.command == "DO_CHANGE_SPEED":
            if item.speed_ms <= 0.0:
                error(seq, "INVALID_PARAM", "%s: speed must be greater than zero" % label)
            elif item.speed_ms > cfg.max_horizontal_speed_ms + (WIRE_SPEED_ROUNDING_MS if item.wire_rounded else 0.0):
                error(
                    seq,
                    "SPEED_LIMIT",
                    "%s: %.1f m/s is above the %.1f m/s limit" % (label, item.speed_ms, cfg.max_horizontal_speed_ms),
                    limit_ms=cfg.max_horizontal_speed_ms,
                )

    if items and items[0].command != "TAKEOFF":
        warnings.append({"seq": 1, "code": "NO_TAKEOFF", "message": "the first item is not TAKEOFF: start this mission airborne"})
    if items and not any(item.command in ("RTL", "LAND") for item in items):
        warnings.append({"seq": len(items), "code": "NO_LANDING", "message": "the mission has no RTL or LAND item: the vehicle will hold at the last waypoint"})
    return MissionValidation(ok=not errors, errors=errors, warnings=warnings)


# Metrics ------------------------------------------------------------------


def mission_metrics(
    items: Sequence[MissionItem],
    home: HomePoint | None,
    safety: SafetyConfig | None = None,
    profiles: Iterable[BatteryProfile] | None = None,
) -> dict[str, Any]:
    """Distance, per-battery time estimates and geofence compliance for a mission.

    The path starts on the ground at home. Times are estimates from nominal
    speeds and currents (see battery_profiles), not measurements.
    """
    cfg = safety or SafetyConfig()
    packs = list(profiles) if profiles is not None else list(PROFILES.values())
    if home is not None:
        items = with_home_altitude(items, home.alt_m)
    validation = validate_mission(items, home, cfg)
    fence_errors = [e for e in validation.errors if e["code"] == "GEOFENCE"]
    alt_errors = [e for e in validation.errors if e["code"] in ("ALTITUDE_CEILING", "ALTITUDE_FLOOR")]

    horizontal = 0.0
    climb = 0.0
    descent = 0.0
    dwell = 0.0
    land_dist = 0.0
    max_dist = 0.0
    alts: list[float] = []
    waypoints = 0
    # Legs with the planning speed in force: (metres, speed override or None).
    legs: list[tuple[float, float | None]] = []
    speed_override: float | None = None

    pos: tuple[float, float] | None = (home.lat, home.lon) if home is not None else None
    alt = 0.0

    def move_to(lat: float, lon: float) -> None:
        nonlocal horizontal, pos
        if pos is not None:
            north, east = ne_from_latlon(lat, lon, pos[0], pos[1])
            dist = math.hypot(north, east)
            horizontal += dist
            legs.append((dist, speed_override))
        pos = (lat, lon)

    def change_alt(target: float) -> None:
        nonlocal climb, descent, alt
        if target > alt:
            climb += target - alt
        else:
            descent += alt - target
        alt = target

    for item in items:
        if item.command not in COMMAND_IDS:
            continue
        if item.command == "TAKEOFF":
            change_alt(item.alt_m)
            alts.append(item.alt_m)
        elif item.command in FLY_TO_COMMANDS:
            waypoints += 1
            move_to(item.lat, item.lon)
            change_alt(item.alt_m)
            alts.append(item.alt_m)
            if home is not None:
                circle_m = loiter_radius_m(item) if item.command == "LOITER_TURNS" else 0.0
                max_dist = max(max_dist, distance_from_home_m(item.lat, item.lon, home) + circle_m)
            if item.command == "WAYPOINT":
                dwell += max(0.0, item.hold_s)
            elif item.command == "LOITER_TIME":
                dwell += max(0.0, item.time_s)
            else:
                circle = 2.0 * math.pi * loiter_radius_m(item) * max(item.turns, 0.0)
                horizontal += circle
                legs.append((circle, speed_override))
        elif item.command == "DO_CHANGE_SPEED":
            speed_override = item.speed_ms if item.speed_ms > 0.0 else None
        elif item.command == "RTL":
            if home is not None:
                move_to(home.lat, home.lon)
            land_dist += alt
            alt = 0.0
        elif item.command == "LAND":
            if item.has_location:
                move_to(item.lat, item.lon)
                if home is not None:
                    max_dist = max(max_dist, distance_from_home_m(item.lat, item.lon, home))
            land_dist += alt
            alt = 0.0

    # The last stretch of a landing is flown at the slow landing speed.
    final = min(land_dist, LAND_FINAL_ALT_M * sum(1 for i in items if i.command in ("RTL", "LAND")))
    vertical_s = climb / CLIMB_SPEED_MS + (descent + land_dist - final) / DESCENT_SPEED_MS + final / LAND_SPEED_MS

    batteries: dict[str, Any] = {}
    for pack in packs:
        cruise = min(pack.cruise_speed_ms, cfg.max_horizontal_speed_ms)
        transit_s = 0.0
        for dist, override in legs:
            speed = cruise if override is None else min(override, cfg.max_horizontal_speed_ms)
            transit_s += dist / max(speed, 0.1)
        total_s = transit_s + vertical_s + dwell
        used_mah = (transit_s * pack.cruise_current_a + (vertical_s + dwell) * pack.hover_current_a) / 3600.0 * 1000.0
        batteries[pack.name] = {
            "label": pack.label,
            "flight_time_s": round(total_s, 1),
            "cruise_speed_ms": round(cruise, 2),
            "used_mah": round(used_mah, 0),
            "used_pct": round(100.0 * used_mah / pack.capacity_mah, 1) if pack.capacity_mah > 0 else None,
            "usable_mah": round(pack.usable_mah, 0),
            "endurance_s": round(pack.endurance_s(), 0),
            "within_endurance": used_mah <= pack.usable_mah,
        }

    return {
        "item_count": len(items),
        "waypoint_count": waypoints,
        "total_distance_m": round(horizontal + climb + descent + land_dist, 1),
        "horizontal_distance_m": round(horizontal, 1),
        "climb_m": round(climb, 1),
        "descent_m": round(descent + land_dist, 1),
        "dwell_s": round(dwell, 1),
        "max_alt_m": round(max(alts), 2) if alts else 0.0,
        "min_alt_m": round(min(alts), 2) if alts else 0.0,
        "max_distance_from_home_m": round(max_dist, 1),
        "batteries": batteries,
        "geofence": {
            "compliant": not fence_errors and home is not None,
            "radius_m": cfg.geofence_radius_m,
            "limit_m": fence_limit_m(cfg),
            "violations": sorted({e["seq"] for e in fence_errors}),
            "home_known": home is not None,
        },
        "altitude": {
            "compliant": not alt_errors,
            "ceiling_m": cfg.alt_ceiling_m,
            "floor_m": cfg.alt_floor_m,
            "violations": sorted({e["seq"] for e in alt_errors}),
        },
        "valid": validation.ok,
    }


# QGC WPL 110 ---------------------------------------------------------------

WPL_HEADER = "QGC WPL 110"


class WplError(ValueError):
    """A waypoint file could not be parsed. line is 1-based, 0 for the whole file."""

    def __init__(self, line: int, message: str) -> None:
        super().__init__("line %d: %s" % (line, message) if line else message)
        self.line = line
        self.reason = message


def parse_wpl(text: str) -> list[WireItem]:
    """Parse a QGC WPL 110 file into wire items (sequence 0 is home)."""
    if not isinstance(text, str):
        raise WplError(0, "file is not text")
    lines = text.replace("\r\n", "\n").replace("\r", "\n").split("\n")
    rows = [(number, line.strip()) for number, line in enumerate(lines, start=1) if line.strip()]
    if not rows:
        raise WplError(0, "file is empty")
    if rows[0][1] != WPL_HEADER:
        raise WplError(rows[0][0], "missing header %r" % WPL_HEADER)
    items: list[WireItem] = []
    for number, line in rows[1:]:
        fields = line.split()
        if len(fields) != 12:
            raise WplError(number, "expected 12 fields, found %d" % len(fields))
        try:
            values = [float(v) for v in fields]
        except ValueError:
            raise WplError(number, "non-numeric field") from None
        if not all(math.isfinite(v) for v in values):
            raise WplError(number, "non-finite number")
        seq, current, frame, command, p1, p2, p3, p4, lat, lon, alt, auto = values
        for label, value in (("index", seq), ("current", current), ("frame", frame), ("command", command), ("autocontinue", auto)):
            if value != int(value) or value < 0:
                raise WplError(number, "%s must be a non-negative integer" % label)
        if int(seq) != len(items):
            raise WplError(number, "index %d out of order, expected %d" % (int(seq), len(items)))
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            raise WplError(number, "latitude or longitude out of range")
        if int(command) > 65535 or int(frame) > 255:
            raise WplError(number, "command or frame out of range")
        items.append(
            WireItem(
                seq=int(seq),
                frame=int(frame),
                command=int(command),
                current=1 if int(current) else 0,
                autocontinue=1 if int(auto) else 0,
                param1=p1,
                param2=p2,
                param3=p3,
                param4=p4,
                x=_e7(lat),
                y=_e7(lon),
                z=alt,
            )
        )
    if len(items) > MAX_MISSION_ITEMS + 1:
        raise WplError(0, "too many items (%d)" % len(items))
    return items


def _wpl_number(value: float) -> str:
    return ("%.6f" % value).rstrip("0").rstrip(".") if value != int(value) else str(int(value))


def serialize_wpl(wire: Sequence[WireItem]) -> str:
    """Write wire items as a QGC WPL 110 file. Sequence 0 is marked current, as QGC does."""
    lines = [WPL_HEADER]
    for index, item in enumerate(wire):
        lines.append(
            "\t".join(
                [
                    str(index),
                    "1" if index == 0 else "0",
                    str(item.frame),
                    str(item.command),
                    _wpl_number(item.param1),
                    _wpl_number(item.param2),
                    _wpl_number(item.param3),
                    _wpl_number(item.param4),
                    "%.7f" % item.lat,
                    "%.7f" % item.lon,
                    "%.2f" % item.z,
                    str(item.autocontinue),
                ]
            )
        )
    return "\n".join(lines) + "\n"


def mission_from_wpl(text: str) -> tuple[HomePoint | None, list[MissionItem]]:
    """The home and the items of a file. A file is a plan: no value in it went over the wire."""
    home, items = from_wire(parse_wpl(text))
    return home, [replace(item, wire_rounded=False) for item in items]


def mission_to_wpl(items: Sequence[MissionItem], home: HomePoint) -> str:
    return serialize_wpl(to_wire(items, home))


# Survey grid ---------------------------------------------------------------


@dataclass
class SurveyGrid:
    waypoints: list[tuple[float, float]]
    transects: list[tuple[tuple[float, float], tuple[float, float]]]
    lanes: int
    spacing_m: float
    angle_deg: float
    alt_m: float
    transect_length_m: float
    path_length_m: float
    area_m2: float

    def to_dict(self) -> dict[str, Any]:
        return {
            "waypoints": [[round(lat, 7), round(lon, 7)] for lat, lon in self.waypoints],
            "transects": [[[round(a[0], 7), round(a[1], 7)], [round(b[0], 7), round(b[1], 7)]] for a, b in self.transects],
            "lanes": self.lanes,
            "spacing_m": self.spacing_m,
            "angle_deg": self.angle_deg,
            "alt_m": self.alt_m,
            "transect_length_m": round(self.transect_length_m, 1),
            "path_length_m": round(self.path_length_m, 1),
            "area_m2": round(self.area_m2, 1),
        }


class SurveyError(ValueError):
    """The survey polygon or its settings cannot produce a grid."""


def polygon_area_m2(points_ne: Sequence[tuple[float, float]]) -> float:
    total = 0.0
    for index, (n1, e1) in enumerate(points_ne):
        n2, e2 = points_ne[(index + 1) % len(points_ne)]
        total += e1 * n2 - e2 * n1
    return abs(total) / 2.0


def point_in_polygon(north: float, east: float, points_ne: Sequence[tuple[float, float]], tolerance_m: float = 0.0) -> bool:
    """Even-odd test, with an optional tolerance band around the boundary."""
    inside = False
    count = len(points_ne)
    for index in range(count):
        n1, e1 = points_ne[index]
        n2, e2 = points_ne[(index + 1) % count]
        if tolerance_m > 0.0 and _segment_distance(north, east, n1, e1, n2, e2) <= tolerance_m:
            return True
        if (e1 > east) != (e2 > east):
            cross = n1 + (east - e1) / (e2 - e1) * (n2 - n1)
            if north < cross:
                inside = not inside
    return inside


def _segment_distance(pn: float, pe: float, n1: float, e1: float, n2: float, e2: float) -> float:
    dn, de = n2 - n1, e2 - e1
    length2 = dn * dn + de * de
    if length2 <= 1e-12:
        return math.hypot(pn - n1, pe - e1)
    t = max(0.0, min(1.0, ((pn - n1) * dn + (pe - e1) * de) / length2))
    return math.hypot(pn - (n1 + t * dn), pe - (e1 + t * de))


def survey_grid(
    polygon: Sequence[tuple[float, float]],
    alt_m: float,
    spacing_m: float,
    angle_deg: float = 0.0,
    max_lanes: int = 200,
) -> SurveyGrid:
    """Fill a polygon with parallel lawnmower transects.

    polygon is a list of (lat, lon) corners in order (three or more, four for
    the usual box). angle_deg is the compass direction the transects run
    along: 0 gives north-south lanes, 90 gives east-west lanes. Lanes are
    spacing_m apart and centred on the polygon, and every transect is clipped
    to the polygon boundary. The route alternates direction lane by lane.
    """
    corners = [(float(lat), float(lon)) for lat, lon in polygon]
    if len(corners) < 3:
        raise SurveyError("a survey polygon needs at least 3 corners")
    for lat, lon in corners:
        if not _finite(lat, lon) or not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            raise SurveyError("survey corner is not a valid coordinate")
    if not _finite(alt_m, spacing_m, angle_deg):
        raise SurveyError("altitude, spacing and angle must be finite numbers")
    if spacing_m < 0.5:
        raise SurveyError("lane spacing must be at least 0.5 m")

    lat0 = sum(c[0] for c in corners) / len(corners)
    lon0 = sum(c[1] for c in corners) / len(corners)
    local = [ne_from_latlon(lat, lon, lat0, lon0) for lat, lon in corners]
    area = polygon_area_m2(local)
    if area < 1.0:
        raise SurveyError("survey polygon is degenerate (area below 1 m2)")

    # Rotate so that the transect direction becomes the u axis. v is across the lanes.
    theta = math.radians(angle_deg)
    cos_t, sin_t = math.cos(theta), math.sin(theta)

    def to_uv(north: float, east: float) -> tuple[float, float]:
        return north * cos_t + east * sin_t, -north * sin_t + east * cos_t

    def to_ne(u: float, v: float) -> tuple[float, float]:
        return u * cos_t - v * sin_t, u * sin_t + v * cos_t

    uv = [to_uv(n, e) for n, e in local]
    v_min = min(p[1] for p in uv)
    v_max = max(p[1] for p in uv)
    width = v_max - v_min
    lanes = max(1, int(math.ceil(width / spacing_m - 1e-9)))
    if lanes > max_lanes:
        raise SurveyError("lane spacing %.1f m gives %d lanes, the limit is %d" % (spacing_m, lanes, max_lanes))
    first = v_min + (width - (lanes - 1) * spacing_m) / 2.0

    segments: list[tuple[tuple[float, float], tuple[float, float]]] = []
    count = len(uv)
    for lane in range(lanes):
        v = first + lane * spacing_m
        crossings: list[float] = []
        for index in range(count):
            u1, v1 = uv[index]
            u2, v2 = uv[(index + 1) % count]
            # Half-open rule so a lane through a vertex is counted once.
            if (v1 <= v < v2) or (v2 <= v < v1):
                crossings.append(u1 + (v - v1) / (v2 - v1) * (u2 - u1))
        crossings.sort()
        lane_segments = [(crossings[i], crossings[i + 1]) for i in range(0, len(crossings) - 1, 2)]
        lane_segments = [seg for seg in lane_segments if seg[1] - seg[0] > 1e-6]
        if not lane_segments:
            continue
        if segments and _reverse_next(segments, lane_segments):
            lane_segments = [(b, a) for a, b in reversed(lane_segments)]
        for a, b in lane_segments:
            segments.append(((a, v), (b, v)))

    if not segments:
        raise SurveyError("no transect crosses the survey polygon")

    waypoints: list[tuple[float, float]] = []
    transects: list[tuple[tuple[float, float], tuple[float, float]]] = []
    transect_length = 0.0
    path_length = 0.0
    previous: tuple[float, float] | None = None
    for start, end in segments:
        a_ne = to_ne(*start)
        b_ne = to_ne(*end)
        a = latlon_from_ne(a_ne[0], a_ne[1], lat0, lon0)
        b = latlon_from_ne(b_ne[0], b_ne[1], lat0, lon0)
        transects.append((a, b))
        length = math.hypot(b_ne[0] - a_ne[0], b_ne[1] - a_ne[1])
        transect_length += length
        if previous is not None:
            path_length += math.hypot(a_ne[0] - previous[0], a_ne[1] - previous[1])
        path_length += length
        previous = b_ne
        waypoints.extend([a, b])

    return SurveyGrid(
        waypoints=waypoints,
        transects=transects,
        lanes=len({round(seg[0][1], 6) for seg in segments}),
        spacing_m=float(spacing_m),
        angle_deg=float(angle_deg),
        alt_m=float(alt_m),
        transect_length_m=transect_length,
        path_length_m=path_length,
        area_m2=area,
    )


def _reverse_next(segments: list, lane_segments: list) -> bool:
    """Boustrophedon order: start the next lane at the end nearest to where the last one stopped."""
    last_u = segments[-1][1][0]
    forward_start = lane_segments[0][0]
    reverse_start = lane_segments[-1][1]
    return abs(reverse_start - last_u) < abs(forward_start - last_u)


def survey_mission(
    grid: SurveyGrid,
    takeoff: bool = True,
    rtl: bool = True,
    speed_ms: float | None = None,
) -> list[MissionItem]:
    """Turn a survey grid into mission items: takeoff, the transect waypoints, RTL."""
    items: list[MissionItem] = []
    if takeoff:
        items.append(MissionItem("TAKEOFF", alt_m=grid.alt_m))
    if speed_ms is not None and speed_ms > 0.0:
        items.append(MissionItem("DO_CHANGE_SPEED", speed_ms=speed_ms))
    for lat, lon in grid.waypoints:
        items.append(MissionItem("WAYPOINT", lat=lat, lon=lon, alt_m=grid.alt_m))
    if rtl:
        items.append(MissionItem("RTL"))
    return items


def default_test_box(home: HomePoint, size_m: float = 40.0, offset_north_m: float = 0.0, offset_east_m: float = 0.0) -> list[tuple[float, float]]:
    """A square survey box centred near home, inside the default geofence."""
    half = size_m / 2.0
    corners_ne = [(-half, -half), (half, -half), (half, half), (-half, half)]
    return [latlon_from_ne(n + offset_north_m, e + offset_east_m, home.lat, home.lon) for n, e in corners_ne]


# Protocol -----------------------------------------------------------------


class MissionProtocolError(LinkOpError):
    pass


class MissionProtocol:
    """Serialized MAVLink mission transfers for one vehicle.

    Thread model: upload(), download(), clear() and set_current() may be
    called from any thread. They pass through a SerialGate, so one transfer
    runs at a time and the others queue. The transfer itself is advanced by
    handle() and step(), which the control loop calls from the one thread
    that owns the link.

    link is anything with the mission_* primitives of MavlinkClient.
    """

    def __init__(
        self,
        link: Any,
        clock: Callable[[], float],
        *,
        timeout_s: float = 1.0,
        max_retries: int = 5,
        int_fallback_after: int = 2,
        waiter: Waiter = event_waiter,
    ) -> None:
        self.link = link
        self.clock = clock
        self.timeout_s = timeout_s
        self.max_retries = max_retries
        self.int_fallback_after = int_fallback_after
        self.waiter = waiter
        self.gate = SerialGate("mission protocol")
        self._lock = threading.RLock()
        self._op: LinkOp | None = None
        self.wire_log: Deque[tuple[float, str, str, int]] = deque(maxlen=4000)
        self.stats: dict[str, int] = {
            "uploads": 0,
            "downloads": 0,
            "clears": 0,
            "set_currents": 0,
            "retries": 0,
            "failures": 0,
            "request_int_seen": 0,
            "request_legacy_seen": 0,
            "legacy_fallbacks": 0,
        }
        self.last_op: dict[str, Any] = {}

    # Public, blocking API -----------------------------------------------

    @property
    def busy(self) -> bool:
        with self._lock:
            return self._op is not None and self._op.active

    def upload(self, wire: Sequence[WireItem], timeout_s: float | None = None) -> dict[str, Any]:
        """Write a full wire mission (sequence 0 is home). Returns {"count": n}."""
        items = [replace(item, seq=index) for index, item in enumerate(wire)]
        if not items:
            raise MissionProtocolError("EMPTY_MISSION", "nothing to upload, use clear() to erase the mission")
        budget = timeout_s if timeout_s is not None else 10.0 + 0.5 * len(items)
        return self._run("upload", budget, items=items)

    def download(self, timeout_s: float | None = None) -> list[WireItem]:
        """Read the full wire mission from the vehicle (sequence 0 is home)."""
        return self._run("download", timeout_s if timeout_s is not None else 60.0)

    def clear(self, timeout_s: float | None = None) -> dict[str, Any]:
        return self._run("clear", timeout_s if timeout_s is not None else 10.0)

    def set_current(self, seq: int, timeout_s: float | None = None) -> dict[str, Any]:
        if seq < 0:
            raise MissionProtocolError("INVALID_SEQUENCE", "sequence number cannot be negative")
        return self._run("set_current", timeout_s if timeout_s is not None else 10.0, seq=int(seq))

    def _run(self, kind: str, timeout_s: float, **args: Any) -> Any:
        def body() -> Any:
            op = LinkOp(kind=kind, args=args)
            with self._lock:
                self._op = op
            finished = self.waiter(op.done, timeout_s)
            with self._lock:
                if not finished and op.active:
                    self._fail(op, self.clock(), LinkTimeout("mission %s" % kind, {"phase": op.phase, "seq": op.seq}))
                self._op = None
                self._remember(op)
            if op.error is not None:
                raise op.error
            return op.result

        return self.gate.run(body)

    def _remember(self, op: LinkOp) -> None:
        self.last_op = {
            "kind": op.kind,
            "ok": op.error is None,
            "code": op.error.code if op.error else "OK",
            "message": op.error.message if op.error else "",
            "duration_s": round(op.duration_s, 3),
            "retries": op.total_retries,
            "items": op.scratch.get("count"),
        }

    # Control loop side --------------------------------------------------

    def step(self, now: float) -> None:
        """Start a pending operation and service timeouts. Call once per loop tick."""
        with self._lock:
            op = self._op
            if op is None or not op.active:
                return
            if op.phase == "PENDING":
                op.started_t = now
                self._start(op, now)
                return
            if now < op.deadline:
                return
            op.retries += 1
            op.total_retries += 1
            self.stats["retries"] += 1
            if op.retries > self.max_retries:
                self._fail(op, now, LinkTimeout("mission %s" % op.kind, {"phase": op.phase, "seq": op.seq, "retries": op.retries - 1}))
                return
            self._retransmit(op, now)

    def handle(self, msg: Any, now: float) -> None:
        """Feed one decoded MAVLink message. Call for every message the link receives."""
        kind = msg.get_type()
        if not kind.startswith("MISSION_") and kind != "COMMAND_ACK":
            return
        if int(getattr(msg, "mission_type", 0) or 0) != 0:
            return
        with self._lock:
            op = self._op
            if op is None or not op.active or op.phase == "PENDING":
                return
            if kind in ("MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK", "MISSION_COUNT", "MISSION_ITEM_INT", "MISSION_ITEM"):
                self.wire_log.append((now, "rx", kind, int(getattr(msg, "seq", -1))))
            handler = getattr(self, "_%s_on_%s" % (op.kind, kind.lower()), None)
            if handler is not None:
                handler(op, msg, now)

    # Helpers ------------------------------------------------------------

    def _log_tx(self, now: float, kind: str, seq: int = -1) -> None:
        self.wire_log.append((now, "tx", kind, seq))

    def _arm(self, op: LinkOp, now: float, reset_retries: bool = True) -> None:
        op.deadline = now + self.timeout_s
        if reset_retries:
            op.retries = 0

    def _fail(self, op: LinkOp, now: float, error: LinkOpError) -> None:
        self.stats["failures"] += 1
        if op.kind in ("upload", "download") and op.phase not in ("PENDING", "DONE"):
            # Tell the autopilot the transfer is over so it does not keep requesting.
            try:
                self.link.mission_ack_send(MISSION_OPERATION_CANCELLED)
                self._log_tx(now, "MISSION_ACK")
            except Exception:  # noqa: BLE001 - the link may already be gone
                pass
        op.fail(now, error)

    def _start(self, op: LinkOp, now: float) -> None:
        if op.kind == "upload":
            op.scratch["count"] = len(op.args["items"])
            op.scratch["highest_sent"] = -1
            op.phase = "COUNT"
            self.link.mission_count_send(len(op.args["items"]))
            self._log_tx(now, "MISSION_COUNT")
        elif op.kind == "download":
            op.scratch["items"] = []
            op.scratch["use_int"] = True
            op.phase = "LIST"
            self.link.mission_request_list_send()
            self._log_tx(now, "MISSION_REQUEST_LIST")
        elif op.kind == "clear":
            op.phase = "CLEAR"
            self.link.mission_clear_all_send()
            self._log_tx(now, "MISSION_CLEAR_ALL")
        elif op.kind == "set_current":
            op.seq = op.args["seq"]
            op.scratch["use_command"] = False
            op.phase = "SET_CURRENT"
            self.link.mission_set_current_send(op.seq)
            self._log_tx(now, "MISSION_SET_CURRENT", op.seq)
        self._arm(op, now)

    def _retransmit(self, op: LinkOp, now: float) -> None:
        if op.kind == "upload":
            if op.phase == "COUNT":
                self.link.mission_count_send(len(op.args["items"]))
                self._log_tx(now, "MISSION_COUNT")
            else:
                self._send_item(op, op.seq, now)
        elif op.kind == "download":
            if op.phase == "LIST":
                self.link.mission_request_list_send()
                self._log_tx(now, "MISSION_REQUEST_LIST")
            else:
                if op.scratch["use_int"] and op.retries >= self.int_fallback_after:
                    # The autopilot does not answer MISSION_REQUEST_INT: fall back to the legacy request.
                    op.scratch["use_int"] = False
                    self.stats["legacy_fallbacks"] += 1
                self._request_item(op, now)
        elif op.kind == "clear":
            self.link.mission_clear_all_send()
            self._log_tx(now, "MISSION_CLEAR_ALL")
        elif op.kind == "set_current":
            if op.retries >= self.int_fallback_after:
                op.scratch["use_command"] = True
            if op.scratch["use_command"]:
                self.link.mission_set_current_command(op.seq)
                self._log_tx(now, "COMMAND_LONG", op.seq)
            else:
                self.link.mission_set_current_send(op.seq)
                self._log_tx(now, "MISSION_SET_CURRENT", op.seq)
        self._arm(op, now, reset_retries=False)

    # Upload -------------------------------------------------------------

    def _send_item(self, op: LinkOp, seq: int, now: float) -> None:
        item: WireItem = op.args["items"][seq]
        self.link.mission_item_int_send(
            item.seq, item.frame, item.command, item.current, item.autocontinue,
            item.param1, item.param2, item.param3, item.param4, item.x, item.y, item.z,
        )
        self._log_tx(now, "MISSION_ITEM_INT", seq)
        op.scratch["highest_sent"] = max(op.scratch["highest_sent"], seq)

    def _upload_request(self, op: LinkOp, msg: Any, now: float) -> None:
        seq = int(msg.seq)
        count = len(op.args["items"])
        if seq >= count:
            self._fail(op, now, MissionProtocolError("INVALID_SEQUENCE", "autopilot requested item %d of %d" % (seq, count)))
            return
        op.phase = "ITEMS"
        op.seq = seq
        self._send_item(op, seq, now)
        self._arm(op, now)

    def _upload_on_mission_request_int(self, op: LinkOp, msg: Any, now: float) -> None:
        self.stats["request_int_seen"] += 1
        self._upload_request(op, msg, now)

    def _upload_on_mission_request(self, op: LinkOp, msg: Any, now: float) -> None:
        # Legacy request form. The reply is still MISSION_ITEM_INT, which ArduPilot accepts.
        self.stats["request_legacy_seen"] += 1
        self._upload_request(op, msg, now)

    def _upload_on_mission_ack(self, op: LinkOp, msg: Any, now: float) -> None:
        result = int(msg.type)
        count = len(op.args["items"])
        if result == MISSION_INVALID_SEQUENCE and op.phase == "ITEMS":
            # ArduPilot answers a repeated item this way and keeps the upload open.
            # It asks again for the item it wants. If it does not, the retries run out.
            return
        if result != MISSION_ACCEPTED:
            name = MISSION_RESULTS.get(result, "RESULT_%d" % result)
            self._fail(op, now, MissionProtocolError("REJECTED", "autopilot rejected the mission: %s" % name, {"result": name, "seq": op.seq}))
            return
        if op.scratch["highest_sent"] < count - 1:
            self._fail(
                op,
                now,
                MissionProtocolError("INCOMPLETE", "autopilot acknowledged after %d of %d items" % (op.scratch["highest_sent"] + 1, count)),
            )
            return
        self.stats["uploads"] += 1
        op.finish(now, {"count": count})

    # Download -----------------------------------------------------------

    def _request_item(self, op: LinkOp, now: float) -> None:
        if op.scratch["use_int"]:
            self.link.mission_request_int_send(op.seq)
            self._log_tx(now, "MISSION_REQUEST_INT", op.seq)
        else:
            self.link.mission_request_send(op.seq)
            self._log_tx(now, "MISSION_REQUEST", op.seq)

    def _download_on_mission_count(self, op: LinkOp, msg: Any, now: float) -> None:
        if op.phase != "LIST":
            return
        count = int(msg.count)
        op.scratch["count"] = count
        if count == 0:
            self.link.mission_ack_send(MISSION_ACCEPTED)
            self._log_tx(now, "MISSION_ACK")
            self.stats["downloads"] += 1
            op.finish(now, [])
            return
        if count > MAX_MISSION_ITEMS + 1:
            self._fail(op, now, MissionProtocolError("TOO_MANY_ITEMS", "vehicle reports %d mission items" % count))
            return
        op.phase = "ITEMS"
        op.seq = 0
        self._request_item(op, now)
        self._arm(op, now)

    def _download_item(self, op: LinkOp, msg: Any, now: float) -> None:
        if op.phase != "ITEMS" or int(msg.seq) != op.seq:
            return
        op.scratch["items"].append(WireItem.from_message(msg))
        op.seq += 1
        if op.seq >= op.scratch["count"]:
            self.link.mission_ack_send(MISSION_ACCEPTED)
            self._log_tx(now, "MISSION_ACK")
            self.stats["downloads"] += 1
            op.finish(now, list(op.scratch["items"]))
            return
        self._request_item(op, now)
        self._arm(op, now)

    def _download_on_mission_item_int(self, op: LinkOp, msg: Any, now: float) -> None:
        self._download_item(op, msg, now)

    def _download_on_mission_item(self, op: LinkOp, msg: Any, now: float) -> None:
        self._download_item(op, msg, now)

    def _download_on_mission_ack(self, op: LinkOp, msg: Any, now: float) -> None:
        result = int(msg.type)
        if result != MISSION_ACCEPTED:
            name = MISSION_RESULTS.get(result, "RESULT_%d" % result)
            self._fail(op, now, MissionProtocolError("REJECTED", "autopilot refused the download: %s" % name, {"result": name}))

    # Clear --------------------------------------------------------------

    def _clear_on_mission_ack(self, op: LinkOp, msg: Any, now: float) -> None:
        result = int(msg.type)
        if result != MISSION_ACCEPTED:
            name = MISSION_RESULTS.get(result, "RESULT_%d" % result)
            self._fail(op, now, MissionProtocolError("REJECTED", "autopilot refused to clear the mission: %s" % name, {"result": name}))
            return
        self.stats["clears"] += 1
        op.finish(now, {"cleared": True})

    # Set current --------------------------------------------------------

    def _set_current_on_mission_current(self, op: LinkOp, msg: Any, now: float) -> None:
        if int(msg.seq) == op.seq:
            self.stats["set_currents"] += 1
            op.finish(now, {"seq": op.seq})

    def _set_current_on_command_ack(self, op: LinkOp, msg: Any, now: float) -> None:
        if int(msg.command) != CMD_DO_SET_MISSION_CURRENT or not op.scratch.get("use_command"):
            return
        if int(msg.result) != 0:
            self._fail(op, now, MissionProtocolError("REJECTED", "autopilot refused to set the current mission item", {"result": int(msg.result)}))

    def _set_current_on_mission_ack(self, op: LinkOp, msg: Any, now: float) -> None:
        result = int(msg.type)
        if result != MISSION_ACCEPTED:
            name = MISSION_RESULTS.get(result, "RESULT_%d" % result)
            self._fail(op, now, MissionProtocolError("REJECTED", "autopilot refused to set the current mission item: %s" % name, {"result": name}))
