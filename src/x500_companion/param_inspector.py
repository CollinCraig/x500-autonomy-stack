"""Live ArduPilot parameter inspector and guarded editor.

Reads the autopilot's parameters over MAVLink (PARAM_REQUEST_LIST for the
full table, PARAM_REQUEST_READ for single values and for gaps in the table),
compares them with what the X500 expects, and writes single values with
PARAM_SET followed by a PARAM_VALUE readback check.

Expected values come from two sources, the second overriding the first:

1. params/x500_autonomy_ek3_src2.param, the autonomy overlay,
2. the selected battery profile (battery_profiles).

Write guard, in order. A write that fails any rule never reaches the link:

1. the name must be a well-formed parameter name (HTTP 400),
2. the vehicle must be disarmed (HTTP 409),
3. the name must not be on the blocklist of frame, arming, failsafe, fence,
   output, sensor and scripting parameters that can make a flyable vehicle
   unflyable or switch off the autopilot's own failsafes (HTTP 403). A name
   with a value window in PARAM_RANGES is editable inside that window even
   when its prefix is blocked (FENCE_RADIUS, FS_EKF_THRESH, EK3_FLOW_DELAY),
   because the window keeps it safe,
4. the value must be finite and inside the known range for that parameter
   (HTTP 400),
5. the name must exist on the vehicle (HTTP 404).

The readback after PARAM_SET must report the written value. A different value
fails the write with READBACK_MISMATCH once the reply window has passed, so a
stale PARAM_VALUE that another ground station asked for does not fail it early.

Like the mission protocol, the conversation is stepped by the control loop,
and writes are serialized through a SerialGate.
"""

from __future__ import annotations

import math
import re
import struct
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from .battery_profiles import PROFILES, BatteryProfile, default_params_dir, get_profile, parse_param_file
from .linkops import LinkOp, LinkOpError, LinkTimeout, SerialGate, Waiter, event_waiter

OVERLAY_FILE = "x500_autonomy_ek3_src2.param"
MAV_PARAM_TYPE_REAL32 = 9

# Exact names that are never written from the console.
BLOCKED_NAMES = frozenset(
    {
        "FRAME_CLASS",
        "FRAME_TYPE",
        "ARMING_CHECK",
        "ARMING_SKIPCHK",
        "ARMING_REQUIRE",
        "ARMING_RUDDER",
        "BRD_SAFETYENABLE",
        "BRD_SAFETY_DEFLT",
        "BRD_SAFETYOPTION",
        "AHRS_ORIENTATION",
        "AHRS_EKF_TYPE",
        "EK2_ENABLE",
        "EK3_ENABLE",
        "FS_THR_ENABLE",
        "FS_EKF_ACTION",
        "FS_CRASH_CHECK",
        "FENCE_ENABLE",
        "FENCE_ACTION",
        "FENCE_TYPE",
        "BATT_MONITOR",
        "FORMAT_VERSION",
        "SYSID_THISMAV",
        "MAV_SYSID",
        "SYSID_ENFORCE",
        "SYSID_SW_TYPE",
        "DISARM_DELAY",
        "FLTMODE_CH",
        "H_SW_TYPE",
        "TKOFF_SLEW_TIME",
        "ESC_CALIBRATION",
        "STAT_RESET",
        "STAT_BOOTCNT",
        "STAT_FLTTIME",
        "STAT_RUNTIME",
    }
)
# Name patterns that are never written from the console.
BLOCKED_PATTERNS: tuple[tuple[str, str], ...] = (
    (r"^MOT_", "motor output and thrust scaling"),
    (r"^SERVO\d+_", "output channel mapping"),
    (r"^SERVO_", "output protocol settings"),
    (r"^RC\d+_(OPTION|MIN|MAX|TRIM|REVERSED|DZ)$", "RC channel calibration and switch functions"),
    (r"^RCMAP_", "stick channel mapping"),
    (r"^COMPASS_", "compass calibration and orientation"),
    (r"^INS_", "inertial sensor calibration and filters"),
    (r"^ATC_", "attitude controller tuning"),
    (r"^PSC_", "position controller tuning"),
    (r"^SERIAL\d+_", "serial port roles"),
    (r"^EK3_SRC\d", "EKF source sets"),
    (r"^CAN_", "CAN bus drivers"),
    (r"^BRD_", "board configuration"),
    (r"^SIM_", "simulator state"),
    (r"^(FLTMODE)\d$", "flight mode switch positions"),
    # Failsafes and the fence: the backstop under the companion's own envelope.
    (r"^FS_", "autopilot failsafe settings"),
    (r"^BATT\d?_FS_", "battery failsafe actions"),
    (r"^BATT\d?_(LOW|CRT)_MAH$", "battery failsafe capacity thresholds"),
    (r"^BATT\d?_(LOW|CRT)_VOLT$", "battery failsafe voltage thresholds"),
    (r"^BATT\d?_(LOW_TIMER|FS_VOLTSRC)$", "battery failsafe trigger settings"),
    (r"^FENCE_", "autopilot geofence settings"),
    (r"^ARMING_", "arming checks and options"),
    (r"^RC_", "RC failsafe and override options"),
    (r"^THR_", "throttle failsafe settings"),
    (r"^GPS\d?_", "GPS driver configuration"),
    (r"^SCR_", "on-board Lua scripting"),
    (r"^AVOID_", "obstacle avoidance"),
    (r"^PRX\d?_", "proximity sensors used by avoidance"),
    (r"^EK3_", "EKF configuration"),
    (r"^AHRS_", "attitude reference configuration"),
    (r"^SYSID_", "MAVLink identity and the GCS failsafe source"),
    (r"^MAV_GCS", "MAVLink identity and the GCS failsafe source"),
)
_BLOCKED_REGEX = tuple((re.compile(pattern), reason) for pattern, reason in BLOCKED_PATTERNS)

# Inclusive value windows for parameters the console may edit. Units are the
# autopilot's own. A listed name is editable inside its window even when a
# blocked pattern matches it. A name that is not listed and not blocked only
# has to be finite.
PARAM_RANGES: dict[str, tuple[float, float]] = {
    "WPNAV_SPEED": (20.0, 1000.0),
    "WPNAV_SPEED_UP": (10.0, 500.0),
    "WPNAV_SPEED_DN": (10.0, 500.0),
    "WPNAV_RADIUS": (5.0, 1000.0),
    "WPNAV_ACCEL": (50.0, 500.0),
    "WP_SPD": (0.2, 10.0),
    "WP_SPD_UP": (0.1, 5.0),
    "WP_SPD_DN": (0.1, 5.0),
    "WP_RADIUS_M": (0.05, 10.0),
    "WP_ACC": (0.5, 5.0),
    "RTL_ALT": (200.0, 3000.0),
    "RTL_ALT_M": (2.0, 30.0),
    "RTL_SPEED": (0.0, 1000.0),
    "LAND_SPEED": (30.0, 200.0),
    "LAND_SPD_MS": (0.3, 2.0),
    "LOIT_SPEED": (20.0, 1000.0),
    "CIRCLE_RADIUS": (0.0, 5000.0),
    "ANGLE_MAX": (1000.0, 4500.0),
    "PILOT_SPEED_UP": (50.0, 500.0),
    "GUID_TIMEOUT": (0.1, 5.0),
    "GUID_OPTIONS": (0.0, 255.0),
    "FENCE_RADIUS": (30.0, 50.0),
    "FENCE_ALT_MAX": (10.0, 30.0),
    "FENCE_MARGIN": (1.0, 10.0),
    "BATT_CAPACITY": (500.0, 30000.0),
    "BATT_LOW_VOLT": (12.0, 16.0),
    "BATT_CRT_VOLT": (11.5, 15.5),
    "BATT_ARM_VOLT": (0.0, 16.8),
    # BATT_FS_LOW_ACT and BATT_FS_CRT_ACT are not listed: 0 switches the
    # battery failsafe off, so the ^BATT_FS_ pattern blocks them.
    "FS_EKF_THRESH": (0.6, 1.0),
    "RNGFND1_MIN": (0.01, 1.0),
    "RNGFND1_MAX": (1.0, 12.0),
    "EK3_FLOW_DELAY": (0.0, 250.0),
    "LOG_BITMASK": (0.0, 16777215.0),
}
VALUE_ABS_LIMIT = 1e9


class ParamWriteRejected(LinkOpError):
    """A parameter write was refused before or after it reached the link."""

    def __init__(self, code: str, message: str, status: int, detail: dict[str, Any] | None = None) -> None:
        super().__init__(code, message, detail)
        self.status = status


def float32(value: float) -> float:
    """Round a value the way the PARAM_SET and PARAM_VALUE wire format does."""
    return struct.unpack("<f", struct.pack("<f", float(value)))[0]


def blocked_reason(name: str) -> str | None:
    """Why a parameter is on the write blocklist, or None when it is editable."""
    if name in BLOCKED_NAMES:
        return "protected parameter"
    if name in PARAM_RANGES:
        # Editable, but only inside its value window (checked by check_write).
        return None
    for regex, reason in _BLOCKED_REGEX:
        if regex.search(name):
            return reason
    return None


def check_write(name: str, value: Any, *, armed: bool, known: bool) -> float:
    """Apply the write guard. Returns the clean value or raises ParamWriteRejected."""
    if not isinstance(name, str) or not re.fullmatch(r"[A-Z][A-Z0-9_]{0,15}", name or ""):
        raise ParamWriteRejected("INVALID_NAME", "parameter name must be 1 to 16 characters of A-Z, 0-9 and _", 400)
    if armed:
        raise ParamWriteRejected("ARMED", "parameter writes are locked while the vehicle is ARMED", 409, {"name": name})
    reason = blocked_reason(name)
    if reason is not None:
        raise ParamWriteRejected(
            "BLOCKED", "%s is protected (%s) and cannot be written from the console" % (name, reason), 403, {"name": name, "reason": reason}
        )
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ParamWriteRejected("INVALID_VALUE", "value must be a finite number", 400, {"name": name})
    if abs(value) > VALUE_ABS_LIMIT:
        raise ParamWriteRejected("OUT_OF_RANGE", "value is out of range", 400, {"name": name})
    window = PARAM_RANGES.get(name)
    if window is not None and not (window[0] <= value <= window[1]):
        raise ParamWriteRejected(
            "OUT_OF_RANGE",
            "%s must be between %g and %g" % (name, window[0], window[1]),
            400,
            {"name": name, "min": window[0], "max": window[1]},
        )
    if not known:
        raise ParamWriteRejected("UNKNOWN_PARAM", "%s has not been read from the vehicle" % name, 404, {"name": name})
    return float(value)


# Expected values ----------------------------------------------------------


def load_overlay(params_dir: Path | str | None = None) -> tuple[dict[str, float], str]:
    """Read the autonomy overlay file. Returns (values, note about the source)."""
    folder = Path(params_dir) if params_dir else default_params_dir()
    path = folder / OVERLAY_FILE
    try:
        text = path.read_text(encoding="ascii")
    except OSError:
        return {}, "%s not found, only the battery profile is compared" % OVERLAY_FILE
    return parse_param_file(text), "params/%s" % OVERLAY_FILE


def expected_values(profile: BatteryProfile, overlay: dict[str, float]) -> dict[str, tuple[float, str]]:
    """Expected value and its source for every parameter the X500 setup defines."""
    expected: dict[str, tuple[float, str]] = {name: (value, "overlay") for name, value in overlay.items()}
    for name, value in profile.params.items():
        expected[name] = (value, "profile")
    return expected


def values_differ(actual: float, expected: float) -> bool:
    return abs(float32(actual) - float32(expected)) > 1e-4 * max(1.0, abs(expected))


@dataclass
class ParamEntry:
    name: str
    value: float
    ptype: int = MAV_PARAM_TYPE_REAL32
    index: int = -1
    t: float = -1.0


class ParamInspector:
    """Parameter cache, list refresh and guarded write for one vehicle."""

    def __init__(
        self,
        link: Any,
        clock: Callable[[], float],
        *,
        params_dir: Path | str | None = None,
        timeout_s: float = 1.0,
        max_retries: int = 3,
        list_idle_s: float = 1.5,
        waiter: Waiter = event_waiter,
    ) -> None:
        self.link = link
        self.clock = clock
        self.timeout_s = timeout_s
        self.max_retries = max_retries
        self.list_idle_s = list_idle_s
        self.waiter = waiter
        self.gate = SerialGate("parameter protocol")
        self.cache: dict[str, ParamEntry] = {}
        self.expected_count = 0
        self.overlay, self.overlay_note = load_overlay(params_dir)
        self._lock = threading.RLock()
        self._op: LinkOp | None = None
        self._indices: set[int] = set()
        self.list_complete = False
        self.list_t = -1.0
        self.stats = {"lists": 0, "writes": 0, "write_rejects": 0, "retries": 0, "param_set_sent": 0}

    # Cache --------------------------------------------------------------

    @property
    def busy(self) -> bool:
        with self._lock:
            return self._op is not None and self._op.active

    def values(self) -> dict[str, float]:
        with self._lock:
            return {name: entry.value for name, entry in self.cache.items()}

    def get(self, name: str) -> float | None:
        with self._lock:
            entry = self.cache.get(name)
            return None if entry is None else entry.value

    def handle(self, msg: Any, now: float) -> None:
        if msg.get_type() != "PARAM_VALUE":
            return
        name = msg.param_id if isinstance(msg.param_id, str) else bytes(msg.param_id).decode("ascii", "ignore")
        name = name.rstrip("\x00")
        index = int(msg.param_index)
        with self._lock:
            self.cache[name] = ParamEntry(name, float(msg.param_value), int(msg.param_type), index if index != 65535 else -1, now)
            count = int(msg.param_count)
            if count > 0:
                self.expected_count = count
            if index != 65535 and index >= 0:
                self._indices.add(index)
            op = self._op
            if op is None or not op.active or op.phase == "PENDING":
                return
            if op.kind == "refresh":
                op.scratch["last_rx_t"] = now
                if self.expected_count and len(self._indices) >= self.expected_count:
                    self._finish_refresh(op, now)
            elif op.kind == "set" and name == op.args["name"]:
                self._finish_set(op, float(msg.param_value), now)
            elif op.kind == "read" and name == op.args["name"]:
                op.finish(now, {"name": name, "value": float(msg.param_value)})

    def step(self, now: float) -> None:
        with self._lock:
            op = self._op
            if op is None or not op.active:
                return
            if op.phase == "PENDING":
                op.started_t = now
                self._start(op, now)
                return
            if op.kind == "refresh":
                self._step_refresh(op, now)
                return
            if now < op.deadline:
                return
            if op.kind == "set" and "mismatch" in op.scratch:
                self._fail_mismatch(op, now)
                return
            op.retries += 1
            op.total_retries += 1
            self.stats["retries"] += 1
            if op.retries > self.max_retries:
                name = op.args.get("name")
                op.fail(now, LinkTimeout("parameter %s" % op.kind, {"name": name} if name else None))
                return
            self._send(op)
            op.deadline = now + self.timeout_s

    def _start(self, op: LinkOp, now: float) -> None:
        if op.kind == "refresh":
            self._indices = set()
            self.list_complete = False
            op.phase = "LIST"
            op.scratch["last_rx_t"] = now
            op.scratch["gap_rounds"] = 0
            self.link.param_request_list()
        else:
            if op.kind == "set":
                armed = bool(op.args["armed_check"]())
                if armed:
                    # The vehicle armed between the API call and this tick.
                    self.stats["write_rejects"] += 1
                    op.fail(now, ParamWriteRejected("ARMED", "parameter writes are locked while the vehicle is ARMED", 409, {"name": op.args["name"]}))
                    return
            op.phase = "WAIT"
            self._send(op)
        op.deadline = now + self.timeout_s

    def _send(self, op: LinkOp) -> None:
        if op.kind == "set":
            entry = self.cache.get(op.args["name"])
            self.link.param_set(op.args["name"], op.args["value"], entry.ptype if entry else None)
            self.stats["param_set_sent"] += 1
        elif op.kind == "read":
            self.link.param_request(op.args["name"])

    def _step_refresh(self, op: LinkOp, now: float) -> None:
        if now - op.scratch["last_rx_t"] < self.list_idle_s:
            return
        # The stream went quiet. Either nothing came at all, or there are gaps to fill.
        if not self.expected_count:
            op.retries += 1
            op.total_retries += 1
            if op.retries > self.max_retries:
                op.fail(now, LinkTimeout("parameter list"))
                return
            self.link.param_request_list()
            op.scratch["last_rx_t"] = now
            return
        missing = [i for i in range(self.expected_count) if i not in self._indices]
        if not missing:
            self._finish_refresh(op, now)
            return
        op.scratch["gap_rounds"] += 1
        op.total_retries += 1
        if op.scratch["gap_rounds"] > self.max_retries + 2:
            op.fail(now, LinkTimeout("parameter list", {"missing": len(missing), "count": self.expected_count}))
            return
        for index in missing[:40]:
            self.link.param_request_index(index)
        op.scratch["last_rx_t"] = now

    def _finish_refresh(self, op: LinkOp, now: float) -> None:
        # A name the vehicle did not report in this pass no longer exists on it.
        for name in [name for name, entry in self.cache.items() if entry.t < op.started_t]:
            del self.cache[name]
        self.list_complete = True
        self.list_t = now
        self.stats["lists"] += 1
        op.finish(now, {"count": len(self.cache), "expected": self.expected_count})

    def _finish_set(self, op: LinkOp, readback: float, now: float) -> None:
        wanted = op.args["value"]
        if abs(float32(readback) - float32(wanted)) <= 1e-6 * max(1.0, abs(wanted)):
            self.stats["writes"] += 1
            op.finish(now, {"name": op.args["name"], "value": readback, "previous": op.args["previous"], "verified": True})
        else:
            # Possibly a stale report. The write fails when the reply window ends without a match.
            op.scratch["mismatch"] = readback

    def _fail_mismatch(self, op: LinkOp, now: float) -> None:
        wanted = op.args["value"]
        readback = op.scratch["mismatch"]
        op.fail(
            now,
            ParamWriteRejected(
                "READBACK_MISMATCH",
                "%s: wrote %g but the vehicle reports %g" % (op.args["name"], wanted, readback),
                502,
                {"name": op.args["name"], "wanted": wanted, "readback": readback},
            ),
        )

    # Blocking API -------------------------------------------------------

    def _run(self, kind: str, timeout_s: float, **args: Any) -> Any:
        def body() -> Any:
            op = LinkOp(kind=kind, args=args)
            with self._lock:
                self._op = op
            finished = self.waiter(op.done, timeout_s)
            with self._lock:
                if not finished and op.active:
                    name = args.get("name")
                    op.fail(self.clock(), LinkTimeout("parameter %s" % kind, {"name": name} if name else None))
                self._op = None
            if op.error is not None:
                raise op.error
            return op.result

        return self.gate.run(body)

    def refresh(self, timeout_s: float = 60.0) -> dict[str, Any]:
        """Read the whole parameter table from the vehicle."""
        return self._run("refresh", timeout_s)

    def read(self, name: str, timeout_s: float = 6.0) -> dict[str, Any]:
        return self._run("read", timeout_s, name=name)

    def write(self, name: str, value: Any, *, armed_check: Callable[[], bool], timeout_s: float = 8.0) -> dict[str, Any]:
        """Guarded PARAM_SET with readback verification."""
        try:
            clean = check_write(name, value, armed=bool(armed_check()), known=name in self.cache)
        except ParamWriteRejected:
            self.stats["write_rejects"] += 1
            raise
        previous = self.get(name)
        return self._run("set", timeout_s, name=name, value=clean, previous=previous, armed_check=armed_check)

    # Views --------------------------------------------------------------

    def summary(self) -> dict[str, Any]:
        with self._lock:
            return {
                "count": len(self.cache),
                "expected_count": self.expected_count,
                "complete": self.list_complete,
                "busy": self._op is not None and self._op.active,
            }

    def table(
        self,
        profile_name: str | None = None,
        query: str | None = None,
        diff_only: bool = False,
        armed: bool = False,
    ) -> dict[str, Any]:
        """The inspector view: live values, expected values and the diff."""
        profile = get_profile(profile_name)
        expected = expected_values(profile, self.overlay)
        needle = (query or "").strip().upper()
        rows: list[dict[str, Any]] = []
        with self._lock:
            live = {name: entry for name, entry in self.cache.items()}
        diff_count = 0
        missing_count = 0
        for name in sorted(set(live) | set(expected)):
            entry = live.get(name)
            exp = expected.get(name)
            differs = bool(entry is not None and exp is not None and values_differ(entry.value, exp[0]))
            missing = entry is None
            if exp is not None and differs:
                diff_count += 1
            if exp is not None and missing:
                missing_count += 1
            if needle and needle not in name:
                continue
            if diff_only and not (differs or (missing and exp is not None)):
                continue
            reason = blocked_reason(name)
            window = PARAM_RANGES.get(name)
            rows.append(
                {
                    "name": name,
                    "value": None if entry is None else round(entry.value, 6),
                    "expected": None if exp is None else exp[0],
                    "source": None if exp is None else exp[1],
                    "diff": differs,
                    "missing": missing,
                    "blocked": reason is not None,
                    "blocked_reason": reason,
                    "editable": reason is None and not missing and not armed,
                    "min": None if window is None else window[0],
                    "max": None if window is None else window[1],
                }
            )
        return {
            "profile": profile.name,
            "profile_label": profile.label,
            "profiles": sorted(PROFILES),
            "overlay": self.overlay_note,
            "count": len(live),
            "expected_count": self.expected_count,
            "complete": self.list_complete,
            "armed": armed,
            "locked": armed,
            "lock_reason": "vehicle is ARMED: parameter writes are locked" if armed else "",
            "diff_count": diff_count,
            "missing_count": missing_count,
            "expected_total": len(expected),
            "shown": len(rows),
            "params": rows,
        }
