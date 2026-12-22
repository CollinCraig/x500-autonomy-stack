"""Flight logs for the LOGS tab: health report, replay track and time series.

Two kinds of log are read:

    session    a folder written by recorder.py (events.jsonl, telemetry.jsonl,
               summary.json). Sessions recorded before telemetry.jsonl existed
               still list, with what their events and summary say.
    dataflash  an ArduPilot DataFlash .bin log copied off the autopilot.

DataFlash logs are read with the binlog-rs command line tool when it is
installed (console option, X500_BINLOG_RS, or "binlog" on PATH): its health
report gives the vibration, EKF and battery figures and its export gives the
records for the track. Without the tool, or when it fails, the built-in reader
(pymavlink DFReader) reads the same records. Both paths feed one accumulator,
so the report has the same shape whatever the source. The "source" field says
which one was used.

Health thresholds (HEALTH_THRESHOLDS) are screening values for a quick look
after a flight. They are not airworthiness criteria, and a PASS here says
nothing about a subsystem that is not in the log.

write_demo_session() writes a synthetic flight in the recorder's own file
formats, so the LOGS tab has something to show on the bench. It only writes
below the folder it is given.
"""

from __future__ import annotations

import json
import math
import os
import random
import re
import shutil
import subprocess
import tempfile
import threading
import time
from collections import OrderedDict
from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any, Callable, Iterable, Iterator

from .battery_profiles import BatteryProfile, get_profile
from .config import SafetyConfig
from .geometry import latlon_from_ne, ne_from_latlon
from .telemetry import COPTER_MODES

SERIES_POINTS = 600
MAX_EVENTS = 200
MAX_SESSIONS_LISTED = 100
MAX_TELEMETRY_ROWS = 200000
MAX_EVENT_LINES = 20000
# The built-in DataFlash reader refuses larger files and stops after this long.
BUILTIN_MAX_BYTES = 512 * 1024 * 1024
BUILTIN_TIME_BUDGET_S = 60.0
BINLOG_HEALTH_TIMEOUT_S = 30.0
BINLOG_EXPORT_TIMEOUT_S = 120.0
BINLOG_ENV = "X500_BINLOG_RS"
BINLOG_NAMES = ("binlog", "binlog-rs")
# DataFlash record types the report uses.
DATAFLASH_TYPES = ("POS", "GPS", "ORGN", "BAT", "VIBE", "XKF4", "NKF4", "MODE", "EV", "ERR", "MSG", "ARM")
# Larger numbers are damage, not measurements. The limit keeps every sum, square
# and difference of log values finite. It is above any microsecond time stamp.
MAX_NUMBER = 1e18
# Above this height over the takeoff point a DataFlash log counts as flying.
AIRBORNE_ALT_M = 0.3
# A session sample this close to home is used as the home position of the report.
HOME_SAMPLE_RADIUS_M = 0.5

_SAFETY = SafetyConfig()

# Screening thresholds: (warn above, fail above).
HEALTH_THRESHOLDS: dict[str, tuple[float, float]] = {
    # VIBE levels, m/s^2. ArduPilot guidance: below 30 is good, above 60 is a problem.
    "vibration_ms2": (30.0, 60.0),
    # Normalised EKF variance or innovation ratio. 0.8 is FS_EKF_THRESH on the airframe.
    "ekf_variance": (0.5, 0.8),
    # Distance between the landing point and home, m.
    "landing_error_m": (1.0, 3.0),
    # Voltage sag under load per cell, V.
    "sag_v_per_cell": (0.3, 0.5),
    # Height above home, m: the envelope ceiling, then the ceiling plus its breach margin.
    "max_alt_m": (_SAFETY.alt_ceiling_m, _SAFETY.alt_ceiling_m + _SAFETY.ceiling_breach_margin_m),
    # Distance from home, m: the usable fence, then the fence radius.
    "dist_home_m": (_SAFETY.geofence_radius_m - _SAFETY.geofence_margin_m, _SAFETY.geofence_radius_m),
}
# The battery check compares the lowest voltage with the low (warn) and
# critical (fail) voltage of the active battery profile, per cell.

_STATUS_ORDER = {"N/A": 0, "PASS": 1, "WARN": 2, "FAIL": 3}
_TOOL_VERDICTS = {"pass": "PASS", "warn": "WARN", "fail": "FAIL"}
_ID_RE = re.compile(r"[A-Za-z0-9._-]{1,96}")
_NAME_RE = re.compile(r"[A-Za-z0-9_-][A-Za-z0-9._-]{0,79}")
_STAMP_RE = re.compile(r"(\d{8})-(\d{6})")
# Session events that are too frequent to be useful in a log report.
_QUIET_EVENTS = frozenset({"ORBIT_FRAME", "SAFETY_CLAMP"})
# ArduPilot LogEvent ids worth naming in the event list.
_EV_NAMES = {
    10: "ARMED",
    11: "DISARMED",
    15: "AUTO_ARMED",
    17: "LAND_COMPLETE_MAYBE",
    18: "LAND_COMPLETE",
    19: "LOST_GPS",
    25: "SET_HOME",
    28: "NOT_LANDED",
    56: "MOTORS_INTERLOCK_DISABLED",
    57: "MOTORS_INTERLOCK_ENABLED",
    62: "EKF_YAW_RESET",
}


class FlightLogError(Exception):
    """A log cannot be found or read. code is stable, status is the HTTP status."""

    def __init__(self, code: str, message: str, status: int = 400) -> None:
        super().__init__(message)
        self.code = code
        self.message = message
        self.status = status

    def to_dict(self) -> dict[str, Any]:
        return {"ok": False, "code": self.code, "message": self.message}


# Accumulator ----------------------------------------------------------------


def _first(a: Any, b: Any) -> Any:
    return a


class _Stream:
    """A time series that thins itself out as it grows, keeping peaks.

    Samples are merged in groups of `stride` with the combine function (max for
    vibration and EKF, min for voltage, first for positions). When the list
    passes the cap, neighbours are merged and the stride doubles.
    """

    def __init__(self, combine: Callable[[Any, Any], Any], cap: int = 4096) -> None:
        self.combine = combine
        self.cap = cap
        self.stride = 1
        self.t: list[float] = []
        self.v: list[Any] = []
        self._pending = 0
        self._pt = 0.0
        self._pv: Any = None

    def add(self, t: float, value: Any) -> None:
        if self._pending == 0:
            self._pt, self._pv = t, value
        else:
            self._pv = self.combine(self._pv, value)
        self._pending += 1
        if self._pending >= self.stride:
            self._flush()

    def _flush(self) -> None:
        if self._pending == 0:
            return
        self.t.append(self._pt)
        self.v.append(self._pv)
        self._pending = 0
        if len(self.t) > self.cap:
            self.t = self.t[0::2]
            merged = []
            for index in range(0, len(self.v) - 1, 2):
                merged.append(self.combine(self.v[index], self.v[index + 1]))
            if len(self.v) % 2:
                merged.append(self.v[-1])
            self.v = merged
            self.stride *= 2

    def finish(self) -> None:
        self._flush()


def _distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    north, east = ne_from_latlon(lat1, lon1, lat2, lon2)
    return math.hypot(north, east)


class TrackAccumulator:
    """Running flight statistics plus thinned series, fed one record at a time."""

    def __init__(self) -> None:
        self.positions = _Stream(_first)
        self.voltages = _Stream(min)
        self.vibrations = _Stream(max)
        self.ekf_values = _Stream(max)
        self.t_first: float | None = None
        self.t_last = 0.0
        self.samples = 0
        self.flying = False
        self.flight_time_s = 0.0
        self.distance_m = 0.0
        self.max_alt_m = 0.0
        self.max_dist_home_m = 0.0
        self.home: tuple[float, float] | None = None
        self.takeoff: tuple[float, float] | None = None
        self.landing_error_m: float | None = None
        self._last_pos: tuple[float, float, float, bool] | None = None
        self._anchor: tuple[float, float] | None = None
        self._landed_pending = False
        self.batt_min_v: float | None = None
        self.batt_max_v: float | None = None
        self._rest: list[float] = []
        self._rest_closed = False
        self._batt_min_flying: float | None = None
        self.vib_max: float | None = None
        self.vib_peak_axis: float | None = None
        self._vib_sum = 0.0
        self._vib_n = 0
        self._vib_sum_flying = 0.0
        self._vib_n_flying = 0
        self.ekf_peak: float | None = None

    def _seen(self, t: float) -> None:
        if self.t_first is None or t < self.t_first:
            self.t_first = t
        if t > self.t_last:
            self.t_last = t

    def set_home(self, lat: float, lon: float) -> None:
        if _valid_position(lat, lon):
            self.home = (lat, lon)

    def position(
        self, t: float, lat: float, lon: float, alt_m: float, flying: bool, dist_home_m: float | None = None
    ) -> None:
        if not _valid_position(lat, lon) or not math.isfinite(alt_m):
            return
        self._seen(t)
        self.samples += 1
        if flying and self.takeoff is None:
            self.takeoff = (lat, lon)
        reference = self.home or self.takeoff
        if dist_home_m is None and reference is not None:
            dist_home_m = _distance_m(lat, lon, reference[0], reference[1])
        last = self._last_pos
        if flying:
            if last is not None and last[3]:
                gap = t - last[0]
                if 0.0 < gap <= 5.0:
                    self.flight_time_s += gap
            if self._anchor is None:
                self._anchor = (lat, lon)
            else:
                # A small dead band keeps position noise out of the path length.
                step = _distance_m(lat, lon, self._anchor[0], self._anchor[1])
                if step >= 0.2:
                    self.distance_m += step
                    self._anchor = (lat, lon)
            self.max_alt_m = max(self.max_alt_m, alt_m)
            if dist_home_m is not None:
                self.max_dist_home_m = max(self.max_dist_home_m, dist_home_m)
            self._landed_pending = True
            self.landing_error_m = None
        elif self._landed_pending:
            # First sample on the ground after a flight: the landing point.
            self._landed_pending = False
            self._anchor = None
            self.landing_error_m = dist_home_m
        self.flying = flying
        self._last_pos = (t, lat, lon, flying)
        self.positions.add(t, (lat, lon, alt_m))

    def battery(self, t: float, volts: float) -> None:
        if not math.isfinite(volts) or volts < 1.0:
            return
        self._seen(t)
        self.batt_min_v = volts if self.batt_min_v is None else min(self.batt_min_v, volts)
        self.batt_max_v = volts if self.batt_max_v is None else max(self.batt_max_v, volts)
        if self.flying:
            self._rest_closed = True
            self._batt_min_flying = volts if self._batt_min_flying is None else min(self._batt_min_flying, volts)
        elif not self._rest_closed and len(self._rest) < 5:
            self._rest.append(volts)
        self.voltages.add(t, volts)

    def vibration(self, t: float, rms: float, peak_axis: float | None = None) -> None:
        if not math.isfinite(rms) or rms < 0.0:
            return
        self._seen(t)
        self.vib_max = rms if self.vib_max is None else max(self.vib_max, rms)
        if peak_axis is not None and math.isfinite(peak_axis):
            self.vib_peak_axis = peak_axis if self.vib_peak_axis is None else max(self.vib_peak_axis, peak_axis)
        self._vib_sum += rms
        self._vib_n += 1
        if self.flying:
            self._vib_sum_flying += rms
            self._vib_n_flying += 1
        self.vibrations.add(t, rms)

    def ekf(self, t: float, value: float) -> None:
        if not math.isfinite(value) or value < 0.0:
            return
        self._seen(t)
        self.ekf_peak = value if self.ekf_peak is None else max(self.ekf_peak, value)
        self.ekf_values.add(t, value)

    # Results ------------------------------------------------------------

    def metrics(self) -> dict[str, Any]:
        duration = 0.0 if self.t_first is None else self.t_last - self.t_first
        sag = None
        if self._batt_min_flying is not None:
            rest = sum(self._rest) / len(self._rest) if self._rest else self.batt_max_v
            sag = max(0.0, (rest or 0.0) - self._batt_min_flying)
        if self._vib_n_flying:
            vib_mean: float | None = self._vib_sum_flying / self._vib_n_flying
        elif self._vib_n:
            vib_mean = self._vib_sum / self._vib_n
        else:
            vib_mean = None
        return {
            "duration_s": round(duration, 1),
            "flight_time_s": round(self.flight_time_s, 1),
            "max_alt_m": round(self.max_alt_m, 2),
            "distance_m": round(self.distance_m, 1),
            "max_dist_home_m": round(self.max_dist_home_m, 2),
            "vib_rms_max": _round(self.vib_max, 3),
            "vib_rms_mean": _round(vib_mean, 3),
            "vib_peak_axis": _round(self.vib_peak_axis, 3),
            "batt_min_v": _round(self.batt_min_v, 3),
            "batt_max_v": _round(self.batt_max_v, 3),
            "batt_sag_v": _round(sag, 3),
            "ekf_peak": _round(self.ekf_peak, 4),
            "landing_error_m": _round(self.landing_error_m, 2),
        }

    def series(self, t0: float | None = None, points: int = SERIES_POINTS) -> dict[str, list[Any]]:
        """Equal-length arrays on one time line, at most `points` long."""
        for stream in (self.positions, self.voltages, self.vibrations, self.ekf_values):
            stream.finish()
        origin = (self.t_first or 0.0) if t0 is None else t0
        pos = self.positions
        if pos.t:
            picks = _pick_indices(len(pos.t), points)
            times = [pos.t[i] for i in picks]
            lat: list[Any] = [round(pos.v[i][0], 7) for i in picks]
            lon: list[Any] = [round(pos.v[i][1], 7) for i in picks]
            alt: list[Any] = [round(pos.v[i][2], 2) for i in picks]
        else:
            # No position in the log: use the densest other stream as the time line.
            base = max((self.voltages, self.vibrations, self.ekf_values), key=lambda s: len(s.t))
            picks = _pick_indices(len(base.t), points)
            times = [base.t[i] for i in picks]
            lat = [None] * len(times)
            lon = [None] * len(times)
            alt = [None] * len(times)
        return {
            "t": [round(t - origin, 2) for t in times],
            "lat": lat,
            "lon": lon,
            "alt_m": alt,
            "batt_v": _align(self.voltages, times, min, 3),
            "ekf_var": _align(self.ekf_values, times, max, 4),
            "vib_rms": _align(self.vibrations, times, max, 3),
        }


def _valid_position(lat: float, lon: float) -> bool:
    if not (math.isfinite(lat) and math.isfinite(lon)):
        return False
    if abs(lat) > 90.0 or abs(lon) > 180.0:
        return False
    return not (lat == 0.0 and lon == 0.0)


def _round(value: float | None, digits: int) -> float | None:
    return None if value is None else round(value, digits)


def _pick_indices(count: int, points: int) -> list[int]:
    if count <= points:
        return list(range(count))
    return [int(round(i * (count - 1) / float(points - 1))) for i in range(points)]


def _align(stream: _Stream, times: list[float], combine: Callable[[Any, Any], Any], digits: int) -> list[Any]:
    """Values of a stream on a time line: combined over each step, else carried forward."""
    out: list[Any] = []
    if not stream.t:
        return [None] * len(times)
    index = 0
    current: Any = stream.v[0]
    count = len(stream.t)
    last = len(times) - 1
    for step, t in enumerate(times):
        merged: Any = None
        while index < count and (stream.t[index] <= t or step == last):
            merged = stream.v[index] if merged is None else combine(merged, stream.v[index])
            index += 1
        if merged is not None:
            current = merged
        out.append(round(current, digits))
    return out


# Health ---------------------------------------------------------------------


def _grade(value: float, warn: float, fail: float) -> str:
    if value > fail:
        return "FAIL"
    if value > warn:
        return "WARN"
    return "PASS"


def _worst(*statuses: str) -> str:
    return max(statuses, key=lambda status: _STATUS_ORDER.get(status, 0))


def _check(key: str, label: str, value: float | None, unit: str, status: str, detail: str) -> dict[str, Any]:
    return {"id": key, "label": label, "value": value, "unit": unit, "status": status, "detail": detail}


def detect_cells(max_v: float | None) -> int | None:
    """Cell count from the highest voltage in a log (4.2 V per cell when full)."""
    if max_v is None or max_v < 2.5:
        return None
    return max(1, min(14, int(math.ceil(max_v / 4.25 - 1e-6))))


def health_report(
    metrics: dict[str, Any],
    profile: BatteryProfile,
    *,
    cells: int | None = None,
    envelope_applies: bool = True,
    tool: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Grade the metrics of a log. See HEALTH_THRESHOLDS.

    envelope_applies is False for DataFlash logs: the height and distance
    limits are those of the companion envelope, which may not have been in
    force for that flight, so they warn at most.
    """
    verdicts = (tool or {}).get("verdicts") or {}
    reasons = (tool or {}).get("reasons") or {}
    checks: list[dict[str, Any]] = []
    flight_time = metrics.get("flight_time_s") or 0.0
    duration = metrics.get("duration_s") or 0.0
    flown = flight_time >= 1.0

    if flown:
        checks.append(
            _check("duration", "DURATION", flight_time, "s", "PASS", "%.0f s in flight of %.0f s logged" % (flight_time, duration))
        )
    else:
        checks.append(_check("duration", "DURATION", flight_time, "s", "N/A", "no flight in this log (%.0f s logged)" % duration))

    def envelope(status: str) -> str:
        return "WARN" if status == "FAIL" and not envelope_applies else status

    max_alt = metrics.get("max_alt_m")
    if flown and max_alt is not None:
        warn, fail = HEALTH_THRESHOLDS["max_alt_m"]
        status = envelope(_grade(max_alt, warn, fail))
        checks.append(_check("max_alt", "MAX AGL", max_alt, "m", status, "ceiling %.0f m" % warn))
    else:
        checks.append(_check("max_alt", "MAX AGL", max_alt if flown else None, "m", "N/A", "no flight in this log"))

    distance = metrics.get("distance_m")
    if flown and distance is not None:
        warn, fail = HEALTH_THRESHOLDS["dist_home_m"]
        far = metrics.get("max_dist_home_m") or 0.0
        status = envelope(_grade(far, warn, fail))
        detail = "farthest point %.1f m from home, fence %.0f m" % (far, fail)
        checks.append(_check("distance", "DISTANCE", distance, "m", status, detail))
    else:
        checks.append(_check("distance", "DISTANCE", distance if flown else None, "m", "N/A", "no flight in this log"))

    warn, fail = HEALTH_THRESHOLDS["vibration_ms2"]
    peak_axis = metrics.get("vib_peak_axis")
    vib = peak_axis if peak_axis is not None else metrics.get("vib_rms_max")
    if vib is None:
        checks.append(_check("vibration", "VIB RMS", None, "m/s^2", "N/A", "no vibration data in this log"))
    else:
        status = _worst(_grade(vib, warn, fail), _TOOL_VERDICTS.get(str(verdicts.get("vibration")), "N/A"))
        what = "peak axis level" if peak_axis is not None else "peak RMS of the three axes"
        mean = metrics.get("vib_rms_mean")
        detail = "%s %.1f, mean RMS %s, warn above %.0f" % (what, vib, "n/a" if mean is None else "%.1f" % mean, warn)
        detail = _with_reasons(detail, reasons.get("vibration"))
        checks.append(_check("vibration", "VIB RMS", metrics.get("vib_rms_max"), "m/s^2", status, detail))

    min_v = metrics.get("batt_min_v")
    if min_v is None:
        checks.append(_check("battery", "BATTERY", None, "V", "N/A", "no battery data in this log"))
    else:
        count = cells or profile.cells
        low_cell = profile.low_v / profile.cells
        critical_cell = profile.critical_v / profile.cells
        cell_v = min_v / count
        status = "FAIL" if cell_v < critical_cell else ("WARN" if cell_v < low_cell else "PASS")
        detail = "min %.2f V (%.2f V/cell, %dS), low below %.2f V/cell" % (min_v, cell_v, count, low_cell)
        sag = metrics.get("batt_sag_v")
        if sag is not None:
            sag_warn, sag_fail = HEALTH_THRESHOLDS["sag_v_per_cell"]
            status = _worst(status, _grade(sag / count, sag_warn, sag_fail))
            detail += ", sag %.2f V" % sag
        status = _worst(status, _TOOL_VERDICTS.get(str(verdicts.get("battery")), "N/A"))
        detail = _with_reasons(detail, reasons.get("battery"))
        checks.append(_check("battery", "BATTERY", min_v, "V", status, detail))

    warn, fail = HEALTH_THRESHOLDS["ekf_variance"]
    ekf_peak = metrics.get("ekf_peak")
    if ekf_peak is None:
        checks.append(_check("ekf", "EKF PEAK", None, "", "N/A", "no EKF data in this log"))
    else:
        status = _worst(_grade(ekf_peak, warn, fail), _TOOL_VERDICTS.get(str(verdicts.get("ekf")), "N/A"))
        detail = _with_reasons("warn above %.1f, fail above %.1f" % (warn, fail), reasons.get("ekf"))
        checks.append(_check("ekf", "EKF PEAK", ekf_peak, "", status, detail))

    warn, fail = HEALTH_THRESHOLDS["landing_error_m"]
    landing = metrics.get("landing_error_m")
    if landing is None:
        checks.append(_check("landing", "LANDING ERROR", None, "m", "N/A", "no landing in this log"))
    else:
        reference = "home" if envelope_applies else "the takeoff point"
        detail = "landed %.2f m from %s, warn above %.0f m" % (landing, reference, warn)
        checks.append(_check("landing", "LANDING ERROR", landing, "m", _grade(landing, warn, fail), detail))

    graded = [check["status"] for check in checks if check["status"] != "N/A" and check["id"] != "duration"]
    if not flown or not graded:
        # Nothing was flown, so nothing can be passed.
        overall = "WARN"
        note = "no flight in this log"
    else:
        overall = _worst(*graded)
        note = ""
    return {"overall": overall, "note": note, "checks": checks}


def _with_reasons(detail: str, reasons: Any) -> str:
    if isinstance(reasons, list) and reasons:
        return "%s; %s" % (detail, "; ".join(str(reason) for reason in reasons[:3]))
    return detail


# Session logs ---------------------------------------------------------------


def _read_json_lines(path: Path, limit: int) -> Iterator[dict[str, Any]]:
    """Objects of a .jsonl file. A broken line (for example one still being written) is skipped."""
    try:
        handle = open(path, "r", encoding="ascii", errors="replace")
    except OSError:
        return
    with handle:
        for number, line in enumerate(handle):
            if number >= limit:
                break
            line = line.strip()
            if not line:
                continue
            try:
                record = json.loads(line)
            except (ValueError, RecursionError):  # ValueError: also an integer with too many digits
                continue
            if isinstance(record, dict):
                yield record


def _number(value: Any) -> float | None:
    """A usable number as a float, else None."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    # Compared before the conversion: float() raises OverflowError for a huge
    # integer. NaN and infinity fail the comparison too.
    return float(value) if -MAX_NUMBER <= value <= MAX_NUMBER else None


def _dig(data: Any, *keys: str) -> Any:
    for key in keys:
        if not isinstance(data, dict):
            return None
        data = data.get(key)
    return data


def _read_summary(folder: Path) -> dict[str, Any]:
    try:
        data = json.loads((folder / "summary.json").read_text(encoding="ascii", errors="replace"))
    except (OSError, ValueError, RecursionError):
        return {}
    return data if isinstance(data, dict) else {}


def _started_utc(folder: Path, summary: dict[str, Any]) -> str:
    stamp = _dig(summary, "session", "started_utc")
    if isinstance(stamp, str) and stamp:
        return stamp
    match = _STAMP_RE.search(folder.name)
    if match:
        day, clock = match.groups()
        return "%s-%s-%sT%s:%s:%sZ" % (day[0:4], day[4:6], day[6:8], clock[0:2], clock[2:4], clock[4:6])
    return _mtime_utc(folder)


def _mtime_utc(path: Path) -> str:
    try:
        stamp = path.stat().st_mtime
    except OSError:
        stamp = 0.0
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(stamp))


def read_session(folder: Path | str, profile: BatteryProfile | None = None) -> dict[str, Any]:
    """Report for a recorder session folder."""
    folder = Path(folder)
    profile = profile or get_profile(None)
    summary = _read_summary(folder)
    acc = TrackAccumulator()
    events: list[dict[str, Any]] = []
    event_span = 0.0
    for record in _read_json_lines(folder / "events.jsonl", MAX_EVENT_LINES):
        t = _number(record.get("t")) or 0.0
        event_span = max(event_span, t)
        kind = str(record.get("kind", ""))
        if kind == "HOME":
            lat = _number(_dig(record, "data", "lat"))
            lon = _number(_dig(record, "data", "lon"))
            if lat is not None and lon is not None:
                acc.set_home(lat, lon)
        if kind in _QUIET_EVENTS:
            continue
        events.append({"t": round(t, 2), "kind": kind, "message": str(record.get("message", ""))})
    rows = 0
    # The sample closest to home. Event values are rounded more coarsely than
    # telemetry samples, so a sample taken on the pad places home better.
    nearest: tuple[float, float, float] | None = None
    for row in _read_json_lines(folder / "telemetry.jsonl", MAX_TELEMETRY_ROWS):
        t = _number(row.get("t"))
        if t is None:
            continue
        rows += 1
        armed = bool(row.get("armed"))
        lat = _number(row.get("lat"))
        lon = _number(row.get("lon"))
        alt = _number(row.get("alt_m"))
        if lat is not None and lon is not None and alt is not None:
            dist_home = _number(row.get("dist_home_m"))
            if dist_home is not None and (nearest is None or dist_home < nearest[0]) and _valid_position(lat, lon):
                nearest = (dist_home, lat, lon)
            acc.position(t, lat, lon, alt, armed, dist_home)
        else:
            acc.flying = armed
        volts = _number(row.get("batt_v"))
        if volts is not None:
            acc.battery(t, volts)
        vib = _number(row.get("vib_rms"))
        if vib is not None:
            acc.vibration(t, vib)
        ekf = _number(row.get("ekf_var"))
        if ekf is not None:
            acc.ekf(t, ekf)

    metrics = acc.metrics()
    series = acc.series(t0=0.0)
    notes: list[str] = []
    if rows == 0:
        # Recorded before telemetry.jsonl existed: use what the summary card kept.
        notes.append("no telemetry samples in this session: figures come from the summary card")
        metrics["duration_s"] = round(_number(_dig(summary, "session", "duration_s")) or event_span, 1)
        metrics["flight_time_s"] = round(_number(_dig(summary, "session", "flight_time_s")) or 0.0, 1)
        if metrics["flight_time_s"] >= 1.0:
            min_v = _number(_dig(summary, "battery", "min_voltage_v"))
            metrics["batt_min_v"] = min_v if min_v is not None and min_v >= 1.0 else None
            metrics["batt_sag_v"] = _number(_dig(summary, "battery", "max_sag_v"))
            metrics["ekf_peak"] = _number(_dig(summary, "ekf", "peak_variance"))
            metrics["landing_error_m"] = _number(_dig(summary, "gps_denied", "return_error_ekf_m"))
    else:
        metrics["duration_s"] = round(max(metrics["duration_s"], event_span), 1)
    home = acc.home
    if nearest is not None and nearest[0] <= HOME_SAMPLE_RADIUS_M:
        home = (nearest[1], nearest[2])
    return {
        "kind": "session",
        "name": folder.name,
        "source": "session",
        "started_utc": _started_utc(folder, summary),
        "samples": rows,
        "profile": profile.name,
        "metrics": metrics,
        "health": health_report(metrics, profile),
        "home": None if home is None else {"lat": round(home[0], 7), "lon": round(home[1], 7)},
        "track": _track(series),
        "series": series,
        "events": events[-MAX_EVENTS:],
        "notes": notes,
    }


def _track(series: dict[str, list[Any]]) -> list[list[Any]]:
    return [
        [t, lat, lon, alt]
        for t, lat, lon, alt in zip(series["t"], series["lat"], series["lon"], series["alt_m"])
        if lat is not None and lon is not None
    ]


# DataFlash logs -------------------------------------------------------------


class _DataflashReport:
    """Turns DataFlash records (type name and fields) into the accumulator."""

    def __init__(self, t0_us: float | None = None) -> None:
        self.acc = TrackAccumulator()
        self.t0_us = t0_us
        self.records = 0
        self.events: list[dict[str, Any]] = []
        self.messages: list[dict[str, Any]] = []
        self._pos_seen = False
        self._gps_alt0: float | None = None
        self._ekf_core: int | None = None
        self._vib_imu: int | None = None
        self._batt_inst: int | None = None

    def _t(self, fields: dict[str, Any]) -> float | None:
        stamp = _number(fields.get("TimeUS"))
        if stamp is None:
            return None
        if self.t0_us is None:
            self.t0_us = stamp
        return (stamp - self.t0_us) / 1e6

    def feed(self, kind: str, fields: dict[str, Any]) -> None:
        t = self._t(fields)
        if t is None:
            return
        self.records += 1
        acc = self.acc
        if kind == "POS":
            lat, lon = _number(fields.get("Lat")), _number(fields.get("Lng"))
            alt = _number(fields.get("RelHomeAlt"))
            if lat is not None and lon is not None and alt is not None:
                self._pos_seen = True
                acc.position(t, lat, lon, alt, alt > AIRBORNE_ALT_M)
        elif kind == "GPS":
            # Only used when the log has no POS records.
            if self._pos_seen or (_number(fields.get("Status")) or 0.0) < 3.0:
                return
            lat, lon, alt = _number(fields.get("Lat")), _number(fields.get("Lng")), _number(fields.get("Alt"))
            if lat is None or lon is None or alt is None:
                return
            if self._gps_alt0 is None:
                self._gps_alt0 = alt
            rel = alt - self._gps_alt0
            acc.position(t, lat, lon, rel, rel > 1.0)
        elif kind == "ORGN":
            if int(_number(fields.get("Type")) or 0) == 1:
                lat, lon = _number(fields.get("Lat")), _number(fields.get("Lng"))
                if lat is not None and lon is not None:
                    acc.set_home(lat, lon)
        elif kind == "BAT":
            inst = int(_number(fields.get("Inst", fields.get("Instance"))) or 0)
            if self._batt_inst is None:
                self._batt_inst = inst
            volts = _number(fields.get("Volt"))
            if inst == self._batt_inst and volts is not None:
                acc.battery(t, volts)
        elif kind == "VIBE":
            imu = int(_number(fields.get("IMU")) or 0)
            if self._vib_imu is None:
                self._vib_imu = imu
            axes = [_number(fields.get(name)) for name in ("VibeX", "VibeY", "VibeZ")]
            if any(axis is None for axis in axes):
                return
            x, y, z = (float(axis) for axis in axes)  # type: ignore[arg-type]
            if imu == self._vib_imu:
                acc.vibration(t, math.sqrt((x * x + y * y + z * z) / 3.0), max(x, y, z))
            else:
                # Other IMUs only raise the peak, so the series stays one sensor.
                peak = max(x, y, z)
                if acc.vib_peak_axis is None or peak > acc.vib_peak_axis:
                    acc.vib_peak_axis = peak
        elif kind in ("XKF4", "NKF4"):
            core = int(_number(fields.get("C")) or 0)
            if self._ekf_core is None:
                self._ekf_core = core
            ratios = [_number(fields.get(name)) for name in ("SV", "SP", "SH", "SM")]
            values = [ratio for ratio in ratios if ratio is not None]
            if not values:
                return
            if core == self._ekf_core:
                acc.ekf(t, max(values))
            elif acc.ekf_peak is None or max(values) > acc.ekf_peak:
                acc.ekf_peak = max(values)
        elif kind == "MODE":
            number = int(_number(fields.get("ModeNum", fields.get("Mode"))) or 0)
            name = COPTER_MODES.get(number, "MODE_%d" % number)
            if not self.events or self.events[-1]["kind"] != "MODE" or self.events[-1]["message"] != name:
                self.events.append({"t": round(t, 2), "kind": "MODE", "message": name})
        elif kind == "EV":
            number = int(_number(fields.get("Id")) or 0)
            self.events.append({"t": round(t, 2), "kind": "EVENT", "message": _EV_NAMES.get(number, "EVENT_%d" % number)})
        elif kind == "ERR":
            text = "subsystem %s code %s" % (fields.get("Subsys"), fields.get("ECode"))
            self.events.append({"t": round(t, 2), "kind": "ERROR", "message": text})
        elif kind == "ARM":
            armed = int(_number(fields.get("ArmState")) or 0) == 1
            self.events.append({"t": round(t, 2), "kind": "ARM", "message": "ARMED" if armed else "DISARMED"})
        elif kind == "MSG":
            text = fields.get("Message")
            if isinstance(text, str) and text:
                clean = "".join(ch if 32 <= ord(ch) < 127 else "?" for ch in text)
                self.messages.append({"t": round(t, 2), "kind": "MSG", "message": clean})

    def event_list(self) -> list[dict[str, Any]]:
        """Mode changes, events and errors first, then as many text messages as fit."""
        events = self.events[-MAX_EVENTS:]
        room = MAX_EVENTS - len(events)
        merged = events + (self.messages[-room:] if room > 0 else [])
        merged.sort(key=lambda event: event["t"])
        return merged


def find_binlog(configured: str | None = None) -> str | None:
    """The binlog-rs executable: the configured path, X500_BINLOG_RS, then PATH."""
    explicit = configured or os.environ.get(BINLOG_ENV)
    if explicit:
        return explicit if os.path.isfile(explicit) and os.access(explicit, os.X_OK) else None
    for name in BINLOG_NAMES:
        found = shutil.which(name)
        if found:
            return found
    return None


def _run_tool(command: list[str], timeout_s: float) -> subprocess.CompletedProcess[str] | None:
    try:
        return subprocess.run(
            command,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=timeout_s,
            check=False,
            stdin=subprocess.DEVNULL,
        )
    except (OSError, subprocess.SubprocessError):
        return None


def binlog_health(tool: str, path: Path, profile: BatteryProfile) -> dict[str, Any] | None:
    """The health report of binlog-rs, or None when the tool fails or answers something else."""
    chemistry = "liion" if profile.chemistry == "liion" else "lipo"
    done = _run_tool([tool, "health", str(path), "--battery", chemistry, "--json"], BINLOG_HEALTH_TIMEOUT_S)
    if done is None or done.returncode != 0:
        return None
    try:
        report = json.loads(done.stdout)
    except (ValueError, RecursionError):
        return None
    if not isinstance(report, dict) or report.get("schema_version") != 1 or report.get("command") != "health":
        return None
    if _dig(report, "tool", "name") != "binlog":
        return None
    if not (_number(_dig(report, "parse", "records_parsed")) or 0.0) > 0.0:
        return None
    return report


def _binlog_records(tool: str, path: Path) -> Iterator[tuple[str, dict[str, Any]]] | None:
    """Records exported by binlog-rs as (type, fields). None when the export fails."""
    scratch = tempfile.mkdtemp(prefix="x500-binlog-")
    target = Path(scratch) / "export.jsonl"
    command = [tool, "export", str(path), "--type", ",".join(DATAFLASH_TYPES), "--format", "jsonl", "--output", str(target)]
    done = _run_tool(command, BINLOG_EXPORT_TIMEOUT_S)
    if done is None or done.returncode != 0 or not target.is_file():
        shutil.rmtree(scratch, ignore_errors=True)
        return None

    def records() -> Iterator[tuple[str, dict[str, Any]]]:
        try:
            for record in _read_json_lines(target, 50_000_000):
                kind = record.get("type")
                if isinstance(kind, str):
                    yield kind, record
        finally:
            shutil.rmtree(scratch, ignore_errors=True)

    return records()


def _builtin_records(path: Path, notes: list[str]) -> Iterator[tuple[str, dict[str, Any]]]:
    """Records read by the built-in reader (pymavlink DFReader)."""
    try:
        size = path.stat().st_size
    except OSError as exc:
        raise FlightLogError("UNREADABLE", "cannot read %s: %s" % (path.name, exc.strerror or "error"), 422) from None
    if size > BUILTIN_MAX_BYTES:
        raise FlightLogError(
            "TOO_LARGE",
            "%s is %d MB, the built-in reader stops at %d MB: install binlog-rs for large logs"
            % (path.name, size // (1024 * 1024), BUILTIN_MAX_BYTES // (1024 * 1024)),
            413,
        )
    try:
        from pymavlink import DFReader

        log = DFReader.DFReader_binary(str(path), zero_time_base=False)
    except Exception as exc:  # the reader raises many things on a damaged file
        raise FlightLogError("UNREADABLE", "%s is not a readable DataFlash log (%s)" % (path.name, type(exc).__name__), 422) from None
    known = getattr(log, "name_to_id", None)
    wanted = [name for name in DATAFLASH_TYPES if known is None or name in known]
    deadline = time.monotonic() + BUILTIN_TIME_BUDGET_S
    count = 0
    try:
        while wanted:
            try:
                message = log.recv_match(type=wanted)
            except Exception:
                notes.append("the log is damaged after %d records" % count)
                break
            if message is None:
                break
            count += 1
            if count % 2000 == 0 and time.monotonic() > deadline:
                notes.append("stopped reading after %d s: the report covers the first part of the log" % BUILTIN_TIME_BUDGET_S)
                break
            yield message.get_type(), message.to_dict()
    finally:
        try:
            log.close()
        except Exception:
            pass


def read_dataflash(
    path: Path | str, profile: BatteryProfile | None = None, binlog: str | None = None
) -> dict[str, Any]:
    """Report for a DataFlash .bin log. binlog is the binlog-rs executable, or None."""
    path = Path(path)
    profile = profile or get_profile(None)
    notes: list[str] = []
    tool_report = binlog_health(binlog, path, profile) if binlog else None
    records: Iterable[tuple[str, dict[str, Any]]] | None = None
    if tool_report is not None:
        records = _binlog_records(binlog or "", path)
    if binlog and (tool_report is None or records is None):
        notes.append("binlog-rs could not read this log: the built-in reader was used")
        tool_report = None
        records = None
    source = "binlog-rs" if records is not None else "builtin"
    t0_us = _number(_dig(tool_report, "flight", "first_time_us")) if tool_report else None
    report = _DataflashReport(t0_us)
    for kind, fields in records if records is not None else _builtin_records(path, notes):
        report.feed(kind, fields)
    if report.records == 0:
        raise FlightLogError("UNREADABLE", "%s has no readable flight records" % path.name, 422)

    acc = report.acc
    metrics = acc.metrics()
    cells = detect_cells(metrics["batt_max_v"])
    tool: dict[str, Any] | None = None
    if tool_report is not None:
        # binlog-rs measured these over every record of the log.
        for key, value in (
            ("duration_s", _number(_dig(tool_report, "flight", "duration_s"))),
            ("vib_peak_axis", _number(_dig(tool_report, "vibration", "max_vibe_ms2"))),
            ("ekf_peak", _number(_dig(tool_report, "ekf", "max_ratio"))),
            ("batt_min_v", _number(_dig(tool_report, "battery", "voltage", "min_v"))),
            ("batt_max_v", _number(_dig(tool_report, "battery", "voltage", "max_v"))),
            ("batt_sag_v", _number(_dig(tool_report, "battery", "sag", "max_sag_v"))),
        ):
            if value is not None:
                metrics[key] = round(value, 4 if key == "ekf_peak" else 3)
        metrics["duration_s"] = round(metrics["duration_s"], 1)
        tool_cells = _number(_dig(tool_report, "battery", "cells"))
        if tool_cells is not None and tool_cells >= 1:
            cells = int(tool_cells)
        tool = {
            "name": "binlog-rs",
            "version": str(_dig(tool_report, "tool", "version") or ""),
            "overall": tool_report.get("overall"),
            "verdicts": tool_report.get("verdicts") if isinstance(tool_report.get("verdicts"), dict) else {},
            "reasons": {
                name: _dig(tool_report, name, "reasons")
                for name in ("vibration", "ekf", "battery")
                if isinstance(_dig(tool_report, name, "reasons"), list)
            },
            "firmware": _dig(tool_report, "flight", "firmware"),
            "parse_clean": _dig(tool_report, "parse", "clean"),
        }
    series = acc.series(t0=0.0 if t0_us is not None else None)
    reference = acc.home or acc.takeoff
    return {
        "kind": "dataflash",
        "name": path.name,
        "source": source,
        "started_utc": _mtime_utc(path),
        "samples": acc.samples,
        "profile": profile.name,
        "cells": cells,
        "metrics": metrics,
        "health": health_report(metrics, profile, cells=cells, envelope_applies=False, tool=tool),
        "home": None if reference is None else {"lat": round(reference[0], 7), "lon": round(reference[1], 7)},
        "track": _track(series),
        "series": series,
        "events": report.event_list(),
        "tool": tool,
        "notes": notes,
    }


# Library --------------------------------------------------------------------


@dataclass(frozen=True)
class LogEntry:
    id: str
    kind: str
    name: str
    path: Path
    size_bytes: int
    stamp: tuple[int, ...]
    active: bool = False


@dataclass
class FlightLogLibrary:
    """The logs the console can show: session folders and DataFlash files."""

    sessions_root: Path
    logs_dirs: tuple[Path, ...] = ()
    binlog_path: str | None = None
    active_session: Path | None = None
    profile: Callable[[], BatteryProfile] = lambda: get_profile(None)
    cache_size: int = 48
    _cache: "OrderedDict[tuple[Any, ...], dict[str, Any]]" = field(default_factory=OrderedDict, repr=False)
    # The console reads logs from several worker threads.
    _cache_lock: threading.Lock = field(default_factory=threading.Lock, repr=False)

    # Discovery ----------------------------------------------------------

    def binlog_tool(self) -> str | None:
        return find_binlog(self.binlog_path)

    def binlog_status(self) -> dict[str, bool]:
        return {
            "available": self.binlog_tool() is not None,
            "path_configured": bool(self.binlog_path or os.environ.get(BINLOG_ENV)),
        }

    def _session_entry(self, folder: Path, active: bool) -> LogEntry | None:
        if not _NAME_RE.fullmatch(folder.name):
            return None
        size = 0
        stamp: list[int] = []
        found = False
        for name in ("events.jsonl", "telemetry.jsonl", "summary.json"):
            try:
                info = (folder / name).stat()
            except OSError:
                stamp.extend((0, 0))
                continue
            found = True
            size += info.st_size
            stamp.extend((info.st_mtime_ns, info.st_size))
        if not found:
            return None
        return LogEntry("s-" + folder.name, "session", folder.name, folder, size, tuple(stamp), active)

    def entries(self) -> list[LogEntry]:
        """Every log, unsorted. Ids are built here and nowhere else."""
        found: dict[str, LogEntry] = {}
        active = self.active_session.resolve() if self.active_session is not None else None
        folders: list[Path] = []
        if self.sessions_root.is_dir():
            try:
                folders = [child for child in self.sessions_root.iterdir() if child.is_dir()]
            except OSError:
                folders = []
        if self.active_session is not None and self.active_session.is_dir():
            if all(child.resolve() != active for child in folders):
                folders.append(self.active_session)
        for folder in folders:
            entry = self._session_entry(folder, active is not None and folder.resolve() == active)
            if entry is not None:
                found.setdefault(entry.id, entry)
        for index, folder in enumerate(self.logs_dirs):
            if not folder.is_dir():
                continue
            try:
                files = sorted(folder.iterdir())
            except OSError:
                continue
            for path in files:
                if path.suffix.lower() != ".bin" or not path.is_file() or not _NAME_RE.fullmatch(path.name):
                    continue
                try:
                    info = path.stat()
                except OSError:
                    continue
                entry = LogEntry(
                    "b%d-%s" % (index, path.name), "dataflash", path.name, path, info.st_size, (info.st_mtime_ns, info.st_size)
                )
                found.setdefault(entry.id, entry)
        return list(found.values())

    # Reports ------------------------------------------------------------

    @staticmethod
    def _cache_key(entry: LogEntry, profile: BatteryProfile, tool: str | None) -> tuple[Any, ...]:
        """Everything a report depends on: the file, the whole battery profile and the reader."""
        return (entry.id, entry.stamp, profile.cache_key(), tool if entry.kind == "dataflash" else None)

    def _report(self, entry: LogEntry) -> dict[str, Any]:
        profile = self.profile()
        tool = self.binlog_tool() if entry.kind == "dataflash" else None
        key = self._cache_key(entry, profile, tool)
        with self._cache_lock:
            cached = self._cache.get(key)
            if cached is not None:
                self._cache.move_to_end(key)
                return cached
        if entry.kind == "session":
            report = read_session(entry.path, profile)
        else:
            report = read_dataflash(entry.path, profile, tool)
        report = {"id": entry.id, **report}
        with self._cache_lock:
            self._cache[key] = report
            while len(self._cache) > self.cache_size:
                self._cache.popitem(last=False)
        return report

    def _cached_report(self, entry: LogEntry, profile: BatteryProfile, tool: str | None) -> dict[str, Any] | None:
        """The report of an earlier request, if it was graded for this battery profile."""
        with self._cache_lock:
            return self._cache.get(self._cache_key(entry, profile, tool))

    def listing(self) -> dict[str, Any]:
        """The log list, newest first. DataFlash files are not parsed for it."""
        rows: list[dict[str, Any]] = []
        profile, tool = self.profile(), self.binlog_tool()
        for entry in self.entries():
            row: dict[str, Any] = {
                "id": entry.id,
                "kind": entry.kind,
                "name": entry.name,
                "started_utc": _mtime_utc(entry.path),
                "size_bytes": entry.size_bytes,
                "duration_s": None,
                "flight_time_s": None,
                "samples": None,
                "overall": None,
                "active": entry.active,
            }
            report: dict[str, Any] | None
            if entry.kind == "session":
                try:
                    report = self._report(entry)
                except (FlightLogError, OSError):
                    report = None
            else:
                report = self._cached_report(entry, profile, tool)
            if report is not None:
                row["started_utc"] = report["started_utc"]
                row["duration_s"] = report["metrics"]["duration_s"]
                row["flight_time_s"] = report["metrics"]["flight_time_s"]
                row["samples"] = report["samples"]
                row["overall"] = report["health"]["overall"]
            rows.append(row)
        rows.sort(key=lambda row: (row["started_utc"], row["id"]), reverse=True)
        sessions = 0
        kept = []
        for row in rows:
            if row["kind"] == "session":
                sessions += 1
                if sessions > MAX_SESSIONS_LISTED and not row["active"]:
                    continue
            kept.append(row)
        return {"logs": kept, "count": len(kept), "binlog": self.binlog_status()}

    def report(self, log_id: str) -> dict[str, Any]:
        """The full report of one log. Raises FlightLogError."""
        if not isinstance(log_id, str) or not _ID_RE.fullmatch(log_id):
            raise FlightLogError("NOT_FOUND", "no such log", 404)
        for entry in self.entries():
            if entry.id == log_id:
                return self._report(entry)
        raise FlightLogError("NOT_FOUND", "no such log: %s" % log_id, 404)

    def write_demo(self, duration_s: float = 180.0, seed: int = 1) -> str:
        folder = write_demo_session(self.sessions_root, duration_s=duration_s, seed=seed)
        return "s-" + folder.name


# Demo session ---------------------------------------------------------------

DEMO_HOME = (-35.363261, 149.165230, 584.0)
_DEMO_FILES = ("events.jsonl", "telemetry.jsonl", "summary.json")


def _demo_path(duration_s: float) -> tuple[list[tuple[float, float]], float]:
    """Lawnmower corners (north, east) around home and the cruise speed that fits the time."""
    overhead = 6.0 + 8.0 + 14.0 + 6.0  # ground, climb, landing, ground
    cruise_time = max(12.0, duration_s - overhead)
    leg, spacing = 30.0, 8.0
    lanes = max(2, min(9, int(round((cruise_time * 2.6 - 60.0) / (leg + spacing)))))
    width = spacing * (lanes - 1)
    points: list[tuple[float, float]] = [(0.0, 0.0)]
    for lane in range(lanes):
        east = -width / 2.0 + lane * spacing
        near, far = (-leg / 2.0 + 4.0, leg / 2.0 + 4.0)
        ends = (near, far) if lane % 2 == 0 else (far, near)
        points.append((ends[0], east))
        points.append((ends[1], east))
    points.append((0.0, 0.0))
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))
    return points, max(1.0, min(3.2, length / cruise_time))


def write_demo_session(
    root: Path | str,
    duration_s: float = 180.0,
    seed: int = 1,
    name: str | None = None,
    started_utc: str | None = None,
) -> Path:
    """Write a synthetic flight session below root. Returns the session folder.

    The flight is a takeoff to 12 m, a lawnmower pattern near the default SITL
    home, a return and a landing a little off the pad. The files have the
    recorder's formats, so the session reads like a recorded one. The same
    seed, duration and start time give the same files.
    """
    duration_s = max(20.0, min(1800.0, float(duration_s)))
    folder_name = name or "demo-flight-seed%d" % int(seed)
    if not _NAME_RE.fullmatch(folder_name):
        raise ValueError("demo session name must use letters, digits, dot, dash and underscore")
    started = started_utc or time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
    try:
        wall0 = datetime.strptime(started, "%Y-%m-%dT%H:%M:%SZ").replace(tzinfo=timezone.utc)
    except ValueError:
        raise ValueError("started_utc must look like 2026-01-31T12:00:00Z") from None
    # Nothing is written before the arguments have been checked.
    folder = Path(root) / folder_name
    folder.mkdir(parents=True, exist_ok=True)
    for stale in _DEMO_FILES:
        try:
            (folder / stale).unlink()
        except OSError:
            pass
    rng = random.Random(int(seed))
    home_lat, home_lon, home_alt = DEMO_HOME
    cruise_alt = 12.0
    corners, speed = _demo_path(duration_s)
    landing_offset = (0.25 + 0.3 * rng.random(), -0.2 + 0.4 * rng.random())
    corners[-1] = landing_offset

    t_arm, t_climb = 6.0, 8.0
    t_cruise0 = t_arm + t_climb
    leg_lengths = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(corners, corners[1:])]
    t_cruise = sum(leg_lengths) / speed
    t_descent0 = t_cruise0 + t_cruise
    t_disarm = t_descent0 + 14.0
    t_end = max(t_disarm + 4.0, duration_s)

    events: list[dict[str, Any]] = []

    def event(t: float, kind: str, message: str, data: dict[str, Any] | None = None) -> None:
        wall = (wall0 + timedelta(seconds=t)).strftime("%H:%M:%S")
        events.append({"t": round(t, 3), "wall": wall, "kind": kind, "message": message, "data": data or {}})

    def position(t: float) -> tuple[float, float, float, float, float]:
        """north, east, height, ground speed, climb rate at time t."""
        if t < t_arm:
            return 0.0, 0.0, 0.0, 0.0, 0.0
        if t < t_cruise0:
            frac = (t - t_arm) / t_climb
            return 0.0, 0.0, cruise_alt * frac, 0.0, cruise_alt / t_climb
        if t < t_descent0:
            travelled = (t - t_cruise0) * speed
            for (a, b), length in zip(zip(corners, corners[1:]), leg_lengths):
                if travelled <= length or (a, b) == (corners[-2], corners[-1]):
                    frac = 0.0 if length <= 0.0 else min(1.0, travelled / length)
                    return a[0] + (b[0] - a[0]) * frac, a[1] + (b[1] - a[1]) * frac, cruise_alt, speed, 0.0
                travelled -= length
        north, east = corners[-1]
        if t < t_disarm:
            frac = min(1.0, (t - t_descent0) / 12.0)
            return north, east, cruise_alt * (1.0 - frac), 0.0, -cruise_alt / 12.0 if frac < 1.0 else 0.0
        return north, east, 0.0, 0.0, 0.0

    event(0.4, "HOME", "home position set", {"lat": home_lat, "lon": home_lon, "alt_m": home_alt})
    event(t_arm - 0.6, "COMMAND", "arm: arm requested (the autopilot runs its own arming checks)", {"ok": True})
    event(t_arm, "ARMED", "vehicle armed")
    event(t_arm + 0.3, "COMMAND", "mission_start: mission start requested (%d items)" % (len(corners) + 1), {"ok": True})
    event(t_arm + 0.3, "MISSION_START", "AUTO mission start requested", {"items": len(corners) + 1})
    event(t_arm + 0.4, "STATE", "IDLE -> MISSION", {"from": "IDLE", "to": "MISSION", "controller": None, "reason": ""})
    event(t_arm + 0.9, "MISSION_ACTIVE", "vehicle is in AUTO", {"latency_s": 0.6})
    leg_t = t_cruise0
    for index, length in enumerate(leg_lengths, start=2):
        event(leg_t, "MISSION_ITEM", "mission item %d active" % index, {"seq": index, "total": len(corners) + 1})
        leg_t += length / speed
    event(t_disarm, "MISSION_COMPLETE", "AUTO mission finished: landed and disarmed", {"duration_s": round(t_disarm - t_arm, 1)})
    event(t_disarm, "STATE", "MISSION -> IDLE", {"from": "MISSION", "to": "IDLE", "controller": None, "reason": ""})
    event(t_disarm, "DISARMED", "vehicle disarmed")

    rows: list[dict[str, Any]] = []
    consumed_mah = 0.0
    min_v, max_sag, peak_ekf = 99.0, 0.0, 0.0
    spike_t = t_cruise0 + 0.62 * t_cruise
    rest_v = 16.62
    t = 0.0
    while t <= t_end + 1e-6:
        armed = t_arm <= t < t_disarm
        period = 0.5 if armed else 2.0
        north, east, height, ground_speed, climb = position(t)
        north += rng.gauss(0.0, 0.05) if armed else 0.0
        east += rng.gauss(0.0, 0.05) if armed else 0.0
        lat, lon = latlon_from_ne(north, east, home_lat, home_lon)
        current = 0.6 if not armed else 15.5 + 1.2 * ground_speed + (4.0 if climb > 0.2 else 0.0) + rng.gauss(0.0, 0.5)
        consumed_mah += current * period / 3.6
        open_v = rest_v - 1.1 * consumed_mah / 5200.0
        volts = open_v - 0.021 * current + rng.gauss(0.0, 0.012)
        vib = 0.4 + (5.5 + 1.6 * ground_speed + 3.0 * abs(climb) + abs(rng.gauss(0.0, 0.9)) if armed and height > 0.2 else 0.0)
        if abs(t - spike_t) < 1.0:
            vib += 9.0
        ekf = 0.06 + (0.05 * ground_speed + 0.04 * abs(rng.gauss(0.0, 1.0)) if armed else 0.0)
        if armed and abs((t - t_cruise0) % 14.0 - 7.0) < 0.6:
            ekf += 0.17
        if armed:
            min_v = min(min_v, volts)
            max_sag = max(max_sag, rest_v - volts)
            peak_ekf = max(peak_ekf, ekf)
        if t < t_arm:
            mode, state, seq = "GUIDED", "IDLE", 0
        elif t < t_disarm:
            mode, state = "AUTO", "MISSION"
            seq = 1 if t < t_cruise0 else min(len(corners), 2 + int((t - t_cruise0) / max(t_cruise, 1e-6) * (len(corners) - 1)))
        else:
            mode, state, seq = "AUTO", "IDLE", len(corners)
        heading = 0.0
        if ground_speed > 0.1:
            ahead = position(t + 0.5)
            heading = math.degrees(math.atan2(ahead[1] - east, ahead[0] - north)) % 360.0
        rows.append(
            {
                "t": round(t, 2),
                "lat": round(lat, 7),
                "lon": round(lon, 7),
                "alt_m": round(height, 2),
                "agl_m": round(max(height, 0.05), 2),
                "batt_v": round(volts, 3),
                "batt_a": round(current, 2),
                "ekf_var": round(ekf, 4),
                "vib_rms": round(vib, 3),
                "gs_ms": round(ground_speed, 2),
                "climb_ms": round(climb, 2),
                "roll_deg": round(rng.gauss(0.0, 1.5) if armed else 0.0, 1),
                "pitch_deg": round((-3.0 * ground_speed if armed else 0.0) + rng.gauss(0.0, 0.8) * armed, 1),
                "hdg_deg": round(heading, 1),
                "sats": 14,
                "dist_home_m": round(math.hypot(north, east), 2),
                "mode": mode,
                "armed": armed,
                "state": state,
                "mission_seq": seq,
            }
        )
        t += period

    flight_time = t_disarm - t_arm
    summary = {
        "session": {"started_utc": started, "duration_s": round(t_end, 1), "flight_time_s": round(flight_time, 1)},
        "state_transitions": {
            "count": 2,
            "sequence": ["MISSION", "IDLE"],
            "log": [dict(e["data"], t=e["t"]) for e in events if e["kind"] == "STATE"],
        },
        "slz_landing": {
            "hazard_aborts": 0,
            "abort_triggers": [],
            "abort_climb_delta_m": [],
            "replan_offset_m": [],
            "touchdowns": 0,
        },
        "gps_denied": {
            "gps_kill_switches": 0,
            "src2_ack_latency_s": [],
            "visual_home_locks": 0,
            "dead_reckoning_drift_m": [],
            "return_error_ekf_m": None,
            "return_error_truth_m": None,
            "degraded_flow_events": 0,
            "gps_restored": False,
        },
        "orbit": {"orbits_completed": 0, "frames_captured": 0, "radius_mean_m": [], "radius_max_error_m": []},
        "battery": {
            "min_voltage_v": round(min_v, 2),
            "max_sag_v": round(max_sag, 2),
            "consumed_mah": round(consumed_mah, 0),
        },
        "ekf": {
            "peak_vel_variance": round(peak_ekf, 4),
            "peak_pos_horiz_variance": round(peak_ekf * 0.8, 4),
            "peak_pos_vert_variance": round(peak_ekf * 0.5, 4),
            "peak_compass_variance": round(peak_ekf * 0.6, 4),
            "peak_terrain_variance": 0.0,
            "peak_variance": round(peak_ekf, 4),
        },
        "safety": {"manual_override_count": 0, "link_losses": 0, "setpoint_clamps": 0, "setpoints_sent": 0},
        "synthetic": True,
    }
    events.sort(key=lambda record: record["t"])
    (folder / "events.jsonl").write_bytes("".join(json.dumps(record) + "\n" for record in events).encode("ascii"))
    (folder / "telemetry.jsonl").write_bytes("".join(json.dumps(row) + "\n" for row in rows).encode("ascii"))
    (folder / "summary.json").write_bytes((json.dumps(summary, indent=2) + "\n").encode("ascii"))
    return folder
