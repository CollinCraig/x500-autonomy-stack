"""Flight session recorder and post-flight summary card.

A session directory holds three files:

    events.jsonl      one JSON object per event, as it happens
    telemetry.jsonl   one JSON object per telemetry sample (2 Hz armed, 0.5 Hz disarmed)
    summary.json      the summary card, written when a manoeuvre ends and at shutdown

flightlog.py turns these into the flight health report and the replay track.

The files live on the companion's SD card. A full or failing card never stops
the flight: a write error is counted in write_errors, the record is still kept
in memory and passed to the listeners (the console log), and one
RECORDER_ERROR event (memory only) reports it at most every
WRITE_ERROR_REPORT_S.
"""

from __future__ import annotations

import json
import math
import time
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Deque

from .telemetry import VehicleState


def _is_coordinate_key(key: str) -> bool:
    return key in ("lat", "lon") or key.endswith(("_lat", "_lon"))


def _jsonable(value: Any, key: str = "") -> Any:
    if isinstance(value, dict):
        return {str(k): _jsonable(v, str(k)) for k, v in value.items()}
    if isinstance(value, (list, tuple, set, frozenset)):
        return [_jsonable(v) for v in value]
    if isinstance(value, float):
        # Four decimals of a degree is about 11 m: latitude and longitude keep seven.
        return round(value, 7 if _is_coordinate_key(key) else 4)
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    if isinstance(value, Path):
        return str(value)
    return str(value)


SAMPLE_PERIOD_ARMED_S = 0.5
SAMPLE_PERIOD_DISARMED_S = 2.0
MAX_SAMPLES = 14400
WRITE_ERROR_REPORT_S = 10.0


def telemetry_sample(t: float, state: VehicleState, autonomy_state: str) -> dict[str, Any]:
    """One row of telemetry.jsonl."""
    lat, lon = state.latlon
    return {
        "t": round(t, 2),
        "lat": round(lat, 7),
        "lon": round(lon, 7),
        "alt_m": round(state.alt_rel_home_m, 2),
        "agl_m": round(state.agl_m, 2),
        "batt_v": round(state.batt_voltage, 3),
        "batt_a": round(state.batt_current, 2),
        "ekf_var": round(state.ekf_max_variance, 4),
        "vib_rms": round(state.vib_rms, 3),
        "gs_ms": round(state.groundspeed_ms, 2),
        "climb_ms": round(state.climb_rate_ms, 2),
        "roll_deg": round(math.degrees(state.roll), 1),
        "pitch_deg": round(math.degrees(state.pitch), 1),
        "hdg_deg": round(state.heading_deg, 1),
        "sats": state.gps_sats,
        "dist_home_m": round(state.dist_home_m, 2),
        "mode": state.mode,
        "armed": state.armed,
        "state": autonomy_state,
        "mission_seq": state.mission_seq,
    }


class FlightRecorder:
    """Collects events, state transitions and running extremes for one session."""

    def __init__(self, session_dir: Path | str | None = None, max_events: int = 2000) -> None:
        self.session_dir = Path(session_dir) if session_dir else None
        self.started_utc = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        self.events: Deque[dict[str, Any]] = deque(maxlen=max_events)
        self.samples: Deque[dict[str, Any]] = deque(maxlen=MAX_SAMPLES)
        self.event_listeners: list[Callable[[dict[str, Any]], None]] = []
        self._last_sample_t = -1e9
        self._home_logged = False
        self._samples_file = None
        self.transitions: list[dict[str, Any]] = []
        self._t0: float | None = None
        self._last_t = 0.0
        self._armed_since: float | None = None
        self.flight_time_s = 0.0
        self.override_count = 0
        self.link_losses = 0
        self.peak_ekf = {"vel": 0.0, "pos_horiz": 0.0, "pos_vert": 0.0, "compass": 0.0, "terrain": 0.0}
        self._last_state = "IDLE"
        self._events_file = None
        self.write_errors = 0
        self.last_write_error = ""
        self._write_error_report_t = -1e9
        if self.session_dir is not None:
            self.session_dir.mkdir(parents=True, exist_ok=True)
            self._events_file = open(self.session_dir / "events.jsonl", "a", encoding="ascii")
            self._samples_file = open(self.session_dir / "telemetry.jsonl", "a", encoding="ascii")

    # Recording ----------------------------------------------------------

    def _rel(self, now: float) -> float:
        if self._t0 is None:
            self._t0 = now
        self._last_t = now
        return round(now - self._t0, 3)

    def event(self, now: float, kind: str, message: str, data: dict[str, Any] | None = None) -> dict[str, Any]:
        record = {
            "t": self._rel(now),
            "wall": time.strftime("%H:%M:%S"),
            "kind": kind,
            "message": message,
            "data": _jsonable(data or {}),
        }
        self.events.append(record)
        self._write(self._events_file, "events.jsonl", record, now)
        for listener in self.event_listeners:
            listener(record)
        return record

    def _write(self, handle: Any, name: str, row: dict[str, Any], now: float) -> None:
        """Append one JSON line. A full or failing SD card is counted, never raised."""
        if handle is None:
            return
        try:
            handle.write(json.dumps(row) + "\n")
            handle.flush()
        except (OSError, ValueError) as exc:  # ENOSPC, EIO, or a file already closed
            self.write_errors += 1
            self.last_write_error = "%s: %s" % (name, exc)
            if now - self._write_error_report_t >= WRITE_ERROR_REPORT_S:
                self._write_error_report_t = now
                self._report_write_error(now)

    def _report_write_error(self, now: float) -> None:
        """A RECORDER_ERROR event for the console, kept in memory only (writing it would fail too)."""
        record = {
            "t": self._rel(now),
            "wall": time.strftime("%H:%M:%S"),
            "kind": "RECORDER_ERROR",
            "message": "session file write failed (%d so far): %s" % (self.write_errors, self.last_write_error),
            "data": {"write_errors": self.write_errors},
        }
        self.events.append(record)
        for listener in self.event_listeners:
            listener(record)

    def sample(self, now: float, state: VehicleState, autonomy_state: str) -> dict[str, Any] | None:
        """Store a telemetry sample if one is due. Call once per control tick."""
        if state.home_known and not self._home_logged:
            # The flight log report measures the landing error from this point.
            self._home_logged = True
            self.event(
                now,
                "HOME",
                "home position set",
                {"lat": round(state.home_lat, 7), "lon": round(state.home_lon, 7), "alt_m": round(state.home_alt_m, 2)},
            )
        period = SAMPLE_PERIOD_ARMED_S if state.armed else SAMPLE_PERIOD_DISARMED_S
        if now - self._last_sample_t < period - 1e-6:
            return None
        if not state.connected or not state.position_known:
            return None
        self._last_sample_t = now
        row = telemetry_sample(self._rel(now), state, autonomy_state)
        self.samples.append(row)
        self._write(self._samples_file, "telemetry.jsonl", row, now)
        return row

    def update(self, now: float, state: VehicleState, autonomy_state: str, controller: str | None, reason: str = "") -> None:
        """Call once per control tick."""
        self._rel(now)
        if autonomy_state != self._last_state:
            entry = {
                "t": self._rel(now),
                "from": self._last_state,
                "to": autonomy_state,
                "controller": controller,
                "reason": reason,
            }
            self.transitions.append(entry)
            self.event(now, "STATE", "%s -> %s" % (self._last_state, autonomy_state), entry)
            self._last_state = autonomy_state
        if state.armed and self._armed_since is None:
            self._armed_since = now
            self.event(now, "ARMED", "vehicle armed")
        elif not state.armed and self._armed_since is not None:
            self.flight_time_s += now - self._armed_since
            self._armed_since = None
            self.event(now, "DISARMED", "vehicle disarmed")
        if state.ekf_t >= 0.0 and state.armed:
            peaks = self.peak_ekf
            peaks["vel"] = max(peaks["vel"], state.ekf_vel_var)
            peaks["pos_horiz"] = max(peaks["pos_horiz"], state.ekf_pos_horiz_var)
            peaks["pos_vert"] = max(peaks["pos_vert"], state.ekf_pos_vert_var)
            peaks["compass"] = max(peaks["compass"], state.ekf_compass_var)
            peaks["terrain"] = max(peaks["terrain"], state.ekf_terrain_var)

    # Summary ------------------------------------------------------------

    def _events_of(self, kind: str) -> list[dict[str, Any]]:
        return [e for e in self.events if e["kind"] == kind]

    def summary_card(self, state: VehicleState, setpoints_sent: int = 0, clamp_count: int = 0) -> dict[str, Any]:
        duration = 0.0 if self._t0 is None else self._last_t - self._t0
        flight = self.flight_time_s
        if self._armed_since is not None:
            flight += self._last_t - self._armed_since
        aborts = self._events_of("HAZARD_ABORT")
        climbs = self._events_of("ABORT_CLIMB_DONE")
        replans = self._events_of("REPLAN_OFFSET")
        slz_touchdowns = self._events_of("TOUCHDOWN")
        src2 = self._events_of("SRC2_ACTIVE")
        locks = self._events_of("HOME_PAD_LOCK")
        gps_touchdowns = self._events_of("GPS_DENIED_TOUCHDOWN")
        orbit_done = self._events_of("ORBIT_COMPLETE")
        last_gps = gps_touchdowns[-1]["data"] if gps_touchdowns else {}
        card = {
            "session": {
                "started_utc": self.started_utc,
                "duration_s": round(duration, 1),
                "flight_time_s": round(flight, 1),
            },
            "state_transitions": {
                "count": len(self.transitions),
                "sequence": [t["to"] for t in self.transitions],
                "log": self.transitions[-60:],
            },
            "slz_landing": {
                "hazard_aborts": len(aborts),
                "abort_triggers": [e["data"].get("trigger") for e in aborts],
                "abort_climb_delta_m": [e["data"].get("climb_delta_m") for e in climbs],
                "replan_offset_m": [e["data"].get("offset_m") for e in replans],
                "touchdowns": len(slz_touchdowns),
            },
            "gps_denied": {
                "gps_kill_switches": len(src2),
                "src2_ack_latency_s": [e["data"].get("ack_latency_s") for e in src2],
                "visual_home_locks": len(locks),
                "dead_reckoning_drift_m": [e["data"].get("drift_m") for e in locks],
                "return_error_ekf_m": last_gps.get("return_error_ekf_m"),
                "return_error_truth_m": last_gps.get("return_error_truth_m"),
                "degraded_flow_events": len(self._events_of("DEGRADED_FLOW")),
                "gps_restored": len(self._events_of("SRC1_ACTIVE")) > 0,
            },
            "orbit": {
                "orbits_completed": len(orbit_done),
                "frames_captured": len(self._events_of("ORBIT_FRAME")),
                "radius_mean_m": [e["data"].get("radius_mean_m") for e in orbit_done],
                "radius_max_error_m": [e["data"].get("radius_max_error_m") for e in orbit_done],
            },
            "battery": {
                "min_voltage_v": round(state.batt_min_voltage, 2),
                "max_sag_v": round(state.batt_max_sag, 2),
                "consumed_mah": round(state.batt_consumed_mah, 0),
            },
            "ekf": {
                "peak_vel_variance": round(self.peak_ekf["vel"], 4),
                "peak_pos_horiz_variance": round(self.peak_ekf["pos_horiz"], 4),
                "peak_pos_vert_variance": round(self.peak_ekf["pos_vert"], 4),
                "peak_compass_variance": round(self.peak_ekf["compass"], 4),
                "peak_terrain_variance": round(self.peak_ekf["terrain"], 4),
                "peak_variance": round(max(self.peak_ekf.values()), 4),
            },
            "safety": {
                "manual_override_count": self.override_count,
                "link_losses": self.link_losses,
                "setpoint_clamps": clamp_count,
                "setpoints_sent": setpoints_sent,
            },
        }
        return card

    def save(self, state: VehicleState, setpoints_sent: int = 0, clamp_count: int = 0) -> Path | None:
        if self.session_dir is None:
            return None
        path = self.session_dir / "summary.json"
        try:
            path.write_text(json.dumps(self.summary_card(state, setpoints_sent, clamp_count), indent=2), encoding="ascii")
        except OSError as exc:  # a full SD card must not stop the control loop or the shutdown
            self.write_errors += 1
            self.last_write_error = "summary.json: %s" % exc
            return None
        return path

    def close(self) -> None:
        if self._events_file is not None:
            self._events_file.close()
            self._events_file = None
        if self._samples_file is not None:
            self._samples_file.close()
            self._samples_file = None
