"""Flight session recorder and post-flight summary card."""

from __future__ import annotations

import json
import time
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Deque

from .telemetry import VehicleState


def _jsonable(value: Any) -> Any:
    if isinstance(value, dict):
        return {str(k): _jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, set, frozenset)):
        return [_jsonable(v) for v in value]
    if isinstance(value, float):
        return round(value, 4)
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    if isinstance(value, Path):
        return str(value)
    return str(value)


class FlightRecorder:
    """Collects events, state transitions and running extremes for one session."""

    def __init__(self, session_dir: Path | str | None = None, max_events: int = 2000) -> None:
        self.session_dir = Path(session_dir) if session_dir else None
        self.started_utc = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        self.events: Deque[dict[str, Any]] = deque(maxlen=max_events)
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
        if self.session_dir is not None:
            self.session_dir.mkdir(parents=True, exist_ok=True)
            self._events_file = open(self.session_dir / "events.jsonl", "a", encoding="ascii")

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
        if self._events_file is not None:
            self._events_file.write(json.dumps(record) + "\n")
            self._events_file.flush()
        return record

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
        path.write_text(json.dumps(self.summary_card(state, setpoints_sent, clamp_count), indent=2), encoding="ascii")
        return path

    def close(self) -> None:
        if self._events_file is not None:
            self._events_file.close()
            self._events_file = None
