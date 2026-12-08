"""Real-time vehicle state built from MAVLink telemetry.

The store consumes decoded pymavlink messages and keeps one flat snapshot of
everything the autonomy layer needs. It never sends anything.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Deque

from .config import MTF01P_MAX_RANGE_M, MTF01P_MIN_RANGE_M
from .geometry import ne_from_latlon

COPTER_MODES: dict[int, str] = {
    0: "STABILIZE",
    1: "ACRO",
    2: "ALT_HOLD",
    3: "AUTO",
    4: "GUIDED",
    5: "LOITER",
    6: "RTL",
    7: "CIRCLE",
    9: "LAND",
    11: "DRIFT",
    13: "SPORT",
    14: "FLIP",
    15: "AUTOTUNE",
    16: "POSHOLD",
    17: "BRAKE",
    18: "THROW",
    19: "AVOID_ADSB",
    20: "GUIDED_NOGPS",
    21: "SMART_RTL",
    22: "FLOWHOLD",
    23: "FOLLOW",
    24: "ZIGZAG",
    25: "SYSTEMID",
    26: "AUTOROTATE",
    27: "AUTO_RTL",
    28: "TURTLE",
}
MODE_NUMBERS: dict[str, int] = {name: number for number, name in COPTER_MODES.items()}

# EKF_STATUS_REPORT flag bits.
EKF_ATTITUDE = 1
EKF_VELOCITY_HORIZ = 2
EKF_VELOCITY_VERT = 4
EKF_POS_HORIZ_REL = 8
EKF_POS_HORIZ_ABS = 16
EKF_POS_VERT_ABS = 32
EKF_POS_VERT_AGL = 64
EKF_CONST_POS_MODE = 128
EKF_PRED_POS_HORIZ_REL = 256
EKF_PRED_POS_HORIZ_ABS = 512
EKF_UNINITIALIZED = 1024

MAV_MODE_FLAG_SAFETY_ARMED = 128
MAV_AUTOPILOT_INVALID = 8
MAV_SENSOR_ROTATION_PITCH_270 = 25
MAV_CMD_SET_EKF_SOURCE_SET = 42007
MAV_RESULT_ACCEPTED = 0

# Resting-voltage estimate decay used for sag tracking, in volts per second.
REST_VOLTAGE_DECAY_V_S = 0.005


@dataclass
class VehicleState:
    # Link
    connected: bool = False
    last_heartbeat_t: float = -1.0
    system_status: int = 0
    # Flight mode
    mode: str = "UNKNOWN"
    custom_mode: int = -1
    armed: bool = False
    # EKF3
    ekf_flags: int = 0
    ekf_vel_var: float = 0.0
    ekf_pos_horiz_var: float = 0.0
    ekf_pos_vert_var: float = 0.0
    ekf_compass_var: float = 0.0
    ekf_terrain_var: float = 0.0
    ekf_t: float = -1.0
    ekf_source_set: int = 1
    ekf_source_confirmed: bool = False
    # GPS
    gps_fix_type: int = 0
    gps_sats: int = 0
    gps_hdop: float = 99.99
    gps_t: float = -1.0
    # MTF-01P rangefinder
    range_m: float = 0.0
    range_min_m: float = MTF01P_MIN_RANGE_M
    range_max_m: float = MTF01P_MAX_RANGE_M
    range_quality: int | None = None
    range_t: float = -1.0
    # MTF-01P optical flow
    flow_quality: int = 0
    flow_comp_x_ms: float = 0.0
    flow_comp_y_ms: float = 0.0
    flow_rate_x: float = 0.0
    flow_rate_y: float = 0.0
    flow_t: float = -1.0
    # Local NED position and velocity from the EKF
    north: float = 0.0
    east: float = 0.0
    down: float = 0.0
    vn: float = 0.0
    ve: float = 0.0
    vd: float = 0.0
    local_t: float = -1.0
    # Attitude
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    attitude_t: float = -1.0
    # Battery
    batt_voltage: float = 0.0
    batt_current: float = 0.0
    batt_remaining_pct: int = -1
    batt_consumed_mah: float = 0.0
    batt_rest_voltage: float = 0.0
    batt_sag: float = 0.0
    batt_max_sag: float = 0.0
    batt_min_voltage: float = 0.0
    batt_t: float = -1.0
    # Home and EKF origin
    home_known: bool = False
    home_lat: float = 0.0
    home_lon: float = 0.0
    home_alt_m: float = 0.0
    origin_known: bool = False
    origin_lat: float = 0.0
    origin_lon: float = 0.0
    origin_alt_m: float = 0.0
    home_north: float = 0.0
    home_east: float = 0.0
    home_down: float = 0.0
    # Simulator ground truth (SIM_STATE). Absent on hardware.
    truth_known: bool = False
    truth_north: float = 0.0
    truth_east: float = 0.0
    truth_alt_m: float = 0.0
    truth_roll: float = 0.0
    truth_pitch: float = 0.0
    truth_yaw: float = 0.0
    truth_t: float = -1.0
    world_origin_known: bool = False
    world_origin_lat: float = 0.0
    world_origin_lon: float = 0.0
    world_origin_alt_m: float = 0.0
    statustext: Deque[tuple[float, int, str]] = field(default_factory=lambda: deque(maxlen=60))

    # Derived quantities -------------------------------------------------

    def heartbeat_age(self, now: float) -> float:
        if self.last_heartbeat_t < 0.0:
            return math.inf
        return max(0.0, now - self.last_heartbeat_t)

    @property
    def range_valid(self) -> bool:
        return self.range_t >= 0.0 and self.range_min_m <= self.range_m <= self.range_max_m

    @property
    def alt_rel_home_m(self) -> float:
        """Height above the home point from the EKF, positive up."""
        return -(self.down - self.home_down)

    @property
    def agl_m(self) -> float:
        """Height above ground: tilt-corrected rangefinder, else EKF height."""
        if self.range_valid:
            return self.range_m * math.cos(self.roll) * math.cos(self.pitch)
        return self.alt_rel_home_m

    @property
    def dist_home_m(self) -> float:
        return math.hypot(self.north - self.home_north, self.east - self.home_east)

    @property
    def ground_speed_ms(self) -> float:
        return math.hypot(self.vn, self.ve)

    @property
    def ekf_pos_abs(self) -> bool:
        return bool(self.ekf_flags & EKF_POS_HORIZ_ABS)

    @property
    def ekf_pos_rel(self) -> bool:
        return bool(self.ekf_flags & EKF_POS_HORIZ_REL)

    @property
    def ekf_has_position(self) -> bool:
        if self.ekf_flags & EKF_CONST_POS_MODE:
            return False
        return self.ekf_pos_abs or self.ekf_pos_rel

    @property
    def ekf_max_variance(self) -> float:
        return max(self.ekf_vel_var, self.ekf_pos_horiz_var, self.ekf_pos_vert_var, self.ekf_compass_var)

    @property
    def ekf_healthy(self) -> bool:
        attitude_ok = bool(self.ekf_flags & EKF_ATTITUDE)
        return attitude_ok and self.ekf_has_position and self.ekf_max_variance < 1.0

    @property
    def gps_ok(self) -> bool:
        return self.gps_fix_type >= 3

    @property
    def nav_source(self) -> str:
        if self.ekf_source_set == 2:
            return "OPTFLOW + LIDAR [EK3_SRC2]"
        return "GPS M10 [EK3_SRC1]"

    def to_dict(self, now: float) -> dict[str, Any]:
        age = self.heartbeat_age(now)
        return {
            "connected": self.connected,
            "heartbeat_age_s": None if math.isinf(age) else round(age, 2),
            "mode": self.mode,
            "armed": self.armed,
            "ekf": {
                "flags": self.ekf_flags,
                "healthy": self.ekf_healthy,
                "pos_abs": self.ekf_pos_abs,
                "pos_rel": self.ekf_pos_rel,
                "vel_var": round(self.ekf_vel_var, 4),
                "pos_horiz_var": round(self.ekf_pos_horiz_var, 4),
                "pos_vert_var": round(self.ekf_pos_vert_var, 4),
                "compass_var": round(self.ekf_compass_var, 4),
                "terrain_var": round(self.ekf_terrain_var, 4),
                "source_set": self.ekf_source_set,
                "source_confirmed": self.ekf_source_confirmed,
                "nav_source": self.nav_source,
            },
            "gps": {
                "fix_type": self.gps_fix_type,
                "sats": self.gps_sats,
                "hdop": round(self.gps_hdop, 2),
            },
            "rangefinder": {
                "range_m": round(self.range_m, 3),
                "valid": self.range_valid,
                "quality": self.range_quality,
                "max_m": self.range_max_m,
            },
            "flow": {
                "quality": self.flow_quality,
                "rate_x": round(self.flow_rate_x, 4),
                "rate_y": round(self.flow_rate_y, 4),
                "comp_x_ms": round(self.flow_comp_x_ms, 3),
                "comp_y_ms": round(self.flow_comp_y_ms, 3),
            },
            "local": {
                "north": round(self.north, 3),
                "east": round(self.east, 3),
                "down": round(self.down, 3),
                "vn": round(self.vn, 3),
                "ve": round(self.ve, 3),
                "vd": round(self.vd, 3),
            },
            "attitude": {
                "roll": round(self.roll, 4),
                "pitch": round(self.pitch, 4),
                "yaw": round(self.yaw, 4),
            },
            "battery": {
                "voltage": round(self.batt_voltage, 2),
                "current": round(self.batt_current, 2),
                "remaining_pct": self.batt_remaining_pct,
                "consumed_mah": round(self.batt_consumed_mah, 1),
                "sag": round(self.batt_sag, 2),
                "max_sag": round(self.batt_max_sag, 2),
                "min_voltage": round(self.batt_min_voltage, 2),
            },
            "home": {
                "known": self.home_known,
                "north": round(self.home_north, 3),
                "east": round(self.home_east, 3),
                "dist_m": round(self.dist_home_m, 2),
            },
            "agl_m": round(self.agl_m, 3),
            "alt_rel_home_m": round(self.alt_rel_home_m, 3),
            "truth": (
                {
                    "north": round(self.truth_north, 3),
                    "east": round(self.truth_east, 3),
                    "alt_m": round(self.truth_alt_m, 3),
                }
                if self.truth_known
                else None
            ),
        }


class TelemetryStore:
    """Feeds decoded MAVLink messages into a VehicleState."""

    def __init__(self) -> None:
        self.state = VehicleState()
        self.pending_ekf_source: int | None = None
        self.message_counts: dict[str, int] = {}
        self._last_batt_update_t: float | None = None

    def expect_ekf_source(self, source_set: int) -> None:
        """Record a source-set request so its COMMAND_ACK can be matched."""
        self.pending_ekf_source = source_set

    def handle(self, msg: Any, now: float) -> str:
        kind = msg.get_type()
        self.message_counts[kind] = self.message_counts.get(kind, 0) + 1
        handler = getattr(self, "_on_" + kind.lower(), None)
        if handler is not None:
            handler(msg, now)
        return kind

    # Message handlers ---------------------------------------------------

    def _on_heartbeat(self, msg: Any, now: float) -> None:
        # Only the autopilot heartbeat feeds the watchdog. Ground stations and
        # other companions on a routed link are ignored.
        if getattr(msg, "autopilot", MAV_AUTOPILOT_INVALID) == MAV_AUTOPILOT_INVALID:
            return
        s = self.state
        s.connected = True
        s.last_heartbeat_t = now
        s.custom_mode = int(msg.custom_mode)
        s.mode = COPTER_MODES.get(s.custom_mode, "MODE_%d" % s.custom_mode)
        s.armed = bool(msg.base_mode & MAV_MODE_FLAG_SAFETY_ARMED)
        s.system_status = int(msg.system_status)

    def _on_ekf_status_report(self, msg: Any, now: float) -> None:
        s = self.state
        s.ekf_flags = int(msg.flags)
        s.ekf_vel_var = float(msg.velocity_variance)
        s.ekf_pos_horiz_var = float(msg.pos_horiz_variance)
        s.ekf_pos_vert_var = float(msg.pos_vert_variance)
        s.ekf_compass_var = float(msg.compass_variance)
        s.ekf_terrain_var = float(msg.terrain_alt_variance)
        s.ekf_t = now

    def _on_gps_raw_int(self, msg: Any, now: float) -> None:
        s = self.state
        s.gps_fix_type = int(msg.fix_type)
        sats = int(msg.satellites_visible)
        s.gps_sats = 0 if sats == 255 else sats
        s.gps_hdop = 99.99 if msg.eph == 65535 else msg.eph / 100.0
        s.gps_t = now

    def _on_distance_sensor(self, msg: Any, now: float) -> None:
        if int(msg.orientation) != MAV_SENSOR_ROTATION_PITCH_270:
            return
        s = self.state
        s.range_m = msg.current_distance / 100.0
        s.range_min_m = msg.min_distance / 100.0
        s.range_max_m = msg.max_distance / 100.0 if msg.max_distance > 0 else MTF01P_MAX_RANGE_M
        quality = int(getattr(msg, "signal_quality", 0) or 0)
        s.range_quality = quality if quality > 0 else None
        s.range_t = now

    def _on_optical_flow(self, msg: Any, now: float) -> None:
        s = self.state
        s.flow_quality = int(msg.quality)
        s.flow_comp_x_ms = float(msg.flow_comp_m_x)
        s.flow_comp_y_ms = float(msg.flow_comp_m_y)
        s.flow_rate_x = float(getattr(msg, "flow_rate_x", 0.0) or 0.0)
        s.flow_rate_y = float(getattr(msg, "flow_rate_y", 0.0) or 0.0)
        s.flow_t = now

    def _on_optical_flow_rad(self, msg: Any, now: float) -> None:
        s = self.state
        s.flow_quality = int(msg.quality)
        dt = msg.integration_time_us * 1e-6
        if dt > 0.0:
            s.flow_rate_x = msg.integrated_x / dt
            s.flow_rate_y = msg.integrated_y / dt
        s.flow_t = now

    def _on_local_position_ned(self, msg: Any, now: float) -> None:
        s = self.state
        s.north, s.east, s.down = float(msg.x), float(msg.y), float(msg.z)
        s.vn, s.ve, s.vd = float(msg.vx), float(msg.vy), float(msg.vz)
        s.local_t = now

    def _on_attitude(self, msg: Any, now: float) -> None:
        s = self.state
        s.roll, s.pitch, s.yaw = float(msg.roll), float(msg.pitch), float(msg.yaw)
        s.attitude_t = now

    def _on_sys_status(self, msg: Any, now: float) -> None:
        voltage = msg.voltage_battery / 1000.0
        current = msg.current_battery / 100.0 if msg.current_battery >= 0 else 0.0
        self.state.batt_remaining_pct = int(msg.battery_remaining)
        self._update_battery(voltage, current, now)

    def _on_battery_status(self, msg: Any, now: float) -> None:
        s = self.state
        if msg.current_consumed >= 0:
            s.batt_consumed_mah = float(msg.current_consumed)
        if s.batt_t < 0.0:
            cells = [v for v in msg.voltages if v not in (0, 65535)]
            if cells:
                current = msg.current_battery / 100.0 if msg.current_battery >= 0 else 0.0
                self._update_battery(sum(cells) / 1000.0, current, now)

    def _update_battery(self, voltage: float, current: float, now: float) -> None:
        s = self.state
        s.batt_voltage = voltage
        s.batt_current = current
        s.batt_t = now
        if voltage < 1.0:
            return
        if self._last_batt_update_t is None:
            s.batt_rest_voltage = voltage
            s.batt_min_voltage = voltage
        else:
            dt = max(0.0, now - self._last_batt_update_t)
            s.batt_rest_voltage = max(voltage, s.batt_rest_voltage - REST_VOLTAGE_DECAY_V_S * dt)
            s.batt_min_voltage = min(s.batt_min_voltage, voltage)
        self._last_batt_update_t = now
        s.batt_sag = max(0.0, s.batt_rest_voltage - voltage)
        s.batt_max_sag = max(s.batt_max_sag, s.batt_sag)

    def _on_home_position(self, msg: Any, now: float) -> None:
        s = self.state
        s.home_known = True
        s.home_lat = msg.latitude * 1e-7
        s.home_lon = msg.longitude * 1e-7
        s.home_alt_m = msg.altitude / 1000.0
        if not s.world_origin_known:
            s.world_origin_known = True
            s.world_origin_lat = s.home_lat
            s.world_origin_lon = s.home_lon
            s.world_origin_alt_m = s.home_alt_m
        self._update_home_local()

    def _on_gps_global_origin(self, msg: Any, now: float) -> None:
        s = self.state
        s.origin_known = True
        s.origin_lat = msg.latitude * 1e-7
        s.origin_lon = msg.longitude * 1e-7
        s.origin_alt_m = msg.altitude / 1000.0
        self._update_home_local()

    def _update_home_local(self) -> None:
        s = self.state
        if not (s.home_known and s.origin_known):
            return
        s.home_north, s.home_east = ne_from_latlon(s.home_lat, s.home_lon, s.origin_lat, s.origin_lon)
        s.home_down = -(s.home_alt_m - s.origin_alt_m)

    def _on_sim_state(self, msg: Any, now: float) -> None:
        s = self.state
        if not s.world_origin_known:
            return
        lat_int = int(getattr(msg, "lat_int", 0) or 0)
        lon_int = int(getattr(msg, "lon_int", 0) or 0)
        lat = lat_int * 1e-7 if lat_int else float(msg.lat)
        lon = lon_int * 1e-7 if lon_int else float(msg.lon)
        s.truth_north, s.truth_east = ne_from_latlon(lat, lon, s.world_origin_lat, s.world_origin_lon)
        s.truth_alt_m = float(msg.alt) - s.world_origin_alt_m
        s.truth_roll, s.truth_pitch, s.truth_yaw = float(msg.roll), float(msg.pitch), float(msg.yaw)
        s.truth_known = True
        s.truth_t = now

    def _on_statustext(self, msg: Any, now: float) -> None:
        text = msg.text if isinstance(msg.text, str) else bytes(msg.text).decode("ascii", "replace")
        self.state.statustext.append((now, int(msg.severity), text.rstrip("\x00")))

    def _on_command_ack(self, msg: Any, now: float) -> None:
        if int(msg.command) != MAV_CMD_SET_EKF_SOURCE_SET or self.pending_ekf_source is None:
            return
        if int(msg.result) == MAV_RESULT_ACCEPTED:
            self.state.ekf_source_set = self.pending_ekf_source
            self.state.ekf_source_confirmed = True
        self.pending_ekf_source = None
