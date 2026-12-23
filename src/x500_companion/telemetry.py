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
from .geometry import latlon_from_ne, ne_from_latlon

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
MAV_LANDED_STATE_ON_GROUND = 1

# MISSION_CURRENT.mission_state values (MISSION_STATE enum).
MISSION_STATES: dict[int, str] = {
    0: "UNKNOWN",
    1: "NO_MISSION",
    2: "NOT_STARTED",
    3: "ACTIVE",
    4: "PAUSED",
    5: "COMPLETE",
}

RC_CHANNEL_COUNT = 8
TRAIL_MAX_POINTS = 600
TRAIL_MIN_STEP_M = 0.5
TRAIL_MAX_INTERVAL_S = 2.0
STATUSTEXT_MAX = 200

# A rangefinder or optical flow report older than this is not a measurement of
# where the vehicle is now. Both streams run at 10 Hz or more.
SENSOR_TIMEOUT_S = 1.0
# Slower streams get longer: GPS and RC input at 5 Hz, battery and landed state at 2 Hz.
REPORT_TIMEOUT_S = 3.0

# Resting-voltage estimate decay used for sag tracking, in volts per second.
REST_VOLTAGE_DECAY_V_S = 0.005


@dataclass
class VehicleState:
    # Link
    connected: bool = False
    last_heartbeat_t: float = -1.0
    system_status: int = 0
    # The autopilot's own landing detector (EXTENDED_SYS_STATE, MAV_LANDED_STATE).
    landed_state: int = 0
    landed_t: float = -1.0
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
    # Time of the last accepted LOCAL_POSITION_NED. The heartbeat does not
    # refresh it, so a position stream that stops or turns non-finite ages.
    local_t: float = -1.0
    # True when the latest LOCAL_POSITION_NED was rejected as NaN or infinite.
    # The last finite numbers stay for display, but they are not trusted
    # (safety.position_valid) until a finite report arrives.
    local_nonfinite: bool = False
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
    statustext: Deque[tuple[float, int, str]] = field(default_factory=lambda: deque(maxlen=STATUSTEXT_MAX))
    # Global position (GLOBAL_POSITION_INT)
    global_lat: float = 0.0
    global_lon: float = 0.0
    global_alt_msl_m: float = 0.0
    global_alt_rel_m: float = 0.0
    global_hdg_deg: float | None = None
    global_t: float = -1.0
    # Raw GPS position (GPS_RAW_INT), used when no fused position is reported
    gps_lat: float = 0.0
    gps_lon: float = 0.0
    gps_alt_msl_m: float = 0.0
    # VFR_HUD
    hud_airspeed_ms: float = 0.0
    hud_groundspeed_ms: float = 0.0
    hud_heading_deg: float = 0.0
    hud_climb_ms: float = 0.0
    hud_throttle_pct: int = 0
    hud_t: float = -1.0
    # RC input (RC_CHANNELS), PWM in microseconds
    rc_channels: list[int] = field(default_factory=lambda: [0] * RC_CHANNEL_COUNT)
    rc_chancount: int = 0
    rc_rssi: int = 255
    rc_t: float = -1.0
    # Mission progress (MISSION_CURRENT, MISSION_ITEM_REACHED)
    mission_seq: int = -1
    mission_total: int = -1
    mission_state_id: int = 0
    mission_reached_seq: int = -1
    # Every MISSION_ITEM_REACHED in order, so two reports between two control
    # ticks, or the same item reached again after a restart, are both seen.
    # ArduCopter reports DO items too: a navigation item that is followed by a
    # DO item is reported with the sequence number of that DO item.
    mission_reached_count: int = 0
    mission_reached_log: Deque[int] = field(default_factory=lambda: deque(maxlen=64))
    mission_t: float = -1.0
    # Vibration (VIBRATION), m/s/s
    vib_x: float = 0.0
    vib_y: float = 0.0
    vib_z: float = 0.0
    vib_clipping: int = 0
    vib_t: float = -1.0
    # Breadcrumb trail: [lat, lon, alt_rel_m, t]
    trail: Deque[tuple[float, float, float, float]] = field(default_factory=lambda: deque(maxlen=TRAIL_MAX_POINTS))

    # Set by age_sensors(): the last report is too old to be used
    range_stale: bool = False
    flow_stale: bool = False
    ekf_stale: bool = False

    # Derived quantities -------------------------------------------------

    def heartbeat_age(self, now: float) -> float:
        if self.last_heartbeat_t < 0.0:
            return math.inf
        return max(0.0, now - self.last_heartbeat_t)

    def position_age(self, now: float) -> float:
        """Age of the last accepted local position, infinite before the first one."""
        if self.local_t < 0.0:
            return math.inf
        return max(0.0, now - self.local_t)

    def age_sensors(self, now: float, max_age_s: float) -> None:
        """Mark range, flow and EKF reports that stopped arriving as stale.

        Their age is kept apart from the heartbeat, like the position age: a
        dead rangefinder stops its own stream and nothing else. This is the
        configured limit. Flight decisions also apply the fixed limits below
        (range_fresh, flow_fresh), so the shorter of the two counts.
        """
        self.range_stale = self.range_t >= 0.0 and now - self.range_t > max_age_s
        self.flow_stale = self.flow_t >= 0.0 and now - self.flow_t > max_age_s
        self.ekf_stale = self.ekf_t >= 0.0 and now - self.ekf_t > max_age_s

    def range_fresh(self, now: float) -> bool:
        """True when the last rangefinder report is in its window and recent."""
        return self.range_valid and self.range_recent(now)

    def range_recent(self, now: float) -> bool:
        """True when the rangefinder reports, in its window or not."""
        return self.range_t >= 0.0 and now - self.range_t <= SENSOR_TIMEOUT_S

    def attitude_fresh(self, now: float) -> bool:
        """True when the attitude is recent enough to project the camera onto the ground."""
        return self.attitude_t >= 0.0 and now - self.attitude_t <= SENSOR_TIMEOUT_S

    def flow_fresh(self, now: float) -> bool:
        return self.flow_t >= 0.0 and not self.flow_stale and now - self.flow_t <= SENSOR_TIMEOUT_S

    def gps_fresh(self, now: float) -> bool:
        return self.gps_t >= 0.0 and now - self.gps_t <= REPORT_TIMEOUT_S

    def gps_usable(self, now: float) -> bool:
        """True when a recent GPS report shows a 3D fix. A silent GPS keeps its last fix."""
        return self.gps_ok and self.gps_fresh(now)

    def battery_fresh(self, now: float) -> bool:
        return self.batt_t >= 0.0 and now - self.batt_t <= REPORT_TIMEOUT_S

    def reported_on_ground(self, now: float) -> bool:
        """True when a recent report of the autopilot's landing detector says landed."""
        fresh = self.landed_t >= 0.0 and now - self.landed_t <= REPORT_TIMEOUT_S
        return fresh and self.landed_state == MAV_LANDED_STATE_ON_GROUND

    def rc_fresh(self, now: float) -> bool:
        return self.rc_t >= 0.0 and self.rc_chancount > 0 and now - self.rc_t <= REPORT_TIMEOUT_S

    @property
    def range_valid(self) -> bool:
        return self.range_t >= 0.0 and not self.range_stale and self.range_min_m <= self.range_m <= self.range_max_m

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

    # Global position and flight instruments -----------------------------

    @property
    def position_known(self) -> bool:
        """True when a latitude and longitude for the vehicle is available."""
        if self.global_t >= 0.0 and (self.global_lat != 0.0 or self.global_lon != 0.0):
            return True
        if self.origin_known and self.local_t >= 0.0:
            return True
        return self.gps_t >= 0.0 and self.gps_ok

    @property
    def latlon(self) -> tuple[float, float]:
        """Best latitude and longitude: fused global, else local NED on the EKF origin, else raw GPS."""
        if self.global_t >= 0.0 and (self.global_lat != 0.0 or self.global_lon != 0.0):
            return self.global_lat, self.global_lon
        if self.origin_known and self.local_t >= 0.0:
            return latlon_from_ne(self.north, self.east, self.origin_lat, self.origin_lon)
        return self.gps_lat, self.gps_lon

    @property
    def alt_msl_m(self) -> float:
        if self.global_t >= 0.0:
            return self.global_alt_msl_m
        if self.home_known:
            return self.home_alt_m + self.alt_rel_home_m
        return self.gps_alt_msl_m

    @property
    def heading_deg(self) -> float:
        """Compass heading in degrees, 0 to 360."""
        if self.hud_t >= 0.0 and self.attitude_t < 0.0:
            return self.hud_heading_deg % 360.0
        return math.degrees(self.yaw) % 360.0

    @property
    def groundspeed_ms(self) -> float:
        if self.local_t >= 0.0:
            return self.ground_speed_ms
        return self.hud_groundspeed_ms

    @property
    def climb_rate_ms(self) -> float:
        """Vertical speed, positive up."""
        if self.local_t >= 0.0:
            return -self.vd
        return self.hud_climb_ms

    @property
    def vib_rms(self) -> float:
        """Root mean square of the three VIBRATION axes, m/s/s."""
        return math.sqrt((self.vib_x * self.vib_x + self.vib_y * self.vib_y + self.vib_z * self.vib_z) / 3.0)

    @property
    def mission_state(self) -> str:
        return MISSION_STATES.get(self.mission_state_id, "UNKNOWN")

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
                "valid": self.range_fresh(now),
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
                "lat": round(self.home_lat, 7),
                "lon": round(self.home_lon, 7),
                "alt_m": round(self.home_alt_m, 2),
            },
            "agl_m": round(self.agl_m, 3),
            "alt_rel_home_m": round(self.alt_rel_home_m, 3),
            # Flat v2 fields for the primary flight display and the map.
            "roll_deg": round(math.degrees(self.roll), 2),
            "pitch_deg": round(math.degrees(self.pitch), 2),
            "yaw_deg": round(math.degrees(self.yaw), 2),
            "heading_deg": round(self.heading_deg, 1),
            "groundspeed_ms": round(self.groundspeed_ms, 2),
            "airspeed_ms": round(self.hud_airspeed_ms, 2),
            "climb_rate_ms": round(self.climb_rate_ms, 2),
            "throttle_pct": self.hud_throttle_pct,
            "alt_rel_m": round(self.alt_rel_home_m, 2),
            "alt_msl_m": round(self.alt_msl_m, 2),
            "position_known": self.position_known,
            "lat": round(self.latlon[0], 7),
            "lon": round(self.latlon[1], 7),
            "gps_sats": self.gps_sats,
            "gps_hdop": round(self.gps_hdop, 2),
            "gps_fix_type": self.gps_fix_type,
            "home_lat": round(self.home_lat, 7),
            "home_lon": round(self.home_lon, 7),
            "home_alt_m": round(self.home_alt_m, 2),
            "rc_channels": list(self.rc_channels[:RC_CHANNEL_COUNT]),
            "rc_rssi": self.rc_rssi,
            "rc_valid": self.rc_fresh(now),
            "vibration": {
                "x": round(self.vib_x, 3),
                "y": round(self.vib_y, 3),
                "z": round(self.vib_z, 3),
                "rms": round(self.vib_rms, 3),
                "clipping": self.vib_clipping,
            },
            "mission_current_seq": self.mission_seq,
            "mission_count": self.mission_total,
            "mission_state": self.mission_state,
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


def _finite(*values: Any) -> bool:
    try:
        return all(math.isfinite(float(v)) for v in values)
    except (TypeError, ValueError):
        return False


class TelemetryStore:
    """Feeds decoded MAVLink messages into a VehicleState.

    Messages with a non-finite (NaN or infinite) value in a field that feeds
    the state are dropped and counted in nonfinite_dropped. A NaN position
    would otherwise pass the geofence and ceiling comparisons. A dropped
    position also marks the stored one untrusted (local_nonfinite), and the
    envelope ages it by local_t, so the last finite fix is never trusted
    while the reports that should replace it are being thrown away.
    """

    def __init__(self) -> None:
        self.state = VehicleState()
        self.pending_ekf_source: int | None = None
        self.message_counts: dict[str, int] = {}
        self.nonfinite_dropped: dict[str, int] = {}
        self._last_batt_update_t: float | None = None
        # When SYS_STATUS last carried a voltage. It wins over BATTERY_STATUS while it does.
        self._sys_voltage_t: float | None = None

    def _reject_nonfinite(self, msg: Any, *values: Any) -> bool:
        """True (and counted) when one of the values is not a finite number."""
        if _finite(*values):
            return False
        kind = msg.get_type()
        self.nonfinite_dropped[kind] = self.nonfinite_dropped.get(kind, 0) + 1
        return True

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

    def _on_extended_sys_state(self, msg: Any, now: float) -> None:
        self.state.landed_state = int(msg.landed_state)
        self.state.landed_t = now

    def _on_ekf_status_report(self, msg: Any, now: float) -> None:
        if self._reject_nonfinite(
            msg, msg.velocity_variance, msg.pos_horiz_variance, msg.pos_vert_variance, msg.compass_variance, msg.terrain_alt_variance
        ):
            return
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
        s.gps_lat = msg.lat * 1e-7
        s.gps_lon = msg.lon * 1e-7
        s.gps_alt_msl_m = msg.alt / 1000.0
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
        if self._reject_nonfinite(msg, msg.flow_comp_m_x, msg.flow_comp_m_y):
            return
        s = self.state
        s.flow_quality = int(msg.quality)
        s.flow_comp_x_ms = float(msg.flow_comp_m_x)
        s.flow_comp_y_ms = float(msg.flow_comp_m_y)
        rate_x = float(getattr(msg, "flow_rate_x", 0.0) or 0.0)
        rate_y = float(getattr(msg, "flow_rate_y", 0.0) or 0.0)
        # The rate fields are an extension that may be unset: keep them finite.
        s.flow_rate_x = rate_x if math.isfinite(rate_x) else 0.0
        s.flow_rate_y = rate_y if math.isfinite(rate_y) else 0.0
        s.flow_t = now

    def _on_optical_flow_rad(self, msg: Any, now: float) -> None:
        if self._reject_nonfinite(msg, msg.integrated_x, msg.integrated_y):
            return
        s = self.state
        s.flow_quality = int(msg.quality)
        dt = msg.integration_time_us * 1e-6
        if dt > 0.0:
            s.flow_rate_x = msg.integrated_x / dt
            s.flow_rate_y = msg.integrated_y / dt
        s.flow_t = now

    def _on_local_position_ned(self, msg: Any, now: float) -> None:
        s = self.state
        if self._reject_nonfinite(msg, msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz):
            # The vehicle has moved on from the stored fix: stop trusting it.
            s.local_nonfinite = True
            return
        s.local_nonfinite = False
        s.north, s.east, s.down = float(msg.x), float(msg.y), float(msg.z)
        s.vn, s.ve, s.vd = float(msg.vx), float(msg.vy), float(msg.vz)
        s.local_t = now
        if s.global_t < 0.0:
            # No fused global position on this link: build the trail from local NED.
            self._update_trail(now)

    def _on_attitude(self, msg: Any, now: float) -> None:
        if self._reject_nonfinite(msg, msg.roll, msg.pitch, msg.yaw):
            return
        s = self.state
        s.roll, s.pitch, s.yaw = float(msg.roll), float(msg.pitch), float(msg.yaw)
        s.attitude_t = now

    def _on_global_position_int(self, msg: Any, now: float) -> None:
        s = self.state
        s.global_lat = msg.lat * 1e-7
        s.global_lon = msg.lon * 1e-7
        s.global_alt_msl_m = msg.alt / 1000.0
        s.global_alt_rel_m = msg.relative_alt / 1000.0
        s.global_hdg_deg = None if int(msg.hdg) == 65535 else msg.hdg / 100.0
        s.global_t = now
        self._update_trail(now)

    def _on_vfr_hud(self, msg: Any, now: float) -> None:
        if self._reject_nonfinite(msg, msg.airspeed, msg.groundspeed, msg.heading, msg.climb):
            return
        s = self.state
        s.hud_airspeed_ms = float(msg.airspeed)
        s.hud_groundspeed_ms = float(msg.groundspeed)
        s.hud_heading_deg = float(msg.heading)
        s.hud_climb_ms = float(msg.climb)
        s.hud_throttle_pct = int(msg.throttle)
        s.hud_t = now

    def _on_rc_channels(self, msg: Any, now: float) -> None:
        s = self.state
        s.rc_channels = [int(getattr(msg, "chan%d_raw" % i)) for i in range(1, RC_CHANNEL_COUNT + 1)]
        s.rc_chancount = int(msg.chancount)
        s.rc_rssi = int(msg.rssi)
        s.rc_t = now

    def _on_mission_current(self, msg: Any, now: float) -> None:
        s = self.state
        s.mission_seq = int(msg.seq)
        total = int(getattr(msg, "total", 0) or 0)
        # 65535 means "not supported by this autopilot" in the extension field.
        s.mission_total = -1 if total == 65535 else total
        s.mission_state_id = int(getattr(msg, "mission_state", 0) or 0)
        s.mission_t = now

    def _on_mission_item_reached(self, msg: Any, now: float) -> None:
        s = self.state
        s.mission_reached_seq = int(msg.seq)
        s.mission_reached_count += 1
        s.mission_reached_log.append(int(msg.seq))

    def _on_vibration(self, msg: Any, now: float) -> None:
        if self._reject_nonfinite(msg, msg.vibration_x, msg.vibration_y, msg.vibration_z):
            return
        s = self.state
        s.vib_x = float(msg.vibration_x)
        s.vib_y = float(msg.vibration_y)
        s.vib_z = float(msg.vibration_z)
        s.vib_clipping = int(msg.clipping_0) + int(msg.clipping_1) + int(msg.clipping_2)
        s.vib_t = now

    def _update_trail(self, now: float) -> None:
        """Append to the breadcrumb trail when the vehicle has moved or time has passed."""
        s = self.state
        if not s.armed or not s.position_known:
            return
        lat, lon = s.latlon
        # A link that only carries GLOBAL_POSITION_INT has no local height.
        alt = s.global_alt_rel_m if s.local_t < 0.0 and s.global_t >= 0.0 else s.alt_rel_home_m
        if s.trail:
            last = s.trail[-1]
            north, east = ne_from_latlon(lat, lon, last[0], last[1])
            moved = math.hypot(north, east) >= TRAIL_MIN_STEP_M or abs(alt - last[2]) >= TRAIL_MIN_STEP_M
            if not moved and now - last[3] < TRAIL_MAX_INTERVAL_S:
                return
            if not moved:
                # Hovering: refresh the timestamp of the last point instead of stacking points.
                s.trail[-1] = (last[0], last[1], last[2], now)
                return
        s.trail.append((round(lat, 7), round(lon, 7), round(alt, 2), round(now, 2)))

    def _on_sys_status(self, msg: Any, now: float) -> None:
        self.state.batt_remaining_pct = int(msg.battery_remaining)
        if msg.voltage_battery in (0, 65535):
            # No reading (UINT16_MAX is not a 65.5 V pack): BATTERY_STATUS takes over.
            self._sys_voltage_t = None
            return
        self._sys_voltage_t = now
        voltage = msg.voltage_battery / 1000.0
        current = msg.current_battery / 100.0 if msg.current_battery >= 0 else 0.0
        self._update_battery(voltage, current, now)

    def _on_battery_status(self, msg: Any, now: float) -> None:
        s = self.state
        if msg.id != 0:
            return  # another battery monitor, not the flight pack
        if msg.current_consumed >= 0:
            s.batt_consumed_mah = float(msg.current_consumed)
        if self._sys_voltage_t is None or now - self._sys_voltage_t > REPORT_TIMEOUT_S:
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
        if self._reject_nonfinite(msg, lat, lon, msg.alt, msg.roll, msg.pitch, msg.yaw):
            return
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
