"""MAVLink I/O for the companion computer.

Wraps a pymavlink connection. Supported link strings:

    udpin:0.0.0.0:14580          listen for a mavlink-router UDP endpoint
    udpout:127.0.0.1:14580       send to a UDP endpoint
    tcp:127.0.0.1:5760           SITL or a TCP bridge
    serial:/dev/ttyAMA0:921600   direct TELEM2 UART on the Pi 5
    /dev/ttyAMA0                 bare serial device (default 921600 baud)

The client identifies as the vehicle system id with the onboard computer
component id, so it never feeds the autopilot's ground station failsafe.
"""

from __future__ import annotations

import math
import os
import time
from collections import deque
from dataclasses import dataclass
from typing import Any, Callable, Deque

os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402

from .telemetry import MODE_NUMBERS, TelemetryStore, VehicleState  # noqa: E402

mavlink = mavutil.mavlink

DEFAULT_BAUD = 921600
COMPANION_COMPONENT_ID = 191  # MAV_COMP_ID_ONBOARD_COMPUTER

# SET_POSITION_TARGET_LOCAL_NED type mask bits (a set bit means "ignore").
_IGNORE_POS = 0b0000_0000_0111
_IGNORE_VEL = 0b0000_0011_1000
_IGNORE_ACC = 0b0001_1100_0000
_IGNORE_YAW = 0b0100_0000_0000
_IGNORE_YAW_RATE = 0b1000_0000_0000

MASK_POSITION = _IGNORE_VEL | _IGNORE_ACC | _IGNORE_YAW | _IGNORE_YAW_RATE
MASK_POSITION_YAW = _IGNORE_VEL | _IGNORE_ACC | _IGNORE_YAW_RATE
MASK_VELOCITY = _IGNORE_POS | _IGNORE_ACC | _IGNORE_YAW | _IGNORE_YAW_RATE
MASK_VELOCITY_YAW = _IGNORE_POS | _IGNORE_ACC | _IGNORE_YAW_RATE
MASK_POSVEL = _IGNORE_ACC | _IGNORE_YAW | _IGNORE_YAW_RATE
MASK_POSVEL_YAW = _IGNORE_ACC | _IGNORE_YAW_RATE

MISSION_TYPE_MISSION = 0  # MAV_MISSION_TYPE_MISSION

# Telemetry the stack needs, with the rate requested from the autopilot.
STREAM_RATES_HZ: dict[int, float] = {
    mavlink.MAVLINK_MSG_ID_HEARTBEAT: 5.0,
    mavlink.MAVLINK_MSG_ID_ATTITUDE: 20.0,
    mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 20.0,
    mavlink.MAVLINK_MSG_ID_DISTANCE_SENSOR: 10.0,
    mavlink.MAVLINK_MSG_ID_OPTICAL_FLOW: 10.0,
    mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT: 5.0,
    mavlink.MAVLINK_MSG_ID_GPS_RAW_INT: 5.0,
    mavlink.MAVLINK_MSG_ID_SYS_STATUS: 2.0,
    mavlink.MAVLINK_MSG_ID_BATTERY_STATUS: 2.0,
    mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE: 2.0,
    mavlink.MAVLINK_MSG_ID_HOME_POSITION: 1.0,
    mavlink.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN: 1.0,
    # Ground station telemetry for the v2 console: map, flight display, RC and mission progress.
    mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 5.0,
    mavlink.MAVLINK_MSG_ID_VFR_HUD: 5.0,
    mavlink.MAVLINK_MSG_ID_RC_CHANNELS: 5.0,
    mavlink.MAVLINK_MSG_ID_MISSION_CURRENT: 2.0,
    mavlink.MAVLINK_MSG_ID_VIBRATION: 2.0,
}
# Simulator ground truth. Harmless on hardware: the autopilot rejects it.
SIM_STREAM_RATES_HZ: dict[int, float] = {
    mavlink.MAVLINK_MSG_ID_SIM_STATE: 20.0,
}


class LinkError(RuntimeError):
    """Raised when the MAVLink link cannot be opened or stays silent."""


def parse_uri(uri: str) -> tuple[str, int]:
    """Split a link string into a pymavlink device string and a baud rate."""
    uri = uri.strip()
    if not uri:
        raise ValueError("empty MAVLink link string")
    if uri.startswith("serial:"):
        parts = uri.split(":")
        if len(parts) == 2:
            return parts[1], DEFAULT_BAUD
        if len(parts) == 3:
            return parts[1], int(parts[2])
        raise ValueError("serial link must look like serial:<device>:<baud>")
    for prefix in ("udpin:", "udpout:", "udp:", "tcp:", "tcpin:"):
        if uri.startswith(prefix):
            body = uri[len(prefix):]
            host, sep, port = body.rpartition(":")
            if not sep or not host or not port.isdigit():
                raise ValueError("network link must look like %s<host>:<port>" % prefix)
            return uri, DEFAULT_BAUD
    if uri.startswith("/dev/") or uri.upper().startswith("COM"):
        return uri, DEFAULT_BAUD
    raise ValueError("unsupported MAVLink link string: %r" % uri)


@dataclass(frozen=True)
class SentSetpoint:
    t: float
    kind: str
    north: float
    east: float
    down: float
    vn: float
    ve: float
    vd: float
    yaw: float | None


class MavlinkClient:
    """Thin, explicit MAVLink interface used by the orchestrator."""

    def __init__(
        self,
        uri: str = "",
        *,
        source_system: int = 1,
        source_component: int = COMPANION_COMPONENT_ID,
        connection: Any | None = None,
        telemetry: TelemetryStore | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.uri = uri
        self.source_system = source_system
        self.source_component = source_component
        self.telemetry = telemetry or TelemetryStore()
        self.clock = clock
        self._conn = connection
        self.target_system = 1
        self.target_component = 1
        # Other components of the vehicle system whose messages are accepted
        # (an onboard rangefinder or gimbal that talks MAVLink itself, for
        # example). Everything else on a routed link is dropped in poll().
        self.extra_components: frozenset[int] = frozenset()
        self.foreign_messages_dropped = 0
        self.params: dict[str, float] = {}
        self.acks: Deque[tuple[float, int, int]] = deque(maxlen=100)
        self.setpoints_sent = 0
        self.last_setpoint_t = -1.0
        self.setpoint_log: Deque[SentSetpoint] = deque(maxlen=400)
        self.commands_sent = 0
        self.global_setpoints_sent = 0
        # Protocol handlers (mission, parameters) see every decoded message.
        self.listeners: list[Callable[[Any, float], None]] = []

    # Connection ---------------------------------------------------------

    @property
    def state(self) -> VehicleState:
        return self.telemetry.state

    @property
    def connection(self) -> Any:
        if self._conn is None:
            raise LinkError("MAVLink link is not open")
        return self._conn

    def connect(self, timeout_s: float = 30.0) -> None:
        """Open the link and wait for an autopilot heartbeat."""
        if self._conn is None:
            device, baud = parse_uri(self.uri)
            self._conn = mavutil.mavlink_connection(
                device,
                baud=baud,
                source_system=self.source_system,
                source_component=self.source_component,
                autoreconnect=True,
            )
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.send_heartbeat()
            msg = self._conn.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if msg is None or msg.autopilot == mavlink.MAV_AUTOPILOT_INVALID:
                continue
            self.target_system = msg.get_srcSystem()
            self.target_component = msg.get_srcComponent()
            self.telemetry.handle(msg, self.clock())
            return
        raise LinkError("no autopilot heartbeat on %s within %.0f s" % (self.uri or "link", timeout_s))

    def close(self) -> None:
        if self._conn is not None:
            self._conn.close()
            self._conn = None

    def from_vehicle(self, msg: Any) -> bool:
        """True when a message comes from the vehicle this client is connected to.

        Only the autopilot that connect() chose (target_system and
        target_component), plus any extra_components of the same system, may
        feed telemetry. A second vehicle, a ground station or a spoofed frame
        on the routed link must not move the mode, the armed state or the
        heartbeat watchdog.
        """
        try:
            system = int(msg.get_srcSystem())
            component = int(msg.get_srcComponent())
        except (AttributeError, TypeError, ValueError):
            return False
        return system == self.target_system and (
            component == self.target_component or component in self.extra_components
        )

    def poll(self, max_messages: int = 800) -> list[Any]:
        """Drain pending messages from the vehicle into the telemetry store without blocking."""
        out: list[Any] = []
        now = self.clock()
        for _ in range(max_messages):
            msg = self.connection.recv_match(blocking=False)
            if msg is None:
                break
            kind = msg.get_type()
            if kind == "BAD_DATA":
                continue
            if not self.from_vehicle(msg):
                self.foreign_messages_dropped += 1
                continue
            self.telemetry.handle(msg, now)
            if kind == "COMMAND_ACK":
                self.acks.append((now, int(msg.command), int(msg.result)))
            elif kind == "PARAM_VALUE":
                name = msg.param_id if isinstance(msg.param_id, str) else msg.param_id.decode("ascii", "ignore")
                self.params[name.rstrip("\x00")] = float(msg.param_value)
            for listener in self.listeners:
                listener(msg, now)
            out.append(msg)
        return out

    # Telemetry requests -------------------------------------------------

    def set_message_interval(self, message_id: int, rate_hz: float) -> None:
        interval_us = -1.0 if rate_hz <= 0 else 1e6 / rate_hz
        self._command_long(mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, message_id, interval_us)

    def request_streams(self, include_sim: bool = True) -> None:
        rates = dict(STREAM_RATES_HZ)
        if include_sim:
            rates.update(SIM_STREAM_RATES_HZ)
        for message_id, rate in rates.items():
            self.set_message_interval(message_id, rate)

    def request_message(self, message_id: int) -> None:
        self._command_long(mavlink.MAV_CMD_REQUEST_MESSAGE, message_id)

    def send_heartbeat(self) -> None:
        self.connection.mav.heartbeat_send(
            mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
            mavlink.MAV_AUTOPILOT_INVALID,
            0,
            0,
            mavlink.MAV_STATE_ACTIVE,
        )

    # GUIDED setpoints ---------------------------------------------------

    def send_position_target(self, north: float, east: float, down: float, yaw: float | None = None) -> None:
        mask = MASK_POSITION if yaw is None else MASK_POSITION_YAW
        self._send_target("position", mask, north, east, down, 0.0, 0.0, 0.0, yaw)

    def send_velocity_target(self, vn: float, ve: float, vd: float, yaw: float | None = None) -> None:
        mask = MASK_VELOCITY if yaw is None else MASK_VELOCITY_YAW
        self._send_target("velocity", mask, 0.0, 0.0, 0.0, vn, ve, vd, yaw)

    def send_posvel_target(
        self,
        north: float,
        east: float,
        down: float,
        vn: float,
        ve: float,
        vd: float,
        yaw: float | None = None,
    ) -> None:
        mask = MASK_POSVEL if yaw is None else MASK_POSVEL_YAW
        self._send_target("posvel", mask, north, east, down, vn, ve, vd, yaw)

    def _send_target(
        self,
        kind: str,
        mask: int,
        north: float,
        east: float,
        down: float,
        vn: float,
        ve: float,
        vd: float,
        yaw: float | None,
    ) -> None:
        # Backstop behind SafetyEnvelope.filter_setpoint: a NaN or infinite
        # target never reaches the autopilot.
        values = [north, east, down, vn, ve, vd] + ([] if yaw is None else [yaw])
        if not all(math.isfinite(v) for v in values):
            raise ValueError("refusing to send a non-finite %s setpoint" % kind)
        now = self.clock()
        self.connection.mav.set_position_target_local_ned_send(
            int(now * 1000.0) & 0xFFFFFFFF,
            self.target_system,
            self.target_component,
            mavlink.MAV_FRAME_LOCAL_NED,
            mask,
            north,
            east,
            down,
            vn,
            ve,
            vd,
            0.0,
            0.0,
            0.0,
            0.0 if yaw is None else yaw,
            0.0,
        )
        self.setpoints_sent += 1
        self.last_setpoint_t = now
        self.setpoint_log.append(SentSetpoint(now, kind, north, east, down, vn, ve, vd, yaw))

    def send_position_target_global(
        self, lat: float, lon: float, alt_rel_m: float, yaw: float | None = None
    ) -> None:
        """GUIDED fly-to in latitude, longitude and height above home.

        SET_POSITION_TARGET_GLOBAL_INT in the MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        frame, position only. yaw is in radians, or None to leave the heading
        to the autopilot.
        """
        values = [lat, lon, alt_rel_m] + ([] if yaw is None else [yaw])
        if not all(math.isfinite(v) for v in values):
            raise ValueError("refusing to send a non-finite global setpoint")
        mask = MASK_POSITION if yaw is None else MASK_POSITION_YAW
        now = self.clock()
        self.connection.mav.set_position_target_global_int_send(
            int(now * 1000.0) & 0xFFFFFFFF,
            self.target_system,
            self.target_component,
            mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            mask,
            int(round(lat * 1e7)),
            int(round(lon * 1e7)),
            float(alt_rel_m),
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0 if yaw is None else yaw,
            0.0,
        )
        self.setpoints_sent += 1
        self.global_setpoints_sent += 1
        self.last_setpoint_t = now
        self.setpoint_log.append(SentSetpoint(now, "global", lat, lon, -alt_rel_m, 0.0, 0.0, 0.0, yaw))

    # Commands -----------------------------------------------------------

    def _command_long(self, command: int, *params: float) -> None:
        padded = list(params) + [0.0] * (7 - len(params))
        self.connection.mav.command_long_send(
            self.target_system, self.target_component, command, 0, *padded[:7]
        )
        self.commands_sent += 1

    def set_mode(self, name: str) -> None:
        number = MODE_NUMBERS[name.upper()]
        self._command_long(
            mavlink.MAV_CMD_DO_SET_MODE, mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number
        )

    def arm(self, arm: bool = True) -> None:
        self._command_long(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1.0 if arm else 0.0)

    def takeoff(self, altitude_m: float) -> None:
        self._command_long(mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, altitude_m)

    def set_ekf_source_set(self, source_set: int) -> None:
        """Select EK3_SRC1, EK3_SRC2 or EK3_SRC3 (MAV_CMD_SET_EKF_SOURCE_SET)."""
        if source_set not in (1, 2, 3):
            raise ValueError("EKF source set must be 1, 2 or 3")
        self.telemetry.expect_ekf_source(source_set)
        self._command_long(mavlink.MAV_CMD_SET_EKF_SOURCE_SET, float(source_set))

    def send_banner_request(self) -> None:
        self._command_long(mavlink.MAV_CMD_DO_SEND_BANNER)

    def change_speed(self, speed_ms: float) -> None:
        """Horizontal speed for GUIDED and AUTO navigation (MAV_CMD_DO_CHANGE_SPEED)."""
        self._command_long(mavlink.MAV_CMD_DO_CHANGE_SPEED, 1.0, float(speed_ms), -1.0)

    # Mission protocol primitives ----------------------------------------
    # The state machine that sequences these lives in mission.MissionProtocol.

    def mission_count_send(self, count: int) -> None:
        self.connection.mav.mission_count_send(
            self.target_system, self.target_component, int(count), MISSION_TYPE_MISSION
        )

    def mission_item_int_send(
        self,
        seq: int,
        frame: int,
        command: int,
        current: int,
        autocontinue: int,
        param1: float,
        param2: float,
        param3: float,
        param4: float,
        x: int,
        y: int,
        z: float,
    ) -> None:
        self.connection.mav.mission_item_int_send(
            self.target_system,
            self.target_component,
            int(seq),
            int(frame),
            int(command),
            int(current),
            int(autocontinue),
            float(param1),
            float(param2),
            float(param3),
            float(param4),
            int(x),
            int(y),
            float(z),
            MISSION_TYPE_MISSION,
        )

    def mission_request_list_send(self) -> None:
        self.connection.mav.mission_request_list_send(
            self.target_system, self.target_component, MISSION_TYPE_MISSION
        )

    def mission_request_int_send(self, seq: int) -> None:
        self.connection.mav.mission_request_int_send(
            self.target_system, self.target_component, int(seq), MISSION_TYPE_MISSION
        )

    def mission_request_send(self, seq: int) -> None:
        """Legacy MISSION_REQUEST, the fallback for autopilots without the INT form."""
        self.connection.mav.mission_request_send(
            self.target_system, self.target_component, int(seq), MISSION_TYPE_MISSION
        )

    def mission_ack_send(self, result: int = 0) -> None:
        self.connection.mav.mission_ack_send(
            self.target_system, self.target_component, int(result), MISSION_TYPE_MISSION
        )

    def mission_clear_all_send(self) -> None:
        self.connection.mav.mission_clear_all_send(
            self.target_system, self.target_component, MISSION_TYPE_MISSION
        )

    def mission_set_current_send(self, seq: int) -> None:
        self.connection.mav.mission_set_current_send(self.target_system, self.target_component, int(seq))

    def mission_set_current_command(self, seq: int) -> None:
        """MAV_CMD_DO_SET_MISSION_CURRENT, the command form of MISSION_SET_CURRENT."""
        self._command_long(mavlink.MAV_CMD_DO_SET_MISSION_CURRENT, float(seq))

    def mission_start(self) -> None:
        """MAV_CMD_MISSION_START. ArduCopter switches to AUTO and runs the mission."""
        self._command_long(mavlink.MAV_CMD_MISSION_START)

    # Parameters ---------------------------------------------------------

    def param_set(self, name: str, value: float, param_type: int | None = None) -> None:
        self.connection.mav.param_set_send(
            self.target_system,
            self.target_component,
            name.encode("ascii"),
            float(value),
            mavlink.MAV_PARAM_TYPE_REAL32 if param_type is None else int(param_type),
        )

    def param_request_list(self) -> None:
        self.connection.mav.param_request_list_send(self.target_system, self.target_component)

    def param_request_index(self, index: int) -> None:
        self.connection.mav.param_request_read_send(self.target_system, self.target_component, b"", int(index))

    def param_request(self, name: str) -> None:
        self.connection.mav.param_request_read_send(
            self.target_system, self.target_component, name.encode("ascii"), -1
        )

    # Precision landing --------------------------------------------------

    def send_landing_target(
        self,
        angle_x: float,
        angle_y: float,
        distance_m: float,
        size_x: float = 0.0,
        size_y: float = 0.0,
    ) -> None:
        """LANDING_TARGET in the body FRD frame, as ArduPilot PLND_TYPE 1 expects.

        angle_x is the target bearing to the right of the optical axis and
        angle_y is the bearing forward of it, both in radians.
        """
        self.connection.mav.landing_target_send(
            int(self.clock() * 1e6),
            0,
            mavlink.MAV_FRAME_BODY_FRD,
            angle_x,
            angle_y,
            distance_m,
            size_x,
            size_y,
        )
