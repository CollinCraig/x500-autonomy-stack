"""Kinematic multicopter that speaks MAVLink like an ArduCopter vehicle.

Purpose: bench preview of the console (--demo-sim) and fast, deterministic
unit tests of the controllers. It models just enough behaviour for that:

* GUIDED position, velocity and position-plus-velocity targets with speed and
  acceleration limits, LAND, RTL and pilot hold modes,
* an EKF position estimate that tracks truth on GPS and drifts on optical
  flow (scale error plus bias), so a visual home lock has real work to do,
* MTF-01P style rangefinder and flow reports, including the 12 m range limit
  and obstacles from the shared GroundWorld,
* a 4S battery with load sag.

It is not a flight dynamics model and proves nothing about real flight. All
flight behaviour claims in this repository come from ArduCopter SITL.
"""

from __future__ import annotations

import math
from typing import Any

from ..config import MTF01P_MAX_RANGE_M, MTF01P_MIN_RANGE_M
from ..geometry import clamp, latlon_from_ne, wrap_pi
from ..telemetry import COPTER_MODES, MODE_NUMBERS
from .loopback import LoopbackConnection, mavlink2

G = 9.80665

_HOLD_MODES = frozenset({"STABILIZE", "ALT_HOLD", "LOITER", "POSHOLD", "BRAKE", "ACRO", "SPORT", "DRIFT", "FLOWHOLD"})

_DEFAULT_RATES_HZ = {
    mavlink2.MAVLINK_MSG_ID_HEARTBEAT: 1.0,
    mavlink2.MAVLINK_MSG_ID_ATTITUDE: 10.0,
    mavlink2.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 10.0,
    mavlink2.MAVLINK_MSG_ID_DISTANCE_SENSOR: 10.0,
    mavlink2.MAVLINK_MSG_ID_OPTICAL_FLOW: 10.0,
    mavlink2.MAVLINK_MSG_ID_EKF_STATUS_REPORT: 4.0,
    mavlink2.MAVLINK_MSG_ID_GPS_RAW_INT: 4.0,
    mavlink2.MAVLINK_MSG_ID_SYS_STATUS: 2.0,
    mavlink2.MAVLINK_MSG_ID_BATTERY_STATUS: 2.0,
    mavlink2.MAVLINK_MSG_ID_HOME_POSITION: 1.0,
    mavlink2.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN: 1.0,
    mavlink2.MAVLINK_MSG_ID_SIM_STATE: 10.0,
}


class KinematicVehicleSim:
    def __init__(
        self,
        world: Any | None = None,
        home_lat: float = -35.363261,
        home_lon: float = 149.165230,
        home_alt_m: float = 584.0,
        flow_scale_error: float = 0.04,
        flow_bias_ms: tuple[float, float] = (0.03, -0.02),
    ) -> None:
        self.world = world
        self.link = LoopbackConnection()
        self.mav = mavlink2.MAVLink(self.link.from_vehicle, srcSystem=1, srcComponent=1)
        self._parser = mavlink2.MAVLink(None)
        self._parser.robust_parsing = True
        self.home_lat, self.home_lon, self.home_alt_m = home_lat, home_lon, home_alt_m
        self.flow_scale_error = flow_scale_error
        self.flow_bias_ms = flow_bias_ms
        self.t = 0.0
        # Truth, NED relative to home.
        self.north = 0.0
        self.east = 0.0
        self.down = 0.0
        self.vn = 0.0
        self.ve = 0.0
        self.vd = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        # EKF estimate minus truth.
        self.est_off_n = 0.0
        self.est_off_e = 0.0
        self.mode = MODE_NUMBERS["STABILIZE"]
        self.armed = False
        self.ekf_source = 1
        self.params: dict[str, float] = {"SIM_GPS1_ENABLE": 1.0}
        self.target: dict[str, Any] | None = None
        self.yaw_target: float | None = None
        self.flow_quality_override: int | None = None
        self.battery_voltage_override: float | None = None
        self.silent = False
        self.setpoints_received = 0
        self.capacity_ah = 5.2
        self.used_ah = 0.0
        self.current_a = 0.0
        self._landed_t: float | None = None
        self._no_aid_t: float | None = None
        self._accel_n = 0.0
        self._accel_e = 0.0
        self._intervals = {mid: 1.0 / hz for mid, hz in _DEFAULT_RATES_HZ.items()}
        self._last_sent: dict[int, float] = {}

    # Test and demo helpers ----------------------------------------------

    @property
    def mode_name(self) -> str:
        return COPTER_MODES.get(self.mode, "MODE_%d" % self.mode)

    @property
    def gps_enabled(self) -> bool:
        return self.params.get("SIM_GPS1_ENABLE", 1.0) >= 0.5

    @property
    def est_north(self) -> float:
        return self.north + self.est_off_n

    @property
    def est_east(self) -> float:
        return self.east + self.est_off_e

    @property
    def altitude_m(self) -> float:
        return -self.down

    def set_mode_name(self, name: str) -> None:
        """Pilot or ground station mode change."""
        self._set_mode(MODE_NUMBERS[name])

    def place_airborne(self, north: float, east: float, alt_m: float, yaw: float = 0.0) -> None:
        """Put the vehicle in a GUIDED hover without flying the takeoff."""
        self.north, self.east, self.down = north, east, -alt_m
        self.vn = self.ve = self.vd = 0.0
        self.yaw = yaw
        self.armed = True
        self.mode = MODE_NUMBERS["GUIDED"]
        self.target = None
        self._landed_t = None

    # Simulation step ----------------------------------------------------

    def step(self, dt: float) -> None:
        self._receive()
        self._dynamics(dt)
        self.t += dt
        if not self.silent:
            self._emit()

    def advance_to(self, t: float, max_dt: float = 0.02) -> None:
        steps = 0
        while self.t + 1e-9 < t and steps < 500:
            self.step(min(max_dt, t - self.t))
            steps += 1
        if steps >= 500:
            self.t = t

    # Incoming MAVLink ---------------------------------------------------

    def _receive(self) -> None:
        data = self.link.to_vehicle.read_all()
        if not data:
            return
        for msg in self._parser.parse_buffer(data) or []:
            handler = getattr(self, "_rx_" + msg.get_type().lower(), None)
            if handler is not None:
                handler(msg)

    def _ack(self, command: int, result: int = 0) -> None:
        if not self.silent:
            self.mav.command_ack_send(command, result)

    def _rx_command_long(self, msg: Any) -> None:
        m = mavlink2
        cmd = int(msg.command)
        if cmd == m.MAV_CMD_SET_MESSAGE_INTERVAL:
            mid = int(msg.param1)
            if msg.param2 > 0:
                self._intervals[mid] = msg.param2 * 1e-6
            else:
                self._intervals.pop(mid, None)
            self._ack(cmd)
        elif cmd == m.MAV_CMD_REQUEST_MESSAGE:
            self._send_message(int(msg.param1))
            self._ack(cmd)
        elif cmd == m.MAV_CMD_DO_SET_MODE:
            number = int(msg.param2)
            if number in COPTER_MODES:
                self._set_mode(number)
                self._ack(cmd)
            else:
                self._ack(cmd, m.MAV_RESULT_FAILED)
        elif cmd == m.MAV_CMD_COMPONENT_ARM_DISARM:
            if msg.param1 >= 0.5:
                self.armed = True
                self._landed_t = None
            else:
                self.armed = False
            self._ack(cmd)
        elif cmd == m.MAV_CMD_NAV_TAKEOFF:
            if self.armed and self.mode_name == "GUIDED":
                self.target = {
                    "kind": "position",
                    "pos": (self.est_north, self.est_east, -float(msg.param7)),
                    "vel": (0.0, 0.0, 0.0),
                    "t": self.t,
                }
                self._ack(cmd)
            else:
                self._ack(cmd, m.MAV_RESULT_FAILED)
        elif cmd == m.MAV_CMD_SET_EKF_SOURCE_SET:
            self.ekf_source = int(msg.param1)
            self._ack(cmd)
            self._text("EKF3 source set %d" % self.ekf_source)
        elif cmd == m.MAV_CMD_DO_SEND_BANNER:
            self._text("KinematicVehicleSim (bench model, not ArduPilot)")
            self._ack(cmd)
        else:
            self._ack(cmd, m.MAV_RESULT_UNSUPPORTED)

    def _rx_set_position_target_local_ned(self, msg: Any) -> None:
        self.setpoints_received += 1
        if not self.armed or self.mode_name != "GUIDED":
            return
        mask = int(msg.type_mask)
        use_pos = not (mask & 0b111)
        use_vel = not (mask & 0b111000)
        if use_pos and use_vel:
            kind = "posvel"
        elif use_pos:
            kind = "position"
        elif use_vel:
            kind = "velocity"
        else:
            return
        self.target = {"kind": kind, "pos": (msg.x, msg.y, msg.z), "vel": (msg.vx, msg.vy, msg.vz), "t": self.t}
        if not (mask & 0b0100_0000_0000):
            self.yaw_target = float(msg.yaw)

    def _rx_param_set(self, msg: Any) -> None:
        name = msg.param_id if isinstance(msg.param_id, str) else msg.param_id.decode("ascii", "ignore")
        name = name.rstrip("\x00")
        if name in self.params:
            self.params[name] = float(msg.param_value)
            self._param_value(name)

    def _rx_param_request_read(self, msg: Any) -> None:
        name = msg.param_id if isinstance(msg.param_id, str) else msg.param_id.decode("ascii", "ignore")
        name = name.rstrip("\x00")
        if name in self.params:
            self._param_value(name)

    def _param_value(self, name: str) -> None:
        if not self.silent:
            self.mav.param_value_send(
                name.encode("ascii"), self.params[name], mavlink2.MAV_PARAM_TYPE_REAL32, len(self.params), 0
            )

    def _text(self, text: str) -> None:
        if not self.silent:
            self.mav.statustext_send(mavlink2.MAV_SEVERITY_INFO, text.encode("ascii")[:50])

    def _set_mode(self, number: int) -> None:
        if number != self.mode:
            self.mode = number
            self.target = None
            self._landed_t = None

    # Dynamics -----------------------------------------------------------

    def _aiding(self) -> str:
        if self.ekf_source == 1 and self.gps_enabled:
            return "gps"
        if self.ekf_source == 2 and self._flow_ok():
            return "flow"
        return "none"

    def _range(self) -> float:
        ground = self.world.height_at(self.north, self.east) if self.world is not None else 0.0
        agl = max(0.0, self.altitude_m - ground)
        tilt = max(0.3, math.cos(self.roll) * math.cos(self.pitch))
        return max(MTF01P_MIN_RANGE_M, agl / tilt)

    def _flow_quality(self) -> int:
        if self.flow_quality_override is not None:
            return self.flow_quality_override
        return 150 if self._range() <= MTF01P_MAX_RANGE_M else 0

    def _flow_ok(self) -> bool:
        return self._flow_quality() >= 10 and self._range() <= MTF01P_MAX_RANGE_M

    def _dynamics(self, dt: float) -> None:
        if dt <= 0.0:
            return
        aiding = self._aiding()
        # EKF estimate error.
        if aiding == "gps":
            decay = math.exp(-dt / 0.8)
            self.est_off_n *= decay
            self.est_off_e *= decay
            self._no_aid_t = None
        elif aiding == "flow":
            moving = math.hypot(self.vn, self.ve) > 0.05 or self.armed
            if moving:
                self.est_off_n += (self.flow_scale_error * self.vn + self.flow_bias_ms[0]) * dt
                self.est_off_e += (self.flow_scale_error * self.ve + self.flow_bias_ms[1]) * dt
            self._no_aid_t = None
        else:
            if self._no_aid_t is None:
                self._no_aid_t = self.t
            if self.armed:
                self.est_off_n += 0.6 * dt
                self.est_off_e -= 0.4 * dt
            # The autopilot's own EKF failsafe: land when the position is lost
            # while the companion still expects GPS aiding.
            if self.armed and self.ekf_source == 1 and self.t - self._no_aid_t > 2.0:
                if self.mode_name not in ("LAND",) and self.mode_name not in _HOLD_MODES:
                    self._set_mode(MODE_NUMBERS["LAND"])
                    self._text("EKF failsafe: LAND")

        if not self.armed:
            self.vn = self.ve = self.vd = 0.0
            self.current_a = 0.4
            self._battery(dt)
            return

        mode = self.mode_name
        vn_cmd = ve_cmd = vd_cmd = 0.0
        est_n, est_e = self.est_north, self.est_east
        if mode == "GUIDED" and self.target is not None:
            target = self.target
            kind = target["kind"]
            if kind in ("position", "posvel"):
                pn, pe, pd = target["pos"]
                vn_cmd = 1.0 * (pn - est_n)
                ve_cmd = 1.0 * (pe - est_e)
                vd_cmd = 1.2 * (pd - self.down)
                if kind == "posvel":
                    vn_cmd += target["vel"][0]
                    ve_cmd += target["vel"][1]
                    vd_cmd += target["vel"][2]
            elif self.t - target["t"] < 3.0:
                vn_cmd, ve_cmd, vd_cmd = target["vel"]
        elif mode == "LAND":
            vd_cmd = 0.5
        elif mode == "RTL":
            dist = math.hypot(est_n, est_e)
            if dist > 0.4:
                speed = min(2.0, 0.8 * dist)
                vn_cmd, ve_cmd = -speed * est_n / dist, -speed * est_e / dist
            else:
                vd_cmd = 0.5
        speed = math.hypot(vn_cmd, ve_cmd)
        if speed > 3.0:
            vn_cmd, ve_cmd = vn_cmd * 3.0 / speed, ve_cmd * 3.0 / speed
        vd_cmd = clamp(vd_cmd, -1.5, 1.0)

        max_dv = 3.0 * dt
        dvn = clamp(vn_cmd - self.vn, -max_dv, max_dv)
        dve = clamp(ve_cmd - self.ve, -max_dv, max_dv)
        dvd = clamp(vd_cmd - self.vd, -2.5 * dt, 2.5 * dt)
        self.vn += dvn
        self.ve += dve
        self.vd += dvd
        self.north += self.vn * dt
        self.east += self.ve * dt
        self.down += self.vd * dt

        # Attitude follows the horizontal acceleration.
        blend = min(1.0, dt / 0.15)
        self._accel_n += blend * (dvn / dt - self._accel_n)
        self._accel_e += blend * (dve / dt - self._accel_e)
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        forward = cy * self._accel_n + sy * self._accel_e
        right = -sy * self._accel_n + cy * self._accel_e
        self.pitch = clamp(-forward / G, -0.45, 0.45)
        self.roll = clamp(right / G, -0.45, 0.45)
        if self.yaw_target is not None and mode == "GUIDED":
            err = wrap_pi(self.yaw_target - self.yaw)
            self.yaw = wrap_pi(self.yaw + clamp(err, -1.2 * dt, 1.2 * dt))

        # Ground contact.
        if self.down >= 0.0:
            self.down = 0.0
            self.vd = min(self.vd, 0.0)
            if mode in ("LAND", "RTL"):
                self.vn = self.ve = 0.0
                if self._landed_t is None:
                    self._landed_t = self.t
                elif self.t - self._landed_t > 1.0:
                    self.armed = False
                    self._text("Disarming motors")
        else:
            self._landed_t = None

        accel = math.hypot(self._accel_n, self._accel_e)
        self.current_a = 16.0 + 5.0 * accel + 8.0 * max(0.0, -self.vd)
        self._battery(dt)

    def _battery(self, dt: float) -> None:
        self.used_ah += self.current_a * dt / 3600.0

    @property
    def battery_voltage(self) -> float:
        if self.battery_voltage_override is not None:
            return self.battery_voltage_override
        open_circuit = 16.8 - 2.6 * min(1.0, self.used_ah / self.capacity_ah)
        return open_circuit - 0.02 * self.current_a

    # Outgoing MAVLink ---------------------------------------------------

    def _emit(self) -> None:
        for mid, period in self._intervals.items():
            if self.t - self._last_sent.get(mid, -1e9) >= period - 1e-6:
                self._last_sent[mid] = self.t
                self._send_message(mid)

    def _ekf_flags(self) -> int:
        aiding = self._aiding()
        flags = 0x67
        if aiding == "gps":
            flags |= 0x318
        elif aiding == "flow":
            flags |= 0x108
        else:
            flags |= 0x80
        return flags

    def _send_message(self, mid: int) -> None:
        m = mavlink2
        mav = self.mav
        boot_ms = int(self.t * 1000.0)
        if mid == m.MAVLINK_MSG_ID_HEARTBEAT:
            base = m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (m.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
            status = m.MAV_STATE_ACTIVE if self.armed else m.MAV_STATE_STANDBY
            mav.heartbeat_send(m.MAV_TYPE_QUADROTOR, m.MAV_AUTOPILOT_ARDUPILOTMEGA, base, self.mode, status)
        elif mid == m.MAVLINK_MSG_ID_ATTITUDE:
            mav.attitude_send(boot_ms, self.roll, self.pitch, self.yaw, 0.0, 0.0, 0.0)
        elif mid == m.MAVLINK_MSG_ID_LOCAL_POSITION_NED:
            mav.local_position_ned_send(boot_ms, self.est_north, self.est_east, self.down, self.vn, self.ve, self.vd)
        elif mid == m.MAVLINK_MSG_ID_DISTANCE_SENSOR:
            rng = min(self._range(), MTF01P_MAX_RANGE_M + 1.0)
            mav.distance_sensor_send(
                boot_ms,
                int(MTF01P_MIN_RANGE_M * 100),
                int(MTF01P_MAX_RANGE_M * 100),
                int(rng * 100),
                m.MAV_DISTANCE_SENSOR_LASER,
                0,
                m.MAV_SENSOR_ROTATION_PITCH_270,
                255,
            )
        elif mid == m.MAVLINK_MSG_ID_OPTICAL_FLOW:
            agl = max(self._range(), 0.1)
            mav.optical_flow_send(
                int(self.t * 1e6),
                0,
                0,
                0,
                self.vn,
                self.ve,
                self._flow_quality(),
                agl,
                flow_rate_x=self.ve / agl,
                flow_rate_y=-self.vn / agl,
            )
        elif mid == m.MAVLINK_MSG_ID_EKF_STATUS_REPORT:
            lost = self._aiding() == "none"
            mav.ekf_status_report_send(
                self._ekf_flags(), 1.2 if lost else 0.01, 1.1 if lost else 0.005, 0.002, 0.03, 0.0
            )
        elif mid == m.MAVLINK_MSG_ID_GPS_RAW_INT:
            lat, lon = latlon_from_ne(self.north, self.east, self.home_lat, self.home_lon)
            if self.gps_enabled:
                fix, sats, eph = 3, 12, 80
            else:
                fix, sats, eph = 1, 0, 9999
            mav.gps_raw_int_send(
                int(self.t * 1e6), fix, int(lat * 1e7), int(lon * 1e7), int((self.home_alt_m - self.down) * 1000),
                eph, 120, 0, 0, sats,
            )
        elif mid == m.MAVLINK_MSG_ID_SYS_STATUS:
            remaining = int(100 * max(0.0, 1.0 - self.used_ah / self.capacity_ah))
            mav.sys_status_send(
                0, 0, 0, 0, int(self.battery_voltage * 1000), int(self.current_a * 100), remaining, 0, 0, 0, 0, 0, 0
            )
        elif mid == m.MAVLINK_MSG_ID_BATTERY_STATUS:
            remaining = int(100 * max(0.0, 1.0 - self.used_ah / self.capacity_ah))
            voltages = [int(self.battery_voltage * 1000)] + [65535] * 9
            mav.battery_status_send(
                0, 0, 1, 32767, voltages, int(self.current_a * 100), int(self.used_ah * 1000), -1, remaining
            )
        elif mid == m.MAVLINK_MSG_ID_HOME_POSITION:
            mav.home_position_send(
                int(self.home_lat * 1e7), int(self.home_lon * 1e7), int(self.home_alt_m * 1000),
                0.0, 0.0, 0.0, [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0,
            )
        elif mid == m.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN:
            mav.gps_global_origin_send(int(self.home_lat * 1e7), int(self.home_lon * 1e7), int(self.home_alt_m * 1000))
        elif mid == m.MAVLINK_MSG_ID_SIM_STATE:
            lat, lon = latlon_from_ne(self.north, self.east, self.home_lat, self.home_lon)
            mav.sim_state_send(
                1.0, 0.0, 0.0, 0.0, self.roll, self.pitch, self.yaw, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                lat, lon, self.home_alt_m - self.down, 0.0, 0.0, self.vn, self.ve, self.vd,
                lat_int=int(round(lat * 1e7)), lon_int=int(round(lon * 1e7)),
            )
