import json
import math

import pytest

from helpers import make_state
from x500_companion.sim.loopback import mavlink2 as m
from x500_companion.telemetry import TelemetryStore


def heartbeat(mode=4, armed=True, autopilot=m.MAV_AUTOPILOT_ARDUPILOTMEGA):
    base = m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (m.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
    return m.MAVLink_heartbeat_message(m.MAV_TYPE_QUADROTOR, autopilot, base, mode, m.MAV_STATE_ACTIVE, 3)


def test_heartbeat_sets_mode_armed_and_watchdog_time():
    store = TelemetryStore()
    assert math.isinf(store.state.heartbeat_age(5.0))
    store.handle(heartbeat(mode=4, armed=True), 10.0)
    s = store.state
    assert (s.mode, s.armed, s.connected) == ("GUIDED", True, True)
    assert s.heartbeat_age(10.5) == pytest.approx(0.5)


@pytest.mark.parametrize("number,name", [(0, "STABILIZE"), (2, "ALT_HOLD"), (5, "LOITER"), (6, "RTL"), (9, "LAND"), (17, "BRAKE")])
def test_copter_mode_numbers(number, name):
    store = TelemetryStore()
    store.handle(heartbeat(mode=number), 1.0)
    assert store.state.mode == name


def test_ground_station_heartbeat_does_not_feed_the_watchdog():
    store = TelemetryStore()
    gcs = m.MAVLink_heartbeat_message(m.MAV_TYPE_GCS, m.MAV_AUTOPILOT_INVALID, 0, 0, m.MAV_STATE_ACTIVE, 3)
    store.handle(gcs, 10.0)
    assert not store.state.connected
    assert math.isinf(store.state.heartbeat_age(10.0))


def test_ekf_status_flags_and_variances():
    store = TelemetryStore()
    store.handle(m.MAVLink_ekf_status_report_message(0x37F, 0.01, 0.02, 0.03, 0.04, 0.05), 1.0)
    s = store.state
    assert s.ekf_pos_abs and s.ekf_pos_rel and s.ekf_healthy
    assert (s.ekf_vel_var, s.ekf_pos_horiz_var, s.ekf_pos_vert_var) == pytest.approx((0.01, 0.02, 0.03))
    assert (s.ekf_compass_var, s.ekf_terrain_var) == pytest.approx((0.04, 0.05))
    # Flow only: relative position without absolute position.
    store.handle(m.MAVLink_ekf_status_report_message(0x16F, 0.01, 0.02, 0.03, 0.04, 0.05), 2.0)
    assert store.state.ekf_pos_rel and not store.state.ekf_pos_abs and store.state.ekf_has_position
    # Constant position mode means no usable position.
    store.handle(m.MAVLink_ekf_status_report_message(0xE7, 1.5, 1.2, 0.03, 0.04, 0.05), 3.0)
    assert not store.state.ekf_has_position and not store.state.ekf_healthy


def test_gps_raw_int():
    store = TelemetryStore()
    store.handle(m.MAVLink_gps_raw_int_message(0, 3, 0, 0, 0, 85, 120, 0, 0, 14), 1.0)
    s = store.state
    assert (s.gps_fix_type, s.gps_sats, s.gps_ok) == (3, 14, True)
    assert s.gps_hdop == pytest.approx(0.85)
    store.handle(m.MAVLink_gps_raw_int_message(0, 1, 0, 0, 0, 65535, 65535, 0, 0, 255), 2.0)
    assert not store.state.gps_ok and store.state.gps_sats == 0


def distance(cm, orientation=25, quality=0, max_cm=1200):
    return m.MAVLink_distance_sensor_message(0, 8, max_cm, cm, m.MAV_DISTANCE_SENSOR_LASER, 0, orientation, 255, signal_quality=quality)


def test_mtf01p_rangefinder_window_and_quality():
    store = TelemetryStore()
    store.handle(distance(453, quality=87), 1.0)
    s = store.state
    assert s.range_m == pytest.approx(4.53) and s.range_valid
    assert s.range_max_m == pytest.approx(12.0) and s.range_quality == 87
    store.handle(distance(1300), 2.0)
    assert not store.state.range_valid  # beyond the 12 m limit
    store.handle(distance(200, quality=0), 3.0)
    assert store.state.range_valid and store.state.range_quality is None


def test_forward_facing_distance_sensor_is_ignored():
    store = TelemetryStore()
    store.handle(distance(300, orientation=0), 1.0)
    assert store.state.range_t < 0 and not store.state.range_valid


def test_agl_uses_tilt_corrected_range_then_falls_back_to_ekf_height():
    s = make_state(range_m=10.0, roll=math.radians(20), pitch=0.0, down=-9.0)
    assert s.agl_m == pytest.approx(10.0 * math.cos(math.radians(20)))
    s.range_m = 30.0
    assert s.agl_m == pytest.approx(9.0)


def test_optical_flow_and_optical_flow_rad():
    store = TelemetryStore()
    store.handle(m.MAVLink_optical_flow_message(0, 0, 3, -2, 0.4, -0.3, 180, 2.5, flow_rate_x=0.11, flow_rate_y=-0.07), 1.0)
    s = store.state
    assert s.flow_quality == 180
    assert (s.flow_comp_x_ms, s.flow_comp_y_ms) == pytest.approx((0.4, -0.3))
    assert (s.flow_rate_x, s.flow_rate_y) == pytest.approx((0.11, -0.07))
    store.handle(m.MAVLink_optical_flow_rad_message(0, 0, 100000, 0.02, -0.01, 0, 0, 0, 0, 140, 0, 2.0), 2.0)
    assert store.state.flow_quality == 140
    assert store.state.flow_rate_x == pytest.approx(0.2)
    assert store.state.flow_rate_y == pytest.approx(-0.1)


def test_local_position_and_attitude():
    store = TelemetryStore()
    store.handle(m.MAVLink_local_position_ned_message(0, 3.0, -4.0, -6.0, 0.5, 0.0, -0.2), 1.0)
    store.handle(m.MAVLink_attitude_message(0, 0.01, -0.02, 1.5, 0, 0, 0), 1.0)
    s = store.state
    assert (s.north, s.east, s.down) == pytest.approx((3.0, -4.0, -6.0))
    assert s.dist_home_m == pytest.approx(5.0)
    assert s.alt_rel_home_m == pytest.approx(6.0)
    assert (s.roll, s.pitch, s.yaw) == pytest.approx((0.01, -0.02, 1.5))


def sys_status(volts, amps, remaining=80):
    return m.MAVLink_sys_status_message(0, 0, 0, 0, int(volts * 1000), int(amps * 100), remaining, 0, 0, 0, 0, 0, 0)


def test_battery_sag_tracking_on_a_4s_pack():
    store = TelemetryStore()
    store.handle(sys_status(16.6, 0.5), 0.0)
    assert store.state.batt_sag == pytest.approx(0.0)
    store.handle(sys_status(15.4, 28.0), 1.0)  # punch out
    s = store.state
    assert s.batt_voltage == pytest.approx(15.4) and s.batt_current == pytest.approx(28.0)
    assert s.batt_sag == pytest.approx(1.2, abs=0.02)
    store.handle(sys_status(16.3, 12.0), 2.0)
    s = store.state
    assert s.batt_sag < 0.35
    assert s.batt_max_sag == pytest.approx(1.2, abs=0.02)
    assert s.batt_min_voltage == pytest.approx(15.4)
    assert s.batt_remaining_pct == 80


def test_battery_status_reports_consumed_charge():
    store = TelemetryStore()
    voltages = [16200] + [65535] * 9
    store.handle(m.MAVLink_battery_status_message(0, 0, 1, 32767, voltages, 1500, 1234, -1, 70), 1.0)
    assert store.state.batt_consumed_mah == pytest.approx(1234)
    assert store.state.batt_voltage == pytest.approx(16.2)


def battery_status(millivolts, battery_id=0, consumed=100):
    return m.MAVLink_battery_status_message(battery_id, 0, 1, 32767, [millivolts] + [65535] * 9, 1500, consumed, -1, 70)


def test_battery_voltage_keeps_updating_from_battery_status_alone():
    store = TelemetryStore()
    unknown = m.MAVLink_sys_status_message(0, 0, 0, 0, 65535, -1, 80, 0, 0, 0, 0, 0, 0)
    for t, millivolts in enumerate((16200, 15000, 13800)):
        store.handle(unknown, float(t))
        store.handle(battery_status(millivolts), float(t))
        # UINT16_MAX in SYS_STATUS means "not sent", never a 65.5 V pack.
        assert store.state.batt_voltage == pytest.approx(millivolts / 1000.0) and store.state.batt_t == t
    # Once SYS_STATUS carries the voltage it is the only source.
    store.handle(sys_status(13.6, 10.0), 3.0)
    store.handle(battery_status(16000), 3.1)
    assert store.state.batt_voltage == pytest.approx(13.6)


def test_a_second_battery_monitor_is_not_the_flight_pack():
    store = TelemetryStore()
    store.handle(battery_status(14100, consumed=2000), 1.0)
    store.handle(battery_status(16800, battery_id=1, consumed=3), 1.1)
    assert store.state.batt_voltage == pytest.approx(14.1) and store.state.batt_consumed_mah == pytest.approx(2000)


def test_home_and_origin_give_home_in_the_local_frame():
    store = TelemetryStore()
    lat0, lon0 = -35.363261, 149.165230
    store.handle(m.MAVLink_gps_global_origin_message(int(lat0 * 1e7), int(lon0 * 1e7), 584000), 1.0)
    home_lat = lat0 + math.degrees(10.0 / 6378137.0)
    store.handle(
        m.MAVLink_home_position_message(int(home_lat * 1e7), int(lon0 * 1e7), 586000, 0, 0, 0, [1, 0, 0, 0], 0, 0, 0),
        1.0,
    )
    s = store.state
    assert s.home_known and s.origin_known
    assert s.home_north == pytest.approx(10.0, abs=0.02)
    assert s.home_east == pytest.approx(0.0, abs=0.02)
    assert s.home_down == pytest.approx(-2.0)


def test_sim_state_gives_ground_truth_relative_to_the_first_home():
    store = TelemetryStore()
    lat0, lon0 = -35.363261, 149.165230
    store.handle(m.MAVLink_gps_global_origin_message(int(lat0 * 1e7), int(lon0 * 1e7), 584000), 1.0)
    store.handle(
        m.MAVLink_home_position_message(int(lat0 * 1e7), int(lon0 * 1e7), 584000, 0, 0, 0, [1, 0, 0, 0], 0, 0, 0), 1.0
    )
    lat = lat0 + math.degrees(25.0 / 6378137.0)
    msg = m.MAVLink_sim_state_message(
        1, 0, 0, 0, 0.02, -0.03, 0.5, 0, 0, 0, 0, 0, 0, lat, lon0, 590.0, 0, 0, 0, 0, 0,
        lat_int=int(round(lat * 1e7)), lon_int=int(round(lon0 * 1e7)),
    )
    store.handle(msg, 2.0)
    s = store.state
    assert s.truth_known
    assert s.truth_north == pytest.approx(25.0, abs=0.02) and s.truth_east == pytest.approx(0.0, abs=0.02)
    assert s.truth_alt_m == pytest.approx(6.0)
    assert (s.truth_roll, s.truth_pitch, s.truth_yaw) == pytest.approx((0.02, -0.03, 0.5))


def test_ekf_source_set_follows_the_command_ack():
    store = TelemetryStore()
    assert store.state.ekf_source_set == 1 and not store.state.ekf_source_confirmed
    assert "EK3_SRC1" in store.state.nav_source
    store.expect_ekf_source(2)
    store.handle(m.MAVLink_command_ack_message(m.MAV_CMD_SET_EKF_SOURCE_SET, m.MAV_RESULT_FAILED), 1.0)
    assert store.state.ekf_source_set == 1
    store.expect_ekf_source(2)
    store.handle(m.MAVLink_command_ack_message(m.MAV_CMD_SET_EKF_SOURCE_SET, m.MAV_RESULT_ACCEPTED), 2.0)
    assert store.state.ekf_source_set == 2 and store.state.ekf_source_confirmed
    assert store.state.nav_source == "OPTFLOW + LIDAR [EK3_SRC2]"


def test_unsolicited_source_ack_is_ignored():
    store = TelemetryStore()
    store.handle(m.MAVLink_command_ack_message(m.MAV_CMD_SET_EKF_SOURCE_SET, m.MAV_RESULT_ACCEPTED), 1.0)
    assert store.state.ekf_source_set == 1 and not store.state.ekf_source_confirmed


def test_statustext_is_kept():
    store = TelemetryStore()
    store.handle(m.MAVLink_statustext_message(m.MAV_SEVERITY_INFO, b"EKF3 IMU0 fusing optical flow"), 4.0)
    assert store.state.statustext[-1] == (4.0, m.MAV_SEVERITY_INFO, "EKF3 IMU0 fusing optical flow")


def test_snapshot_is_json_serialisable():
    s = make_state()
    payload = json.dumps(s.to_dict(100.5))
    data = json.loads(payload)
    assert data["mode"] == "GUIDED" and data["heartbeat_age_s"] == 0.5
    assert data["ekf"]["nav_source"] == "GPS M10 [EK3_SRC1]"
    assert data["truth"] is None
