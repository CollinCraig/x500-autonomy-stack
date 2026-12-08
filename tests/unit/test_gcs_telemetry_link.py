"""Ground-station additions to the telemetry store, the MAVLink client and the recorder."""

import json
import math

import pytest

from helpers import decode, make_state
from x500_companion.geometry import latlon_from_ne, ne_from_latlon
from x500_companion.mavlink_client import (
    MASK_POSITION,
    MASK_POSITION_YAW,
    SIM_STREAM_RATES_HZ,
    STREAM_RATES_HZ,
    MavlinkClient,
)
from x500_companion.recorder import (
    MAX_SAMPLES,
    SAMPLE_PERIOD_ARMED_S,
    SAMPLE_PERIOD_DISARMED_S,
    FlightRecorder,
    telemetry_sample,
)
from x500_companion.sim.loopback import LoopbackConnection, mavlink2 as m
from x500_companion.telemetry import (
    MISSION_STATES,
    RC_CHANNEL_COUNT,
    TRAIL_MAX_INTERVAL_S,
    TRAIL_MAX_POINTS,
    TRAIL_MIN_STEP_M,
    TelemetryStore,
)

LAT0, LON0, ALT0 = -35.363261, 149.165230, 584.0


def heartbeat(armed=True, mode=4):
    base = m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (m.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
    return m.MAVLink_heartbeat_message(m.MAV_TYPE_QUADROTOR, m.MAV_AUTOPILOT_ARDUPILOTMEGA, base, mode, m.MAV_STATE_ACTIVE, 3)


def global_position(north=0.0, east=0.0, alt_rel=0.0, hdg=9000):
    lat, lon = latlon_from_ne(north, east, LAT0, LON0)
    return m.MAVLink_global_position_int_message(
        0, int(round(lat * 1e7)), int(round(lon * 1e7)), int((ALT0 + alt_rel) * 1000), int(alt_rel * 1000), 0, 0, 0, hdg
    )


def local_position(north=0.0, east=0.0, down=0.0, vn=0.0, ve=0.0, vd=0.0):
    return m.MAVLink_local_position_ned_message(0, north, east, down, vn, ve, vd)


def gps_raw(fix=3, north=0.0, east=0.0):
    lat, lon = latlon_from_ne(north, east, LAT0, LON0)
    return m.MAVLink_gps_raw_int_message(0, fix, int(round(lat * 1e7)), int(round(lon * 1e7)), 590000, 80, 120, 0, 0, 12)


def origin():
    return m.MAVLink_gps_global_origin_message(int(LAT0 * 1e7), int(LON0 * 1e7), int(ALT0 * 1000))


def home():
    return m.MAVLink_home_position_message(
        int(LAT0 * 1e7), int(LON0 * 1e7), int(ALT0 * 1000), 0.0, 0.0, 0.0, [1.0, 0.0, 0.0, 0.0], 0.0, 0.0, 0.0
    )


def rc_channels(values, chancount=8, rssi=200):
    padded = list(values) + [0] * (18 - len(values))
    return m.MAVLink_rc_channels_message(0, chancount, *padded, rssi)


# Telemetry store -----------------------------------------------------------


def test_global_position_int():
    store = TelemetryStore()
    assert store.state.global_t < 0.0 and store.state.global_hdg_deg is None
    store.handle(global_position(north=10.0, east=-5.0, alt_rel=12.5, hdg=27050), 3.0)
    s = store.state
    lat, lon = latlon_from_ne(10.0, -5.0, LAT0, LON0)
    assert (s.global_lat, s.global_lon) == pytest.approx((lat, lon), abs=1e-7)
    assert s.global_alt_msl_m == pytest.approx(596.5) and s.global_alt_rel_m == pytest.approx(12.5)
    assert s.global_hdg_deg == pytest.approx(270.5) and s.global_t == 3.0
    assert s.position_known and s.latlon == (s.global_lat, s.global_lon) and s.alt_msl_m == pytest.approx(596.5)
    store.handle(global_position(hdg=65535), 4.0)
    assert store.state.global_hdg_deg is None  # heading unknown


def test_position_sources_in_order_of_preference():
    store = TelemetryStore()
    s = store.state
    assert not s.position_known and s.latlon == (0.0, 0.0) and s.alt_msl_m == 0.0
    # A raw GPS position without a 3D fix is not a position.
    store.handle(gps_raw(fix=1, north=30.0), 1.0)
    assert not s.position_known
    store.handle(gps_raw(fix=3, north=30.0), 1.5)
    assert s.position_known and s.latlon == pytest.approx(latlon_from_ne(30.0, 0.0, LAT0, LON0), abs=1e-7)
    assert s.alt_msl_m == pytest.approx(590.0)
    # The EKF local position on the EKF origin is better than raw GPS.
    store.handle(origin(), 2.0)
    assert s.latlon == pytest.approx(latlon_from_ne(30.0, 0.0, LAT0, LON0), abs=1e-7)  # no local position yet
    store.handle(local_position(north=8.0, east=6.0, down=-4.0), 2.5)
    assert s.latlon == pytest.approx(latlon_from_ne(8.0, 6.0, LAT0, LON0), abs=1e-9)
    # With a home position the altitude comes from home plus the EKF height.
    store.handle(home(), 3.0)
    assert s.alt_msl_m == pytest.approx(ALT0 + 4.0)
    # The fused global position wins over both.
    store.handle(global_position(north=-3.0, east=2.0, alt_rel=5.0), 3.5)
    assert s.latlon == pytest.approx(latlon_from_ne(-3.0, 2.0, LAT0, LON0), abs=1e-7)
    assert s.alt_msl_m == pytest.approx(ALT0 + 5.0)


def test_an_all_zero_global_position_is_not_a_position():
    store = TelemetryStore()
    store.handle(m.MAVLink_global_position_int_message(0, 0, 0, 0, 0, 0, 0, 0, 65535), 1.0)
    assert store.state.global_t == 1.0 and not store.state.position_known
    store.handle(origin(), 2.0)
    store.handle(local_position(north=5.0), 2.0)
    assert store.state.position_known
    assert store.state.latlon == pytest.approx(latlon_from_ne(5.0, 0.0, LAT0, LON0), abs=1e-9)


def test_vfr_hud_and_flight_instrument_fallbacks():
    store = TelemetryStore()
    store.handle(m.MAVLink_vfr_hud_message(1.5, 2.5, 360, 42, 590.0, -0.75), 1.0)
    s = store.state
    assert (s.hud_airspeed_ms, s.hud_groundspeed_ms, s.hud_climb_ms, s.hud_throttle_pct, s.hud_t) == (1.5, 2.5, -0.75, 42, 1.0)
    # Without attitude and local position the instruments read the HUD message.
    assert s.heading_deg == 0.0 and s.groundspeed_ms == 2.5 and s.climb_rate_ms == -0.75
    store.handle(m.MAVLink_vfr_hud_message(0.0, 2.5, 275, 42, 590.0, 0.0), 1.1)
    assert s.heading_deg == 275.0
    # Attitude and the EKF velocity take over when they are present.
    store.handle(m.MAVLink_attitude_message(0, 0.0, 0.0, -math.pi / 2.0, 0.0, 0.0, 0.0), 1.2)
    assert s.heading_deg == pytest.approx(270.0)
    store.handle(local_position(vn=3.0, ve=4.0, vd=-1.25), 1.3)
    assert s.groundspeed_ms == pytest.approx(5.0) and s.climb_rate_ms == pytest.approx(1.25)


def test_rc_channels():
    store = TelemetryStore()
    s = store.state
    assert s.rc_channels == [0] * RC_CHANNEL_COUNT == [0] * 8 and s.rc_t < 0.0
    assert store.state.to_dict(0.0)["rc_valid"] is False
    values = [1501, 1502, 1003, 1504, 1165, 1000, 1507, 1508, 1900, 1100]
    store.handle(rc_channels(values, chancount=10, rssi=187), 2.0)
    assert s.rc_channels == values[:8] and s.rc_chancount == 10 and s.rc_rssi == 187 and s.rc_t == 2.0
    snapshot = s.to_dict(2.0)
    assert snapshot["rc_channels"] == values[:8] and snapshot["rc_rssi"] == 187 and snapshot["rc_valid"] is True
    # A receiver that reports no channels is not a valid input.
    store.handle(rc_channels([0] * 8, chancount=0), 3.0)
    assert s.to_dict(3.0)["rc_valid"] is False


def test_mission_current_and_item_reached():
    store = TelemetryStore()
    s = store.state
    assert (s.mission_seq, s.mission_total, s.mission_state, s.mission_reached_seq) == (-1, -1, "UNKNOWN", -1)
    store.handle(m.MAVLink_mission_current_message(3, total=8, mission_state=3, mission_mode=1), 5.0)
    assert (s.mission_seq, s.mission_total, s.mission_state_id, s.mission_state, s.mission_t) == (3, 8, 3, "ACTIVE", 5.0)
    store.handle(m.MAVLink_mission_item_reached_message(2), 5.1)
    assert s.mission_reached_seq == 2
    # 65535 in the total means the autopilot does not report it.
    store.handle(m.MAVLink_mission_current_message(1, total=65535, mission_state=0), 6.0)
    assert (s.mission_seq, s.mission_total, s.mission_state) == (1, -1, "UNKNOWN")
    names = {}
    for number in range(7):
        store.handle(m.MAVLink_mission_current_message(0, total=0, mission_state=number), 7.0)
        names[number] = s.mission_state
    assert names == {0: "UNKNOWN", 1: "NO_MISSION", 2: "NOT_STARTED", 3: "ACTIVE", 4: "PAUSED", 5: "COMPLETE", 6: "UNKNOWN"}
    assert MISSION_STATES[5] == "COMPLETE"
    snapshot = s.to_dict(7.0)
    assert (snapshot["mission_current_seq"], snapshot["mission_count"], snapshot["mission_state"]) == (0, 0, "UNKNOWN")


def test_vibration():
    store = TelemetryStore()
    assert store.state.vib_rms == 0.0
    store.handle(m.MAVLink_vibration_message(0, 3.0, 4.0, 12.0, 1, 2, 3), 2.0)
    s = store.state
    assert (s.vib_x, s.vib_y, s.vib_z, s.vib_clipping, s.vib_t) == (3.0, 4.0, 12.0, 6, 2.0)
    assert s.vib_rms == pytest.approx(math.sqrt((9.0 + 16.0 + 144.0) / 3.0))
    assert s.to_dict(2.0)["vibration"] == {"x": 3.0, "y": 4.0, "z": 12.0, "rms": round(s.vib_rms, 3), "clipping": 6}


def test_trail_only_grows_while_armed_with_a_known_position():
    store = TelemetryStore()
    store.handle(heartbeat(armed=False), 0.0)
    for index in range(5):
        store.handle(global_position(north=2.0 * index), 0.1 * index)
    assert len(store.state.trail) == 0
    armed = TelemetryStore()
    armed.handle(heartbeat(armed=True), 0.0)
    armed.handle(local_position(north=5.0), 0.1)  # no origin, no position
    assert len(armed.state.trail) == 0


def test_trail_adds_a_point_every_half_metre():
    store = TelemetryStore()
    store.handle(heartbeat(), 0.0)
    for index in range(11):  # 0.0 to 3.0 m in 0.3 m steps, 0.1 s apart
        store.handle(global_position(north=0.3 * index), 0.1 * index)
    trail = list(store.state.trail)
    norths = [ne_from_latlon(lat, lon, LAT0, LON0)[0] for lat, lon, _, _ in trail]
    assert norths == pytest.approx([0.0, 0.6, 1.2, 1.8, 2.4, 3.0], abs=0.02)
    assert [point[3] for point in trail] == pytest.approx([0.0, 0.2, 0.4, 0.6, 0.8, 1.0])
    assert all(len(point) == 4 for point in trail)
    assert TRAIL_MIN_STEP_M == 0.5 and TRAIL_MAX_INTERVAL_S == 2.0


def test_trail_does_not_stack_points_in_a_hover():
    store = TelemetryStore()
    store.handle(heartbeat(), 0.0)
    for index in range(100):  # ten seconds in one place
        store.handle(global_position(north=4.0, east=0.01 * (index % 3)), 0.1 * index)
    trail = store.state.trail
    assert len(trail) == 1
    # The time of the last point is refreshed so the console can tell the trail is live.
    assert trail[-1][3] >= 9.9 - TRAIL_MAX_INTERVAL_S
    store.handle(global_position(north=5.0), 10.0)
    assert len(trail) == 2


def test_trail_records_a_climb_and_uses_the_height_above_home():
    store = TelemetryStore()
    store.handle(heartbeat(), 0.0)
    store.handle(origin(), 0.0)
    store.handle(home(), 0.0)
    store.handle(global_position(), 0.1)
    for index in range(1, 9):  # straight up, 0.2 m per step
        store.handle(local_position(down=-0.2 * index), 0.1 + 0.1 * index)
        store.handle(global_position(alt_rel=0.2 * index), 0.1 + 0.1 * index)
    heights = [point[2] for point in store.state.trail]
    assert heights == pytest.approx([0.0, 0.6, 1.2], abs=1e-6)
    assert len({(point[0], point[1]) for point in store.state.trail}) == 1


def test_trail_from_the_local_position_when_no_global_position_is_reported():
    store = TelemetryStore()
    store.handle(heartbeat(), 0.0)
    store.handle(origin(), 0.0)
    for index in range(6):
        store.handle(local_position(east=0.4 * index, down=-3.0), 0.1 * index)
    trail = list(store.state.trail)
    easts = [ne_from_latlon(lat, lon, LAT0, LON0)[1] for lat, lon, _, _ in trail]
    assert easts == pytest.approx([0.0, 0.8, 1.6], abs=0.02)
    # Once a fused global position arrives the local position no longer adds points.
    store.handle(global_position(east=1.6, alt_rel=3.0), 1.0)
    count = len(store.state.trail)
    for index in range(10):
        store.handle(local_position(east=20.0 + index, down=-3.0), 1.1 + 0.01 * index)
    assert len(store.state.trail) == count


def test_trail_is_bounded():
    store = TelemetryStore()
    store.handle(heartbeat(), 0.0)
    for index in range(TRAIL_MAX_POINTS + 150):
        store.handle(global_position(north=0.05 * index, east=1.0 * (index % 2)), 0.1 * index)
    trail = store.state.trail
    assert len(trail) == TRAIL_MAX_POINTS == 600
    # The oldest points were dropped, the newest is the last position.
    assert trail[0][3] == pytest.approx(15.0) and trail[-1][3] == pytest.approx(0.1 * (TRAIL_MAX_POINTS + 149))


def test_snapshot_has_the_flat_fields_the_console_reads():
    store = TelemetryStore()
    store.handle(heartbeat(), 9.0)
    store.handle(origin(), 9.0)
    store.handle(home(), 9.0)
    store.handle(gps_raw(fix=3), 9.0)
    store.handle(local_position(north=3.0, east=4.0, down=-7.5, vn=1.2, ve=0.0, vd=-0.5), 9.0)
    store.handle(m.MAVLink_attitude_message(0, math.radians(5.0), math.radians(-3.0), math.radians(90.0), 0.0, 0.0, 0.0), 9.0)
    store.handle(m.MAVLink_vfr_hud_message(0.4, 1.2, 90, 55, 591.5, 0.5), 9.0)
    store.handle(global_position(north=3.0, east=4.0, alt_rel=7.5), 9.0)
    store.handle(rc_channels([1500, 1500, 1400, 1500, 1165, 1000, 1500, 1500]), 9.0)
    store.handle(m.MAVLink_mission_current_message(2, total=6, mission_state=3), 9.0)
    store.handle(m.MAVLink_vibration_message(0, 1.0, 1.0, 1.0, 0, 0, 0), 9.0)
    snapshot = store.state.to_dict(10.0)
    lat, lon = latlon_from_ne(3.0, 4.0, LAT0, LON0)
    expected = {
        "roll_deg": 5.0, "pitch_deg": -3.0, "yaw_deg": 90.0, "heading_deg": 90.0, "groundspeed_ms": 1.2,
        "airspeed_ms": 0.4, "climb_rate_ms": 0.5, "throttle_pct": 55, "alt_rel_m": 7.5, "alt_msl_m": 591.5,
        "position_known": True, "gps_sats": 12, "gps_hdop": 0.8, "gps_fix_type": 3, "home_alt_m": 584.0,
        "rc_rssi": 200, "rc_valid": True, "mission_current_seq": 2, "mission_count": 6, "mission_state": "ACTIVE",
    }
    for key, value in expected.items():
        assert snapshot[key] == pytest.approx(value, abs=0.011) if isinstance(value, float) else snapshot[key] == value, key
    assert (snapshot["lat"], snapshot["lon"]) == pytest.approx((lat, lon), abs=2e-7)
    assert (snapshot["home_lat"], snapshot["home_lon"]) == pytest.approx((LAT0, LON0), abs=2e-7)
    assert snapshot["home"]["lat"] == snapshot["home_lat"] and snapshot["home"]["alt_m"] == 584.0
    assert snapshot["rc_channels"] == [1500, 1500, 1400, 1500, 1165, 1000, 1500, 1500]
    assert snapshot["vibration"]["rms"] == 1.0
    json.dumps(snapshot)
    # A fresh state serialises too, with nothing known.
    empty = TelemetryStore().state.to_dict(0.0)
    assert empty["position_known"] is False and (empty["lat"], empty["lon"]) == (0.0, 0.0)
    assert empty["mission_state"] == "UNKNOWN" and empty["mission_count"] == -1 and empty["rc_valid"] is False
    json.dumps(empty)


# MAVLink client ------------------------------------------------------------


@pytest.fixture()
def link():
    conn = LoopbackConnection()
    client = MavlinkClient(connection=conn, clock=lambda: 12.5)
    return conn, client


def sent(conn):
    return decode(conn.to_vehicle.read_all())


def test_global_position_target_encoding(link):
    conn, client = link
    client.send_position_target_global(-35.3631234, 149.1654321, 12.5)
    client.send_position_target_global(-35.3631234, 149.1654321, 8.0, yaw=1.25)
    first, second = sent(conn)
    assert first.get_type() == "SET_POSITION_TARGET_GLOBAL_INT"
    assert first.coordinate_frame == m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT == 6
    assert first.type_mask == MASK_POSITION == 0x0DF8 and second.type_mask == MASK_POSITION_YAW
    assert (first.lat_int, first.lon_int, first.alt) == (-353631234, 1491654321, 12.5)
    assert (first.vx, first.vy, first.vz, first.afx, first.afy, first.afz, first.yaw, first.yaw_rate) == (0.0,) * 8
    assert (first.target_system, first.target_component, first.time_boot_ms) == (1, 1, 12500)
    assert second.yaw == pytest.approx(1.25) and second.alt == 8.0
    assert client.setpoints_sent == 2 and client.global_setpoints_sent == 2 and client.last_setpoint_t == 12.5
    logged = client.setpoint_log[-1]
    assert (logged.kind, logged.north, logged.east, logged.down, logged.yaw, logged.t) == (
        "global", -35.3631234, 149.1654321, -8.0, 1.25, 12.5
    )
    # Local setpoints do not count as global ones.
    client.send_position_target(1.0, 2.0, -3.0)
    assert client.setpoints_sent == 3 and client.global_setpoints_sent == 2


def test_change_speed_command(link):
    conn, client = link
    client.change_speed(2.5)
    (msg,) = sent(conn)
    assert msg.get_type() == "COMMAND_LONG" and msg.command == m.MAV_CMD_DO_CHANGE_SPEED == 178
    # param1 1: ground speed. param3 -1: leave the throttle alone.
    assert (msg.param1, msg.param2, msg.param3) == (1.0, 2.5, -1.0)
    assert (msg.target_system, msg.target_component) == (1, 1) and client.commands_sent == 1


def test_mission_protocol_senders(link):
    conn, client = link
    client.mission_count_send(7)
    client.mission_item_int_send(3, 3, 16, 0, 1, 2.0, 0.0, 0.0, 0.0, -353631234, 1491654321, 12.5)
    client.mission_request_list_send()
    client.mission_request_int_send(4)
    client.mission_request_send(5)
    client.mission_ack_send()
    client.mission_ack_send(m.MAV_MISSION_OPERATION_CANCELLED)
    client.mission_clear_all_send()
    client.mission_set_current_send(2)
    messages = sent(conn)
    assert [msg.get_type() for msg in messages] == [
        "MISSION_COUNT", "MISSION_ITEM_INT", "MISSION_REQUEST_LIST", "MISSION_REQUEST_INT", "MISSION_REQUEST",
        "MISSION_ACK", "MISSION_ACK", "MISSION_CLEAR_ALL", "MISSION_SET_CURRENT",
    ]
    count, item, request_list, request_int, request, ack, cancel, clear, current = messages
    for msg in messages:
        assert (msg.target_system, msg.target_component) == (1, 1)
        assert (msg.get_srcSystem(), msg.get_srcComponent()) == (1, 191)
    for msg in messages[:-1]:
        assert msg.mission_type == 0  # the flight plan, not the fence or the rally points
    assert count.count == 7
    assert (item.seq, item.frame, item.command, item.current, item.autocontinue) == (3, 3, 16, 0, 1)
    assert (item.param1, item.param2, item.param3, item.param4) == (2.0, 0.0, 0.0, 0.0)
    assert (item.x, item.y, item.z) == (-353631234, 1491654321, 12.5)
    assert request_int.seq == 4 and request.seq == 5 and current.seq == 2
    assert ack.type == m.MAV_MISSION_ACCEPTED and cancel.type == m.MAV_MISSION_OPERATION_CANCELLED
    # Protocol messages are not commands.
    assert client.commands_sent == 0


def test_mission_item_sender_coerces_number_types(link):
    conn, client = link
    client.mission_item_int_send(1.0, 3.0, 22.0, False, True, 0, 0, 0, 0, -353632610.0, 1491652300.0, 10)
    (item,) = sent(conn)
    assert (item.seq, item.frame, item.command, item.current, item.autocontinue, item.x, item.y, item.z) == (
        1, 3, 22, 0, 1, -353632610, 1491652300, 10.0
    )


def test_mission_commands(link):
    conn, client = link
    client.mission_set_current_command(4)
    client.mission_start()
    current, start = sent(conn)
    assert current.get_type() == "COMMAND_LONG" and current.command == m.MAV_CMD_DO_SET_MISSION_CURRENT == 224
    assert current.param1 == 4.0
    assert start.command == m.MAV_CMD_MISSION_START == 300
    assert (start.param1, start.param2) == (0.0, 0.0)
    assert client.commands_sent == 2


def test_parameter_senders(link):
    conn, client = link
    client.param_set("RTL_ALT", 1200)
    client.param_set("FENCE_MARGIN", 2.5, m.MAV_PARAM_TYPE_INT8)
    client.param_request_list()
    client.param_request_index(17)
    client.param_request("WPNAV_SPEED")
    set_default, set_typed, request_list, by_index, by_name = sent(conn)
    assert set_default.get_type() == "PARAM_SET" and set_default.param_id.rstrip("\x00") == "RTL_ALT"
    assert set_default.param_value == 1200.0 and set_default.param_type == m.MAV_PARAM_TYPE_REAL32
    assert set_typed.param_type == m.MAV_PARAM_TYPE_INT8 and set_typed.param_value == 2.5
    assert request_list.get_type() == "PARAM_REQUEST_LIST"
    assert by_index.get_type() == "PARAM_REQUEST_READ" and by_index.param_index == 17
    assert by_index.param_id.rstrip("\x00") == ""
    assert by_name.param_index == -1 and by_name.param_id.rstrip("\x00") == "WPNAV_SPEED"
    for msg in (set_default, set_typed, request_list, by_index, by_name):
        assert (msg.target_system, msg.target_component) == (1, 1)
    # A sixteen character name fills the field exactly.
    client.param_set("A234567890123456", 1.0)
    assert sent(conn)[0].param_id.rstrip("\x00") == "A234567890123456"


def test_stream_requests_cover_the_ground_station_messages(link):
    conn, client = link
    wanted = {
        m.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 5.0,
        m.MAVLINK_MSG_ID_VFR_HUD: 5.0,
        m.MAVLINK_MSG_ID_RC_CHANNELS: 5.0,
        m.MAVLINK_MSG_ID_MISSION_CURRENT: 2.0,
        m.MAVLINK_MSG_ID_VIBRATION: 2.0,
    }
    for message_id, rate in wanted.items():
        assert STREAM_RATES_HZ[message_id] == rate
    client.request_streams()
    intervals = {int(msg.param1): msg.param2 for msg in sent(conn) if msg.command == m.MAV_CMD_SET_MESSAGE_INTERVAL}
    assert set(intervals) == set(STREAM_RATES_HZ) | set(SIM_STREAM_RATES_HZ)
    for message_id, rate in wanted.items():
        assert intervals[message_id] == pytest.approx(1e6 / rate)
    client.request_streams(include_sim=False)
    assert {int(msg.param1) for msg in sent(conn)} == set(STREAM_RATES_HZ)


def test_listeners_see_every_decoded_message_after_the_telemetry_store(link):
    conn, client = link
    vehicle = m.MAVLink(conn.from_vehicle, srcSystem=1, srcComponent=1)
    seen: list[tuple[str, float, bool]] = []
    second: list[str] = []
    client.listeners.append(lambda msg, now: seen.append((msg.get_type(), now, client.state.armed)))
    client.listeners.append(lambda msg, now: second.append(msg.get_type()))
    vehicle.heartbeat_send(
        m.MAV_TYPE_QUADROTOR, m.MAV_AUTOPILOT_ARDUPILOTMEGA,
        m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | m.MAV_MODE_FLAG_SAFETY_ARMED, 4, m.MAV_STATE_ACTIVE,
    )
    conn.from_vehicle.write(b"\x00\x17 line noise, not a frame \x01\x02")
    vehicle.param_value_send(b"RTL_ALT", 1500.0, m.MAV_PARAM_TYPE_REAL32, 90, 60)
    vehicle.mission_ack_send(1, 191, m.MAV_MISSION_ACCEPTED, 0)
    vehicle.command_ack_send(m.MAV_CMD_DO_SET_MODE, 0)
    returned = client.poll()
    kinds = [kind for kind, _, _ in seen]
    assert kinds == ["HEARTBEAT", "PARAM_VALUE", "MISSION_ACK", "COMMAND_ACK"] == second
    assert [msg.get_type() for msg in returned] == kinds
    # The store handled the heartbeat before the first listener ran, and every call carries the poll time.
    assert all(armed for _, _, armed in seen) and all(now == 12.5 for _, now, _ in seen)
    assert client.params["RTL_ALT"] == 1500.0 and list(client.acks) == [(12.5, m.MAV_CMD_DO_SET_MODE, 0)]
    # Nothing left: listeners are not called again.
    assert client.poll() == [] and len(seen) == 4


def test_a_client_without_listeners_still_polls(link):
    conn, client = link
    vehicle = m.MAVLink(conn.from_vehicle, srcSystem=1, srcComponent=1)
    vehicle.mission_current_send(2, total=5, mission_state=3, mission_mode=0)
    assert client.listeners == []
    assert [msg.get_type() for msg in client.poll()] == ["MISSION_CURRENT"]
    assert (client.state.mission_seq, client.state.mission_total, client.state.mission_state) == (2, 5, "ACTIVE")


# Recorder ------------------------------------------------------------------


def flying(now, **overrides):
    """A hovering vehicle with a fused global position and a known home."""
    lat, lon = latlon_from_ne(3.0, 4.0, LAT0, LON0)
    base = dict(
        global_t=now, global_lat=lat, global_lon=lon, global_alt_msl_m=ALT0 + 10.0, home_lat=LAT0, home_lon=LON0,
        home_alt_m=ALT0, north=3.0, east=4.0, vn=1.5, ve=2.0, vd=-0.5, batt_current=17.25, gps_sats=14,
        yaw=math.radians(45.0), roll=math.radians(2.0), pitch=math.radians(-4.0), mission_seq=3,
        vib_x=1.0, vib_y=1.0, vib_z=1.0, ekf_vel_var=0.05,
    )
    base.update(overrides)
    return make_state(now, **base)


def test_telemetry_sample_row():
    row = telemetry_sample(12.3456, flying(50.0), "MISSION")
    lat, lon = latlon_from_ne(3.0, 4.0, LAT0, LON0)
    assert list(row) == [
        "t", "lat", "lon", "alt_m", "agl_m", "batt_v", "batt_a", "ekf_var", "vib_rms", "gs_ms", "climb_ms",
        "roll_deg", "pitch_deg", "hdg_deg", "sats", "dist_home_m", "mode", "armed", "state", "mission_seq",
    ]
    assert row["t"] == 12.35 and (row["lat"], row["lon"]) == (round(lat, 7), round(lon, 7))
    assert (row["alt_m"], row["batt_v"], row["batt_a"], row["ekf_var"], row["vib_rms"]) == (10.0, 16.0, 17.25, 0.05, 1.0)
    assert (row["gs_ms"], row["climb_ms"], row["roll_deg"], row["pitch_deg"], row["hdg_deg"]) == (2.5, 0.5, 2.0, -4.0, 45.0)
    assert (row["sats"], row["dist_home_m"], row["mode"], row["armed"], row["state"], row["mission_seq"]) == (
        14, 5.0, "GUIDED", True, "MISSION", 3
    )
    assert row["agl_m"] == pytest.approx(10.0 * math.cos(math.radians(2.0)) * math.cos(math.radians(-4.0)), abs=0.01)
    json.dumps(row)


def test_samples_are_taken_at_two_hertz_armed_and_every_two_seconds_disarmed():
    assert (SAMPLE_PERIOD_ARMED_S, SAMPLE_PERIOD_DISARMED_S) == (0.5, 2.0)
    rec = FlightRecorder()
    stored = [rec.sample(0.1 * tick, flying(0.1 * tick), "IDLE") is not None for tick in range(31)]
    assert [tick for tick, kept in enumerate(stored) if kept] == [0, 5, 10, 15, 20, 25, 30]
    assert [row["t"] for row in rec.samples] == pytest.approx([0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0])
    idle = FlightRecorder()
    stored = [idle.sample(0.1 * tick, flying(0.1 * tick, armed=False), "IDLE") is not None for tick in range(61)]
    assert [tick for tick, kept in enumerate(stored) if kept] == [0, 20, 40, 60]
    # Arming switches to the fast rate at once.
    assert idle.sample(6.5, flying(6.5), "IDLE") is not None


def test_no_sample_without_a_link_or_a_position():
    rec = FlightRecorder()
    assert rec.sample(1.0, flying(1.0, connected=False), "IDLE") is None
    unknown = make_state(1.0, origin_known=False)
    assert not unknown.position_known and rec.sample(1.0, unknown, "IDLE") is None
    assert len(rec.samples) == 0
    # A skipped sample does not delay the next one.
    assert rec.sample(1.1, flying(1.1), "IDLE") is not None


def test_samples_go_to_telemetry_jsonl(tmp_path):
    rec = FlightRecorder(tmp_path / "session")
    for tick in range(11):
        rec.sample(100.0 + 0.25 * tick, flying(100.0 + 0.25 * tick), "MISSION")
    rec.close()
    text = (tmp_path / "session" / "telemetry.jsonl").read_text(encoding="ascii")
    rows = [json.loads(line) for line in text.splitlines()]
    assert rows == list(rec.samples) and len(rows) == 6 and text.endswith("\n")
    assert [row["t"] for row in rows] == [0.0, 0.5, 1.0, 1.5, 2.0, 2.5]
    assert all(row["state"] == "MISSION" and row["armed"] is True for row in rows)
    # Samples after close are kept in memory and do not raise.
    assert rec.sample(200.0, flying(200.0), "IDLE") is not None and len(rec.samples) == 7
    assert len((tmp_path / "session" / "telemetry.jsonl").read_text(encoding="ascii").splitlines()) == 6


def test_home_event_is_logged_once_when_home_becomes_known(tmp_path):
    rec = FlightRecorder(tmp_path / "session")
    rec.sample(1.0, flying(1.0, home_known=False), "IDLE")
    assert [event["kind"] for event in rec.events] == []
    # The event does not wait for a due sample or a known position.
    rec.sample(1.1, flying(1.1, connected=False), "IDLE")
    assert [event["kind"] for event in rec.events] == ["HOME"]
    for tick in range(20):
        rec.sample(2.0 + tick, flying(2.0 + tick, home_lat=LAT0 + 0.001), "IDLE")
    homes = [event for event in rec.events if event["kind"] == "HOME"]
    assert len(homes) == 1 and homes[0]["message"] == "home position set"
    # Seven decimals: the event places home to about a centimetre.
    assert homes[0]["data"] == {"lat": round(LAT0, 7), "lon": round(LON0, 7), "alt_m": 584.0}
    rec.close()
    lines = (tmp_path / "session" / "events.jsonl").read_text(encoding="ascii").splitlines()
    assert [json.loads(line)["kind"] for line in lines] == ["HOME"]


def test_event_listeners_receive_every_record():
    rec = FlightRecorder()
    seen: list[dict] = []
    other: list[str] = []
    rec.event_listeners.append(seen.append)
    rec.event_listeners.append(lambda record: other.append(record["kind"]))
    first = rec.event(5.0, "MISSION_UPLOAD", "mission uploaded", {"items": 4})
    rec.update(6.0, flying(6.0, armed=False), "MISSION", "mission", "start")
    rec.sample(6.0, flying(6.0), "MISSION")
    assert [record["kind"] for record in seen] == ["MISSION_UPLOAD", "STATE", "HOME"] == other
    assert seen[0] is first and seen[0]["data"] == {"items": 4} and seen[0]["t"] == 0.0
    assert seen == list(rec.events)


def test_event_coordinates_keep_seven_decimals():
    rec = FlightRecorder()
    record = rec.event(
        1.0,
        "GOTO",
        "fly to",
        {
            "lat": -35.36312345678,
            "lon": 149.16543219876,
            "alt_m": 12.123456,
            "target": {"lat": -35.3631234, "lon": 149.1654321, "alt_m": 9.87654321},
            "target_lat": -35.3631239,
            "home_lon": 149.1652304,
            "flat": 0.123456789,
        },
    )
    data = record["data"]
    assert (data["lat"], data["lon"]) == (-35.3631235, 149.1654322)
    assert data["target"] == {"lat": -35.3631234, "lon": 149.1654321, "alt_m": 9.8765}
    assert (data["target_lat"], data["home_lon"]) == (-35.3631239, 149.1652304)
    # Everything else keeps the four decimals of the event log.
    assert (data["alt_m"], data["flat"]) == (12.1235, 0.1235)


def test_sample_buffer_is_bounded():
    rec = FlightRecorder()
    assert rec.samples.maxlen == MAX_SAMPLES == 14400
    small = FlightRecorder()
    small.samples = type(small.samples)(maxlen=5)
    for tick in range(12):
        small.sample(float(tick), flying(float(tick)), "IDLE")
    assert [row["t"] for row in small.samples] == [7.0, 8.0, 9.0, 10.0, 11.0]
