import math

import pytest

from helpers import decode
from x500_companion.mavlink_client import (
    COMPANION_COMPONENT_ID,
    DEFAULT_BAUD,
    MASK_POSITION,
    MASK_POSITION_YAW,
    MASK_POSVEL_YAW,
    MASK_VELOCITY,
    MASK_VELOCITY_YAW,
    STREAM_RATES_HZ,
    LinkError,
    MavlinkClient,
    parse_uri,
)
from x500_companion.sim.kinematic_vehicle import KinematicVehicleSim
from x500_companion.sim.loopback import LoopbackConnection, mavlink2 as m


@pytest.mark.parametrize(
    "uri,expected",
    [
        ("udpin:0.0.0.0:14580", ("udpin:0.0.0.0:14580", DEFAULT_BAUD)),
        ("udpout:127.0.0.1:14580", ("udpout:127.0.0.1:14580", DEFAULT_BAUD)),
        ("tcp:127.0.0.1:5760", ("tcp:127.0.0.1:5760", DEFAULT_BAUD)),
        ("serial:/dev/ttyAMA0:921600", ("/dev/ttyAMA0", 921600)),
        ("serial:/dev/ttyAMA0", ("/dev/ttyAMA0", DEFAULT_BAUD)),
        ("serial:/dev/ttyUSB0:57600", ("/dev/ttyUSB0", 57600)),
        ("/dev/ttyAMA0", ("/dev/ttyAMA0", DEFAULT_BAUD)),
    ],
)
def test_parse_uri_accepts_udp_tcp_and_serial(uri, expected):
    assert parse_uri(uri) == expected


@pytest.mark.parametrize("uri", ["", "ftp:host:1", "tcp:nohost", "udpin:0.0.0.0:port", "serial:a:b:c:d"])
def test_parse_uri_rejects_malformed_links(uri):
    with pytest.raises(ValueError):
        parse_uri(uri)


def test_default_link_speed_matches_telem2():
    assert DEFAULT_BAUD == 921600


def test_type_masks_match_the_mavlink_definition():
    assert MASK_POSITION == 0x0DF8
    assert MASK_POSITION_YAW == 0x09F8
    assert MASK_VELOCITY == 0x0DC7
    assert MASK_VELOCITY_YAW == 0x09C7
    assert MASK_POSVEL_YAW == 0x09C0


@pytest.fixture()
def link():
    conn = LoopbackConnection()
    client = MavlinkClient(connection=conn, clock=lambda: 12.5)
    return conn, client


def sent(conn):
    return decode(conn.to_vehicle.read_all())


def test_client_identifies_as_the_onboard_computer(link):
    conn, client = link
    client.send_heartbeat()
    (msg,) = sent(conn)
    assert msg.get_type() == "HEARTBEAT"
    assert msg.get_srcSystem() == 1 and msg.get_srcComponent() == COMPANION_COMPONENT_ID == 191
    assert msg.type == m.MAV_TYPE_ONBOARD_CONTROLLER and msg.autopilot == m.MAV_AUTOPILOT_INVALID


def test_position_target_encoding(link):
    conn, client = link
    client.send_position_target(3.0, -4.0, -6.0)
    client.send_position_target(3.0, -4.0, -6.0, yaw=1.25)
    plain, with_yaw = sent(conn)
    assert plain.get_type() == "SET_POSITION_TARGET_LOCAL_NED"
    assert plain.coordinate_frame == m.MAV_FRAME_LOCAL_NED
    assert plain.type_mask == MASK_POSITION
    assert (plain.x, plain.y, plain.z) == pytest.approx((3.0, -4.0, -6.0))
    assert with_yaw.type_mask == MASK_POSITION_YAW and with_yaw.yaw == pytest.approx(1.25)
    assert client.setpoints_sent == 2 and client.last_setpoint_t == 12.5
    assert client.setpoint_log[-1].kind == "position"


def test_velocity_and_posvel_target_encoding(link):
    conn, client = link
    client.send_velocity_target(1.0, -0.5, 0.2)
    client.send_velocity_target(1.0, -0.5, 0.2, yaw=-0.4)
    client.send_posvel_target(1.0, 2.0, -5.0, 0.3, 0.4, 0.0, yaw=2.0)
    vel, vel_yaw, posvel = sent(conn)
    assert vel.type_mask == MASK_VELOCITY and (vel.vx, vel.vy, vel.vz) == pytest.approx((1.0, -0.5, 0.2))
    assert vel_yaw.type_mask == MASK_VELOCITY_YAW and vel_yaw.yaw == pytest.approx(-0.4)
    assert posvel.type_mask == MASK_POSVEL_YAW
    assert (posvel.x, posvel.y, posvel.z, posvel.vx, posvel.vy) == pytest.approx((1.0, 2.0, -5.0, 0.3, 0.4))


@pytest.mark.parametrize("name,number", [("GUIDED", 4), ("LOITER", 5), ("LAND", 9), ("RTL", 6), ("ALT_HOLD", 2)])
def test_mode_switch_command(link, name, number):
    conn, client = link
    client.set_mode(name)
    (msg,) = sent(conn)
    assert msg.get_type() == "COMMAND_LONG" and msg.command == m.MAV_CMD_DO_SET_MODE
    assert msg.param1 == m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED and msg.param2 == number


def test_ekf_source_set_command_and_validation(link):
    conn, client = link
    client.set_ekf_source_set(2)
    (msg,) = sent(conn)
    assert msg.command == m.MAV_CMD_SET_EKF_SOURCE_SET == 42007 and msg.param1 == 2
    assert client.telemetry.pending_ekf_source == 2
    with pytest.raises(ValueError):
        client.set_ekf_source_set(4)


def test_param_set_get_and_message_requests(link):
    conn, client = link
    client.param_set("SIM_GPS1_ENABLE", 0)
    client.param_request("EK3_SRC2_VELXY")
    client.set_message_interval(m.MAVLINK_MSG_ID_ATTITUDE, 20.0)
    client.request_message(m.MAVLINK_MSG_ID_HOME_POSITION)
    client.arm(True)
    client.takeoff(6.0)
    p_set, p_get, interval, request, arm, takeoff = sent(conn)
    assert p_set.get_type() == "PARAM_SET" and p_set.param_id == "SIM_GPS1_ENABLE" and p_set.param_value == 0
    assert p_get.get_type() == "PARAM_REQUEST_READ" and p_get.param_id == "EK3_SRC2_VELXY"
    assert interval.command == m.MAV_CMD_SET_MESSAGE_INTERVAL and interval.param2 == pytest.approx(50000.0)
    assert request.command == m.MAV_CMD_REQUEST_MESSAGE and request.param1 == m.MAVLINK_MSG_ID_HOME_POSITION
    assert arm.command == m.MAV_CMD_COMPONENT_ARM_DISARM and arm.param1 == 1
    assert takeoff.command == m.MAV_CMD_NAV_TAKEOFF and takeoff.param7 == pytest.approx(6.0)


def test_landing_target_encoding(link):
    conn, client = link
    client.send_landing_target(0.05, -0.02, 3.4, 0.4, 0.4)
    (msg,) = sent(conn)
    assert msg.get_type() == "LANDING_TARGET" and msg.frame == m.MAV_FRAME_BODY_FRD
    assert (msg.angle_x, msg.angle_y, msg.distance) == pytest.approx((0.05, -0.02, 3.4))


def test_request_streams_covers_every_message_the_stack_reads(link):
    conn, client = link
    client.request_streams()
    ids = {int(msg.param1) for msg in sent(conn) if msg.command == m.MAV_CMD_SET_MESSAGE_INTERVAL}
    for name in (
        "HEARTBEAT", "ATTITUDE", "LOCAL_POSITION_NED", "DISTANCE_SENSOR", "OPTICAL_FLOW", "EKF_STATUS_REPORT",
        "GPS_RAW_INT", "SYS_STATUS", "BATTERY_STATUS", "HOME_POSITION", "SIM_STATE", "EXTENDED_SYS_STATE",
    ):
        assert getattr(m, "MAVLINK_MSG_ID_" + name) in ids
    assert STREAM_RATES_HZ[m.MAVLINK_MSG_ID_HEARTBEAT] >= 4.0


def test_poll_feeds_telemetry_from_a_vehicle():
    sim = KinematicVehicleSim()
    client = MavlinkClient(connection=sim.link, clock=lambda: sim.t)
    sim.place_airborne(4.0, -3.0, 5.0)
    for _ in range(60):
        sim.step(0.05)
        client.poll()
    s = client.state
    assert s.connected and s.mode == "GUIDED" and s.armed
    assert (s.north, s.east) == pytest.approx((4.0, -3.0), abs=0.05)
    assert s.range_m == pytest.approx(5.0, abs=0.05) and s.range_valid
    assert s.home_known and s.truth_known
    assert s.batt_voltage > 14.0


def test_setpoints_reach_the_vehicle_over_the_wire():
    sim = KinematicVehicleSim()
    client = MavlinkClient(connection=sim.link, clock=lambda: sim.t)
    sim.place_airborne(0.0, 0.0, 5.0)
    for _ in range(200):
        client.send_position_target(6.0, 0.0, -5.0)
        sim.step(0.05)
        client.poll()
    assert sim.setpoints_received == 200
    assert sim.north == pytest.approx(6.0, abs=0.2)


def test_source_set_ack_round_trip_updates_the_state():
    sim = KinematicVehicleSim()
    client = MavlinkClient(connection=sim.link, clock=lambda: sim.t)
    client.set_ekf_source_set(2)
    sim.step(0.05)
    client.poll()
    assert sim.ekf_source == 2
    assert client.state.ekf_source_set == 2 and client.state.ekf_source_confirmed
    assert any(cmd == m.MAV_CMD_SET_EKF_SOURCE_SET and result == 0 for _, cmd, result in client.acks)


def test_param_value_replies_are_cached():
    sim = KinematicVehicleSim()
    client = MavlinkClient(connection=sim.link, clock=lambda: sim.t)
    client.param_set("SIM_GPS1_ENABLE", 0)
    sim.step(0.05)
    client.poll()
    assert client.params["SIM_GPS1_ENABLE"] == 0.0 and not sim.gps_enabled


def test_closed_link_raises():
    client = MavlinkClient("tcp:127.0.0.1:1")
    with pytest.raises(LinkError):
        client.poll()
    assert math.isinf(client.state.heartbeat_age(0.0))
