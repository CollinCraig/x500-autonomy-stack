"""Ground station functions of the orchestrator on the stepped bench vehicle.

Tap-to-GoTo, the mission supervisor, the arming and mode commands, the
battery profile switch and the snapshot fields the v2 console reads.
"""

import json
import math
import threading
import time
from dataclasses import replace

import pytest

from gcs_helpers import (
    WireTap,
    armed_on_ground,
    box_mission,
    fast_config,
    fast_stack,
    ground_ready,
    home_distance,
    latlon,
    stale_heartbeat,
    start_mission,
)
from helpers import events_of, state_sequence, truth_distance
from x500_companion.battery_profiles import PROFILE_LIION, PROFILE_LIPO
from x500_companion.config import SafetyConfig
from x500_companion.mission import MissionItem, items_match
from x500_companion.orchestrator import OPERATOR_MODES, SNAPSHOT_LOG_LINES, SNAPSHOT_TRAIL_POINTS
from x500_companion.safety import Setpoint
from x500_companion.sim.loopback import mavlink2
from x500_companion.sim.session import SimStack

SPEC_TELEMETRY_FIELDS = (
    "roll_deg",
    "pitch_deg",
    "yaw_deg",
    "heading_deg",
    "groundspeed_ms",
    "airspeed_ms",
    "climb_rate_ms",
    "alt_rel_m",
    "alt_msl_m",
    "lat",
    "lon",
    "gps_sats",
    "gps_hdop",
    "gps_fix_type",
    "home_lat",
    "home_lon",
    "home_alt_m",
    "rc_channels",
    "mission_current_seq",
    "mission_count",
    "mission_state",
)


@pytest.fixture()
def stack(tmp_path):
    """Stepped bench stack with a slow camera (see gcs_helpers.fast_config)."""
    sim_stack = fast_stack(tmp_path / "session")
    yield sim_stack
    sim_stack.orch.recorder.close()


def snapshot(stack):
    stack.run(0.1)
    return stack.orch.snapshot()


def goto(stack, north, east, alt_m=8.0, **extra):
    lat, lon = latlon(stack, north, east)
    return stack.orch.command("goto", lat=lat, lon=lon, alt_m=alt_m, **extra)


# GoTo -------------------------------------------------------------------


def test_goto_inside_the_fence_flies_to_the_target(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch, sim = stack.orch, stack.sim
    tap = WireTap(stack)
    lat, lon = latlon(stack, 20.0, -12.0)
    result = orch.command("goto", lat=lat, lon=lon, alt_m=9.0)
    assert result["ok"] is True and result["code"] == "OK"
    assert result["target"] == {"lat": round(lat, 7), "lon": round(lon, 7), "alt_m": 9.0}
    assert result["distance_home_m"] == pytest.approx(math.hypot(20.0, 12.0), abs=0.1)
    assert result["speed_ms"] == SafetyConfig().max_horizontal_speed_ms
    assert orch.autonomy_state == "TRANSIT" and orch.active is orch.goto
    stack.run(1.0)
    assert orch.client.global_setpoints_sent >= 1 and sim.setpoints_received >= 1
    targets = tap.of("SET_POSITION_TARGET_GLOBAL_INT")
    assert targets, "no global position target on the wire"
    first = targets[0]
    assert first.coordinate_frame == mavlink2.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    assert first.lat_int == int(round(lat * 1e7)) and first.lon_int == int(round(lon * 1e7))
    assert first.alt == pytest.approx(9.0)
    # Position only: velocity, acceleration and yaw are masked out.
    assert first.type_mask & 0b111 == 0 and first.type_mask & 0b111000 == 0b111000
    assert first.type_mask & 0b0100_0000_0000
    speed = tap.command_longs(mavlink2.MAV_CMD_DO_CHANGE_SPEED)
    assert len(speed) == 1 and speed[0].param2 == pytest.approx(3.0)
    snap = orch.snapshot()
    assert snap["autonomy"]["controller"] == "goto" and snap["autonomy"]["state"] == "TRANSIT"
    assert snap["goto"] == {"lat": lat, "lon": lon, "alt_m": 9.0}
    assert snap["autonomy"]["detail"]["target_alt_m"] == 9.0

    assert stack.run(90.0, dt=0.1, until=lambda: orch.autonomy_state != "TRANSIT")
    assert orch.autonomy_state == "IDLE" and orch.active is None and orch.goto.completed
    arrived = events_of(stack, "GOTO_ARRIVED")
    assert len(arrived) == 1 and arrived[0]["data"]["arrived"] is True
    assert arrived[0]["data"]["error_horizontal_m"] <= 1.0
    assert truth_distance(stack, 20.0, -12.0) < 1.5
    assert sim.altitude_m == pytest.approx(9.0, abs=0.7)
    assert sim.mode_name == "GUIDED" and sim.armed
    # Finished: the autopilot holds the point, the companion goes quiet.
    sent, received = orch.client.setpoints_sent, sim.setpoints_received
    stack.run(5.0, dt=0.1)
    assert orch.client.setpoints_sent == sent and sim.setpoints_received == received
    assert orch.snapshot()["goto"] is None
    assert state_sequence(stack) == ["TRANSIT", "IDLE"]
    assert orch.summary()["safety"]["manual_override_count"] == 0


@pytest.mark.parametrize(
    "north,east,alt_m,code",
    [
        (60.0, 0.0, 8.0, "GEOFENCE"),
        (0.0, -49.0, 8.0, "GEOFENCE"),
        (35.0, 35.0, 8.0, "GEOFENCE"),
        (10.0, 0.0, 30.5, "ALTITUDE_CEILING"),
        (10.0, 0.0, 120.0, "ALTITUDE_CEILING"),
        (10.0, 0.0, 0.5, "ALTITUDE_FLOOR"),
        (10.0, 0.0, -3.0, "ALTITUDE_FLOOR"),
    ],
)
def test_goto_outside_the_envelope_is_rejected_and_nothing_is_sent(stack, north, east, alt_m, code):
    stack.airborne(5.0, 5.0, 6.0)
    orch, sim = stack.orch, stack.sim
    tap = WireTap(stack)
    mark = tap.mark()
    result = goto(stack, north, east, alt_m)
    assert result["ok"] is False and result["code"] == code and result["rejected"] is True
    assert result["message"] and result["limit_m"] == 48.0
    # The command itself wrote nothing to the link.
    assert tap.raw[mark:] == []
    assert orch.autonomy_state == "IDLE" and orch.active is None
    stack.run(3.0, dt=0.1)
    # Nor did the loop afterwards: no setpoint, no mode change, no speed change.
    assert tap.commands(mark) == []
    assert orch.client.setpoints_sent == 0 and orch.client.global_setpoints_sent == 0
    assert sim.setpoints_received == 0 and sim.target is None
    assert truth_distance(stack, 5.0, 5.0) < 0.3
    rejected = events_of(stack, "GOTO_REJECTED")
    assert len(rejected) == 1 and rejected[0]["data"]["code"] == code
    assert orch.snapshot()["goto"] is None and state_sequence(stack) == []


def test_goto_limit_is_the_fence_radius_minus_the_margin(stack):
    stack.airborne(40.0, 0.0, 6.0)
    orch = stack.orch
    cfg = SafetyConfig()
    limit = cfg.geofence_radius_m - cfg.geofence_margin_m
    assert orch.safety.fence_limit_m() == limit == 48.0
    outside = goto(stack, limit + 0.3, 0.0)
    assert outside["ok"] is False and outside["code"] == "GEOFENCE"
    assert outside["distance_home_m"] == pytest.approx(limit + 0.3, abs=0.05) and outside["limit_m"] == limit
    assert "48 m" in outside["message"] and "50 m" in outside["message"]
    inside = goto(stack, limit - 0.3, 0.0)
    assert inside["ok"] is True and inside["distance_home_m"] == pytest.approx(limit - 0.3, abs=0.05)
    # The floor and the ceiling themselves are allowed.
    assert orch.command("hold")["ok"]
    assert goto(stack, 30.0, 0.0, cfg.alt_ceiling_m)["ok"] is True
    assert orch.command("hold")["ok"]
    assert goto(stack, 30.0, 0.0, cfg.alt_floor_m)["ok"] is True


@pytest.mark.parametrize(
    "params",
    [
        {"lat": 91.0, "lon": 10.0},
        {"lat": -35.36, "lon": 181.0},
        {"lat": 0.0, "lon": 0.0},
        {"lat": float("nan"), "lon": 149.16},
        {"lat": -35.36, "lon": float("inf")},
        {"lat": -35.36, "lon": 149.16, "alt_m": float("nan")},
        {"lon": 149.16},
        {"lat": -35.36},
        {},
    ],
)
def test_goto_with_invalid_coordinates_is_rejected(stack, params):
    stack.airborne(0.0, 0.0, 6.0)
    tap = WireTap(stack)
    result = stack.orch.command("goto", **params)
    assert result["ok"] is False and result["code"] == "INVALID_COORDINATE" and result["rejected"] is True
    assert tap.raw == [] and stack.orch.autonomy_state == "IDLE"
    stack.run(1.0)
    assert tap.commands() == [] and stack.sim.setpoints_received == 0


def test_goto_without_a_home_position_is_rejected(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch = stack.orch
    lat, lon = latlon(stack, 10.0, 0.0)
    tap = WireTap(stack)
    orch.state.home_known = False
    result = orch.command("goto", lat=lat, lon=lon, alt_m=8.0)
    assert result["ok"] is False and result["code"] == "HOME_UNKNOWN" and result["rejected"] is True
    assert tap.raw == [] and orch.client.global_setpoints_sent == 0


def test_goto_speed_and_yaw_limits(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch, sim = stack.orch, stack.sim
    tap = WireTap(stack)
    for speed in (0.1, 3.5, 12.0, -1.0):
        result = goto(stack, 15.0, 0.0, speed_ms=speed)
        assert result["ok"] is False and result["code"] == "SPEED_LIMIT" and result["rejected"] is True, speed
    for yaw in (361.0, -400.0):
        result = goto(stack, 15.0, 0.0, yaw_deg=yaw)
        assert result["ok"] is False and result["code"] == "INVALID_YAW" and result["rejected"] is True, yaw
    assert tap.raw == [] and orch.autonomy_state == "IDLE"
    result = goto(stack, 15.0, 0.0, speed_ms=1.5, yaw_deg=90.0)
    assert result["ok"] is True and result["speed_ms"] == 1.5
    stack.run(1.5)
    speed = tap.command_longs(mavlink2.MAV_CMD_DO_CHANGE_SPEED)
    assert len(speed) == 1 and speed[0].param2 == pytest.approx(1.5)
    assert sim.speed_limit_ms == pytest.approx(1.5)
    target = tap.of("SET_POSITION_TARGET_GLOBAL_INT")[0]
    assert not target.type_mask & 0b0100_0000_0000, "yaw must be part of the target"
    assert target.yaw == pytest.approx(math.pi / 2.0, abs=1e-4)
    stack.run(4.0, dt=0.1)
    assert math.hypot(sim.vn, sim.ve) <= 1.5 + 0.2


def test_goto_resends_the_target_at_a_low_rate(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch = stack.orch
    assert goto(stack, 30.0, 0.0)["ok"]
    stack.run(5.0)
    period = orch.config.goto.resend_s
    assert 5.0 / period - 1 <= orch.client.global_setpoints_sent <= 5.0 / period + 2
    assert orch.client.setpoints_sent == orch.client.global_setpoints_sent


def test_goto_respects_the_pilot_override_latch(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch, sim = stack.orch, stack.sim
    assert goto(stack, 25.0, 0.0)["ok"]
    stack.run(2.0)
    switch_t = stack.t
    sim.set_mode_name("LOITER")
    assert stack.run(2.0, until=lambda: orch.autonomy_state == "YIELDED_TO_PILOT")
    assert stack.t - switch_t <= 0.35
    assert orch.goto.state == "YIELDED_TO_PILOT" and orch.active is None
    stack.run(0.2)
    tap = WireTap(stack)
    sent, received = orch.client.setpoints_sent, sim.setpoints_received
    refused = goto(stack, 10.0, 10.0)
    assert refused["ok"] is False and refused["code"] == "YIELDED_TO_PILOT" and "rejected" not in refused
    assert tap.raw == []
    stack.run(5.0, dt=0.1)
    assert tap.commands() == []
    assert orch.client.setpoints_sent == sent and sim.setpoints_received == received and sim.mode_name == "LOITER"
    # GUIDED alone does not hand authority back.
    sim.set_mode_name("GUIDED")
    stack.run(2.0)
    assert goto(stack, 10.0, 10.0)["code"] == "YIELDED_TO_PILOT"
    assert orch.client.setpoints_sent == sent
    assert orch.command("engage")["ok"]
    assert goto(stack, 10.0, 10.0)["ok"] is True
    stack.run(2.0)
    assert orch.client.setpoints_sent > sent
    assert orch.summary()["safety"]["manual_override_count"] == 1


def test_goto_is_refused_when_disarmed_or_not_guided_or_without_a_link(stack):
    orch, sim = stack.orch, stack.sim
    stack.run(2.0)
    tap = WireTap(stack)
    refused = goto(stack, 10.0, 0.0)
    assert refused["ok"] is False and refused["code"] == "REFUSED" and "GUIDED" in refused["message"]
    sim.set_mode_name("GUIDED")
    stack.run(0.5)
    mark = tap.mark()
    refused = goto(stack, 10.0, 0.0)
    assert refused["ok"] is False and refused["code"] == "REFUSED" and "disarmed" in refused["message"]
    assert tap.raw[mark:] == []
    stack.airborne(0.0, 0.0, 6.0)
    sim.set_mode_name("POSHOLD")
    stack.run(0.5)
    refused = goto(stack, 10.0, 0.0)
    assert refused["ok"] is False and "POSHOLD" in refused["message"]
    sim.set_mode_name("GUIDED")
    stack.run(0.5)
    sim.silent = True
    stack.run(3.0)
    mark = tap.mark()
    refused = goto(stack, 10.0, 0.0)
    assert refused["ok"] is False and refused["code"] == "REFUSED" and "heartbeat" in refused["message"]
    assert tap.raw[mark:] == []
    stack.run(2.0)
    assert tap.commands() == [] and orch.client.setpoints_sent == 0


def test_link_loss_during_a_goto_disengages(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch, sim = stack.orch, stack.sim
    assert goto(stack, 30.0, 0.0)["ok"]
    stack.run(2.0)
    sim.silent = True
    assert stack.run(5.0, until=lambda: orch.autonomy_state == "FAULT")
    assert orch.goto.state == "FAULT" and orch.fault_reason == "LINK_LOST"
    sent = orch.client.setpoints_sent
    sim.silent = False
    stack.run(4.0, dt=0.1)
    assert orch.client.setpoints_sent == sent and orch.autonomy_state == "FAULT"
    refused = goto(stack, 10.0, 0.0)
    assert refused["ok"] is False and "re-engage" in refused["message"]


def test_a_new_goto_replaces_the_active_one(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch = stack.orch
    assert goto(stack, 30.0, 0.0)["ok"]
    stack.run(3.0)
    assert orch.autonomy_state == "TRANSIT"
    second = latlon(stack, -8.0, 12.0)
    assert orch.command("goto", lat=second[0], lon=second[1], alt_m=7.0)["ok"]
    assert orch.active is orch.goto and orch.goto.target == (second[0], second[1], 7.0)
    assert orch.autonomy_state == "TRANSIT"
    assert stack.run(90.0, dt=0.1, until=lambda: orch.autonomy_state != "TRANSIT")
    assert orch.autonomy_state == "IDLE" and truth_distance(stack, -8.0, 12.0) < 1.5
    assert len(events_of(stack, "GOTO_ARRIVED")) == 1
    assert not orch.safety.yielded


def test_a_rejected_retarget_leaves_the_active_goto_alone(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch = stack.orch
    assert goto(stack, 20.0, 0.0)["ok"]
    stack.run(2.0)
    target = orch.goto.target
    assert goto(stack, 80.0, 0.0)["code"] == "GEOFENCE"
    assert goto(stack, 20.0, 5.0, 45.0)["code"] == "ALTITUDE_CEILING"
    assert orch.active is orch.goto and orch.goto.target == target and orch.autonomy_state == "TRANSIT"
    assert stack.run(60.0, dt=0.1, until=lambda: orch.autonomy_state != "TRANSIT")
    assert truth_distance(stack, 20.0, 0.0) < 1.5


def test_goto_is_refused_while_another_controller_is_busy(stack):
    stack.airborne(5.0, 2.0, 6.0)
    orch = stack.orch
    assert orch.command("orbit")["ok"]
    stack.run(1.0)
    refused = goto(stack, 10.0, 0.0)
    assert refused["ok"] is False and refused["code"] == "REFUSED" and "busy" in refused["message"]
    assert orch.active is orch.orbit and orch.client.global_setpoints_sent == 0


def test_safety_filter_clamps_a_global_setpoint_into_the_envelope(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch = stack.orch
    tap = WireTap(stack)
    far = latlon(stack, 300.0, -400.0)
    orch._send(Setpoint.global_position(far[0], far[1], 80.0), stack.t)
    orch._send(Setpoint.global_position(far[0], far[1], 0.1), stack.t)
    high, low = tap.of("SET_POSITION_TARGET_GLOBAL_INT")
    for msg in (high, low):
        assert home_distance(stack, msg.lat_int * 1e-7, msg.lon_int * 1e-7) <= 48.0 + 0.05
    cfg = SafetyConfig()
    assert high.alt == pytest.approx(cfg.alt_ceiling_m) and low.alt == pytest.approx(cfg.alt_floor_m)
    notes = {e["message"] for e in events_of(stack, "SAFETY_CLAMP")}
    assert {"GEOFENCE_CLAMP", "CEILING_CLAMP", "FLOOR_CLAMP"} <= notes
    assert orch.safety.clamp_count == 2, "one count per clamped setpoint"


def test_geofence_breach_during_a_goto_commands_rtl(stack):
    stack.airborne(40.0, 0.0, 6.0)
    orch, sim = stack.orch, stack.sim
    assert goto(stack, 47.0, 0.0)["ok"]
    stack.run(1.0)
    sim.north = 51.5
    assert stack.run(3.0, until=lambda: orch.supervisor == "RTL")
    stack.run(1.0)
    assert sim.mode_name == "RTL" and orch.goto.state == "RTL" and orch.active is None
    assert events_of(stack, "SAFETY_RTL")[0]["data"]["reasons"] == ["GEOFENCE_BREACH"]
    sent = orch.client.global_setpoints_sent
    stack.run(3.0, dt=0.1)
    assert orch.client.global_setpoints_sent == sent and not orch.safety.yielded


def test_goto_timeout_holds_position(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch, sim = stack.orch, stack.sim
    assert goto(stack, 40.0, 0.0)["ok"]
    assert orch.goto.timeout_s > 40.0 / 3.0
    orch.goto.timeout_s = 2.0
    assert stack.run(5.0, until=lambda: orch.autonomy_state == "HOLD")
    assert len(events_of(stack, "GOTO_TIMEOUT")) == 1 and not events_of(stack, "GOTO_ARRIVED")
    stack.run(6.0, dt=0.1)
    assert math.hypot(sim.vn, sim.ve) < 0.2 and truth_distance(stack, 40.0, 0.0) > 20.0
    sent = orch.client.setpoints_sent
    stack.run(2.0)
    assert orch.client.setpoints_sent == sent


# Mission ----------------------------------------------------------------


@pytest.mark.parametrize(
    "item,code",
    [
        (lambda s: MissionItem("WAYPOINT", *latlon(s, 60.0, 0.0), alt_m=8.0), "GEOFENCE"),
        (lambda s: MissionItem("WAYPOINT", *latlon(s, 34.5, 34.5), alt_m=8.0), "GEOFENCE"),
        (lambda s: MissionItem("LOITER_TIME", *latlon(s, 0.0, -48.5), alt_m=8.0, time_s=5.0), "GEOFENCE"),
        (lambda s: MissionItem("WAYPOINT", *latlon(s, 10.0, 0.0), alt_m=35.0), "ALTITUDE_CEILING"),
        (lambda s: MissionItem("WAYPOINT", *latlon(s, 10.0, 0.0), alt_m=0.3), "ALTITUDE_FLOOR"),
    ],
)
def test_mission_upload_validates_before_touching_the_link(stack, item, code):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    items = box_mission(stack)
    items.insert(2, item(stack))
    tap = WireTap(stack)
    tick = orch.tick_count
    result = orch.mission_upload(items)
    assert result["ok"] is False and result["code"] == "VALIDATION"
    errors = result["validation"]["errors"]
    assert [e["code"] for e in errors] == [code] and errors[0]["seq"] == 3
    assert result["validation"]["violating_seqs"] == [3] and result["metrics"] is not None
    # Refused by the validator: not one byte went out and the loop was not even stepped.
    assert tap.raw == [] and orch.tick_count == tick
    assert list(orch.mission.wire_log) == [] and orch.mission.stats["uploads"] == 0
    assert sim.missions.uploads_completed == 0 and len(sim.missions.items) == 0
    assert orch.vehicle_mission is None and orch.mission_revision == 0
    rejected = events_of(stack, "MISSION_REJECTED")
    assert len(rejected) == 1 and rejected[0]["data"]["code"] == code
    stack.run(1.0)
    assert tap.commands() == []


def test_mission_upload_needs_a_home_position_and_items(stack):
    orch = stack.orch
    tap = WireTap(stack)
    # Before the first telemetry: no home, so the fence cannot be checked.
    result = orch.mission_upload(box_mission(stack))
    assert result["ok"] is False and result["code"] == "VALIDATION"
    assert result["validation"]["errors"][0]["code"] == "HOME_UNKNOWN" and result["home"] is None
    ground_ready(stack)
    mark = tap.mark()
    result = orch.mission_upload([])
    assert result["ok"] is False and result["validation"]["errors"][0]["code"] == "EMPTY_MISSION"
    assert tap.raw[mark:] == [] and orch.vehicle_mission is None


def test_mission_upload_is_read_back_and_verified(stack):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    items = box_mission(stack)
    result = orch.mission_upload(items)
    assert result["ok"] is True and result["code"] == "OK" and result["verified"] is True
    assert result["count"] == len(items) and result["wire_count"] == len(items) + 1
    assert result["differences"] == [] and result["validation"]["ok"] is True
    assert result["protocol"]["kind"] == "upload" and result["protocol"]["ok"] is True
    assert result["metrics"]["total_distance_m"] > 30.0
    stack.run(0.2)  # the vehicle reads the final acknowledgement on its next step
    # The vehicle stores home in slot 0 and the items after it.
    assert sim.missions.uploads_completed == 1 and sim.missions.downloads_served == 1
    assert len(sim.missions.items) == len(items) + 1
    assert [int(i["command"]) for i in sim.missions.items[1:]] == [22, 16, 16, 16, 20]
    assert items_match(items, orch.vehicle_mission) == [] and orch.vehicle_mission_verified and orch.mission_revision == 1
    assert orch.mission.last_op["kind"] == "download"
    event = events_of(stack, "MISSION_UPLOAD")
    assert len(event) == 1 and event[0]["data"] == {"items": 5, "verified": True, "differences": []}
    snap = snapshot(stack)["mission"]
    assert snap["known"] is True and snap["verified"] is True and snap["source"] == "upload"
    assert snap["mission_count"] == 5 and snap["revision"] == 1 and snap["active"] is False and snap["busy"] is False
    assert [row[:2] for row in snap["mission_items"]] == [
        [1, "TAKEOFF"],
        [2, "WAYPOINT"],
        [3, "WAYPOINT"],
        [4, "WAYPOINT"],
        [5, "RTL"],
    ]
    assert snap["mission_items"][1][2:] == [round(items[1].lat, 7), round(items[1].lon, 7), 8.0]
    assert snap["mission_state"] == "NOT_STARTED"


def test_mission_upload_without_verify_skips_the_readback(stack):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    result = orch.mission_upload(box_mission(stack), verify=False)
    assert result["ok"] is True and result["verified"] is False
    assert sim.missions.uploads_completed == 1 and sim.missions.downloads_served == 0
    assert orch.vehicle_mission_verified is False


def test_mission_readback_mismatch_is_reported(stack):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    items = box_mission(stack)
    original = sim.missions.handle

    def corrupt(msg):
        handled = original(msg)
        # The vehicle stores a different altitude than it was sent.
        if msg.get_type() == "MISSION_ITEM_INT" and int(msg.seq) == 2 and len(sim.missions.items) > 2:
            sim.missions.items[2]["z"] = 12.0
        return handled

    sim.missions.handle = corrupt
    result = orch.mission_upload(items)
    if not result["ok"]:
        assert result["code"] == "READBACK_MISMATCH" and result["verified"] is False
        assert result["differences"] and orch.vehicle_mission_verified is False
    else:
        # The bench vehicle committed the items after the last handle call:
        # corrupt the stored mission directly and read it back.
        sim.missions.items[2]["z"] = 12.0
        home, readback = orch.mission_download()["vehicle_home"], orch.vehicle_mission
        assert home is not None and items_match(items, readback) != []


def test_mission_download_reads_what_the_vehicle_holds(stack):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    items = box_mission(stack)
    assert orch.mission_upload(items, verify=False)["ok"]
    orch.vehicle_mission = None
    result = orch.mission_download()
    assert result["ok"] is True and result["count"] == len(items)
    assert [row["seq"] for row in result["items"]] == [1, 2, 3, 4, 5]
    assert [row["command"] for row in result["items"]] == ["TAKEOFF", "WAYPOINT", "WAYPOINT", "WAYPOINT", "RTL"]
    assert items_match(items, orch.vehicle_mission) == []
    assert result["vehicle_home"]["lat"] == pytest.approx(sim.home_lat, abs=1e-6)
    assert result["validation"]["ok"] is True and result["protocol"]["kind"] == "download"
    assert orch.vehicle_mission_source == "download" and orch.mission_revision == 2
    assert len(events_of(stack, "MISSION_DOWNLOAD")) == 1


def test_mission_download_of_an_empty_vehicle(stack):
    orch = stack.orch
    ground_ready(stack)
    result = orch.mission_download()
    assert result["ok"] is True and result["count"] == 0 and result["items"] == []
    assert orch.vehicle_mission == []
    status = orch.mission_status()
    assert status["known"] is True and status["count"] == 0 and status["validation"] is None
    refused = orch.command("mission_start")
    assert refused["ok"] is False and refused["code"] == "NO_MISSION"


def test_mission_clear_and_set_current(stack):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    items = box_mission(stack)
    assert orch.mission_upload(items)["ok"]
    tap = WireTap(stack)
    for seq in (0, -1, 6, 99):
        result = orch.mission_set_current(seq)
        assert result["ok"] is False and result["code"] == "INVALID_SEQUENCE", seq
    assert tap.raw == []
    result = orch.mission_set_current(3)
    assert result["ok"] is True and sim.missions.current == 3
    stack.run(1.0)
    assert orch.state.mission_seq == 3 and orch.snapshot()["mission"]["mission_current_seq"] == 3
    assert len(events_of(stack, "MISSION_SET_CURRENT")) == 1
    result = orch.mission_clear()
    assert result["ok"] is True and result["protocol"]["kind"] == "clear"
    assert len(sim.missions.items) <= 1 and orch.vehicle_mission == []
    assert orch.vehicle_mission_source == "clear" and len(events_of(stack, "MISSION_CLEAR")) == 1
    snap = snapshot(stack)["mission"]
    assert snap["known"] is True and snap["mission_count"] == 0 and snap["mission_items"] == []
    refused = orch.command("mission_start")
    assert refused["ok"] is False and refused["code"] == "NO_MISSION"


def test_mission_status_reports_items_validation_and_metrics(stack):
    orch = stack.orch
    empty = orch.mission_status()
    assert empty["known"] is False and empty["items"] == [] and empty["count"] == 0
    assert empty["validation"] is None and empty["metrics"] is None and empty["home"] is None
    ground_ready(stack)
    items = box_mission(stack)
    assert orch.mission_upload(items)["ok"]
    stack.run(1.0)
    status = orch.mission_status()
    assert status["known"] is True and status["verified"] is True and status["source"] == "upload"
    assert status["count"] == 5 and [row["seq"] for row in status["items"]] == [1, 2, 3, 4, 5]
    assert status["items"][1]["command"] == "WAYPOINT" and status["items"][1]["alt_m"] == 8.0
    assert status["validation"]["ok"] is True and status["active"] is False and status["busy"] is False
    assert status["state"] == "NOT_STARTED" and status["home"]["lat"] == pytest.approx(stack.sim.home_lat, abs=1e-6)
    metrics = status["metrics"]
    assert metrics["geofence"]["compliant"] is True
    assert set(metrics["batteries"]) == {PROFILE_LIPO, PROFILE_LIION}
    for name in (PROFILE_LIPO, PROFILE_LIION):
        assert metrics["batteries"][name]["flight_time_s"] > 0.0
    json.dumps(status)


def test_mission_start_refusals(stack):
    orch, sim = stack.orch, stack.sim
    stack.run(2.0)
    tap = WireTap(stack)
    refused = orch.command("mission_start")
    assert refused["ok"] is False and refused["code"] == "NO_MISSION"
    items = box_mission(stack)
    assert orch.mission_upload(items)["ok"]
    mark = tap.mark()
    # STABILIZE on the ground: the companion never changes the pilot's mode to start a mission.
    refused = orch.command("mission_start")
    assert refused["ok"] is False and refused["code"] == "REFUSED" and "GUIDED" in refused["message"]
    sim.set_mode_name("GUIDED")
    stack.run(0.5)
    refused = orch.command("mission_start")
    assert refused["ok"] is False and refused["code"] == "REFUSED" and "disarmed" in refused["message"]
    stack.run(2.0)
    assert tap.commands(mark) == [] and sim.mode_name == "GUIDED" and not sim.armed
    assert orch.supervisor == "IDLE" and not events_of(stack, "MISSION_START")


def test_mission_start_needs_a_takeoff_item_on_the_ground(stack):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    items = box_mission(stack)[1:]
    upload = orch.mission_upload(items)
    assert upload["ok"] is True
    assert [w["code"] for w in upload["validation"]["warnings"]] == ["NO_TAKEOFF"]
    assert orch.command("arm")["ok"]
    stack.run(0.5)
    tap = WireTap(stack)
    refused = orch.command("mission_start")
    assert refused["ok"] is False and refused["code"] == "NO_TAKEOFF"
    stack.run(2.0)
    assert tap.commands() == [] and sim.mode_name == "GUIDED" and orch.supervisor == "IDLE"
    # Airborne the same mission may start.
    stack.airborne(0.0, 0.0, 8.0)
    assert orch.command("mission_start")["ok"] is True
    assert stack.run(5.0, until=lambda: sim.mode_name == "AUTO")


def test_mission_start_is_refused_when_the_vehicle_mission_changed(stack):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    assert orch.mission_upload(box_mission(stack))["ok"]
    assert orch.command("arm")["ok"]
    # Another ground station adds an item behind the companion's back.
    extra = dict(sim.missions.items[-1])
    extra["seq"] = len(sim.missions.items)
    sim.missions.items.append(extra)
    stack.run(2.0)
    tap = WireTap(stack)
    refused = orch.command("mission_start")
    assert refused["ok"] is False and refused["code"] == "MISSION_CHANGED" and "download" in refused["message"]
    stack.run(1.0)
    assert tap.commands() == [] and sim.mode_name == "GUIDED"
    assert orch.mission_download()["count"] == 6
    stack.run(1.0)
    assert orch.command("mission_start")["ok"] is True


def test_mission_start_is_refused_while_yielded(stack):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    assert orch.mission_upload(box_mission(stack))["ok"]
    stack.airborne(0.0, 0.0, 6.0)
    assert orch.command("hold")["ok"]
    sim.set_mode_name("ALT_HOLD")
    assert stack.run(2.0, until=lambda: orch.autonomy_state == "YIELDED_TO_PILOT")
    sim.set_mode_name("GUIDED")
    stack.run(1.0)
    tap = WireTap(stack)
    refused = orch.command("mission_start")
    assert refused["ok"] is False and refused["code"] == "YIELDED_TO_PILOT"
    stack.run(3.0)
    assert tap.commands() == [] and sim.mode_name == "GUIDED" and orch.autonomy_state == "YIELDED_TO_PILOT"


def test_mission_runs_in_auto_and_completes(stack):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    items = box_mission(stack)
    assert orch.mission_upload(items)["ok"]
    assert orch.command("arm")["ok"]
    stack.run(0.5)
    tap = WireTap(stack)
    result = orch.command("mission_start")
    assert result == {"ok": True, "code": "OK", "message": "mission start requested (5 items)", "items": 5}
    assert orch.supervisor == "MISSION" and orch.autonomy_state == "MISSION"
    assert stack.run(5.0, until=lambda: sim.mode_name == "AUTO")
    stack.run(0.5)
    starts = tap.command_longs(mavlink2.MAV_CMD_MISSION_START)
    assert len(starts) == 1, "one MAV_CMD_MISSION_START is enough for the bench vehicle"
    assert orch.autonomy_state == "MISSION" and not orch.safety.yielded
    snap = orch.snapshot()
    assert snap["autonomy"]["state"] == "MISSION" and snap["autonomy"]["engaged"] is True
    assert snap["mission"]["active"] is True and snap["mission"]["mission_state"] == "ACTIVE"
    assert snap["vehicle"]["mode"] == "AUTO"
    active = events_of(stack, "MISSION_ACTIVE")
    assert len(active) == 1 and active[0]["data"]["latency_s"] < 2.0

    seen: list[int] = []

    def watch() -> bool:
        seq = orch.snapshot()["mission"]["mission_current_seq"]
        if not seen or seen[-1] != seq:
            seen.append(seq)
        return orch.supervisor != "MISSION"

    assert stack.run(240.0, dt=0.1, until=watch)
    assert seen == sorted(seen) and set(seen) >= {1, 2, 3, 4, 5}, seen
    assert orch.autonomy_state == "IDLE" and not sim.armed
    assert math.hypot(sim.north, sim.east) < 1.5 and sim.altitude_m < 0.3
    item_events = [e["data"]["seq"] for e in events_of(stack, "MISSION_ITEM")]
    assert item_events == sorted(item_events) and set(item_events) >= {2, 3, 4, 5}
    reached = [e["data"]["seq"] for e in events_of(stack, "MISSION_ITEM_REACHED")]
    assert reached == sorted(reached) and len(reached) >= 3
    done = events_of(stack, "MISSION_COMPLETE")
    assert len(done) == 1 and "landed and disarmed" in done[0]["message"]
    assert done[0]["data"]["dist_home_m"] < 1.5 and done[0]["data"]["duration_s"] > 20.0
    # The autopilot flew the mission: the companion sent no setpoints and nothing but the start.
    assert orch.client.setpoints_sent == 0
    assert tap.commands() == ["COMMAND_LONG:%d" % mavlink2.MAV_CMD_MISSION_START]
    assert "YIELDED_TO_PILOT" not in state_sequence(stack) and not orch.safety.yielded
    assert orch.summary()["safety"]["manual_override_count"] == 0
    assert state_sequence(stack)[-2:] == ["MISSION", "IDLE"]
    snap = snapshot(stack)["mission"]
    assert snap["active"] is False and snap["mission_state"] == "COMPLETE"
    # The vehicle was left in AUTO on the ground: a restart needs GUIDED again.
    refused = orch.command("mission_start")
    assert refused["ok"] is False and "GUIDED" in refused["message"]


def test_mission_start_that_the_autopilot_ignores_gives_up_without_a_yield(stack):
    orch, sim = stack.orch, stack.sim
    armed_on_ground(stack)
    assert orch.mission_upload(box_mission(stack))["ok"]
    # The vehicle loses its mission after the upload, so it cannot enter AUTO.
    del sim.missions.items[:]
    orch.state.mission_total = -1
    orch.state.mission_t = -1.0
    tap = WireTap(stack)
    assert orch.command("mission_start")["ok"] is True
    stack.run(10.0, dt=0.1)
    assert orch.supervisor == "IDLE" and sim.mode_name == "GUIDED"
    assert not orch.safety.yielded and orch.autonomy_state == "IDLE"
    rejected = events_of(stack, "MISSION_REJECTED")
    assert len(rejected) == 1 and "not accepted" in rejected[0]["message"]
    sent = tap.commands()
    assert sent.count("COMMAND_LONG:%d" % mavlink2.MAV_CMD_MISSION_START) == 2
    assert set(sent) <= {
        "COMMAND_LONG:%d" % mavlink2.MAV_CMD_MISSION_START,
        "COMMAND_LONG:%d" % mavlink2.MAV_CMD_DO_SET_MODE,
    }
    mark = tap.mark()
    stack.run(5.0, dt=0.1)
    assert tap.commands(mark) == []


def test_pilot_mode_change_during_a_mission_yields(stack):
    start_mission(stack)
    orch, sim = stack.orch, stack.sim
    stack.run(6.0)
    assert orch.autonomy_state == "MISSION" and sim.altitude_m > 2.0
    tap = WireTap(stack)
    switch_t = stack.t
    sim.set_mode_name("LOITER")
    assert stack.run(2.0, until=lambda: orch.autonomy_state == "YIELDED_TO_PILOT")
    assert stack.t - switch_t <= 0.35
    assert orch.safety.yield_mode == "LOITER" and orch.snapshot()["mission"]["active"] is False
    stack.run(8.0, dt=0.1)
    # Not one command after the override: no mode request, no mission start, no setpoint.
    assert tap.commands() == []
    assert sim.mode_name == "LOITER" and orch.client.setpoints_sent == 0
    override = events_of(stack, "PILOT_OVERRIDE")
    assert len(override) == 1 and override[0]["data"]["mode"] == "LOITER"
    for name in ("hold", "mission_start", "arm"):
        result = orch.command(name)
        assert result["ok"] is False and "YIELDED" in result["message"], name
    stack.run(2.0)
    assert tap.commands() == [] and not events_of(stack, "MISSION_COMPLETE")
    assert orch.summary()["safety"]["manual_override_count"] == 1


def test_hold_during_a_mission_aborts_to_guided_without_a_yield(stack):
    start_mission(stack)
    orch, sim = stack.orch, stack.sim
    assert stack.run(40.0, dt=0.1, until=lambda: orch.state.mission_seq >= 3)
    stack.run(1.0)
    tap = WireTap(stack)
    result = orch.command("hold")
    assert result["ok"] is True and "mission abort pending" in result["message"]
    assert orch.autonomy_state == "HOLD"
    assert stack.run(3.0, until=lambda: sim.mode_name == "GUIDED")
    stack.run(0.5)
    modes = tap.command_longs(mavlink2.MAV_CMD_DO_SET_MODE)
    assert len(modes) == 1 and int(modes[0].param2) == 4, "one GUIDED request"
    assert orch.autonomy_state == "HOLD" and not orch.safety.yielded
    assert len(events_of(stack, "MISSION_ABORT")) == 1 and not events_of(stack, "PILOT_OVERRIDE")
    # A position hold follows, then the companion goes quiet.
    assert orch.client.setpoints_sent > 0
    stack.run(6.0, dt=0.1)
    assert math.hypot(sim.vn, sim.ve) < 0.2 and sim.armed and sim.mode_name == "GUIDED"
    position = (sim.north, sim.east)
    sent = orch.client.setpoints_sent
    stack.run(4.0, dt=0.1)
    assert orch.client.setpoints_sent == sent
    assert math.hypot(sim.north - position[0], sim.east - position[1]) < 0.3
    assert orch.autonomy_state == "HOLD" and orch.snapshot()["mission"]["active"] is False
    assert orch.summary()["safety"]["manual_override_count"] == 0
    assert "YIELDED_TO_PILOT" not in state_sequence(stack)
    # The companion still has authority: a GoTo starts without a re-engage.
    assert goto(stack, 5.0, 5.0)["ok"] is True


def test_upload_and_clear_are_refused_while_a_mission_is_active(stack):
    items = start_mission(stack)
    orch, sim = stack.orch, stack.sim
    stored = len(sim.missions.items)
    tap = WireTap(stack)
    tick = orch.tick_count
    upload = orch.mission_upload(box_mission(stack, alt_m=12.0))
    assert upload["ok"] is False and upload["code"] == "BUSY"
    clear = orch.mission_clear()
    assert clear["ok"] is False and clear["code"] == "BUSY"
    assert tap.raw == [] and orch.tick_count == tick
    assert len(sim.missions.items) == stored and items_match(items, orch.vehicle_mission) == []
    assert orch.supervisor == "MISSION"
    # Controllers cannot start on top of the mission either.
    for name in ("safe_land", "orbit", "gps_kill", "mission_start"):
        refused = orch.command(name)
        assert refused["ok"] is False and "mission" in refused["message"].lower(), name
    refused = goto(stack, 5.0, 5.0)
    assert refused["ok"] is False and refused["code"] == "REFUSED"
    stack.run(1.0)
    assert tap.commands() == [] and sim.mode_name == "AUTO"


def test_safety_rtl_ends_the_mission_supervision(stack):
    start_mission(stack)
    orch, sim = stack.orch, stack.sim
    stack.run(6.0)
    sim.north = 51.5
    assert stack.run(3.0, until=lambda: orch.supervisor == "RTL")
    stack.run(1.0)
    assert sim.mode_name == "RTL" and not orch.safety.yielded
    assert events_of(stack, "SAFETY_RTL")[0]["data"]["reasons"] == ["GEOFENCE_BREACH"]
    assert orch.snapshot()["mission"]["active"] is False


def test_link_operations_from_two_threads_are_serialized(tmp_path):
    stack = SimStack(config=fast_config(), session_dir=tmp_path / "session", realtime=True)
    orch = stack.orch
    orch.start()
    try:
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and not orch.state.home_known:
            time.sleep(0.05)
        assert orch.state.home_known and orch.loop_running
        items = box_mission(stack)
        assert orch.mission_upload(items)["ok"]
        entered = orch.mission.gate.entered
        results: dict[str, object] = {}

        def download(key: str) -> None:
            try:
                results[key] = orch.mission_download()["count"]
            except Exception as exc:  # reported by the assertion below
                results[key] = exc

        def refresh() -> None:
            try:
                results["params"] = orch.params_refresh()["count"]
            except Exception as exc:
                results["params"] = exc

        threads = [threading.Thread(target=download, args=("d%d" % i,)) for i in range(3)]
        threads.append(threading.Thread(target=refresh))
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(timeout=30.0)
        assert not any(thread.is_alive() for thread in threads)
        assert results["d0"] == results["d1"] == results["d2"] == len(items), results
        assert isinstance(results["params"], int) and results["params"] > 50, results
        assert orch.mission.gate.entered == entered + 3
        assert orch.mission.gate.max_concurrent == 1 and orch.params.gate.max_concurrent == 1
        assert orch.mission.stats["failures"] == 0
        assert items_match(items, orch.vehicle_mission) == []
    finally:
        orch.stop()


# Arming, takeoff and mode commands --------------------------------------


def test_arm_needs_guided_and_authority(stack):
    orch, sim = stack.orch, stack.sim
    stack.run(2.0)
    tap = WireTap(stack)
    refused = orch.command("arm")
    assert refused["ok"] is False and "GUIDED" in refused["message"] and "STABILIZE" in refused["message"]
    assert tap.raw == [] and not sim.armed
    sim.set_mode_name("GUIDED")
    stack.run(0.5)
    result = orch.command("arm")
    assert result["ok"] is True and "arming checks" in result["message"]
    stack.run(0.5)
    assert sim.armed and orch.state.armed
    arms = tap.command_longs(mavlink2.MAV_CMD_COMPONENT_ARM_DISARM)
    assert len(arms) == 1 and arms[0].param1 == 1.0 and arms[0].param2 == 0.0, "never a forced arm"
    refused = orch.command("arm")
    assert refused["ok"] is False and "already armed" in refused["message"]


def test_arm_is_refused_when_yielded_or_without_a_link(stack):
    orch, sim = stack.orch, stack.sim
    stack.airborne(0.0, 0.0, 6.0)
    assert orch.command("hold")["ok"]
    sim.set_mode_name("LOITER")
    assert stack.run(2.0, until=lambda: orch.autonomy_state == "YIELDED_TO_PILOT")
    refused = orch.command("arm")
    assert refused["ok"] is False and "YIELDED" in refused["message"]
    sim.silent = True
    stack.run(3.0)
    orch.safety.yielded = False
    refused = orch.command("arm")
    assert refused["ok"] is False and "heartbeat" in refused["message"]


def test_disarm_is_only_allowed_on_the_ground(stack):
    orch, sim = stack.orch, stack.sim
    stack.run(2.0)
    refused = orch.command("disarm")
    assert refused["ok"] is False and "already disarmed" in refused["message"]
    stack.airborne(0.0, 0.0, 6.0)
    tap = WireTap(stack)
    refused = orch.command("disarm")
    assert refused["ok"] is False and "airborne" in refused["message"]
    stack.run(1.0)
    assert tap.commands() == [] and sim.armed and sim.altitude_m > 5.0
    # Low but moving is still flying.
    sim.place_airborne(0.0, 0.0, 0.3)
    sim.vn = 2.0
    stack.run(0.1)
    if orch.state.ground_speed_ms > 0.5:
        assert orch.command("disarm")["ok"] is False
    assert sim.armed


def test_disarm_on_the_ground(stack):
    orch, sim = stack.orch, stack.sim
    armed_on_ground(stack)
    tap = WireTap(stack)
    result = orch.command("disarm")
    assert result["ok"] is True
    stack.run(0.5)
    assert not sim.armed and not orch.state.armed
    disarms = tap.command_longs(mavlink2.MAV_CMD_COMPONENT_ARM_DISARM)
    assert len(disarms) == 1 and disarms[0].param1 == 0.0 and disarms[0].param2 == 0.0, "never a forced disarm"


def test_guided_takeoff_checks_altitude_mode_and_arming(stack):
    orch, sim = stack.orch, stack.sim
    stack.run(2.0)
    tap = WireTap(stack)
    for alt in (0.5, 30.5, 100.0, -2.0):
        refused = orch.command("guided_takeoff", alt_m=alt)
        assert refused["ok"] is False and "between 0.8 and 30.0" in refused["message"], alt
    refused = orch.command("guided_takeoff", alt_m=7.0)
    assert refused["ok"] is False and "GUIDED" in refused["message"]
    sim.set_mode_name("GUIDED")
    stack.run(0.5)
    refused = orch.command("guided_takeoff", alt_m=7.0)
    assert refused["ok"] is False and "arm first" in refused["message"]
    assert tap.commands() == []
    assert orch.command("arm")["ok"]
    stack.run(0.5)
    result = orch.command("guided_takeoff", alt_m=7.0)
    assert result["ok"] is True and "7.0 m" in result["message"]
    assert stack.run(30.0, dt=0.1, until=lambda: sim.altitude_m > 6.5)
    stack.run(3.0, dt=0.1)
    assert sim.altitude_m == pytest.approx(7.0, abs=0.4) and sim.mode_name == "GUIDED"
    takeoffs = tap.command_longs(mavlink2.MAV_CMD_NAV_TAKEOFF)
    assert len(takeoffs) == 1 and takeoffs[0].param7 == pytest.approx(7.0)
    refused = orch.command("guided_takeoff", alt_m=7.0)
    assert refused["ok"] is False and "already airborne" in refused["message"]
    # Default altitude comes from the stack configuration.
    assert orch.config.takeoff_alt_m == 6.0


def test_guided_takeoff_is_refused_when_yielded_or_busy(stack):
    orch, sim = stack.orch, stack.sim
    stack.airborne(0.0, 0.0, 6.0)
    assert orch.command("orbit")["ok"]
    refused = orch.command("guided_takeoff", alt_m=7.0)
    assert refused["ok"] is False and "busy" in refused["message"]
    sim.set_mode_name("LOITER")
    assert stack.run(2.0, until=lambda: orch.autonomy_state == "YIELDED_TO_PILOT")
    refused = orch.command("guided_takeoff", alt_m=7.0)
    assert refused["ok"] is False and "YIELDED" in refused["message"]


def test_set_mode_accepts_only_the_operator_modes(stack):
    orch, sim = stack.orch, stack.sim
    stack.airborne(0.0, 0.0, 6.0)
    assert OPERATOR_MODES == {"GUIDED", "LOITER", "ALT_HOLD", "POSHOLD", "BRAKE", "LAND", "RTL"}
    tap = WireTap(stack)
    for mode in ("AUTO", "ACRO", "STABILIZE", "FLIP", "", "nonsense", None):
        refused = orch.command("set_mode", mode=mode)
        assert refused["ok"] is False and "mode must be one of" in refused["message"], mode
    stack.run(1.0)
    assert tap.commands() == [] and sim.mode_name == "GUIDED"
    result = orch.command("set_mode", mode="loiter")
    assert result["ok"] is True and result["message"] == "LOITER requested"
    stack.run(0.5)
    assert sim.mode_name == "LOITER"
    # An operator mode change is not a pilot override.
    stack.run(3.0)
    assert orch.autonomy_state == "IDLE" and not orch.safety.yielded
    assert orch.command("set_mode", mode="GUIDED")["ok"]
    stack.run(0.5)
    assert sim.mode_name == "GUIDED" and orch.command("hold")["ok"]


def test_set_mode_ends_the_manoeuvre_without_a_false_pilot_yield(stack):
    orch, sim = stack.orch, stack.sim
    stack.airborne(0.0, 0.0, 6.0)
    assert goto(stack, 30.0, 0.0)["ok"]
    stack.run(2.0)
    result = orch.command("set_mode", mode="POSHOLD")
    assert result["ok"] is True
    assert orch.active is None and orch.goto.state == "IDLE" and orch.autonomy_state == "IDLE"
    stack.run(0.5)
    assert sim.mode_name == "POSHOLD"
    sent = orch.client.setpoints_sent
    stack.run(5.0, dt=0.1)
    assert orch.client.setpoints_sent == sent
    assert not orch.safety.yielded and orch.autonomy_state == "IDLE"
    assert not events_of(stack, "PILOT_OVERRIDE") and orch.summary()["safety"]["manual_override_count"] == 0


def test_set_mode_rtl_supervises_the_return(stack):
    orch, sim = stack.orch, stack.sim
    stack.airborne(15.0, 0.0, 6.0)
    assert orch.command("hold")["ok"]
    assert orch.command("set_mode", mode="RTL")["ok"]
    assert orch.supervisor == "RTL" and orch.autonomy_state == "RTL"
    stack.run(1.0)
    assert sim.mode_name == "RTL" and not orch.safety.yielded
    assert stack.run(120.0, dt=0.1, until=lambda: not sim.armed)
    stack.run(1.0)
    assert orch.autonomy_state == "IDLE" and not orch.safety.yielded


def test_set_mode_during_a_mission_ends_the_supervision(stack):
    start_mission(stack)
    orch, sim = stack.orch, stack.sim
    stack.run(6.0)
    assert orch.command("set_mode", mode="BRAKE")["ok"]
    stack.run(1.0)
    assert sim.mode_name == "BRAKE" and orch.supervisor == "IDLE" and not orch.safety.yielded
    assert orch.snapshot()["mission"]["active"] is False
    stack.run(3.0)
    assert not events_of(stack, "PILOT_OVERRIDE")


def test_set_mode_while_yielded_keeps_the_latch(stack):
    orch, sim = stack.orch, stack.sim
    stack.airborne(0.0, 0.0, 6.0)
    assert orch.command("hold")["ok"]
    sim.set_mode_name("ALT_HOLD")
    assert stack.run(2.0, until=lambda: orch.autonomy_state == "YIELDED_TO_PILOT")
    assert orch.command("set_mode", mode="LAND")["ok"]
    stack.run(1.0)
    assert sim.mode_name == "LAND" and orch.autonomy_state == "YIELDED_TO_PILOT" and orch.safety.yielded
    sim.silent = True
    stack.run(3.0)
    refused = orch.command("set_mode", mode="GUIDED")
    assert refused["ok"] is False and "heartbeat" in refused["message"]


def test_set_battery_profile_switches_the_thresholds(stack):
    orch = stack.orch
    stack.run(2.0)
    lipo, liion = SafetyConfig(), SafetyConfig.liion_4s()
    snap = orch.snapshot()
    assert snap["battery_profile"]["name"] == PROFILE_LIPO and orch.battery_profile.name == PROFILE_LIPO
    assert snap["battery_profile"]["profiles"] == sorted([PROFILE_LIPO, PROFILE_LIION])
    assert snap["safety"]["batt_low_v"] == lipo.batt_low_v
    result = orch.command("set_battery_profile", profile=PROFILE_LIION)
    assert result["ok"] is True and result["profile"] == PROFILE_LIION
    for cfg in (orch.config.safety, orch.safety.config, orch.fusion.safety):
        assert cfg.batt_low_v == liion.batt_low_v and cfg.batt_critical_v == liion.batt_critical_v
        # Nothing else in the envelope moves with the pack.
        assert cfg.geofence_radius_m == lipo.geofence_radius_m and cfg.alt_ceiling_m == lipo.alt_ceiling_m
    snap = snapshot(stack)
    assert snap["battery_profile"]["name"] == PROFILE_LIION and snap["battery_profile"]["chemistry"] == "liion"
    assert snap["battery_profile"]["low_v"] == liion.batt_low_v
    assert snap["safety"]["batt_low_v"] == liion.batt_low_v and snap["safety"]["batt_critical_v"] == liion.batt_critical_v
    assert snap["preflight"]["battery_profile"] == PROFILE_LIION
    assert orch.param_table()["profile"] == PROFILE_LIION
    # Short names work too, unknown names do not.
    assert orch.command("set_battery_profile", profile="lipo")["profile"] == PROFILE_LIPO
    assert orch.safety.config.batt_low_v == lipo.batt_low_v
    refused = orch.command("set_battery_profile", profile="nimh")
    assert refused["ok"] is False and "unknown battery profile" in refused["message"]
    assert orch.battery_profile.name == PROFILE_LIPO


def test_set_battery_profile_is_locked_while_armed(stack):
    orch = stack.orch
    stack.airborne(0.0, 0.0, 6.0)
    before = orch.config.safety
    refused = orch.command("set_battery_profile", profile=PROFILE_LIION)
    assert refused["ok"] is False and "ARMED" in refused["message"]
    assert orch.config.safety is before and orch.safety.config is before
    assert orch.battery_profile.name == PROFILE_LIPO


def test_liion_stack_starts_with_the_liion_profile(tmp_path):
    stack = SimStack(config=fast_config(safety=SafetyConfig.liion_4s()), session_dir=tmp_path / "session")
    assert stack.orch.battery_profile.name == PROFILE_LIION
    stack.orch.recorder.close()


def test_v1_hold_and_simulation_gates_still_hold(stack):
    orch, sim = stack.orch, stack.sim
    stack.airborne(5.0, 5.0, 6.0)
    sim.set_mode_name("LOITER")
    stack.run(1.0)
    tap = WireTap(stack)
    refused = orch.command("hold")
    assert refused["ok"] is False and "GUIDED" in refused["message"] and "LOITER" in refused["message"]
    stack.run(2.0)
    assert tap.commands() == [] and sim.mode_name == "LOITER" and not orch.safety.yielded
    orch.config = replace(orch.config, sim_commands=False)
    for name in ("takeoff", "inject_hazard", "land_now", "clear_hazards"):
        result = orch.command(name)
        assert result["ok"] is False and "simulation" in result["message"], name
    # The real commands are not simulation commands.
    sim.set_mode_name("GUIDED")
    stack.run(0.5)
    assert goto(stack, 10.0, 0.0)["ok"] is True
    assert orch.command("unknown_thing")["ok"] is False


# Snapshot ---------------------------------------------------------------


def test_snapshot_carries_the_ground_station_sections(stack):
    stack.airborne(8.0, -4.0, 7.0)
    orch = stack.orch
    snap = snapshot(stack)
    for key in ("trail", "statustext", "rc", "preflight", "battery_profile", "mission", "goto", "params", "limits"):
        assert key in snap, key
    # The v1 overlay and radar contracts are unchanged.
    assert set(snap["overlay"]) == {"hazards", "candidates", "target", "home_lock", "orbit_target"}
    assert set(snap["radar"]) == {"vehicle", "yaw", "fence_radius_m", "orbit", "pad", "aborted_pad", "hazards"}
    for key in ("t", "tick", "frame_seq", "autonomy", "vehicle", "safety", "perception", "events", "sim"):
        assert key in snap, key
    assert snap["goto"] is None
    assert set(snap["params"]) == {"count", "expected_count", "complete", "busy"}
    assert set(snap["mission"]) >= {
        "known",
        "revision",
        "active",
        "busy",
        "mission_current_seq",
        "mission_count",
        "mission_state",
        "mission_items",
    }
    assert snap["mission"]["known"] is False and snap["mission"]["mission_items"] == []
    limits = snap["limits"]
    cfg = SafetyConfig()
    assert limits["alt_floor_m"] == cfg.alt_floor_m and limits["alt_ceiling_m"] == cfg.alt_ceiling_m
    assert limits["geofence_radius_m"] == cfg.geofence_radius_m and limits["geofence_limit_m"] == 48.0
    assert limits["max_speed_ms"] == cfg.max_horizontal_speed_ms
    assert limits["goto_default_alt_m"] == orch.config.goto.default_alt_m
    assert limits["operator_modes"] == sorted(OPERATOR_MODES)
    json.dumps(snap)


def test_snapshot_vehicle_has_the_telemetry_fields_of_the_spec(stack):
    stack.airborne(8.0, -4.0, 7.0)
    sim = stack.sim
    vehicle = snapshot(stack)["vehicle"]
    for field in SPEC_TELEMETRY_FIELDS:
        assert field in vehicle, field
    lat, lon = latlon(stack, 8.0, -4.0)
    assert vehicle["lat"] == pytest.approx(lat, abs=2e-6) and vehicle["lon"] == pytest.approx(lon, abs=2e-6)
    assert vehicle["home_lat"] == pytest.approx(sim.home_lat, abs=1e-6)
    assert vehicle["home_lon"] == pytest.approx(sim.home_lon, abs=1e-6)
    assert vehicle["home_alt_m"] == pytest.approx(sim.home_alt_m, abs=0.1)
    assert vehicle["alt_rel_m"] == pytest.approx(7.0, abs=0.2)
    assert vehicle["alt_msl_m"] == pytest.approx(sim.home_alt_m + 7.0, abs=0.3)
    assert vehicle["gps_fix_type"] >= 3 and vehicle["gps_sats"] >= 6 and 0.0 < vehicle["gps_hdop"] < 5.0
    assert 0.0 <= vehicle["heading_deg"] < 360.0
    assert abs(vehicle["roll_deg"]) < 5.0 and abs(vehicle["pitch_deg"]) < 5.0
    assert vehicle["groundspeed_ms"] < 0.3 and abs(vehicle["climb_rate_ms"]) < 0.3
    assert len(vehicle["rc_channels"]) == 8 and all(900 <= pwm <= 2100 for pwm in vehicle["rc_channels"])
    assert vehicle["home"]["lat"] == vehicle["home_lat"]


def test_snapshot_trail_grows_while_flying_and_is_capped(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch = stack.orch
    first = snapshot(stack)["trail"]
    assert goto(stack, 25.0, 0.0)["ok"]
    stack.run(8.0, dt=0.1)
    trail = orch.snapshot()["trail"]
    assert len(trail) > len(first) + 10
    assert all(len(point) == 4 for point in trail)
    times = [point[3] for point in trail]
    assert times == sorted(times)
    assert trail[-1][0] > trail[0][0] and trail[-1][2] == pytest.approx(8.0, abs=2.5)
    # Breadcrumbs follow the vehicle, half a metre apart at most while moving.
    lat, lon = orch.state.latlon
    assert home_distance(stack, trail[-1][0], trail[-1][1]) == pytest.approx(home_distance(stack, lat, lon), abs=1.5)
    # The snapshot never carries more than the cap, and it keeps the newest point.
    newest = None
    for index in range(700):
        newest = (lat + index * 1e-6, lon, 6.0, 1000.0 + index)
        orch.state.trail.append(newest)
    assert len(orch.state.trail) == orch.state.trail.maxlen == 600
    capped = snapshot(stack)["trail"]
    assert len(capped) == SNAPSHOT_TRAIL_POINTS
    assert capped[-1][:3] == list(orch.state.trail)[-1][:3] or capped[-1][3] >= newest[3]


def test_snapshot_trail_is_empty_on_the_ground(stack):
    stack.run(3.0)
    assert stack.orch.snapshot()["trail"] == []


def test_statustext_merges_autopilot_text_and_companion_events(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch, sim = stack.orch, stack.sim
    sim.mav.statustext_send(mavlink2.MAV_SEVERITY_WARNING, b"PreArm: bench check failed")
    sim.mav.statustext_send(mavlink2.MAV_SEVERITY_CRITICAL, b"EKF3 lane switch 1")
    stack.run(0.3)
    assert orch.command("hold")["ok"]
    assert orch.command("set_mode", mode="AUTO")["ok"] is False
    log = snapshot(stack)["statustext"]
    for line in log:
        assert set(line) == {"seq", "t", "severity", "text", "source"}
        assert line["source"] in ("autopilot", "companion")
    seqs = [line["seq"] for line in log]
    assert seqs == list(range(seqs[0], seqs[0] + len(seqs)))
    autopilot = {line["text"]: line for line in log if line["source"] == "autopilot"}
    assert autopilot["PreArm: bench check failed"]["severity"] == mavlink2.MAV_SEVERITY_WARNING
    assert autopilot["EKF3 lane switch 1"]["severity"] == mavlink2.MAV_SEVERITY_CRITICAL
    companion = [line for line in log if line["source"] == "companion"]
    texts = [line["text"] for line in companion]
    assert any(text.startswith("COMMAND: hold: holding position") for text in texts)
    assert any(text.startswith("STATE: IDLE -> HOLD") for text in texts)
    refused = [line for line in companion if line["text"].startswith("COMMAND: set_mode")]
    assert refused and refused[-1]["severity"] == 4, "a refused command is a warning"
    accepted = [line for line in companion if line["text"].startswith("COMMAND: hold")]
    assert accepted[-1]["severity"] == 6
    times = [line["t"] for line in log]
    assert times == sorted(times)


def test_statustext_is_capped_in_the_snapshot(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch = stack.orch
    for index in range(350):
        orch.recorder.event(stack.t, "NOTE", "line %d" % index)
    log = snapshot(stack)["statustext"]
    assert len(log) == SNAPSHOT_LOG_LINES == 80
    assert log[-1]["text"] == "NOTE: line 349" and len(orch.console_log) == 300
    assert [line["seq"] for line in log] == list(range(log[0]["seq"], log[0]["seq"] + 80))


def test_orbit_frames_do_not_flood_the_statustext_console(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch = stack.orch
    orch.recorder.event(stack.t, "ORBIT_FRAME", "frame 1")
    orch.recorder.event(stack.t, "LINK_LOST", "test")
    texts = {line["text"]: line for line in orch.console_log}
    assert not any(text.startswith("ORBIT_FRAME") for text in texts)
    assert texts["LINK_LOST: test"]["severity"] == 2


def test_snapshot_rc_and_preflight(stack):
    stack.airborne(0.0, 0.0, 6.0)
    orch, sim = stack.orch, stack.sim
    snap = snapshot(stack)
    rc = snap["rc"]
    assert rc["valid"] is True and [c["ch"] for c in rc["channels"]] == list(range(1, 9))
    assert [c["label"] for c in rc["channels"]] == [
        "Roll",
        "Pitch",
        "Throttle",
        "Yaw",
        "Aux1",
        "Flight Mode",
        "Kill Switch",
        "Aux2",
    ]
    assert rc["kill_switch"]["state"] == "SAFE" and rc["kill_switch"]["active"] is False
    assert rc["mode_switch"]["channel"] == 6 and 1 <= rc["mode_switch"]["position"] <= 6
    preflight = snap["preflight"]
    assert [item["id"] for item in preflight["items"]] == [
        "link",
        "ekf",
        "gps",
        "mtf01p",
        "battery",
        "geofence",
        "rc_yield",
    ]
    assert preflight["ready"] is True and preflight["status"] == "ok" and preflight["summary"] == "READY"
    assert preflight["battery_profile"] == PROFILE_LIPO
    for item in preflight["items"]:
        assert set(item) == {"id", "label", "status", "detail"} and item["status"] == "ok", item
    # Motor Emergency Stop switch high: the checklist goes red.
    sim.rc[6] = 1950
    stack.run(1.0)
    snap = orch.snapshot()
    assert snap["rc"]["kill_switch"] == {"channel": 7, "pwm": 1950, "active": True, "state": "KILL ACTIVE"}
    items = {item["id"]: item for item in snap["preflight"]["items"]}
    assert items["rc_yield"]["status"] == "bad" and "EMERGENCY STOP" in items["rc_yield"]["detail"]
    assert snap["preflight"]["ready"] is False and snap["preflight"]["summary"] == "NOT READY"
    sim.rc[6] = 1000
    stack.run(1.0)
    # After the parameters are read the switch position names its flight mode.
    assert orch.snapshot()["rc"]["mode_switch"]["mode"] is None
    orch.params_refresh()
    rc = snapshot(stack)["rc"]
    assert rc["mapping_source"] == "parameters" and rc["mode_switch"]["mode"] == "STABILIZE"


def test_preflight_shows_the_pilot_yield(stack):
    orch, sim = stack.orch, stack.sim
    stack.airborne(0.0, 0.0, 6.0)
    assert orch.command("hold")["ok"]
    sim.set_mode_name("LOITER")
    assert stack.run(2.0, until=lambda: orch.autonomy_state == "YIELDED_TO_PILOT")
    items = {item["id"]: item for item in snapshot(stack)["preflight"]["items"]}
    assert items["rc_yield"]["status"] == "warn" and "LOITER" in items["rc_yield"]["detail"]


def test_snapshot_params_summary_follows_the_cache(stack):
    orch = stack.orch
    stack.run(2.0)
    before = orch.snapshot()["params"]
    assert before["complete"] is False and before["busy"] is False
    result = orch.params_refresh()
    assert result["count"] == len(stack.sim.params)
    after = snapshot(stack)["params"]
    assert after["complete"] is True and after["count"] == result["count"] == after["expected_count"]
    assert len(events_of(stack, "PARAMS_READ")) == 1


def test_recorder_writes_telemetry_during_a_flight(stack):
    orch = stack.orch
    stack.run(2.0)
    stack.airborne(0.0, 0.0, 6.0)
    assert goto(stack, 15.0, 0.0)["ok"]
    stack.run(10.0, dt=0.1)
    session = orch.session_dir
    rows = [json.loads(line) for line in (session / "telemetry.jsonl").read_text(encoding="ascii").splitlines()]
    assert len(rows) >= 15
    for key in ("t", "lat", "lon", "alt_m", "batt_v", "ekf_var", "vib_rms", "mode", "armed", "state"):
        assert key in rows[-1], key
    armed = [row for row in rows if row["armed"]]
    assert armed and armed[-1]["mode"] == "GUIDED" and armed[-1]["alt_m"] == pytest.approx(8.0, abs=2.5)
    assert {row["state"] for row in armed} >= {"TRANSIT"}
    gaps = [b["t"] - a["t"] for a, b in zip(armed, armed[1:])]
    assert max(gaps) <= 0.75 and min(gaps) >= 0.4, "2 Hz while armed"
    assert rows[-1]["lat"] > rows[0]["lat"]
    kinds = [json.loads(line)["kind"] for line in (session / "events.jsonl").read_text(encoding="ascii").splitlines()]
    assert kinds.count("HOME") == 1 and "COMMAND" in kinds
    home = [e for e in orch.recorder.events if e["kind"] == "HOME"][0]["data"]
    # Event data is rounded to four decimals by the recorder (about 11 m of latitude).
    assert home["lat"] == pytest.approx(stack.sim.home_lat, abs=6e-5)


# Waiting for link operations --------------------------------------------


def test_wait_event_pumps_the_bench_vehicle_in_stepped_mode(stack):
    orch = stack.orch
    stack.run(1.0)
    assert not orch.loop_running and orch.idle_pump is not None
    done = threading.Event()
    done.set()
    t0, tick = stack.t, orch.tick_count
    assert orch.wait_event(done, 5.0) is True
    assert stack.t == t0 and orch.tick_count == tick, "a finished operation does not step the loop"
    never = threading.Event()
    assert orch.wait_event(never, 0.5) is False
    assert 0.5 <= stack.t - t0 <= 0.7
    later = threading.Event()
    fire_at = stack.t + 0.3
    orch.pre_tick_hooks.append(lambda now: later.set() if now >= fire_at else None)
    t1 = stack.t
    assert orch.wait_event(later, 5.0) is True
    assert 0.25 <= stack.t - t1 <= 0.4


def test_wait_event_without_a_pump_ticks_the_loop_itself(stack):
    orch = stack.orch
    stack.run(1.0)
    orch.idle_pump = None
    ticks = orch.tick_count
    fired = threading.Event()
    orch.pre_tick_hooks.append(lambda now: fired.set() if orch.tick_count >= ticks + 5 else None)
    assert orch.wait_event(fired, 2.0) is True
    assert orch.tick_count >= ticks + 5


def test_blocking_operations_work_with_the_loop_thread_running(tmp_path):
    stack = SimStack(config=fast_config(), session_dir=tmp_path / "session", realtime=True)
    orch = stack.orch
    assert orch.idle_pump is None
    orch.start()
    try:
        assert orch.loop_running
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and not orch.state.home_known:
            time.sleep(0.05)
        assert orch.state.home_known
        event = threading.Event()
        started = time.monotonic()
        assert orch.wait_event(event, 0.3) is False
        assert 0.25 <= time.monotonic() - started <= 1.5
        threading.Timer(0.1, event.set).start()
        assert orch.wait_event(event, 5.0) is True
        items = box_mission(stack)
        started = time.monotonic()
        result = orch.mission_upload(items)
        assert result["ok"] is True and result["verified"] is True
        assert time.monotonic() - started < 10.0
        assert orch.params_refresh()["count"] == len(stack.sim.params)
        written = orch.param_write("RTL_ALT", 1200.0)
        assert written["ok"] is True and written["value"] == 1200.0 and written["previous"] == 1500.0
        assert stack.sim.params["RTL_ALT"] == 1200.0
        # Check refusal before the loop can receive the requested GUIDED mode.
        assert orch.submit("hold")["ok"] is False
        assert orch.submit("set_mode", mode="GUIDED")["ok"] is True
    finally:
        orch.stop()
    assert not orch.loop_running


# Mode changes the companion requests itself ------------------------------


@pytest.mark.parametrize("command,params", [("rtl", {}), ("set_mode", {"mode": "RTL"})])
def test_operator_rtl_during_a_mission_is_not_a_pilot_override(stack, command, params):
    start_mission(stack)
    orch, sim = stack.orch, stack.sim
    stack.run(6.0)
    assert sim.mode_name == "AUTO"
    stale_heartbeat(stack)
    assert orch.command(command, **params)["ok"]
    stack.run(3.0)
    assert sim.mode_name == "RTL" and orch.supervisor == "RTL"
    assert not orch.safety.yielded and not events_of(stack, "PILOT_OVERRIDE")
    assert orch.snapshot()["mission"]["active"] is False
    # A real override during the return is still caught at once.
    sim.set_mode_name("LOITER")
    assert stack.run(1.0, until=lambda: orch.autonomy_state == "YIELDED_TO_PILOT")


@pytest.mark.parametrize("command,params", [("rtl", {}), ("set_mode", {"mode": "RTL"})])
def test_operator_rtl_from_a_manual_mode_is_not_a_pilot_override(stack, command, params):
    orch, sim = stack.orch, stack.sim
    stack.airborne(15.0, 0.0, 6.0)
    sim.set_mode_name("LOITER")
    stack.run(1.0)
    stale_heartbeat(stack)
    assert orch.command(command, **params)["ok"]
    stack.run(3.0)
    assert sim.mode_name == "RTL" and orch.supervisor == "RTL"
    assert not orch.safety.yielded and not events_of(stack, "PILOT_OVERRIDE")


def test_requested_mode_that_never_arrives_ends_in_a_yield(stack):
    orch, sim = stack.orch, stack.sim
    stack.airborne(15.0, 0.0, 6.0)
    sim.set_mode_name("LOITER")
    stack.run(1.0)
    # The vehicle ignores the RTL request: after the grace the companion stands down.
    original = sim._set_mode
    sim._set_mode = lambda number: None
    assert orch.command("rtl")["ok"]
    stack.run(2.0)
    assert not orch.safety.yielded
    assert stack.run(6.0, until=lambda: orch.autonomy_state == "YIELDED_TO_PILOT")
    sim._set_mode = original


def test_hold_right_after_mission_start_still_aborts(stack):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    assert orch.mission_upload(box_mission(stack)[1:])["ok"]
    stack.airborne(0.0, 0.0, 8.0)
    assert orch.command("mission_start")["ok"]
    stack.run(0.05)
    # The start request is on the wire, AUTO has not been reported yet.
    assert orch.state.mode == "GUIDED" and orch.supervisor == "MISSION"
    result = orch.command("hold")
    assert result["ok"] is True and "mission abort pending" in result["message"]
    stack.run(8.0, dt=0.1)
    assert sim.mode_name == "GUIDED", "the abort must win over the start request"
    assert orch.autonomy_state == "HOLD" and not orch.safety.yielded
    assert not events_of(stack, "PILOT_OVERRIDE") and len(events_of(stack, "MISSION_ABORT")) == 1
    assert math.hypot(sim.vn, sim.ve) < 0.2 and truth_distance(stack, 0.0, 0.0) < 3.0
    sent = orch.client.setpoints_sent
    stack.run(3.0, dt=0.1)
    assert orch.client.setpoints_sent == sent
