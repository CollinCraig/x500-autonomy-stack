"""Ground station end-to-end tests against live ArduCopter SITL.

    export ARDUPILOT_HOME=/path/to/ardupilot
    pytest tests/sitl -m sitl

Mission upload and AUTO flight, tap-to-GoTo with the geofence guard, and the
parameter inspector with its write guard. The autopilot side of every exchange
is the real ArduCopter code: the mission protocol, AUTO, GUIDED position
targets and the parameter protocol.

Every number these tests assert on is also written to the SITL summary JSON
(see conftest.py), so the published figures are the measured ones.
"""

from __future__ import annotations

import math
import time

import pytest
from fastapi.testclient import TestClient

from helpers import is_subsequence
from x500_companion.console.server import create_app
from x500_companion.geometry import latlon_from_ne, ne_from_latlon
from x500_companion.linkops import LinkOpError
from x500_companion.mission import MissionItem, items_match

pytestmark = pytest.mark.sitl

# Housekeeping the companion sends whether or not an operator command is running:
# its own heartbeat and the periodic stream rate requests (MAV_CMD_SET_MESSAGE_INTERVAL).
HOUSEKEEPING = frozenset({"HEARTBEAT", "COMMAND_LONG:511"})
# Candidates for the guarded write, with two legal values each. The first name
# the firmware has is used: ArduCopter 4.8 renamed several of these.
SAFE_PARAMS = (
    ("RTL_ALT_M", 12.0, 10.0),
    ("RTL_ALT", 1200.0, 1000.0),
    ("WP_SPD", 2.5, 2.0),
    ("WPNAV_SPEED", 250.0, 200.0),
)


def r(value, digits=2):
    return None if value is None else round(float(value), digits)


def companion_arm(rig, timeout_s=90.0):
    """Arm through the companion commands the console uses: GUIDED, then ARM."""
    orch = rig.orch
    s = rig.state
    attempts = 0
    refusals: list[str] = []
    deadline = time.monotonic() + timeout_s
    while not s.armed:
        if time.monotonic() > deadline:
            raise AssertionError("vehicle did not arm: %s / %s" % (refusals[-3:], rig.pilot.texts[-6:]))
        if s.mode != "GUIDED":
            result = orch.submit("set_mode", mode="GUIDED")
        else:
            attempts += 1
            result = orch.submit("arm")
        if not result.get("ok"):
            refusals.append(result.get("message", ""))
        time.sleep(1.0)
    return attempts


def test_sitl_mission_upload_auto_rtl(rig, record):
    """Upload a mission, read it back, fly it in AUTO and return with RTL."""
    orch = rig.orch
    s = rig.state
    rig.wait_ready()
    time.sleep(2.0)
    home_lat, home_lon = s.home_lat, s.home_lon

    def at(north, east):
        return latlon_from_ne(north, east, home_lat, home_lon)

    # North and east of home in metres, with the height above home.
    points = {3: (18.0, 0.0, 8.0), 5: (18.0, 14.0, 10.0), 6: (4.0, 14.0, 10.0), 7: (0.0, 8.0, 8.0)}
    roi = at(10.0, 6.0)
    items = [
        MissionItem("TAKEOFF", alt_m=8.0),
        MissionItem("DO_CHANGE_SPEED", speed_ms=2.5),
        MissionItem("WAYPOINT", lat=at(18.0, 0.0)[0], lon=at(18.0, 0.0)[1], alt_m=8.0),
        MissionItem("ROI", lat=roi[0], lon=roi[1], alt_m=0.0),
        MissionItem("WAYPOINT", lat=at(18.0, 14.0)[0], lon=at(18.0, 14.0)[1], alt_m=10.0, hold_s=2.0),
        MissionItem("LOITER_TIME", lat=at(4.0, 14.0)[0], lon=at(4.0, 14.0)[1], alt_m=10.0, time_s=3.0),
        MissionItem("WAYPOINT", lat=at(0.0, 8.0)[0], lon=at(0.0, 8.0)[1], alt_m=8.0),
        MissionItem("RTL"),
    ]
    nav_seqs = [1, 3, 5, 6, 7, 8]

    # Upload with readback, then an independent download.
    began = time.monotonic()
    uploaded = orch.mission_upload(items)
    upload_wall_s = time.monotonic() - began
    assert uploaded["ok"], uploaded
    # MISSION_CURRENT is a 2 Hz stream: how long until it reports the new item count.
    total_lag_s = rig.wait(lambda: s.mission_t >= 0.0 and s.mission_total == len(items), 5.0, "MISSION_CURRENT total")
    stats = dict(orch.mission.stats)
    downloaded = orch.mission_download()
    download_differences = items_match(items, orch.vehicle_mission)
    vehicle_home = downloaded["vehicle_home"]
    home_offset = math.hypot(*ne_from_latlon(vehicle_home["lat"], vehicle_home["lon"], home_lat, home_lon))
    total_reported = s.mission_total
    state_before = s.mission_state

    # Arm and start from the ground, the way the console does it.
    arm_attempts = companion_arm(rig)
    wire_before = rig.wire.snapshot()
    started = orch.submit("mission_start")
    assert started["ok"], started
    start_t = time.monotonic()

    track = {
        "seqs": [],
        "modes": [],
        "states": set(),
        "max_dist": 0.0,
        "max_alt": 0.0,
        "closest": {seq: 1e9 for seq in points},
        "auto_t0": None,
        "auto_t1": None,
        "yielded": False,
    }

    def tick():
        north, east, alt = rig.truth()
        now = time.monotonic()
        mode = s.mode
        if not track["modes"] or track["modes"][-1] != mode:
            track["modes"].append(mode)
        track["states"].add(orch.autonomy_state)
        track["yielded"] = track["yielded"] or orch.safety.yielded
        if mode == "AUTO" and s.armed:
            if track["auto_t0"] is None:
                track["auto_t0"] = now
            track["auto_t1"] = now
            seq = s.mission_seq
            if not track["seqs"] or track["seqs"][-1] != seq:
                track["seqs"].append(seq)
            track["max_dist"] = max(track["max_dist"], math.hypot(north, east))
            track["max_alt"] = max(track["max_alt"], alt)
            for seq, (pn, pe, _) in points.items():
                track["closest"][seq] = min(track["closest"][seq], math.hypot(north - pn, east - pe))

    rig.wait(lambda: s.mode == "AUTO", 10.0, "AUTO after mission start", tick=tick)
    start_latency = time.monotonic() - start_t
    rig.wait(lambda: not s.armed and orch.supervisor != "MISSION", 400.0, "mission end and disarm", tick=tick)
    time.sleep(1.5)
    truth_n, truth_e, truth_alt = rig.truth()
    start_wire = rig.wire.since(wire_before)
    complete = rig.events("MISSION_COMPLETE")
    item_events = [e["data"].get("seq") for e in rig.events("MISSION_ITEM")]
    reached_events = [e["data"].get("seq") for e in rig.events("MISSION_ITEM_REACHED")]

    metrics = {
        "firmware": rig.firmware_banner(),
        "items": len(items),
        "commands": [item.command for item in items],
        "upload_ok": uploaded["ok"],
        "upload_verified": uploaded["verified"],
        "upload_readback_differences": uploaded["differences"],
        "upload_wire_count": uploaded["wire_count"],
        "upload_protocol_duration_s": uploaded["protocol"]["duration_s"],
        "upload_retries": uploaded["protocol"]["retries"],
        "upload_and_readback_wall_s": r(upload_wall_s, 2),
        "request_int_seen": stats["request_int_seen"],
        "request_legacy_seen": stats["request_legacy_seen"],
        "download_differences": download_differences,
        "download_protocol_duration_s": downloaded["protocol"]["duration_s"],
        "download_retries": downloaded["protocol"]["retries"],
        "download_legacy_fallbacks": orch.mission.stats["legacy_fallbacks"],
        "vehicle_home_offset_m": r(home_offset, 3),
        "mission_current_total_reported": total_reported,
        "mission_current_total_lag_after_upload_s": r(total_lag_s, 2),
        "mission_state_before_start": state_before,
        "companion_arm_attempts": arm_attempts,
        "start_result": started,
        "start_to_auto_s": r(start_latency, 2),
        "messages_sent_by_companion_after_start": start_wire,
        "flight_modes_seen": track["modes"],
        "autonomy_states_seen": sorted(track["states"]),
        "state_sequence": rig.sequence(),
        "mission_current_seqs": track["seqs"],
        "mission_item_events": item_events,
        "mission_item_reached_events": reached_events,
        "time_in_auto_s": r((track["auto_t1"] or 0.0) - (track["auto_t0"] or 0.0), 1),
        "max_dist_home_truth_m": r(track["max_dist"]),
        "max_alt_truth_m": r(track["max_alt"]),
        "waypoint_closest_approach_m": {str(seq): r(value) for seq, value in sorted(track["closest"].items())},
        "landing_error_truth_m": r(math.hypot(truth_n, truth_e)),
        "landing_alt_truth_m": r(truth_alt),
        "mission_complete_event": complete[-1]["data"] if complete else None,
        "mission_complete_message": complete[-1]["message"] if complete else None,
        "pilot_override_events": len(rig.events("PILOT_OVERRIDE")),
        "yielded": track["yielded"],
        "disarmed": not s.armed,
        "supervisor_after": orch.supervisor,
    }
    record(metrics)

    assert metrics["upload_verified"] and metrics["upload_readback_differences"] == []
    assert metrics["upload_wire_count"] == len(items) + 1
    assert metrics["download_differences"] == []
    assert metrics["request_int_seen"] + metrics["request_legacy_seen"] >= len(items) + 1
    assert metrics["vehicle_home_offset_m"] <= 1.0
    # The companion asked for AUTO, so AUTO is not a pilot override.
    assert metrics["yielded"] is False and metrics["pilot_override_events"] == 0
    assert set(metrics["flight_modes_seen"]) <= {"GUIDED", "AUTO"} and "AUTO" in metrics["flight_modes_seen"]
    assert is_subsequence(["MISSION", "IDLE"], metrics["state_sequence"])
    assert "YIELDED_TO_PILOT" not in metrics["state_sequence"] and "FAULT" not in metrics["state_sequence"]
    # MISSION_CURRENT walks through every navigation item in order.
    assert metrics["mission_current_seqs"] == sorted(metrics["mission_current_seqs"])
    assert is_subsequence(nav_seqs, metrics["mission_current_seqs"]), metrics["mission_current_seqs"]
    assert is_subsequence(nav_seqs, metrics["mission_item_events"]), metrics["mission_item_events"]
    assert 0 not in metrics["mission_item_events"]
    # MISSION_ITEM_REACHED is weaker evidence than MISSION_CURRENT: ArduCopter keeps
    # one pending report, so a navigation item that is followed by a DO item goes
    # out with the sequence number of that DO item (1 as 2 and 3 as 4 here).
    reached = metrics["mission_item_reached_events"]
    assert reached == sorted(reached) and is_subsequence([5, 6, 7], reached), reached
    assert all(1 <= seq <= len(items) for seq in reached)
    assert metrics["mission_current_total_reported"] == len(items)
    for seq, closest in metrics["waypoint_closest_approach_m"].items():
        assert closest <= 3.0, (seq, closest)
    assert metrics["max_dist_home_truth_m"] <= 48.0
    assert metrics["max_alt_truth_m"] <= 30.0
    assert metrics["mission_complete_event"] is not None
    assert metrics["disarmed"] and metrics["supervisor_after"] == "IDLE"
    assert metrics["landing_error_truth_m"] <= 2.0


def test_sitl_goto_inside_and_outside_fence(rig, record):
    """GoTo inside the fence flies there. A target outside the envelope sends nothing."""
    orch = rig.orch
    s = rig.state
    rig.takeoff(8.0)
    home_lat, home_lon = s.home_lat, s.home_lon
    limit = orch.safety.fence_limit_m()

    def fly(send, target_ne, alt_m):
        """Send one accepted GoTo and measure the arrival against simulator truth."""
        target = latlon_from_ne(target_ne[0], target_ne[1], home_lat, home_lon)
        wire_before = rig.wire.snapshot()
        began = time.monotonic()
        result = send(target[0], target[1], alt_m)
        modes = set()
        track = {"max_speed": 0.0}

        def tick():
            modes.add(s.mode)
            track["max_speed"] = max(track["max_speed"], s.ground_speed_ms)

        rig.wait(lambda: orch.goto.completed or orch.supervisor in ("HOLD", "FAULT"), 120.0, "GoTo arrival", tick=tick)
        duration = time.monotonic() - began
        time.sleep(2.0)
        north, east, alt = rig.truth()
        sent = rig.wire.since(wire_before)
        return {
            "result": result,
            "target_dist_home_m": r(math.hypot(*target_ne)),
            "arrival_error_truth_m": r(math.hypot(north - target_ne[0], east - target_ne[1])),
            "arrival_alt_error_truth_m": r(alt - alt_m),
            "arrival_error_ekf_m": orch.goto.result.get("error_horizontal_m"),
            "flight_time_s": r(duration, 1),
            "max_ground_speed_ms": r(track["max_speed"]),
            "global_setpoints_on_wire": sent.get("SET_POSITION_TARGET_GLOBAL_INT", 0),
            "local_setpoints_on_wire": sent.get("SET_POSITION_TARGET_LOCAL_NED", 0),
            "speed_requests_on_wire": sent.get("COMMAND_LONG:178", 0),
            "flight_modes_seen": sorted(modes),
            "arrived": bool(orch.goto.result.get("arrived")),
            "state_after": orch.autonomy_state,
        }

    # 1. Accepted GoTo as an operator command.
    first = fly(lambda lat, lon, alt: orch.submit("goto", lat=lat, lon=lon, alt_m=alt), (20.0, -12.0), 10.0)
    assert first["result"]["ok"], first["result"]

    with TestClient(create_app(orch)) as http:
        # 2. Accepted GoTo through the HTTP API.
        def post(lat, lon, alt):
            response = http.post("/api/command/goto", json={"lat": lat, "lon": lon, "alt_m": alt, "speed_ms": 2.0})
            return {"status": response.status_code, **response.json()}

        second = fly(post, (-10.0, 15.0), 8.0)
        assert second["result"]["status"] == 200 and second["result"]["ok"], second["result"]

        # 3. Rejections. Nothing may reach the autopilot and the vehicle stays put.
        time.sleep(2.0)
        hover = rig.truth()
        wire_before = rig.wire.snapshot()
        counters_before = (orch.client.setpoints_sent, orch.client.global_setpoints_sent)
        events_before = len(rig.events("GOTO_REJECTED"))
        outside = latlon_from_ne(60.0, 0.0, home_lat, home_lon)
        margin = latlon_from_ne(0.0, limit + 1.0, home_lat, home_lon)
        inside = latlon_from_ne(5.0, 5.0, home_lat, home_lon)
        rejected = {}
        response = http.post("/api/command/goto", json={"lat": outside[0], "lon": outside[1], "alt_m": 8.0})
        rejected["http_outside_fence"] = {"status": response.status_code, **response.json()}
        rejected["command_inside_margin"] = orch.submit("goto", lat=margin[0], lon=margin[1], alt_m=8.0)
        response = http.post("/api/command/goto", json={"lat": inside[0], "lon": inside[1], "alt_m": 35.0})
        rejected["http_above_ceiling"] = {"status": response.status_code, **response.json()}
        rejected["command_below_floor"] = orch.submit("goto", lat=inside[0], lon=inside[1], alt_m=0.3)
        drift = {"max": 0.0, "states": set()}

        def watch():
            north, east, _ = rig.truth()
            drift["max"] = max(drift["max"], math.hypot(north - hover[0], east - hover[1]))
            drift["states"].add(orch.autonomy_state)
            return False

        quiet_began = time.monotonic()
        while time.monotonic() - quiet_began < 6.0:
            watch()
            time.sleep(0.05)
        sent_during_rejection = rig.wire.since(wire_before)
        counters_after = (orch.client.setpoints_sent, orch.client.global_setpoints_sent)

    metrics = {
        "fence_radius_m": orch.config.safety.geofence_radius_m,
        "usable_fence_limit_m": limit,
        "accepted_command": first,
        "accepted_http": second,
        "rejected": {
            name: {key: value for key, value in result.items() if key in ("status", "ok", "code", "distance_home_m", "limit_m")}
            for name, result in rejected.items()
        },
        "rejected_codes": [result.get("code") for result in rejected.values()],
        "goto_rejected_events": len(rig.events("GOTO_REJECTED")) - events_before,
        "messages_sent_during_rejection": sent_during_rejection,
        "allowed_housekeeping": sorted(HOUSEKEEPING),
        "setpoints_sent_during_rejection": counters_after[0] - counters_before[0],
        "global_setpoints_sent_during_rejection": counters_after[1] - counters_before[1],
        "rejection_window_s": 6.0,
        "hover_drift_during_rejection_m": r(drift["max"]),
        "states_during_rejection": sorted(drift["states"]),
        "armed_in_guided_after": s.armed and s.mode == "GUIDED",
    }
    record(metrics)
    rig.land_and_disarm()

    for flight in (first, second):
        assert flight["arrived"] and flight["state_after"] == "IDLE"
        assert flight["global_setpoints_on_wire"] >= 1 and flight["local_setpoints_on_wire"] == 0
        assert flight["arrival_error_truth_m"] <= 1.5
        assert abs(flight["arrival_alt_error_truth_m"]) <= 0.8
        assert flight["flight_modes_seen"] == ["GUIDED"]
    assert second["max_ground_speed_ms"] <= 2.6
    assert metrics["rejected"]["http_outside_fence"]["status"] == 400
    assert metrics["rejected"]["http_above_ceiling"]["status"] == 400
    assert metrics["rejected_codes"] == ["GEOFENCE", "GEOFENCE", "ALTITUDE_CEILING", "ALTITUDE_FLOOR"]
    assert all(result["ok"] is False for result in metrics["rejected"].values())
    assert metrics["goto_rejected_events"] == 4
    # Zero setpoints, and nothing else on the wire except the housekeeping.
    assert metrics["setpoints_sent_during_rejection"] == 0 and metrics["global_setpoints_sent_during_rejection"] == 0
    assert set(metrics["messages_sent_during_rejection"]) <= HOUSEKEEPING, metrics["messages_sent_during_rejection"]
    assert metrics["hover_drift_during_rejection_m"] <= 0.5
    assert metrics["states_during_rejection"] == ["IDLE"]
    assert metrics["armed_in_guided_after"]


def test_sitl_param_read_write_guard(rig, record):
    """Read the parameter table, write a safe value disarmed, and refuse writes while armed."""
    orch = rig.orch
    s = rig.state
    rig.wait_ready()

    began = time.monotonic()
    listed = orch.params_refresh()
    refresh_wall_s = time.monotonic() - began
    values = orch.params.values()
    name, value_a, value_b = next(entry for entry in SAFE_PARAMS if entry[0] in values)
    original = values[name]
    new_value = value_a if abs(original - value_a) > 1e-6 else value_b

    # The profile diff on real firmware.
    table = orch.param_table()
    missing = sorted(row["name"] for row in table["params"] if row["missing"] and row["expected"] is not None)
    differing = {row["name"]: [row["value"], row["expected"]] for row in table["params"] if row["diff"]}
    diff_only = orch.param_table(diff_only=True)

    # Guarded write while disarmed, confirmed on the pilot link, then restored.
    assert not s.armed
    wire_before = rig.wire.snapshot()
    written = orch.param_write(name, new_value)
    pilot_after_write = rig.pilot_param(name)
    restored = orch.param_write(name, original)
    pilot_after_restore = rig.pilot_param(name)
    param_sets_for_two_writes = rig.wire.since(wire_before).get("PARAM_SET", 0)

    def refused(call):
        """Run a write that must be refused. Returns the error and the PARAM_SET count it caused."""
        before = rig.wire.snapshot()
        try:
            call()
        except LinkOpError as exc:
            return {"code": exc.code, "status": getattr(exc, "status", None)}, rig.wire.since(before).get("PARAM_SET", 0)
        return {"code": "ACCEPTED", "status": 200}, rig.wire.since(before).get("PARAM_SET", 0)

    # Protected parameters and out-of-range values never reach the link.
    # ArduCopter 4.8 has ARMING_SKIPCHK where older firmware has ARMING_CHECK.
    protected = ("FRAME_CLASS", "ARMING_CHECK", "ARMING_SKIPCHK")
    blocked_before = {blocked: rig.pilot_param(blocked) for blocked in protected if blocked in values}
    blocked = {}
    blocked_sets = 0
    for blocked_name, before_value in blocked_before.items():
        error, sets = refused(lambda: orch.param_write(blocked_name, before_value + 1.0))
        blocked[blocked_name] = {**error, "before": before_value, "after": rig.pilot_param(blocked_name)}
        blocked_sets += sets
    out_of_range, range_sets = refused(lambda: orch.param_write("FENCE_RADIUS", 500.0))
    unknown, unknown_sets = refused(lambda: orch.param_write("X500_NO_SUCH", 1.0))

    # Armed and airborne: the same safe write is refused and the vehicle keeps its value.
    rig.takeoff(5.0)
    armed_error, armed_sets = refused(lambda: orch.param_write(name, new_value))
    with TestClient(create_app(orch)) as http:
        before = rig.wire.snapshot()
        response = http.post("/api/params/set", json={"name": name, "value": new_value})
        http_armed = {"status": response.status_code, **response.json()}
        put = http.put("/api/params/%s" % name, json={"value": new_value})
        http_armed_put = {"status": put.status_code, "code": put.json().get("code")}
        locked_table = http.get("/api/params", params={"q": name}).json()
        armed_sets += rig.wire.since(before).get("PARAM_SET", 0)
    pilot_while_armed = rig.pilot_param(name)
    armed_in_flight = s.armed and s.alt_rel_home_m > 3.0

    metrics = {
        "firmware": rig.firmware_banner(),
        "parameters_read": listed["count"],
        "parameter_count_reported": listed["expected"],
        "list_complete": orch.params.list_complete,
        "refresh_wall_s": r(refresh_wall_s, 2),
        "refresh_gap_requests": orch.params.stats["retries"],
        "table_rows": len(table["params"]),
        "expected_names": table["expected_total"],
        "expected_names_missing_on_firmware": missing,
        "expected_values_differing": differing,
        "diff_only_rows": diff_only["shown"],
        "active_profile": table["active_profile"],
        "safe_parameter": name,
        "original_value": original,
        "written_value": new_value,
        "write_result": {key: written[key] for key in ("ok", "value", "previous", "verified")},
        "pilot_link_value_after_write": pilot_after_write,
        "restore_result": {key: restored[key] for key in ("ok", "value", "previous", "verified")},
        "pilot_link_value_after_restore": pilot_after_restore,
        "param_set_messages_for_two_writes": param_sets_for_two_writes,
        "blocked": blocked,
        "param_set_messages_for_blocked_writes": blocked_sets,
        "out_of_range": out_of_range,
        "unknown_parameter": unknown,
        "param_set_messages_for_invalid_writes": range_sets + unknown_sets,
        "armed_in_flight_during_guard_check": armed_in_flight,
        "armed_write": armed_error,
        "armed_write_http_post": {key: http_armed.get(key) for key in ("status", "ok", "code")},
        "armed_write_http_put": http_armed_put,
        "armed_table_locked": locked_table.get("locked"),
        "armed_table_row_editable": [row["editable"] for row in locked_table.get("params", []) if row["name"] == name],
        "param_set_messages_while_armed": armed_sets,
        "pilot_link_value_while_armed": pilot_while_armed,
    }
    record(metrics)
    rig.land_and_disarm()

    assert metrics["list_complete"] and metrics["parameters_read"] >= metrics["parameter_count_reported"] > 500
    assert metrics["table_rows"] >= metrics["parameters_read"]
    # MAV4_OPTIONS only exists once SERIAL4 is a MAVLink port (see test_5).
    assert set(missing) <= {"MAV4_OPTIONS"}, missing
    assert metrics["write_result"]["ok"] and metrics["write_result"]["verified"]
    assert abs(metrics["pilot_link_value_after_write"] - new_value) < 1e-4
    assert metrics["restore_result"]["ok"] and abs(metrics["pilot_link_value_after_restore"] - original) < 1e-4
    assert metrics["param_set_messages_for_two_writes"] == 2
    assert blocked, "no protected parameter found on the vehicle"
    for entry in blocked.values():
        assert entry["code"] == "BLOCKED" and entry["status"] == 403 and entry["after"] == entry["before"]
    assert metrics["param_set_messages_for_blocked_writes"] == 0
    assert out_of_range["code"] == "OUT_OF_RANGE" and unknown["code"] == "UNKNOWN_PARAM"
    assert metrics["param_set_messages_for_invalid_writes"] == 0
    assert metrics["armed_in_flight_during_guard_check"]
    assert armed_error["code"] == "ARMED" and armed_error["status"] == 409
    assert metrics["armed_write_http_post"] == {"status": 409, "ok": False, "code": "ARMED"}
    assert metrics["armed_write_http_put"] == {"status": 409, "code": "ARMED"}
    assert metrics["armed_table_locked"] is True and metrics["armed_table_row_editable"] == [False]
    assert metrics["param_set_messages_while_armed"] == 0
    assert abs(metrics["pilot_link_value_while_armed"] - original) < 1e-4


def test_sitl_mission_abort_resume_and_pilot_override(rig, record):
    """HOLD takes the vehicle out of AUTO, a restart resumes, and the pilot's switch still wins."""
    orch = rig.orch
    pilot = rig.pilot
    s = rig.state
    # RC link with the mode switch in the AltHold position, as in the override test.
    pilot.rc_override(ch1=1500, ch2=1500, ch3=1000, ch4=1500, ch6=1500, ch10=1100)
    time.sleep(3.0)
    rig.wait_ready()
    time.sleep(2.0)
    home_lat, home_lon = s.home_lat, s.home_lon

    def at(north, east):
        return latlon_from_ne(north, east, home_lat, home_lon)

    items = [
        MissionItem("TAKEOFF", alt_m=8.0),
        MissionItem("DO_CHANGE_SPEED", speed_ms=2.0),
        MissionItem("WAYPOINT", lat=at(24.0, 0.0)[0], lon=at(24.0, 0.0)[1], alt_m=8.0),
        MissionItem("WAYPOINT", lat=at(24.0, 20.0)[0], lon=at(24.0, 20.0)[1], alt_m=8.0),
        MissionItem("WAYPOINT", lat=at(0.0, 20.0)[0], lon=at(0.0, 20.0)[1], alt_m=8.0),
        MissionItem("RTL"),
    ]
    uploaded = orch.mission_upload(items)
    assert uploaded["ok"], uploaded
    companion_arm(rig)
    started = orch.submit("mission_start")
    assert started["ok"], started
    rig.wait(lambda: s.mode == "AUTO" and s.alt_rel_home_m > 3.0, 30.0, "AUTO takeoff")
    pilot.rc_override(ch3=1500)
    rig.wait(lambda: s.mission_seq >= 3 and math.hypot(*rig.truth()[:2]) > 8.0, 60.0, "first leg under way")

    # 1. Operator HOLD (the ABORT button) in the middle of the leg.
    speed_at_abort = s.ground_speed_ms
    abort_point = rig.truth()
    wire_before = rig.wire.snapshot()
    abort_t = time.monotonic()
    hold = orch.submit("hold")
    rig.wait(lambda: s.mode == "GUIDED", 5.0, "GUIDED after the abort")
    guided_latency = time.monotonic() - abort_t
    rig.wait(lambda: orch.autonomy_state == "HOLD", 3.0, "HOLD after the abort")
    # The vehicle brakes, overshoots the point where GUIDED was reported and comes back to it.
    overshoot = {"max": 0.0}

    def braking():
        north, east, _ = rig.truth()
        overshoot["max"] = max(overshoot["max"], math.hypot(north - abort_point[0], east - abort_point[1]))

    rig.wait(lambda: s.ground_speed_ms < 0.3, 20.0, "vehicle stopped", tick=braking)
    stop_time = time.monotonic() - abort_t
    began = time.monotonic()
    while time.monotonic() - began < 5.0:
        braking()
        time.sleep(0.05)
    settled_point = rig.truth()
    settled_speed = s.ground_speed_ms
    drift = {"max": 0.0}
    began = time.monotonic()
    while time.monotonic() - began < 3.0:
        north, east, _ = rig.truth()
        drift["max"] = max(drift["max"], math.hypot(north - settled_point[0], east - settled_point[1]))
        time.sleep(0.05)
    abort_wire = rig.wire.since(wire_before)
    yielded_after_abort = orch.safety.yielded
    state_after_abort = orch.autonomy_state
    seq_at_abort = s.mission_seq

    # 2. Start again: ArduCopter resumes the interrupted mission.
    resumed = orch.submit("mission_start")
    rig.wait(lambda: s.mode == "AUTO", 10.0, "AUTO after the restart")
    time.sleep(1.5)
    seq_after_resume = s.mission_seq
    rig.wait(lambda: s.ground_speed_ms > 1.0, 20.0, "moving again")
    time.sleep(3.0)
    yielded_before_flip = orch.safety.yielded

    # 3. Pilot override in AUTO: the mode switch goes to Loiter.
    wire_before_flip = rig.wire.snapshot()
    flip_t = time.monotonic()
    pilot.rc_override(ch6=1900)
    rig.wait(lambda: s.mode != "AUTO", 5.0, "autopilot mode change")
    mode_seen_t = time.monotonic()
    rig.wait(lambda: orch.autonomy_state == "YIELDED_TO_PILOT", 5.0, "companion yield")
    yield_t = time.monotonic()
    wire_at_yield = rig.wire.snapshot()
    time.sleep(8.0)
    quiet_wire = rig.wire.since(wire_at_yield)
    flip_wire = {
        key: wire_at_yield[key] - wire_before_flip.get(key, 0)
        for key in sorted(wire_at_yield)
        if wire_at_yield[key] != wire_before_flip.get(key, 0)
    }
    pilot_mode = s.mode
    refused = orch.submit("mission_start")
    refused_hold = orch.submit("hold")

    metrics = {
        "items": len(items),
        "speed_at_abort_ms": r(speed_at_abort),
        "abort_dist_home_truth_m": r(math.hypot(abort_point[0], abort_point[1])),
        "hold_result": hold,
        "abort_to_guided_s": r(guided_latency, 2),
        "abort_to_stop_s": r(stop_time, 1),
        "max_overshoot_from_abort_point_truth_m": r(overshoot["max"]),
        "settled_offset_from_abort_point_truth_m": r(
            math.hypot(settled_point[0] - abort_point[0], settled_point[1] - abort_point[1])
        ),
        "settled_ground_speed_ms": r(settled_speed),
        "hold_drift_3s_truth_m": r(drift["max"]),
        "messages_sent_for_abort": abort_wire,
        "yielded_after_abort": yielded_after_abort,
        "state_after_abort": state_after_abort,
        "mission_seq_at_abort": seq_at_abort,
        "resume_result": {key: resumed.get(key) for key in ("ok", "code", "message")},
        "mission_seq_after_resume": seq_after_resume,
        "yielded_before_pilot_flip": yielded_before_flip,
        "pilot_mode": pilot_mode,
        "flip_to_autopilot_mode_change_s": r(mode_seen_t - flip_t, 3),
        "flip_to_companion_yield_s": r(yield_t - flip_t, 3),
        "mode_change_seen_to_yield_s": r(yield_t - mode_seen_t, 3),
        "messages_sent_from_flip_to_yield": flip_wire,
        "messages_sent_in_8s_after_yield": quiet_wire,
        "allowed_housekeeping": sorted(HOUSEKEEPING),
        "start_refused_while_yielded": {key: refused.get(key) for key in ("ok", "code", "message")},
        "hold_refused_while_yielded": refused_hold,
        "manual_override_count": orch.summary()["safety"]["manual_override_count"],
        "mission_abort_events": len(rig.events("MISSION_ABORT")),
        "state_sequence": rig.sequence(),
    }
    record(metrics)
    pilot.rc_override(ch10=1100)
    rig.land_and_disarm()

    assert hold["ok"], hold
    assert metrics["abort_to_guided_s"] <= 3.0
    # Leaving AUTO was the companion's own request, not a pilot override.
    assert metrics["yielded_after_abort"] is False and metrics["state_after_abort"] == "HOLD"
    assert metrics["mission_abort_events"] == 1
    assert metrics["abort_to_stop_s"] <= 15.0 and metrics["max_overshoot_from_abort_point_truth_m"] <= 5.0
    assert metrics["settled_ground_speed_ms"] <= 0.3 and metrics["hold_drift_3s_truth_m"] <= 0.5
    assert metrics["messages_sent_for_abort"].get("COMMAND_LONG:176", 0) >= 1
    assert metrics["resume_result"]["ok"] is True
    assert metrics["mission_seq_after_resume"] >= metrics["mission_seq_at_abort"] >= 3
    assert metrics["yielded_before_pilot_flip"] is False
    assert metrics["pilot_mode"] == "LOITER"
    assert metrics["flip_to_companion_yield_s"] <= 1.0
    assert set(metrics["messages_sent_in_8s_after_yield"]) <= HOUSEKEEPING, metrics["messages_sent_in_8s_after_yield"]
    assert metrics["start_refused_while_yielded"]["ok"] is False
    assert metrics["hold_refused_while_yielded"]["ok"] is False
    assert metrics["manual_override_count"] == 1
    assert is_subsequence(["MISSION", "HOLD", "MISSION", "YIELDED_TO_PILOT"], metrics["state_sequence"])
