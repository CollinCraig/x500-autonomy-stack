"""Ground station HTTP API: GoTo, mission planner, parameters and the API description.

Every request goes through the FastAPI application against the stepped bench
vehicle. The tile and flight log routes have their own test files.
"""

import json

import pytest

from gcs_helpers import WireTap, armed_on_ground, box_mission, fast_stack, ground_ready, latlon
from helpers import console_client
from x500_companion.battery_profiles import PROFILE_LIION, PROFILE_LIPO, PROFILES
from x500_companion.console.options import ConsoleOptions
from x500_companion.console.server import COMMANDS, CommandError, create_app, validate_command
from x500_companion.mission import SUPPORTED_COMMANDS, MissionItem, items_match
from x500_companion.sim.loopback import mavlink2

GCS_COMMANDS = {
    "goto": ["alt_m", "lat", "lon", "speed_ms", "yaw_deg"],
    "mission_start": [],
    "arm": [],
    "disarm": [],
    "guided_takeoff": ["alt_m"],
    "set_mode": ["mode"],
    "set_battery_profile": ["profile"],
}
SNAPSHOT_SECTIONS = ("trail", "statustext", "rc", "preflight", "battery_profile", "mission", "goto", "params", "limits")


@pytest.fixture()
def stack(tmp_path):
    sim_stack = fast_stack(tmp_path / "sessions" / "run")
    yield sim_stack
    sim_stack.orch.recorder.close()


@pytest.fixture()
def options(tmp_path):
    # Tiles and logs stay inside the test folder, never in the user cache.
    return ConsoleOptions(tile_cache_dir=tmp_path / "tiles", sessions_root=tmp_path / "sessions")


@pytest.fixture()
def client(stack, options):
    with console_client(create_app(stack.orch, options=options)) as test_client:
        yield test_client


@pytest.fixture()
def flying(stack):
    stack.airborne(0.0, 0.0, 6.0)
    return stack


def items_json(items):
    return [item.to_dict() for item in items]


def goto_body(stack, north, east, alt_m=8.0, **extra):
    lat, lon = latlon(stack, north, east)
    body = {"lat": lat, "lon": lon, "alt_m": alt_m}
    body.update(extra)
    return body


def wait_for(socket, kind, limit=30):
    for _ in range(limit):
        message = json.loads(socket.receive_text())
        if message["type"] == kind:
            return message
    raise AssertionError("no %s message" % kind)


# Tap-to-GoTo -------------------------------------------------------------


def test_goto_endpoint_starts_the_controller(client, flying):
    body = goto_body(flying, 12.0, -5.0, 9.0)
    response = client.post("/api/command/goto", json=body)
    assert response.status_code == 200 and "no-cache" in response.headers["cache-control"]
    result = response.json()
    assert result["ok"] is True and result["code"] == "OK"
    assert result["target"] == {"lat": round(body["lat"], 7), "lon": round(body["lon"], 7), "alt_m": 9.0}
    assert result["distance_home_m"] == pytest.approx(13.0, abs=0.1)
    flying.run(1.5)
    snap = client.get("/api/state").json()
    assert snap["autonomy"]["controller"] == "goto" and snap["autonomy"]["state"] == "TRANSIT"
    assert snap["goto"] == {"lat": body["lat"], "lon": body["lon"], "alt_m": 9.0}
    assert flying.orch.client.global_setpoints_sent >= 1
    assert flying.run(60.0, dt=0.1, until=lambda: flying.orch.autonomy_state == "IDLE")
    assert client.get("/api/state").json()["goto"] is None


def test_goto_endpoint_uses_the_default_altitude_and_optional_fields(client, flying):
    body = goto_body(flying, 10.0, 0.0)
    del body["alt_m"]
    result = client.post("/api/command/goto", json=body).json()
    assert result["ok"] is True and result["target"]["alt_m"] == flying.orch.config.goto.default_alt_m == 10.0
    client.post("/api/command/hold")
    result = client.post("/api/command/goto", json=goto_body(flying, 10.0, 0.0, speed_ms=1.2, yaw_deg=45.0)).json()
    assert result["ok"] is True and result["speed_ms"] == 1.2
    # Explicit nulls mean "use the default".
    client.post("/api/command/hold")
    body = goto_body(flying, 10.0, 0.0, speed_ms=None, yaw_deg=None)
    assert client.post("/api/command/goto", json=body).json()["ok"] is True


@pytest.mark.parametrize(
    "north,east,alt_m,code",
    [
        (70.0, 0.0, 8.0, "GEOFENCE"),
        (-48.4, 0.0, 8.0, "GEOFENCE"),
        (10.0, 0.0, 30.2, "ALTITUDE_CEILING"),
        (10.0, 0.0, 0.2, "ALTITUDE_FLOOR"),
    ],
)
def test_goto_endpoint_rejects_targets_outside_the_envelope(client, flying, north, east, alt_m, code):
    tap = WireTap(flying)
    response = client.post("/api/command/goto", json=goto_body(flying, north, east, alt_m))
    assert response.status_code == 400
    body = response.json()
    assert body["ok"] is False and body["code"] == code and body["rejected"] is True
    assert isinstance(body["message"], str) and body["message"]
    assert body["limit_m"] == 48.0 and isinstance(body["distance_home_m"], float)
    if code == "GEOFENCE":
        assert body["distance_home_m"] > body["limit_m"]
    # The request itself wrote nothing to the link, and neither does the loop afterwards.
    assert tap.raw == []
    flying.run(3.0, dt=0.1)
    assert tap.commands() == []
    assert flying.orch.client.setpoints_sent == 0 and flying.sim.setpoints_received == 0
    snap = client.get("/api/state").json()
    assert snap["autonomy"]["state"] == "IDLE" and snap["goto"] is None
    assert any("GOTO_REJECTED" in line["text"] and line["severity"] == 4 for line in snap["statustext"])


def test_goto_endpoint_rejects_invalid_coordinates(client, flying):
    tap = WireTap(flying)
    for body in ({"lat": 95.0, "lon": 10.0}, {"lat": 0.0, "lon": 0.0}, {"lat": -35.0, "lon": 500.0}):
        response = client.post("/api/command/goto", json=body)
        assert response.status_code == 400 and response.json()["code"] == "INVALID_COORDINATE", body
    assert tap.raw == []


@pytest.mark.parametrize(
    "content,field",
    [
        (b'{"lon": 149.16}', "lat"),
        (b'{"lat": -35.36}', "lon"),
        (b'{"lat": "north", "lon": 149.16}', "lat"),
        (b'{"lat": -35.36, "lon": 149.16, "altitude": 5}', "altitude"),
        (b'{"lat": NaN, "lon": 149.16}', "lat"),
        (b'{"lat": -35.36, "lon": Infinity}', "lon"),
        (b'{"lat": -35.36, "lon": 149.16, "alt_m": [5]}', "alt_m"),
        (b"[1, 2]", ""),
        (b"{not json", ""),
        (b"", ""),
    ],
)
def test_goto_endpoint_rejects_malformed_bodies(client, flying, content, field):
    tap = WireTap(flying)
    response = client.post("/api/command/goto", content=content, headers={"Content-Type": "application/json"})
    assert response.status_code == 400
    body = response.json()
    assert body["ok"] is False and body["code"] == "INVALID_REQUEST" and body["message"]
    assert isinstance(body["errors"], list) and body["errors"]
    if field:
        assert field in [error["field"] for error in body["errors"]]
    assert tap.raw == [] and flying.orch.autonomy_state == "IDLE"


def test_goto_operational_refusal_is_a_normal_answer(client, stack):
    stack.run(2.0)
    response = client.post("/api/command/goto", json=goto_body(stack, 10.0, 0.0))
    assert response.status_code == 200
    body = response.json()
    assert body["ok"] is False and body["code"] == "REFUSED" and "rejected" not in body
    # Yielded to the pilot: refused, still HTTP 200.
    stack.airborne(0.0, 0.0, 6.0)
    assert client.post("/api/command/hold").json()["ok"] is True
    stack.sim.set_mode_name("LOITER")
    assert stack.run(2.0, until=lambda: stack.orch.autonomy_state == "YIELDED_TO_PILOT")
    tap = WireTap(stack)
    response = client.post("/api/command/goto", json=goto_body(stack, 10.0, 0.0))
    assert response.status_code == 200
    assert response.json()["ok"] is False and response.json()["code"] == "YIELDED_TO_PILOT"
    stack.run(2.0)
    assert tap.commands() == []
    # A target outside the envelope is a 400 even then.
    assert client.post("/api/command/goto", json=goto_body(stack, 90.0, 0.0)).status_code == 400


def test_goto_over_the_websocket(client, flying):
    with client.websocket_connect("/ws") as socket:
        socket.send_text(json.dumps({"id": "far", "cmd": "goto", "params": goto_body(flying, 80.0, 0.0)}))
        ack = wait_for(socket, "ack")
        assert ack["id"] == "far" and ack["cmd"] == "goto"
        assert ack["result"]["ok"] is False and ack["result"]["code"] == "GEOFENCE" and ack["result"]["rejected"] is True
        assert flying.orch.client.setpoints_sent == 0
        socket.send_text(json.dumps({"id": "near", "cmd": "goto", "params": goto_body(flying, 8.0, 0.0)}))
        ack = wait_for(socket, "ack")
        assert ack["id"] == "near" and ack["result"]["ok"] is True
        socket.send_text(json.dumps({"id": 3, "cmd": "goto", "params": {"lat": "x", "lon": 1.0}}))
        ack = wait_for(socket, "ack")
        assert ack["result"]["ok"] is False and "finite number" in ack["result"]["message"]
    assert flying.orch.autonomy_state == "TRANSIT"


# Commands ---------------------------------------------------------------


def test_commands_listing_has_the_ground_station_commands(client):
    listing = client.get("/api/commands").json()["commands"]
    assert set(listing) == set(COMMANDS)
    for name, params in GCS_COMMANDS.items():
        assert listing[name] == params, name
    # Every listed command has a handler in the orchestrator.
    for name in COMMANDS:
        assert hasattr(client.app.state.orchestrator, "_cmd_" + name), name


def test_arm_takeoff_and_disarm_over_rest(client, stack):
    ground_ready(stack)
    assert client.post("/api/command/arm").json()["ok"] is True
    stack.run(0.5)
    assert stack.sim.armed
    response = client.post("/api/command/guided_takeoff", json={"alt_m": 45.0})
    assert response.status_code == 200 and response.json()["ok"] is False
    assert client.post("/api/command/guided_takeoff", json={"alt_m": 5.0}).json()["ok"] is True
    assert stack.run(30.0, dt=0.1, until=lambda: stack.sim.altitude_m > 4.5)
    refused = client.post("/api/command/disarm").json()
    assert refused["ok"] is False and "airborne" in refused["message"]
    assert stack.sim.armed
    assert client.post("/api/command/guided_takeoff", json={"alt_m": "high"}).status_code == 400
    assert client.post("/api/command/arm", json={"force": True}).status_code == 400


def test_set_mode_over_rest_validates_the_mode_string(client, flying):
    tap = WireTap(flying)
    for payload in ({"mode": 5}, {"mode": True}, {"mode": "LOITER; DROP"}, {"mode": "A" * 40}, {"mode": ["RTL"]},
                    {"mode": "RTL", "force": 1}, {"profile": "lipo"}):
        response = client.post("/api/command/set_mode", json=payload)
        assert response.status_code == 400 and "detail" in response.json(), payload
    refused = client.post("/api/command/set_mode", json={"mode": "ACRO"})
    assert refused.status_code == 200 and refused.json()["ok"] is False
    assert client.post("/api/command/set_mode", json={}).json()["ok"] is False
    flying.run(1.0)
    assert tap.commands() == [] and flying.sim.mode_name == "GUIDED"
    assert client.post("/api/command/set_mode", json={"mode": "POSHOLD"}).json() == {
        "ok": True, "code": "OK", "ack": "ACCEPTED", "message": "POSHOLD accepted by the autopilot"
    }
    flying.run(0.5)
    assert flying.sim.mode_name == "POSHOLD"
    flying.run(2.0)
    assert client.get("/api/state").json()["autonomy"]["yielded"] is False


def test_set_battery_profile_over_rest(client, stack):
    stack.run(2.0)
    assert client.get("/api/battery/profiles").json()["active"] == PROFILE_LIPO
    result = client.post("/api/command/set_battery_profile", json={"profile": PROFILE_LIION}).json()
    assert result["ok"] is True and result["profile"] == PROFILE_LIION
    stack.run(0.1)
    snap = client.get("/api/state").json()
    assert snap["battery_profile"]["name"] == PROFILE_LIION and snap["safety"]["batt_low_v"] == 13.2
    assert client.get("/api/battery/profiles").json()["active"] == PROFILE_LIION
    assert client.post("/api/command/set_battery_profile", json={"profile": "unknown_pack"}).json()["ok"] is False
    assert client.post("/api/command/set_battery_profile", json={"profile": 3}).status_code == 400
    stack.airborne(0.0, 0.0, 6.0)
    refused = client.post("/api/command/set_battery_profile", json={"profile": "lipo"}).json()
    assert refused["ok"] is False and "ARMED" in refused["message"]


def test_new_commands_over_the_websocket(client, flying):
    with client.websocket_connect("/ws") as socket:
        socket.send_text(json.dumps({"id": 1, "cmd": "set_mode", "params": {"mode": 7}}))
        ack = wait_for(socket, "ack")
        assert ack["result"]["ok"] is False and "short name" in ack["result"]["message"]
        socket.send_text(json.dumps({"id": 2, "cmd": "set_mode", "params": {"mode": "LOITER", "now": True}}))
        assert "does not accept" in wait_for(socket, "ack")["result"]["message"]
        socket.send_text(json.dumps({"id": 3, "cmd": "mission_start"}))
        ack = wait_for(socket, "ack")
        assert ack["result"]["ok"] is False and ack["result"]["code"] == "NO_MISSION"
        socket.send_text(json.dumps({"id": 4, "cmd": "arm", "params": {}}))
        assert "already armed" in wait_for(socket, "ack")["result"]["message"]
        socket.send_text(json.dumps({"id": 5, "cmd": "set_mode", "params": {"mode": "BRAKE"}}))
        assert wait_for(socket, "ack")["result"] == {
            "ok": True, "code": "OK", "ack": "ACCEPTED", "message": "BRAKE accepted by the autopilot"
        }
        socket.send_text(json.dumps({"id": 6, "cmd": "disarm"}))
        assert wait_for(socket, "ack")["result"]["ok"] is False
    flying.run(0.5)
    assert flying.sim.mode_name == "BRAKE" and flying.sim.armed


def test_validate_command_handles_string_parameters():
    assert validate_command("set_mode", {"mode": "LOITER"}) == {"mode": "LOITER"}
    assert validate_command("set_battery_profile", {"profile": "battery_auline_liion"}) == {"profile": PROFILE_LIION}
    assert validate_command("set_mode", {"mode": None}) == {}
    assert validate_command("goto", {"lat": -35, "lon": 149.1, "yaw_deg": 90}) == {"lat": -35.0, "lon": 149.1, "yaw_deg": 90.0}
    for bad in ({"mode": 4}, {"mode": ""}, {"mode": "RTL "}, {"mode": "9LIVES"}, {"mode": 1.5}, {"mode": False}):
        with pytest.raises(CommandError):
            validate_command("set_mode", bad)
    with pytest.raises(CommandError):
        validate_command("goto", {"lat": "LOITER", "lon": 1.0})
    with pytest.raises(CommandError):
        validate_command("mission_start", {"seq": 1})


# Mission planner ---------------------------------------------------------


def test_mission_status_before_anything_is_known(client, stack):
    stack.run(2.0)
    response = client.get("/api/mission")
    assert response.status_code == 200 and "no-cache" in response.headers["cache-control"]
    body = response.json()
    assert body["known"] is False and body["items"] == [] and body["count"] == 0
    assert body["validation"] is None and body["metrics"] is None
    assert body["commands"] == list(SUPPORTED_COMMANDS)
    assert set(body["commands"]) == {"TAKEOFF", "WAYPOINT", "LOITER_TURNS", "LOITER_TIME", "ROI", "DO_CHANGE_SPEED", "RTL", "LAND"}
    assert body["home"]["lat"] == pytest.approx(stack.sim.home_lat, abs=1e-6)


def test_mission_validate_reports_metrics_and_violations(client, stack):
    ground_ready(stack)
    tap = WireTap(stack)
    items = box_mission(stack)
    body = client.post("/api/mission/validate", json={"items": items_json(items)}).json()
    assert body["ok"] is True and body["validation"]["ok"] is True
    assert [row["seq"] for row in body["items"]] == [1, 2, 3, 4, 5]
    assert body["metrics"]["total_distance_m"] > 30.0 and body["metrics"]["geofence"]["compliant"] is True
    assert set(body["metrics"]["batteries"]) == set(PROFILES)
    assert body["home"]["lon"] == pytest.approx(stack.sim.home_lon, abs=1e-6)
    # Items come back from the console with their sequence numbers: those are ignored.
    echoed = client.post("/api/mission/validate", json={"items": body["items"]})
    assert echoed.status_code == 200 and echoed.json()["items"] == body["items"]
    # A violation is an answer of the validator, not a failed request.
    far = items_json(items)
    far[2]["lat"], far[2]["lon"] = latlon(stack, 70.0, 0.0)
    far[3]["alt_m"] = 44.0
    response = client.post("/api/mission/validate", json={"items": far})
    assert response.status_code == 200
    validation = response.json()["validation"]
    assert validation["ok"] is False and validation["violating_seqs"] == [3, 4]
    assert {(e["seq"], e["code"]) for e in validation["errors"]} == {(3, "GEOFENCE"), (4, "ALTITUDE_CEILING")}
    assert response.json()["metrics"]["geofence"]["compliant"] is False
    assert tap.raw == [], "validation never touches the link"


@pytest.mark.parametrize(
    "payload",
    [
        {},
        {"items": "all"},
        {"items": [{"command": "FLY_AWAY", "lat": 1.0, "lon": 1.0}]},
        {"items": [{"lat": 1.0, "lon": 1.0}]},
        {"items": [{"command": "WAYPOINT", "lat": "north", "lon": 1.0}]},
        {"items": [{"command": "TAKEOFF", "alt_m": 5.0}], "verify": "maybe"},
        {"items": [{"command": "TAKEOFF", "alt_m": 5.0}], "force": True},
    ],
)
def test_mission_requests_with_malformed_bodies_are_rejected(client, stack, payload):
    ground_ready(stack)
    tap = WireTap(stack)
    response = client.post("/api/mission/upload", json=payload)
    assert response.status_code == 400
    assert response.json()["code"] == "INVALID_REQUEST" and response.json()["errors"]
    assert tap.raw == [] and stack.orch.vehicle_mission is None


def test_mission_request_with_too_many_items_is_rejected(client, stack):
    ground_ready(stack)
    items = [{"command": "TAKEOFF", "alt_m": 5.0}] * 1001
    assert client.post("/api/mission/validate", json={"items": items}).status_code == 400
    # 501 items pass the body check and are refused by the validator.
    body = client.post("/api/mission/validate", json={"items": items[:501]}).json()
    assert "TOO_MANY_ITEMS" in [e["code"] for e in body["validation"]["errors"]]


def test_mission_upload_download_and_status(client, stack):
    ground_ready(stack)
    items = box_mission(stack)
    response = client.post("/api/mission/upload", json={"items": items_json(items)})
    assert response.status_code == 200
    body = response.json()
    assert body["ok"] is True and body["code"] == "OK" and body["verified"] is True
    assert body["count"] == 5 and body["wire_count"] == 6 and body["differences"] == []
    assert body["protocol"]["kind"] == "upload" and body["validation"]["ok"] is True
    assert stack.sim.missions.uploads_completed == 1 and len(stack.sim.missions.items) == 6
    status = client.get("/api/mission").json()
    assert status["known"] is True and status["verified"] is True and status["count"] == 5
    assert [row["command"] for row in status["items"]] == ["TAKEOFF", "WAYPOINT", "WAYPOINT", "WAYPOINT", "RTL"]
    assert status["metrics"]["total_distance_m"] == body["metrics"]["total_distance_m"]
    stack.run(0.1)
    snap = client.get("/api/state").json()["mission"]
    assert snap["known"] is True and snap["mission_count"] == 5 and snap["revision"] == 1
    # Read it back through the download endpoint.
    downloaded = client.post("/api/mission/download")
    assert downloaded.status_code == 200
    body = downloaded.json()
    assert body["ok"] is True and body["count"] == 5 and body["protocol"]["kind"] == "download"
    readback = [MissionItem.from_dict(row) for row in body["items"]]
    assert items_match(items, readback) == []
    assert body["vehicle_home"]["lat"] == pytest.approx(stack.sim.home_lat, abs=1e-6)
    assert client.get("/api/mission").json()["source"] == "download"


def test_mission_upload_outside_the_envelope_is_a_400_and_nothing_is_sent(client, stack):
    ground_ready(stack)
    items = items_json(box_mission(stack))
    items[1]["lat"], items[1]["lon"] = latlon(stack, 0.0, 49.5)
    tap = WireTap(stack)
    response = client.post("/api/mission/upload", json={"items": items})
    assert response.status_code == 400
    body = response.json()
    assert body["ok"] is False and body["code"] == "VALIDATION"
    assert body["validation"]["errors"][0]["code"] == "GEOFENCE" and body["validation"]["errors"][0]["seq"] == 2
    assert body["metrics"]["geofence"]["compliant"] is False
    assert tap.raw == []
    stack.run(1.0)
    assert tap.commands() == [] and stack.sim.missions.uploads_completed == 0
    assert client.get("/api/mission").json()["known"] is False
    high = items_json(box_mission(stack, alt_m=31.0))
    response = client.post("/api/mission/upload", json={"items": high})
    assert response.status_code == 400
    assert {e["code"] for e in response.json()["validation"]["errors"]} == {"ALTITUDE_CEILING"}
    assert client.post("/api/mission/upload", json={"items": []}).status_code == 400


def test_mission_upload_before_home_is_known_is_a_400(client, stack):
    response = client.post("/api/mission/upload", json={"items": items_json(box_mission(stack))})
    assert response.status_code == 400
    assert response.json()["validation"]["errors"][0]["code"] == "HOME_UNKNOWN"


def test_mission_transfer_failures_map_to_gateway_errors(client, stack):
    ground_ready(stack)
    items = items_json(box_mission(stack))
    stack.sim.missions.reject_upload = mavlink2.MAV_MISSION_NO_SPACE
    response = client.post("/api/mission/upload", json={"items": items})
    assert response.status_code == 502
    body = response.json()
    assert body["ok"] is False and body["code"] == "REJECTED" and "NO_SPACE" in body["message"]
    assert client.get("/api/mission").json()["known"] is False
    # A vehicle that does not answer at all: gateway timeout.
    stack.sim.missions.silent = True
    for path in ("/api/mission/download", "/api/mission/clear"):
        response = client.post(path)
        assert response.status_code == 504, path
        assert response.json()["code"] == "TIMEOUT" and response.json()["ok"] is False
    response = client.post("/api/mission/upload", json={"items": items})
    assert response.status_code == 504 and response.json()["code"] == "TIMEOUT"
    stack.sim.missions.silent = False
    assert client.post("/api/mission/upload", json={"items": items}).status_code == 200


def test_mission_clear_and_current(client, stack):
    ground_ready(stack)
    assert client.post("/api/mission/upload", json={"items": items_json(box_mission(stack))}).status_code == 200
    response = client.post("/api/mission/current", json={"seq": 4})
    assert response.status_code == 200 and response.json()["ok"] is True
    assert stack.sim.missions.current == 4
    stack.run(1.0)
    assert client.get("/api/state").json()["mission"]["mission_current_seq"] == 4
    assert client.get("/api/mission").json()["current_seq"] == 4
    tap = WireTap(stack)
    response = client.post("/api/mission/current", json={"seq": 9})
    assert response.status_code == 400 and response.json()["code"] == "INVALID_SEQUENCE"
    for bad in ({"seq": 0}, {"seq": -2}, {"seq": 1.5}, {"seq": "3rd"}, {}):
        response = client.post("/api/mission/current", json=bad)
        assert response.status_code == 400 and response.json()["code"] == "INVALID_REQUEST", bad
    assert tap.raw == [] and stack.sim.missions.current == 4
    response = client.post("/api/mission/clear")
    assert response.status_code == 200 and response.json()["ok"] is True
    assert len(stack.sim.missions.items) <= 1
    status = client.get("/api/mission").json()
    assert status["known"] is True and status["count"] == 0 and status["source"] == "clear"


def test_mission_start_progress_and_busy_answers(client, stack):
    armed_on_ground(stack)
    refused = client.post("/api/mission/start")
    assert refused.status_code == 200 and refused.json()["ok"] is False and refused.json()["code"] == "NO_MISSION"
    items = items_json(box_mission(stack))
    assert client.post("/api/mission/upload", json={"items": items}).status_code == 200
    started = client.post("/api/mission/start")
    assert started.status_code == 200
    # The answer comes once the vehicle reports AUTO, not when the start is queued.
    assert started.json() == {
        "ok": True, "code": "OK", "message": "mission started: the vehicle is in AUTO (5 items)", "items": 5
    }
    assert stack.run(5.0, until=lambda: stack.sim.mode_name == "AUTO")
    stack.run(1.0)
    snap = client.get("/api/state").json()
    assert snap["autonomy"]["state"] == "MISSION" and snap["mission"]["active"] is True
    assert snap["mission"]["mission_state"] == "ACTIVE" and snap["vehicle"]["mode"] == "AUTO"
    assert client.get("/api/mission").json()["active"] is True
    # While the mission runs the stored mission cannot be replaced or cleared.
    tap = WireTap(stack)
    response = client.post("/api/mission/upload", json={"items": items})
    assert response.status_code == 409 and response.json()["code"] == "BUSY"
    response = client.post("/api/mission/clear")
    assert response.status_code == 409 and response.json()["code"] == "BUSY"
    assert tap.raw == [] and len(stack.sim.missions.items) == 6
    again = client.post("/api/mission/start").json()
    assert again["ok"] is False and again["code"] == "REFUSED"
    seen = set()

    def progress() -> bool:
        seen.add(stack.orch.snapshot()["mission"]["mission_current_seq"])
        return len(seen) >= 3

    assert stack.run(60.0, dt=0.1, until=progress)
    # ABORT: the always-reachable HOLD takes the vehicle back to GUIDED.
    held = client.post("/api/command/hold").json()
    assert held["ok"] is True and "mission abort pending" in held["message"]
    assert stack.run(3.0, until=lambda: stack.sim.mode_name == "GUIDED")
    stack.run(1.0)
    snap = client.get("/api/state").json()
    assert snap["autonomy"]["state"] == "HOLD" and snap["autonomy"]["yielded"] is False
    assert snap["mission"]["active"] is False
    assert client.post("/api/mission/upload", json={"items": items}).status_code == 200


def test_mission_start_command_and_endpoint_are_the_same(client, stack):
    armed_on_ground(stack)
    assert client.post("/api/mission/upload", json={"items": items_json(box_mission(stack))}).status_code == 200
    result = client.post("/api/command/mission_start", json={}).json()
    assert result["ok"] is True and result["items"] == 5
    assert stack.run(5.0, until=lambda: stack.sim.mode_name == "AUTO")


def test_survey_default_box(client, stack):
    ground_ready(stack)
    tap = WireTap(stack)
    response = client.post("/api/mission/survey", json={"use_default_box": True, "alt_m": 9.0, "spacing_m": 10.0})
    assert response.status_code == 200
    body = response.json()
    assert body["ok"] is True and body["validation"]["ok"] is True
    commands = [row["command"] for row in body["items"]]
    assert commands[0] == "TAKEOFF" and commands[-1] == "RTL" and set(commands[1:-1]) == {"WAYPOINT"}
    assert len(body["polygon"]) == 4 and all(len(corner) == 2 for corner in body["polygon"])
    grid = body["grid"]
    assert grid["lanes"] >= 3 and grid["spacing_m"] == 10.0 and grid["alt_m"] == 9.0
    assert len(grid["waypoints"]) == len(commands) - 2 == 2 * grid["lanes"]
    assert grid["area_m2"] == pytest.approx(1600.0, rel=0.02)
    assert all(row["alt_m"] == 9.0 for row in body["items"][:-1])
    assert body["metrics"]["geofence"]["compliant"] is True and body["metrics"]["total_distance_m"] > 100.0
    assert tap.raw == [], "the generator only plans"
    # The generated mission uploads as it is.
    upload = client.post("/api/mission/upload", json={"items": body["items"]})
    assert upload.status_code == 200 and upload.json()["verified"] is True


def test_survey_polygon_options(client, stack):
    ground_ready(stack)
    corners = [list(latlon(stack, n, e)) for n, e in ((-10.0, -15.0), (20.0, -15.0), (20.0, 15.0), (-10.0, 15.0))]
    body = client.post(
        "/api/mission/survey",
        json={"polygon": corners, "alt_m": 12.0, "spacing_m": 6.0, "angle_deg": 90.0, "speed_ms": 2.0,
              "takeoff": False, "rtl": False},
    ).json()
    commands = [row["command"] for row in body["items"]]
    assert commands[0] == "DO_CHANGE_SPEED" and body["items"][0]["speed_ms"] == 2.0
    assert set(commands[1:]) == {"WAYPOINT"} and "RTL" not in commands and "TAKEOFF" not in commands
    assert body["grid"]["angle_deg"] == 90.0 and body["grid"]["lanes"] == 5
    assert body["polygon"] == [[round(lat, 7), round(lon, 7)] for lat, lon in corners]
    assert [w["code"] for w in body["validation"]["warnings"]] == ["NO_TAKEOFF", "NO_LANDING"]
    # A box that leaves the fence is generated and flagged, so the planner can show it.
    wide = [list(latlon(stack, n, e)) for n, e in ((-60.0, -20.0), (60.0, -20.0), (60.0, 20.0), (-60.0, 20.0))]
    response = client.post("/api/mission/survey", json={"polygon": wide, "alt_m": 10.0, "spacing_m": 10.0})
    assert response.status_code == 200
    flagged = response.json()
    assert flagged["validation"]["ok"] is False and flagged["metrics"]["geofence"]["compliant"] is False
    assert {e["code"] for e in flagged["validation"]["errors"]} == {"GEOFENCE"}


def test_survey_errors(client, stack):
    # No home yet: the default box has nowhere to go.
    response = client.post("/api/mission/survey", json={"use_default_box": True})
    assert response.status_code == 400 and response.json()["code"] == "HOME_UNKNOWN"
    ground_ready(stack)
    two = [list(latlon(stack, 0.0, 0.0)), list(latlon(stack, 10.0, 0.0))]
    response = client.post("/api/mission/survey", json={"polygon": two})
    assert response.status_code == 400
    assert response.json()["code"] == "SURVEY" and "3 corners" in response.json()["message"]
    line = [list(latlon(stack, n, 0.0)) for n in (0.0, 10.0, 20.0)]
    response = client.post("/api/mission/survey", json={"polygon": line})
    assert response.status_code == 400 and response.json()["code"] == "SURVEY"
    for bad in ({"use_default_box": True, "spacing_m": 0.0}, {"use_default_box": True, "box_size_m": -5.0},
                {"polygon": [[1.0]]}, {"polygon": "box"}, {"use_default_box": True, "lanes": 4}):
        response = client.post("/api/mission/survey", json=bad)
        assert response.status_code == 400 and response.json()["code"] == "INVALID_REQUEST", bad


def test_waypoint_file_export_and_import_round_trip(client, stack):
    ground_ready(stack)
    items = box_mission(stack)
    items.insert(2, MissionItem("LOITER_TIME", *latlon(stack, 5.0, 5.0), alt_m=8.0, time_s=12.0))
    items.insert(3, MissionItem("DO_CHANGE_SPEED", speed_ms=2.0))
    tap = WireTap(stack)
    exported = client.post("/api/mission/export", json={"items": items_json(items)})
    assert exported.status_code == 200
    body = exported.json()
    assert body["ok"] is True and body["count"] == len(items) and body["filename"].endswith(".waypoints")
    lines = body["text"].splitlines()
    assert lines[0] == "QGC WPL 110" and len(lines) == len(items) + 2
    assert body["text"].isascii() and body["text"].endswith("\n")
    imported = client.post("/api/mission/import", json={"text": body["text"]})
    assert imported.status_code == 200
    result = imported.json()
    assert result["ok"] is True and result["validation"]["ok"] is True
    assert items_match(items, [MissionItem.from_dict(row) for row in result["items"]]) == []
    assert result["file_home"]["lat"] == pytest.approx(stack.sim.home_lat, abs=1e-6)
    assert [row["seq"] for row in result["items"]] == list(range(1, len(items) + 1))
    # Windows line endings import the same way.
    crlf = client.post("/api/mission/import", json={"text": body["text"].replace("\n", "\r\n")})
    assert crlf.status_code == 200 and crlf.json()["items"] == result["items"]
    assert tap.raw == [], "import and export never touch the link"


def test_waypoint_file_export_home(client, stack):
    items = items_json(box_mission(stack))
    # Before telemetry there is no vehicle home: the request has to bring one.
    response = client.post("/api/mission/export", json={"items": items})
    assert response.status_code == 400 and response.json()["code"] == "HOME_UNKNOWN"
    response = client.post("/api/mission/export", json={"items": items, "home": {"lat": 47.1, "lon": 8.5, "alt_m": 400.0}})
    assert response.status_code == 200
    home_line = response.json()["text"].splitlines()[1].split("\t")
    assert float(home_line[8]) == pytest.approx(47.1) and float(home_line[9]) == pytest.approx(8.5)
    assert float(home_line[10]) == pytest.approx(400.0)
    assert client.post("/api/mission/export", json={"items": items, "home": {"lat": 47.1}}).status_code == 400


@pytest.mark.parametrize(
    "text,line",
    [
        ("garbage", 1),
        ("", 0),
        ("QGC WPL 120\n", 1),
        ("QGC WPL 110\n0\t1\t0\t16\t0\t0\t0\t0\t-35.36\t149.16\t584\t1\n1\t0\t3\t16\tzero\n", 3),
        ("QGC WPL 110\n0\t1\t0\t16\t0\t0\t0\t0\t-35.36\t149.16\t584\t1\n1\t0\t3\t16\t0\t0\t0\t0\tnorth\t149.16\t10\t1\n", 3),
    ],
)
def test_malformed_waypoint_files_are_rejected_with_the_line(client, stack, text, line):
    response = client.post("/api/mission/import", json={"text": text})
    assert response.status_code == 400
    body = response.json()
    assert body["ok"] is False and body["code"] == "WPL_PARSE" and body["line"] == line
    # Line 0 stands for the whole file (nothing in it to point at).
    assert (("line %d" % line) in body["message"]) is (line > 0)


def test_waypoint_import_body_checks(client):
    assert client.post("/api/mission/import", json={}).status_code == 400
    assert client.post("/api/mission/import", json={"text": 5}).status_code == 400
    too_long = client.post("/api/mission/import", json={"text": "x" * 400001})
    assert too_long.status_code == 400 and too_long.json()["code"] == "INVALID_REQUEST"


# Parameters -------------------------------------------------------------


def test_params_table_before_and_after_a_refresh(client, stack):
    stack.run(2.0)
    before = client.get("/api/params").json()
    assert before["complete"] is False and before["profile"] == PROFILE_LIPO
    response = client.get("/api/params", params={"refresh": "true"})
    assert response.status_code == 200 and "no-cache" in response.headers["cache-control"]
    table = response.json()
    assert table["complete"] is True and table["count"] == len(stack.sim.params) == table["expected_count"]
    assert table["shown"] == len(table["params"]) >= table["count"]
    assert table["profile"] == PROFILE_LIPO and table["active_profile"] == PROFILE_LIPO
    assert table["profiles"] == sorted(PROFILES) and table["armed"] is False and table["locked"] is False
    names = [row["name"] for row in table["params"]]
    assert names == sorted(names)
    rows = {row["name"]: row for row in table["params"]}
    for row in table["params"]:
        assert set(row) == {"name", "value", "expected", "source", "diff", "missing", "blocked", "blocked_reason",
                            "editable", "min", "max"}
    assert rows["RTL_ALT"]["value"] == 1500.0 and rows["RTL_ALT"]["editable"] is True
    assert rows["RTL_ALT"]["min"] == 200.0 and rows["RTL_ALT"]["max"] == 3000.0
    assert rows["FRAME_CLASS"]["blocked"] is True and rows["FRAME_CLASS"]["editable"] is False
    assert rows["FRAME_CLASS"]["blocked_reason"]
    # The bench vehicle differs from the profile in exactly two places.
    assert table["diff_count"] == 2
    assert rows["FENCE_MARGIN"]["diff"] is True and rows["FENCE_MARGIN"]["expected"] == 2.0
    assert rows["GUID_TIMEOUT"]["diff"] is True and rows["GUID_TIMEOUT"]["value"] == 5.0
    assert rows["BATT_LOW_VOLT"]["diff"] is False and rows["BATT_LOW_VOLT"]["source"] == "profile"
    assert rows["FENCE_MARGIN"]["source"] == "overlay" and rows["FRAME_CLASS"]["source"] in (None, "overlay")


def test_params_search_profile_and_diff_filters(client, stack):
    stack.run(2.0)
    assert client.post("/api/params/refresh").json()["ok"] is True
    batt = client.get("/api/params", params={"q": "batt"}).json()
    assert batt["shown"] >= 6 and all("BATT" in row["name"] for row in batt["params"])
    assert batt["count"] == len(stack.sim.params), "the totals describe the whole table"
    assert client.get("/api/params", params={"q": "NO_SUCH_THING"}).json()["params"] == []
    diff = client.get("/api/params", params={"diff_only": "true"}).json()
    assert [row["name"] for row in diff["params"] if row["diff"]] == ["FENCE_MARGIN", "GUID_TIMEOUT"]
    assert all(row["diff"] or row["missing"] for row in diff["params"])
    liion = client.get("/api/params", params={"profile": PROFILE_LIION, "diff_only": "true"}).json()
    assert liion["profile"] == PROFILE_LIION and liion["active_profile"] == PROFILE_LIPO
    differing = {row["name"]: row for row in liion["params"] if row["diff"]}
    assert {"BATT_CAPACITY", "BATT_LOW_VOLT", "BATT_CRT_VOLT", "BATT_ARM_VOLT"} <= set(differing)
    assert differing["BATT_LOW_VOLT"]["value"] == pytest.approx(14.4) and differing["BATT_LOW_VOLT"]["expected"] == 13.2
    assert differing["BATT_LOW_VOLT"]["source"] == "profile"
    assert liion["diff_count"] > diff["diff_count"]
    both = client.get("/api/params", params={"profile": PROFILE_LIION, "diff_only": "true", "q": "volt"}).json()
    assert both["params"] and all("VOLT" in row["name"] for row in both["params"])
    response = client.get("/api/params", params={"profile": "battery_unknown"})
    assert response.status_code == 400 and response.json()["code"] == "UNKNOWN_PROFILE"
    assert client.get("/api/params", params={"profile": "liion"}).status_code == 400, "full profile names only"


def test_params_refresh_endpoint_and_timeout(client, stack):
    stack.run(2.0)
    body = client.post("/api/params/refresh").json()
    assert body["ok"] is True and body["count"] == len(stack.sim.params)
    stack.run(0.1)
    assert client.get("/api/state").json()["params"]["complete"] is True
    stack.sim.silent = True
    response = client.post("/api/params/refresh")
    assert response.status_code == 504 and response.json()["code"] == "TIMEOUT"
    response = client.get("/api/params", params={"refresh": "true"})
    assert response.status_code == 504 and response.json()["ok"] is False


def test_param_set_with_readback(client, stack):
    stack.run(2.0)
    client.post("/api/params/refresh")
    tap = WireTap(stack)
    response = client.post("/api/params/set", json={"name": "RTL_ALT", "value": 1200})
    assert response.status_code == 200
    body = response.json()
    assert body == {
        "ok": True,
        "code": "OK",
        "message": "RTL_ALT = 1200, readback verified",
        "name": "RTL_ALT",
        "value": 1200.0,
        "previous": 1500.0,
        "verified": True,
    }
    assert stack.sim.params["RTL_ALT"] == 1200.0
    sets = tap.of("PARAM_SET")
    assert len(sets) == 1 and sets[0].param_id == "RTL_ALT" and sets[0].param_value == 1200.0
    rows = {row["name"]: row for row in client.get("/api/params", params={"q": "RTL_ALT"}).json()["params"]}
    assert rows["RTL_ALT"]["value"] == 1200.0
    # The name in the path, lower case accepted.
    response = client.put("/api/params/rtl_alt", json={"value": 1500.0})
    assert response.status_code == 200 and response.json()["previous"] == 1200.0 and response.json()["value"] == 1500.0
    assert stack.sim.params["RTL_ALT"] == 1500.0
    stack.run(0.2)
    log = client.get("/api/state").json()["statustext"]
    assert any(line["text"].startswith("PARAM_SET: RTL_ALT set to 1200") for line in log)


def test_param_write_is_locked_while_armed(client, stack):
    stack.run(2.0)
    client.post("/api/params/refresh")
    stack.airborne(0.0, 0.0, 6.0)
    tap = WireTap(stack)
    for send in (
        lambda: client.post("/api/params/set", json={"name": "RTL_ALT", "value": 1000}),
        lambda: client.put("/api/params/RTL_ALT", json={"value": 1000}),
    ):
        response = send()
        assert response.status_code == 409
        body = response.json()
        assert body["ok"] is False and body["code"] == "ARMED" and "ARMED" in body["message"]
    stack.run(2.0)
    # Nothing was written and the vehicle still has the old value.
    assert tap.of("PARAM_SET") == [] and tap.commands() == []
    assert stack.sim.params["RTL_ALT"] == 1500.0
    table = client.get("/api/params", params={"q": "RTL_ALT"}).json()
    assert table["armed"] is True and table["locked"] is True and "ARMED" in table["lock_reason"]
    assert table["params"][0]["value"] == 1500.0 and table["params"][0]["editable"] is False
    assert all(not row["editable"] for row in client.get("/api/params").json()["params"])
    stack.run(0.2)
    log = client.get("/api/state").json()["statustext"]
    assert any(line["text"].startswith("PARAM_REJECTED: RTL_ALT") and line["severity"] == 4 for line in log)


@pytest.mark.parametrize("name", ["FRAME_CLASS", "FRAME_TYPE", "ARMING_CHECK", "FENCE_ENABLE", "RC6_OPTION", "FLTMODE1", "SIM_GPS1_ENABLE", "MOT_BAT_VOLT_MAX"])
def test_dangerous_parameters_cannot_be_written(client, stack, name):
    stack.run(2.0)
    client.post("/api/params/refresh")
    before = stack.sim.params[name]
    tap = WireTap(stack)
    response = client.post("/api/params/set", json={"name": name, "value": before + 1.0})
    assert response.status_code == 403
    body = response.json()
    assert body["ok"] is False and body["code"] == "BLOCKED" and name in body["message"]
    assert body["detail"]["name"] == name and body["detail"]["reason"]
    assert client.put("/api/params/%s" % name, json={"value": 0}).status_code == 403
    stack.run(1.0)
    assert tap.of("PARAM_SET") == [] and stack.sim.params[name] == before


@pytest.mark.parametrize(
    "name,value,code,status",
    [
        ("RTL_ALT", 50.0, "OUT_OF_RANGE", 400),
        ("RTL_ALT", 3000.5, "OUT_OF_RANGE", 400),
        ("FENCE_RADIUS", 80.0, "OUT_OF_RANGE", 400),
        ("FENCE_ALT_MAX", 60.0, "OUT_OF_RANGE", 400),
        ("GUID_TIMEOUT", 1e12, "OUT_OF_RANGE", 400),
        ("WPNAV_SPEED", -1.0, "OUT_OF_RANGE", 400),
        ("NOT_A_PARAM", 1.0, "UNKNOWN_PARAM", 404),
        ("BAD-NAME", 1.0, "INVALID_NAME", 400),
        ("9LIVES", 1.0, "INVALID_NAME", 400),
    ],
)
def test_param_writes_outside_the_guard_are_rejected(client, stack, name, value, code, status):
    stack.run(2.0)
    client.post("/api/params/refresh")
    before = dict(stack.sim.params)
    tap = WireTap(stack)
    response = client.post("/api/params/set", json={"name": name, "value": value})
    assert response.status_code == status
    body = response.json()
    assert body["ok"] is False and body["code"] == code and body["message"]
    stack.run(1.0)
    assert tap.of("PARAM_SET") == [] and stack.sim.params == before
    if code == "OUT_OF_RANGE" and "min" in body.get("detail", {}):
        assert body["detail"]["min"] <= body["detail"]["max"]


def test_param_write_body_checks(client, stack):
    stack.run(2.0)
    client.post("/api/params/refresh")
    tap = WireTap(stack)
    bad_bodies = (
        b'{"name": "RTL_ALT"}',
        b'{"value": 1200}',
        b'{"name": "RTL_ALT", "value": "high"}',
        b'{"name": "RTL_ALT", "value": NaN}',
        b'{"name": "RTL_ALT", "value": Infinity}',
        b'{"name": "RTL_ALT", "value": [1200]}',
        b'{"name": "RTL_ALT", "value": 1200, "force": true}',
        b'{"name": "A_VERY_LONG_PARAM_NAME", "value": 1}',
        b'{"name": "", "value": 1}',
    )
    for content in bad_bodies:
        response = client.post("/api/params/set", content=content, headers={"Content-Type": "application/json"})
        assert response.status_code == 400 and response.json()["code"] == "INVALID_REQUEST", content
    response = client.put("/api/params/RTL_ALT", content=b'{"value": NaN}', headers={"Content-Type": "application/json"})
    assert response.status_code == 400
    assert tap.of("PARAM_SET") == [] and stack.sim.params["RTL_ALT"] == 1500.0
    # The guard itself refuses values that are not numbers.
    from x500_companion.param_inspector import ParamWriteRejected

    for value in ("1200", True, None, float("nan")):
        with pytest.raises(ParamWriteRejected) as error:
            stack.orch.param_write("RTL_ALT", value)
        assert error.value.code == "INVALID_VALUE" and error.value.status == 400
    assert tap.of("PARAM_SET") == []


def test_param_write_before_the_table_is_read_is_refused(client, stack):
    stack.run(2.0)
    tap = WireTap(stack)
    response = client.post("/api/params/set", json={"name": "RTL_ALT", "value": 1200})
    assert response.status_code == 404 and response.json()["code"] == "UNKNOWN_PARAM"
    assert tap.of("PARAM_SET") == []


def test_param_readback_mismatch_and_timeout(client, stack):
    stack.run(2.0)
    client.post("/api/params/refresh")
    sim = stack.sim
    original = sim._rx_param_set
    # A vehicle that answers with the old value: the write did not take.
    sim._rx_param_set = lambda msg: sim._param_value("RTL_ALT")
    response = client.post("/api/params/set", json={"name": "RTL_ALT", "value": 1200})
    assert response.status_code == 502
    body = response.json()
    assert body["code"] == "READBACK_MISMATCH" and body["detail"]["readback"] == 1500.0 and body["detail"]["wanted"] == 1200.0
    sim._rx_param_set = lambda msg: None
    response = client.post("/api/params/set", json={"name": "RTL_ALT", "value": 1200})
    assert response.status_code == 504 and response.json()["code"] == "TIMEOUT"
    sim._rx_param_set = original
    assert client.post("/api/params/set", json={"name": "RTL_ALT", "value": 1200}).status_code == 200


def test_arming_during_a_parameter_write_is_caught_on_the_loop(client, stack):
    stack.run(2.0)
    client.post("/api/params/refresh")
    orch = stack.orch
    tap = WireTap(stack)
    # The vehicle arms between the request check and the moment the loop sends PARAM_SET.
    calls = {"n": 0}

    def armed() -> bool:
        calls["n"] += 1
        return calls["n"] > 1

    from x500_companion.param_inspector import ParamWriteRejected

    with pytest.raises(ParamWriteRejected) as error:
        orch.params.write("RTL_ALT", 1200.0, armed_check=armed)
    assert error.value.code == "ARMED" and error.value.status == 409
    assert calls["n"] >= 2 and tap.of("PARAM_SET") == [] and stack.sim.params["RTL_ALT"] == 1500.0


def test_battery_profiles_endpoint(client, stack):
    body = client.get("/api/battery/profiles").json()
    assert body["active"] == PROFILE_LIPO
    assert [p["name"] for p in body["profiles"]] == sorted([PROFILE_LIPO, PROFILE_LIION])
    for profile in body["profiles"]:
        assert profile["cells"] == 4 and profile["capacity_mah"] > 0 and profile["endurance_s"] > 0
        assert profile["critical_v"] < profile["low_v"] < profile["full_v"]
        assert {"BATT_CAPACITY", "BATT_LOW_VOLT", "BATT_CRT_VOLT", "BATT_ARM_VOLT"} <= set(profile["params"])
        assert profile["params"]["BATT_LOW_VOLT"] == profile["low_v"]
    chem = {p["name"]: p["chemistry"] for p in body["profiles"]}
    assert chem == {PROFILE_LIPO: "lipo", PROFILE_LIION: "liion"}


# API description and state ----------------------------------------------


def test_openapi_document_is_served_and_lists_every_route(client):
    response = client.get("/api/openapi.json")
    assert response.status_code == 200
    spec = response.json()
    assert spec["openapi"].startswith("3.1") and spec["info"]["title"] == "X500 Field Console"
    documented = set(spec["paths"])
    served = set()
    for route in client.app.routes:
        path = getattr(route, "path", "")
        methods = getattr(route, "methods", None)
        if methods and (path.startswith("/api/") or path.startswith("/video")) and path != "/api/openapi.json":
            served.add(path)
    assert served and served <= documented, sorted(served - documented)
    for path in ("/api/command/goto", "/api/mission/upload", "/api/params/set", "/api/params/{name}", "/api/state"):
        assert path in documented, path
    assert not any(path in documented for path in ("/", "/sw.js", "/manifest.webmanifest"))
    goto = spec["paths"]["/api/command/goto"]["post"]
    assert "400" in goto["responses"] and "GotoRequest" in json.dumps(goto["requestBody"])
    schemas = spec["components"]["schemas"]
    assert set(schemas["GotoRequest"]["required"]) == {"lat", "lon"}
    assert set(schemas["MissionItemModel"]["properties"]["command"]["enum"]) == set(SUPPORTED_COMMANDS)
    for status in ("400", "403", "404", "409"):
        assert status in spec["paths"]["/api/params/set"]["post"]["responses"], status
    for status in ("400", "409", "502", "504"):
        assert status in spec["paths"]["/api/mission/upload"]["post"]["responses"], status
    assert json.dumps(spec).isascii()


def test_interactive_api_viewers_stay_off(client):
    # They load scripts from a CDN, and the console has to work offline.
    for path in ("/docs", "/redoc", "/openapi.json", "/api/docs", "/api/redoc"):
        assert client.get(path).status_code == 404, path


def test_state_and_websocket_carry_the_ground_station_fields(client, flying):
    flying.orch.params_refresh()
    assert flying.orch.mission_upload(box_mission(flying), verify=False)["ok"]
    assert client.post("/api/command/goto", json=goto_body(flying, 10.0, 4.0)).status_code == 200
    flying.run(2.0)
    snap = client.get("/api/state").json()
    with client.websocket_connect("/ws") as socket:
        pushed = wait_for(socket, "state")["data"]
        socket.send_text(json.dumps({"type": "ping", "id": 7}))
        assert wait_for(socket, "pong")["id"] == 7
    for data in (snap, pushed):
        for key in SNAPSHOT_SECTIONS:
            assert key in data, key
        assert set(data["overlay"]) == {"hazards", "candidates", "target", "home_lock", "orbit_target"}
        assert set(data["radar"]) == {"vehicle", "yaw", "fence_radius_m", "orbit", "pad", "aborted_pad", "hazards"}
        vehicle = data["vehicle"]
        for field in ("roll_deg", "pitch_deg", "yaw_deg", "heading_deg", "groundspeed_ms", "airspeed_ms",
                      "climb_rate_ms", "alt_rel_m", "alt_msl_m", "lat", "lon", "gps_sats", "gps_hdop",
                      "gps_fix_type", "home_lat", "home_lon", "home_alt_m", "rc_channels"):
            assert field in vehicle, field
        assert len(data["trail"]) >= 1 and len(data["trail"][0]) == 4
        assert data["statustext"] and data["statustext"][-1]["seq"] >= len(data["statustext"])
        assert len(data["rc"]["channels"]) == 8 and data["rc"]["kill_switch"]["state"] == "SAFE"
        assert len(data["preflight"]["items"]) == 7
        assert data["mission"]["mission_count"] == 5 and len(data["mission"]["mission_items"]) == 5
        assert data["goto"] is not None and data["params"]["complete"] is True
        assert data["battery_profile"]["name"] == PROFILE_LIPO
    assert pushed["tick"] >= snap["tick"]


def test_app_keeps_its_options(stack, options):
    app = create_app(stack.orch, options=options)
    assert app.state.options is options and app.state.orchestrator is stack.orch
