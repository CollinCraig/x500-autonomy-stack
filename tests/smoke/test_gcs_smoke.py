"""Smoke test of the ground station: the real console process, real HTTP.

The console runs in --demo-sim with the bench vehicle on the ground. The
tests plan and upload a survey, read and write parameters, fly the vehicle
with the console commands, send a GoTo, start the mission and abort it. The
tests in this file build on each other and run in file order.

    pytest tests/smoke -m smoke
"""

import asyncio
import json
import math
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import httpx
import pytest
import websockets

pytestmark = pytest.mark.smoke

# The console needs its token on every route (security.py). The server reads it
# from X500_CONSOLE_TOKEN; these requests send it the way a script would.
TOKEN = "smoke-test-token-0123456789abcdef"
http = httpx.Client(
    headers={"Authorization": "Bearer " + TOKEN, "X-X500-CSRF": "1", "Content-Type": "application/json"}
)

ROOT = Path(__file__).resolve().parents[2]
SLOW = 30.0  # mission and parameter transfers run at the real link rate


def free_port() -> int:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


@pytest.fixture(scope="module")
def server(tmp_path_factory):
    port = free_port()
    root = tmp_path_factory.mktemp("gcs_smoke")
    sessions = root / "sessions"
    env = dict(os.environ)
    env["PYTHONPATH"] = str(ROOT / "src") + os.pathsep + env.get("PYTHONPATH", "")
    env["X500_CONSOLE_TOKEN"] = TOKEN
    # Everything the console writes stays below the test folder.
    for name in ("X500_TILE_CACHE", "X500_TILE_UPSTREAM", "X500_LOGS_DIR"):
        env.pop(name, None)
    proc = subprocess.Popen(
        [sys.executable, "-m", "x500_companion", "--demo-sim", "--no-auto-takeoff", "--host", "127.0.0.1",
         "--port", str(port), "--session-dir", str(sessions / "run"), "--sessions-root", str(sessions),
         "--tile-cache", str(root / "tiles")],
        env=env,
        cwd=str(root),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    base = "http://127.0.0.1:%d" % port
    deadline = time.time() + 40.0
    ready = False
    while time.time() < deadline and proc.poll() is None:
        try:
            if http.get(base + "/api/health", timeout=1.0).json().get("tick", 0) > 5:
                ready = True
                break
        except httpx.HTTPError:
            pass
        time.sleep(0.25)
    if not ready:
        proc.kill()
        pytest.fail("console did not start: %s" % proc.communicate()[0])
    yield {"base": base, "port": port, "root": root, "session": sessions / "run", "proc": proc, "memo": {}}
    proc.terminate()
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()


def state(base):
    return http.get(base + "/api/state", timeout=5.0).json()


def wait_state(base, predicate, timeout_s):
    deadline = time.time() + timeout_s
    snap = {}
    while time.time() < deadline:
        snap = state(base)
        if not snap.get("starting") and predicate(snap):
            return snap
        time.sleep(0.2)
    raise AssertionError(
        "state condition not reached, autonomy %s, vehicle mode %s armed %s alt %s, mission %s"
        % (
            snap.get("autonomy"),
            snap.get("vehicle", {}).get("mode"),
            snap.get("vehicle", {}).get("armed"),
            snap.get("vehicle", {}).get("alt_rel_m"),
            {k: v for k, v in snap.get("mission", {}).items() if k != "mission_items"},
        )
    )


def command(base, name, **params):
    return http.post(base + "/api/command/" + name, json=params, timeout=10.0).json()


def offset(snap, north_m, east_m):
    """A point north and east of home, in degrees (small offsets only)."""
    vehicle = snap["vehicle"]
    return vehicle["home_lat"] + north_m / 111320.0, vehicle["home_lon"] + east_m / 91000.0


def home_distance(snap) -> float:
    north, east = snap["radar"]["vehicle"][:2]
    return math.hypot(north, east)


def test_console_starts_on_the_ground_with_the_ground_station_sections(server):
    base = server["base"]
    snap = wait_state(base, lambda s: s["vehicle"]["home_lat"] is not None and s["preflight"]["items"], 15.0)
    assert snap["vehicle"]["armed"] is False and snap["vehicle"]["alt_rel_m"] < 0.5
    assert snap["battery_profile"]["name"] == "battery_zeee_lipo"
    assert len(snap["rc"]["channels"]) == 8 and snap["rc"]["kill_switch"]["state"] == "SAFE"
    assert len(snap["preflight"]["items"]) == 7 and snap["mission"]["known"] is False
    assert snap["trail"] == [] and snap["goto"] is None
    spec = http.get(base + "/api/openapi.json").json()
    assert spec["openapi"].startswith("3.1") and "/api/command/goto" in spec["paths"]
    assert http.get(base + "/docs").status_code == 404
    commands = http.get(base + "/api/commands").json()["commands"]
    assert {"goto", "mission_start", "arm", "disarm", "guided_takeoff", "set_mode", "set_battery_profile"} <= set(commands)


def test_parameters_read_diff_and_write_on_the_ground(server):
    base = server["base"]
    table = http.get(base + "/api/params", params={"refresh": "true"}, timeout=SLOW).json()
    assert table["complete"] is True and table["count"] == table["expected_count"] > 50
    assert table["armed"] is False and table["locked"] is False
    rows = {row["name"]: row for row in table["params"]}
    assert rows["RTL_ALT"]["value"] == 1500.0 and rows["RTL_ALT"]["editable"] is True
    diff = http.get(base + "/api/params", params={"diff_only": "true"}).json()
    assert [row["name"] for row in diff["params"] if row["diff"]] == ["FENCE_MARGIN", "GUID_TIMEOUT"]
    assert diff["diff_count"] == 2
    written = http.post(base + "/api/params/set", json={"name": "RTL_ALT", "value": 1200}, timeout=SLOW)
    assert written.status_code == 200
    assert written.json()["verified"] is True and written.json()["previous"] == 1500.0
    blocked = http.put(base + "/api/params/FRAME_CLASS", json={"value": 2}, timeout=SLOW)
    assert blocked.status_code == 403 and blocked.json()["code"] == "BLOCKED"
    out_of_range = http.post(base + "/api/params/set", json={"name": "RTL_ALT", "value": 5}, timeout=SLOW)
    assert out_of_range.status_code == 400 and out_of_range.json()["code"] == "OUT_OF_RANGE"
    # Read the table again from the vehicle: the write is there, the refused ones are not.
    again = http.get(base + "/api/params", params={"refresh": "true", "q": "RTL_ALT"}, timeout=SLOW).json()
    assert again["params"][0]["value"] == 1200.0
    frame = http.get(base + "/api/params", params={"q": "FRAME_CLASS"}).json()["params"][0]
    assert frame["value"] == rows["FRAME_CLASS"]["value"] and frame["blocked"] is True


def test_survey_is_planned_uploaded_and_verified(server):
    base = server["base"]
    survey = http.post(
        base + "/api/mission/survey",
        json={"use_default_box": True, "box_size_m": 16.0, "alt_m": 8.0, "spacing_m": 6.0},
        timeout=SLOW,
    )
    assert survey.status_code == 200
    plan = survey.json()
    assert plan["ok"] is True and plan["validation"]["ok"] is True and plan["grid"]["lanes"] >= 2
    items = plan["items"]
    assert items[0]["command"] == "TAKEOFF" and items[-1]["command"] == "RTL" and len(items) >= 6
    server["memo"]["items"] = items
    # A plan that leaves the fence is refused before anything is sent.
    snap = state(base)
    far = [dict(item) for item in items]
    far[2]["lat"], far[2]["lon"] = offset(snap, 80.0, 0.0)
    refused = http.post(base + "/api/mission/upload", json={"items": far}, timeout=SLOW)
    assert refused.status_code == 400 and refused.json()["code"] == "VALIDATION"
    assert refused.json()["validation"]["errors"][0]["code"] == "GEOFENCE"
    assert http.get(base + "/api/mission").json()["known"] is False
    upload = http.post(base + "/api/mission/upload", json={"items": items}, timeout=SLOW)
    assert upload.status_code == 200
    result = upload.json()
    assert result["ok"] is True and result["verified"] is True and result["differences"] == []
    assert result["count"] == len(items)
    mission = http.get(base + "/api/mission").json()
    assert mission["known"] is True and mission["verified"] is True and mission["count"] == len(items)
    assert [row["command"] for row in mission["items"]] == [row["command"] for row in items]
    snap = wait_state(base, lambda s: s["mission"]["known"], 5.0)
    assert snap["mission"]["mission_count"] == len(items) and len(snap["mission"]["mission_items"]) == len(items)
    # The file export of the same plan imports back to the same items.
    text = http.post(base + "/api/mission/export", json={"items": items}).json()["text"]
    assert text.startswith("QGC WPL 110\n")
    imported = http.post(base + "/api/mission/import", json={"text": text}).json()
    assert [row["command"] for row in imported["items"]] == [row["command"] for row in items]
    bad = http.post(base + "/api/mission/import", json={"text": "QGC WPL 110\n0\t1\t0\t16\n"})
    assert bad.status_code == 400 and bad.json()["code"] == "WPL_PARSE" and bad.json()["line"] == 2


def test_arm_and_take_off_with_the_console_commands(server):
    base = server["base"]
    assert command(base, "set_mode", mode="ACRO")["ok"] is False
    assert command(base, "set_mode", mode="GUIDED")["ok"] is True
    wait_state(base, lambda s: s["vehicle"]["mode"] == "GUIDED", 5.0)
    assert command(base, "arm")["ok"] is True
    wait_state(base, lambda s: s["vehicle"]["armed"], 5.0)
    assert command(base, "guided_takeoff", alt_m=6.0)["ok"] is True
    snap = wait_state(base, lambda s: s["vehicle"]["alt_rel_m"] > 5.0, 30.0)
    assert snap["vehicle"]["mode"] == "GUIDED" and snap["autonomy"]["yielded"] is False
    assert command(base, "disarm")["ok"] is False


def test_parameters_are_locked_while_armed(server):
    base = server["base"]
    for response in (
        http.post(base + "/api/params/set", json={"name": "RTL_ALT", "value": 1500}, timeout=SLOW),
        http.put(base + "/api/params/RTL_ALT", json={"value": 1500}, timeout=SLOW),
    ):
        assert response.status_code == 409 and response.json()["code"] == "ARMED"
    # Read from the vehicle again: the value did not change.
    table = http.get(base + "/api/params", params={"refresh": "true", "q": "RTL_ALT"}, timeout=SLOW).json()
    assert table["armed"] is True and table["locked"] is True
    assert table["params"][0]["value"] == 1200.0 and table["params"][0]["editable"] is False


def test_goto_inside_the_fence_flies_and_outside_is_rejected(server):
    base = server["base"]
    snap = state(base)
    lat, lon = offset(snap, 10.0, 4.0)
    accepted = http.post(base + "/api/command/goto", json={"lat": lat, "lon": lon, "alt_m": 8.0})
    assert accepted.status_code == 200
    assert accepted.json()["ok"] is True and accepted.json()["code"] == "OK"
    snap = wait_state(base, lambda s: s["goto"] is not None and s["autonomy"]["controller"] == "goto", 5.0)
    assert snap["goto"]["alt_m"] == 8.0
    far_lat, far_lon = offset(snap, 120.0, 0.0)
    rejected = http.post(base + "/api/command/goto", json={"lat": far_lat, "lon": far_lon, "alt_m": 8.0})
    assert rejected.status_code == 400
    body = rejected.json()
    assert body["ok"] is False and body["code"] == "GEOFENCE"
    assert body["limit_m"] == 48.0 and body["distance_home_m"] > 100.0 and body["message"]
    high = http.post(base + "/api/command/goto", json={"lat": lat, "lon": lon, "alt_m": 60.0})
    assert high.status_code == 400 and high.json()["code"] == "ALTITUDE_CEILING"
    malformed = http.post(base + "/api/command/goto", json={"lon": lon})
    assert malformed.status_code == 400 and malformed.json()["code"] == "INVALID_REQUEST"
    # The rejected requests did not disturb the GoTo that is flying.
    snap = state(base)
    assert snap["goto"] is not None and abs(snap["goto"]["lat"] - lat) < 1e-6
    snap = wait_state(base, lambda s: s["goto"] is None and s["autonomy"]["state"] == "IDLE", 30.0)
    assert 8.0 < home_distance(snap) < 13.0 and snap["vehicle"]["alt_rel_m"] > 7.0
    assert len(snap["trail"]) >= 3
    assert any("GOTO_REJECTED" in line["text"] for line in snap["statustext"])


def test_mission_starts_progresses_and_is_aborted_with_hold(server):
    base = server["base"]
    items = server["memo"]["items"]
    started = http.post(base + "/api/mission/start", timeout=10.0)
    assert started.status_code == 200
    assert started.json()["ok"] is True and started.json()["items"] == len(items)
    wait_state(base, lambda s: s["vehicle"]["mode"] == "AUTO" and s["mission"]["active"], 8.0)
    busy = http.post(base + "/api/mission/upload", json={"items": items}, timeout=SLOW)
    assert busy.status_code == 409 and busy.json()["code"] == "BUSY"
    seen = []

    def progressed(snap) -> bool:
        seq = snap["mission"]["mission_current_seq"]
        if seq not in seen:
            seen.append(seq)
        return len(seen) >= 3

    snap = wait_state(base, progressed, 40.0)
    assert seen == sorted(seen), "MISSION_CURRENT only moves forward: %s" % seen
    assert snap["autonomy"]["state"] == "MISSION" and snap["mission"]["mission_state"] == "ACTIVE"
    held = command(base, "hold")
    assert held["ok"] is True and "mission abort pending" in held["message"]
    snap = wait_state(base, lambda s: s["vehicle"]["mode"] == "GUIDED" and s["autonomy"]["state"] == "HOLD", 8.0)
    assert snap["mission"]["active"] is False and snap["autonomy"]["yielded"] is False
    time.sleep(1.5)
    snap = state(base)
    assert snap["vehicle"]["mode"] == "GUIDED" and snap["autonomy"]["state"] == "HOLD"
    assert snap["vehicle"]["armed"] is True and home_distance(snap) < 48.0


def test_websocket_state_carries_the_ground_station_sections(server):
    async def session(lat, lon):
        url = "ws://127.0.0.1:%d/ws?token=%s" % (server["port"], TOKEN)
        states = []
        acks = {}
        pong = None
        async with websockets.connect(url) as ws:
            await ws.send(json.dumps({"type": "ping", "id": "p"}))
            await ws.send(json.dumps({"id": "far", "cmd": "goto", "params": {"lat": lat + 0.01, "lon": lon}}))
            await ws.send(json.dumps({"id": "near", "cmd": "goto", "params": {"lat": lat, "lon": lon, "alt_m": 7.0}}))
            deadline = time.time() + 15.0
            while time.time() < deadline and (
                len(states) < 15 or len(acks) < 2 or pong is None or not any(data["goto"] for data in states)
            ):
                message = json.loads(await asyncio.wait_for(ws.recv(), timeout=5.0))
                if message["type"] == "state":
                    states.append(message["data"])
                elif message["type"] == "ack":
                    acks[message["id"]] = message
                elif message["type"] == "pong":
                    pong = message
        return states, acks, pong

    snap = state(server["base"])
    lat, lon = offset(snap, 4.0, -4.0)
    states, acks, pong = asyncio.run(session(lat, lon))
    assert len(states) >= 15 and pong == {"type": "pong", "id": "p"}
    assert acks["far"]["result"]["ok"] is False and acks["far"]["result"]["code"] == "GEOFENCE"
    assert acks["near"]["result"]["ok"] is True and acks["near"]["cmd"] == "goto"
    ticks = [data["tick"] for data in states]
    assert ticks == sorted(ticks)
    last = states[-1]
    for key in ("trail", "statustext", "rc", "preflight", "battery_profile", "mission", "goto", "params", "limits"):
        assert key in last, key
    assert len(last["trail"]) >= 5 and len(last["trail"][0]) == 4
    assert len(last["rc"]["channels"]) == 8 and "mode_switch" in last["rc"] and "kill_switch" in last["rc"]
    assert len(last["preflight"]["items"]) == 7
    assert last["mission"]["known"] is True and last["mission"]["mission_count"] == len(server["memo"]["items"])
    assert last["params"]["complete"] is True
    # The GoTo takes about 3 s. On a busy host it can be over before the last snapshot.
    flying = [data for data in states if data["goto"] is not None]
    assert flying and all(data["autonomy"]["controller"] == "goto" for data in flying)
    for field in ("roll_deg", "heading_deg", "groundspeed_ms", "climb_rate_ms", "alt_msl_m", "gps_sats", "gps_hdop"):
        assert field in last["vehicle"], field
    assert command(server["base"], "hold")["ok"] is True


def test_session_files_stay_in_the_session_folder(server):
    session = server["session"]
    assert (session / "events.jsonl").exists() and (session / "telemetry.jsonl").exists()
    kinds = [json.loads(line)["kind"] for line in (session / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    for kind in ("PARAMS_READ", "PARAM_SET", "PARAM_REJECTED", "MISSION_UPLOAD", "GOTO_REJECTED", "MISSION_START",
                 "MISSION_ACTIVE", "MISSION_ABORT"):
        assert kind in kinds, kind
    # Nothing was written next to the working directory of the process or into a tile cache.
    assert sorted(p.name for p in server["root"].iterdir()) == ["sessions"]
    assert server["proc"].poll() is None
