"""Regression tests for the Mythos defensive audit of 2026-12-15 (X5-1 to X5-7).

Each test reproduces one finding the way the audit did (bench vehicle, Starlette
TestClient, real MAVLink frames on the loopback link) and asserts the fixed
behaviour. Every test that checks a refusal or a failsafe fails on the
unpatched code (commit 23f7122) and passes with the fix. A few positive
controls (the static shell stays public, tuning inside its window stays
editable, the connected vehicle is still heard) pass on both and guard
against a fix that simply blocks everything.

The module only imports names that exist before and after the fix, so on the
old code each test fails on its own assertion instead of the whole module
failing to import.
"""

from __future__ import annotations

import http.server
import json
import math
import threading
import time
from pathlib import Path

import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from helpers import events_of, make_state, new_stack
from x500_companion.cli import build_parser
from x500_companion.console.models import TilePrefetchRequest
from x500_companion.console.options import ConsoleOptions
from x500_companion.console.server import STATIC_DIR, create_app
from x500_companion.param_inspector import ParamWriteRejected, check_write
from x500_companion.safety import SafetyAction, SafetyEnvelope, Setpoint
from x500_companion.sim.loopback import mavlink2
from x500_companion.telemetry import MODE_NUMBERS

ROOT = Path(__file__).resolve().parents[2]
TOKEN = "regression-token-0123456789abcdef"
LOCAL = "http://127.0.0.1:8080"
EVIL = "http://evil.example"
CSRF = {"X-X500-CSRF": "1"}
JSON_TYPE = {"Content-Type": "application/json"}
BEARER = {"Authorization": "Bearer " + TOKEN}
BOX = {"south": -35.3645, "west": 149.1640, "north": -35.3620, "east": 149.1665}
NAN = float("nan")


# Helpers ------------------------------------------------------------------


def console_app(stack, tmp_path, **extra):
    """A console app with a known token. Hosts may include "testserver" for WebSocket tests."""
    try:
        options = ConsoleOptions(tile_cache_dir=tmp_path / "tiles", token=TOKEN, **extra)
    except TypeError:  # the unpatched ConsoleOptions has no token or allowed_hosts
        options = ConsoleOptions(tile_cache_dir=tmp_path / "tiles")
    return create_app(stack.orch, options=options)


def bare_client(app):
    """No token, no CSRF header: what a foreign page or a stranger on the network sends."""
    return TestClient(app, base_url=LOCAL)


def authed_client(app):
    """What the bundled console sends: token, CSRF header and a JSON content type."""
    return TestClient(app, base_url=LOCAL, headers={**BEARER, **CSRF, **JSON_TYPE})


def hovering(stack, alt_m=8.0):
    stack.airborne(0.0, 0.0, alt_m)
    assert stack.client.state.mode == "GUIDED" and stack.client.state.armed
    return stack


def run_like_control_loop(stack, seconds, dt=0.05):
    """Step the bench vehicle and tick like Orchestrator._run: an exception is caught and the loop goes on."""
    errors = []
    for _ in range(int(round(seconds / dt))):
        stack.t += dt
        stack.sim.advance_to(stack.t)
        try:
            stack.orch.tick(stack.t)
        except Exception as exc:  # what Orchestrator._run does with a failed tick
            errors.append(exc)
    return errors


def lossy_set_mode(monkeypatch, stack, drop):
    """Drop the first `drop` DO_SET_MODE frames, as one lost or corrupted UART frame would."""
    calls = []
    real = stack.client.set_mode

    def set_mode(name):
        calls.append(name)
        if len(calls) <= drop:
            return
        real(name)

    monkeypatch.setattr(stack.client, "set_mode", set_mode)
    return calls


def hold_outside_fence(stack):
    """Hover, take the companion into HOLD (envelope engaged), then put the vehicle 80 m out."""
    hovering(stack)
    assert stack.orch.command("hold")["ok"]
    stack.run(2.0)  # the hold setpoints stop after HOLD_SETPOINT_S
    stack.sim.place_airborne(80.0, 0.0, 8.0)


def foreign_frames(system=42, component=1):
    """A MAVLink encoder for a node that is not the connected autopilot."""
    sink = []

    class Sink:
        def write(self, data):
            sink.append(bytes(data))
            return len(data)

    mav = mavlink2.MAVLink(Sink(), srcSystem=system, srcComponent=component)
    return mav, sink


def inject(stack, chunks):
    for chunk in chunks:
        stack.sim.link.from_vehicle.write(chunk)
    del chunks[:]


# X5-1: console authentication, Origin, Host and CSRF -----------------------


def test_x5_1_console_binds_loopback_by_default():
    args = build_parser().parse_args(["--demo-sim"])
    assert args.host == "127.0.0.1"


def test_x5_1_service_file_requires_a_persistent_token():
    service = (ROOT / "deploy" / "x500-autonomy.service").read_text(encoding="ascii")
    assert "--host 0.0.0.0" in service and "--token-file /var/lib/x500/console-token" in service


@pytest.mark.parametrize("path", ["/api/state", "/api/health", "/api/summary", "/api/events", "/api/params", "/api/openapi.json", "/api/logs"])
def test_x5_1_every_api_route_needs_the_token(stack, tmp_path, path):
    hovering(stack)
    with bare_client(console_app(stack, tmp_path)) as client:
        assert client.get(path).status_code == 401
        assert client.get(path, headers={"Authorization": "Bearer wrong-token-0123456789"}).status_code == 401


def test_x5_1_video_and_frames_need_the_token(stack, tmp_path):
    hovering(stack)
    with bare_client(console_app(stack, tmp_path)) as client:
        assert client.get("/api/frame.jpg").status_code == 401
        assert client.get("/video.mjpg", params={"frames": 1}).status_code == 401
        assert client.get("/api/tiles/17/119845/79316").status_code == 401


@pytest.mark.parametrize("path", ["/api/command/rtl", "/api/command/arm", "/api/mission/clear", "/api/logs/demo", "/api/params/refresh"])
def test_x5_1_bodyless_post_without_token_changes_nothing(stack, tmp_path, path):
    hovering(stack)
    with bare_client(console_app(stack, tmp_path)) as client:
        response = client.post(path, headers={**CSRF, **JSON_TYPE})
    assert response.status_code == 401
    stack.run(1.0)
    assert stack.client.state.mode == "GUIDED"


def test_x5_1_foreign_origin_websocket_cannot_command_the_vehicle(stack, tmp_path):
    hovering(stack)
    app = console_app(stack, tmp_path, allowed_hosts=("testserver",))
    with TestClient(app) as client:
        with pytest.raises(WebSocketDisconnect) as refused:
            with client.websocket_connect("/ws?token=" + TOKEN, headers={"Origin": EVIL}) as socket:
                socket.send_text(json.dumps({"id": 1, "cmd": "set_mode", "params": {"mode": "LAND"}}))
                for _ in range(20):
                    if json.loads(socket.receive_text())["type"] == "ack":
                        break
    assert refused.value.code == 1008
    stack.run(1.0)
    assert stack.client.state.mode == "GUIDED"


def test_x5_1_websocket_without_token_is_refused_before_accept(stack, tmp_path):
    hovering(stack)
    app = console_app(stack, tmp_path, allowed_hosts=("testserver",))
    with TestClient(app) as client:
        with pytest.raises(WebSocketDisconnect) as refused:
            with client.websocket_connect("/ws") as socket:
                socket.send_text(json.dumps({"id": 1, "cmd": "set_mode", "params": {"mode": "LAND"}}))
                socket.receive_text()
    assert refused.value.code == 1008
    stack.run(1.0)
    assert stack.client.state.mode == "GUIDED"


def test_x5_1_websocket_disarmed_vehicle_cannot_be_armed_cross_site(stack, tmp_path):
    stack.run(2.0)
    assert not stack.client.state.armed
    app = console_app(stack, tmp_path, allowed_hosts=("testserver",))
    with TestClient(app) as client:
        with pytest.raises(WebSocketDisconnect):
            with client.websocket_connect("/ws?token=" + TOKEN, headers={"Origin": EVIL}) as socket:
                socket.send_text(json.dumps({"id": 1, "cmd": "set_mode", "params": {"mode": "GUIDED"}}))
                acks = 0
                while acks < 1:
                    acks += json.loads(socket.receive_text())["type"] == "ack"
                stack.run(1.0)
                socket.send_text(json.dumps({"id": 2, "cmd": "arm"}))
                while acks < 2:
                    acks += json.loads(socket.receive_text())["type"] == "ack"
    stack.run(1.0)
    assert not stack.client.state.armed


def test_x5_1_cross_origin_post_is_403_even_with_the_token(stack, tmp_path):
    hovering(stack)
    with authed_client(console_app(stack, tmp_path)) as client:
        response = client.post("/api/command/set_mode", json={"mode": "LAND"}, headers={"Origin": EVIL})
    assert response.status_code == 403
    stack.run(1.0)
    assert stack.client.state.mode == "GUIDED"


def test_x5_1_text_plain_simple_request_is_refused(stack, tmp_path):
    hovering(stack)
    with authed_client(console_app(stack, tmp_path)) as client:
        response = client.post(
            "/api/command/set_mode", content=b'{"mode":"LAND"}', headers={"Content-Type": "text/plain", "Origin": LOCAL}
        )
    assert response.status_code == 415
    stack.run(1.0)
    assert stack.client.state.mode == "GUIDED"


def test_x5_1_mutating_request_without_csrf_header_is_refused(stack, tmp_path):
    hovering(stack)
    with TestClient(console_app(stack, tmp_path), base_url=LOCAL, headers={**BEARER, **JSON_TYPE}) as client:
        response = client.post("/api/command/rtl")
    assert response.status_code == 403
    stack.run(1.0)
    assert stack.client.state.mode == "GUIDED"


def test_x5_1_dns_rebinding_host_is_refused(stack, tmp_path):
    hovering(stack)
    with authed_client(console_app(stack, tmp_path)) as client:
        assert client.get("/api/state", headers={"Host": "attacker-rebind.example:8080"}).status_code == 400
        response = client.post("/api/command/set_mode", json={"mode": "LAND"}, headers={"Host": "attacker-rebind.example:8080"})
    assert response.status_code == 400
    stack.run(1.0)
    assert stack.client.state.mode == "GUIDED"


def test_x5_1_one_token_visit_signs_the_bundled_console_in(stack, tmp_path):
    hovering(stack)
    app = console_app(stack, tmp_path)
    with bare_client(app) as browser:
        # Without the token the page is the sign-in form, not the console.
        login = browser.get("/")
        assert login.status_code == 401 and 'name="token"' in login.text and 'id="video"' not in login.text
        entry = browser.get("/?token=" + TOKEN, follow_redirects=False)
        assert entry.status_code == 303 and entry.headers["location"] == "/"
        cookie = entry.headers["set-cookie"]
        assert "HttpOnly" in cookie and "SameSite=Strict" in cookie and TOKEN in cookie
        # The cookie alone now opens the console, the snapshot and the video, as app.js expects.
        assert 'id="video"' in browser.get("/").text
        assert browser.get("/api/state").status_code == 200
        assert browser.get("/api/frame.jpg").status_code in (200, 503)
        # A command the way app.js sends it: cookie, CSRF header and JSON.
        result = browser.post("/api/command/hold", json={}, headers={**CSRF, "Origin": LOCAL})
        assert result.status_code == 200 and result.json()["ok"] is True


def test_x5_1_static_shell_stays_public(stack, tmp_path):
    with bare_client(console_app(stack, tmp_path)) as client:
        for path in ("/static/app.js", "/static/app.css", "/manifest.webmanifest", "/sw.js"):
            assert client.get(path).status_code == 200, path


def test_x5_1_bundled_console_sends_the_csrf_header_and_json():
    app_js = (STATIC_DIR / "app.js").read_text(encoding="utf-8")
    api = app_js[app_js.index("function api(method, path, body)"):]
    api = api[: api.index("\n  }\n")]
    assert "CSRF_HEADER" in api and "'X-X500-CSRF'" in app_js
    assert "options.headers['Content-Type'] = 'application/json'" in api
    assert "credentials: 'same-origin'" in api
    assert "if (response.status === 401) { authLost(); }" in api


# X5-2: a perception fault must not starve commands or the envelope ----------


def test_x5_2_detector_fault_stops_a_vision_landing(stack, monkeypatch):
    hovering(stack)
    assert stack.orch.command("safe_land")["ok"]
    stack.run(1.0)
    assert stack.orch.active is not None and stack.orch.active.name == "slz_landing"

    def broken_detect(*args, **kwargs):
        raise ValueError("odd frame")

    monkeypatch.setattr(stack.orch.detector, "detect", broken_detect)
    errors = run_like_control_loop(stack, 2.0)
    assert errors == []
    assert stack.orch.active is None and stack.orch.supervisor == "HOLD"
    assert stack.orch.fault_reason == "PERCEPTION_FAULT"


def test_x5_2_camera_fault_still_triggers_geofence_rtl(stack, monkeypatch):
    hold_outside_fence(stack)

    def broken_read():
        raise RuntimeError("CSI camera timeout")

    monkeypatch.setattr(stack.camera, "read", broken_read)
    errors = run_like_control_loop(stack, 5.0)
    assert errors == [], "a perception fault must not escape the tick"
    assert events_of(stack, "SAFETY_RTL")
    assert stack.orch.supervisor in ("RTL", "FAULT")
    assert stack.client.state.mode in ("RTL", "LAND")
    assert events_of(stack, "PERCEPTION_FAULT")


def test_x5_2_queued_operator_rtl_runs_with_a_failing_camera(stack, monkeypatch):
    hovering(stack)

    def broken_read():
        raise RuntimeError("libcamera error")

    monkeypatch.setattr(stack.camera, "read", broken_read)
    done = threading.Event()
    result = {}
    # The console thread queues the command, the control loop executes it in a tick.
    stack.orch._commands.put(("rtl", {}, done, result))
    run_like_control_loop(stack, 2.0)
    assert done.is_set() and result.get("ok") is True
    stack.run(2.0)
    assert stack.client.state.mode == "RTL"


def test_x5_2_repeated_tick_errors_trigger_the_loop_failsafe(tmp_path, monkeypatch):
    stack = new_stack(tmp_path)
    hovering(stack)
    assert stack.orch.command("hold")["ok"]
    stack.run(0.5)

    def advance(now):
        # The real loop thread reads the stack clock: advance it and the bench vehicle every tick.
        stack.t += 0.05
        stack.sim.advance_to(stack.t)

    def broken_evaluate(*args, **kwargs):
        raise RuntimeError("envelope bug")

    stack.orch.pre_tick_hooks.append(advance)
    monkeypatch.setattr(stack.orch.safety, "evaluate", broken_evaluate)
    stack.orch.start()
    try:
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and stack.client.state.mode not in ("RTL", "LAND"):
            time.sleep(0.05)
    finally:
        stack.orch.stop()
    assert stack.client.state.mode in ("RTL", "LAND")
    assert stack.orch.supervisor == "FAULT"
    assert events_of(stack, "LOOP_FAILSAFE")


# X5-3: safety RTL and LAND are confirmed and retried --------------------------


@pytest.mark.parametrize("drop", [1, 3])
def test_x5_3_geofence_rtl_survives_lost_mode_frames(stack, monkeypatch, drop):
    hold_outside_fence(stack)
    calls = lossy_set_mode(monkeypatch, stack, drop)
    stack.run(20.0)
    assert len(calls) > drop
    assert stack.client.state.mode in ("RTL", "LAND"), calls


def test_x5_3_battery_critical_land_survives_a_lost_frame(stack, monkeypatch):
    hovering(stack)
    assert stack.orch.command("hold")["ok"]
    calls = lossy_set_mode(monkeypatch, stack, 1)
    stack.sim.battery_voltage_override = 12.0
    stack.run(30.0)
    assert calls[:2] == ["LAND", "LAND"]
    assert stack.client.state.mode == "LAND"
    assert stack.client.state.alt_rel_home_m < 1.0


def test_x5_3_refused_rtl_falls_back_to_land(stack):
    hold_outside_fence(stack)
    real = stack.sim._rx_command_long

    def deny_rtl(msg):
        if int(msg.command) == mavlink2.MAV_CMD_DO_SET_MODE and int(msg.param2) == MODE_NUMBERS["RTL"]:
            stack.sim._ack(int(msg.command), mavlink2.MAV_RESULT_DENIED)
            return
        real(msg)

    stack.sim._rx_command_long = deny_rtl
    stack.run(6.0)
    assert stack.client.state.mode == "LAND"
    assert events_of(stack, "SAFETY_MODE_FALLBACK")


def test_x5_3_unconfirmed_safety_mode_raises_a_hard_alarm(stack, monkeypatch):
    hold_outside_fence(stack)
    calls = lossy_set_mode(monkeypatch, stack, 10_000)
    stack.run(20.0)
    assert stack.client.state.mode == "GUIDED"
    assert len(calls) >= 10
    alarms = events_of(stack, "SAFETY_MODE_UNCONFIRMED")
    assert alarms and "LAND" in alarms[0]["message"]
    assert stack.orch.snapshot()["safety"]["mode_alarm"]


def test_x5_3_operator_rtl_survives_a_lost_frame_without_a_land_fallback(stack, monkeypatch):
    hovering(stack)
    calls = lossy_set_mode(monkeypatch, stack, 1)
    assert stack.orch.command("rtl")["ok"]
    stack.run(8.0)
    # The operator chose RTL: it is resent until reported, never swapped for LAND.
    assert calls[:2] == ["RTL", "RTL"] and "LAND" not in calls
    assert stack.client.state.mode == "RTL"
    assert not events_of(stack, "SAFETY_MODE_FALLBACK")


# X5-4: NaN and infinity never pass the envelope ------------------------------


@pytest.mark.parametrize(
    "setpoint",
    [
        Setpoint.position(NAN, 0.0, -500.0),
        Setpoint.position(0.0, math.inf, -8.0),
        Setpoint.velocity(NAN, NAN, NAN),
        Setpoint.posvel(0.0, 0.0, -8.0, NAN, 0.0, 0.0),
        Setpoint.global_position(NAN, 149.0, 8.0),
        Setpoint.position(1.0, 1.0, -8.0, yaw=NAN),
    ],
)
def test_x5_4_filter_setpoint_replaces_nonfinite_targets(setpoint):
    envelope = SafetyEnvelope()
    filtered, notes = envelope.filter_setpoint(setpoint, make_state())
    values = [filtered.north, filtered.east, filtered.down, filtered.vn, filtered.ve, filtered.vd, filtered.lat, filtered.lon, filtered.alt_m]
    assert all(math.isfinite(v) for v in values) and (filtered.yaw is None or math.isfinite(filtered.yaw))
    assert "NONFINITE_SETPOINT" in notes


def test_x5_4_nan_position_is_position_invalid_and_holds():
    state = make_state(north=NAN, down=NAN)
    verdict = SafetyEnvelope().evaluate(state, 100.0, engaged=True)
    assert "POSITION_INVALID" in verdict.reasons
    assert verdict.action == SafetyAction.HOLD and verdict.allow_setpoints is False
    assert SafetyEnvelope().can_start(state, 100.0)[0] is False


def test_x5_4_nan_home_fails_the_target_check():
    check = SafetyEnvelope().check_target(-35.36, 149.16, 8.0, make_state(home_lat=NAN, home_lon=149.16))
    assert check.ok is False


def test_x5_4_orchestrator_never_sends_a_nan_setpoint(stack):
    hovering(stack)
    stack.orch._send(Setpoint.velocity(NAN, 0.0, 0.0), stack.t)
    last = stack.client.setpoint_log[-1]
    assert all(math.isfinite(v) for v in (last.north, last.east, last.down, last.vn, last.ve, last.vd))


def test_x5_4_link_refuses_to_encode_a_nan_setpoint(stack):
    with pytest.raises(ValueError):
        stack.client.send_velocity_target(NAN, 0.0, 0.0)
    with pytest.raises(ValueError):
        stack.client.send_position_target_global(NAN, 149.0, 8.0)


def test_x5_4_nan_local_position_is_ignored(stack):
    hovering(stack)
    store = stack.client.telemetry
    before = (store.state.north, store.state.east, store.state.down)
    msg = mavlink2.MAVLink_local_position_ned_message(1000, NAN, 0.0, -8.0, 0.0, 0.0, 0.0)
    store.handle(msg, stack.t)
    assert (store.state.north, store.state.east, store.state.down) == before
    att = mavlink2.MAVLink_attitude_message(1000, NAN, 0.0, 0.0, 0.0, 0.0, 0.0)
    roll = store.state.roll
    store.handle(att, stack.t)
    assert store.state.roll == roll


# X5-5: telemetry only from the connected vehicle -----------------------------


def test_x5_5_foreign_heartbeat_does_not_latch_a_pilot_override(stack):
    hovering(stack)
    assert stack.orch.command("hold")["ok"]
    stack.run(0.5)
    mav, chunks = foreign_frames(system=42)
    mav.heartbeat_send(
        mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, MODE_NUMBERS["STABILIZE"], mavlink2.MAV_STATE_STANDBY
    )
    inject(stack, chunks)
    stack.run(0.2)
    assert stack.orch.safety.yielded is False
    assert stack.orch.supervisor == "HOLD"
    assert not events_of(stack, "PILOT_OVERRIDE")
    assert stack.client.state.mode == "GUIDED" and stack.client.state.armed


def test_x5_5_foreign_component_of_the_same_system_is_ignored(stack):
    hovering(stack)
    assert stack.orch.command("hold")["ok"]
    stack.run(0.5)
    mav, chunks = foreign_frames(system=1, component=42)
    mav.heartbeat_send(
        mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, MODE_NUMBERS["STABILIZE"], mavlink2.MAV_STATE_STANDBY
    )
    inject(stack, chunks)
    stack.run(0.2)
    assert stack.orch.safety.yielded is False and stack.client.state.mode == "GUIDED"


def test_x5_5_foreign_heartbeat_stream_does_not_hide_a_dead_autopilot(stack):
    hovering(stack)
    assert stack.orch.command("hold")["ok"]
    stack.run(0.5)
    mav, chunks = foreign_frames(system=42)
    armed = mavlink2.MAV_MODE_FLAG_SAFETY_ARMED | mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
    # The real autopilot goes silent (the bench vehicle is no longer stepped),
    # while a second vehicle keeps sending a 2 Hz GUIDED, armed heartbeat.
    for step in range(100):
        stack.t += 0.05
        if step % 10 == 0:
            mav.heartbeat_send(
                mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA, armed, MODE_NUMBERS["GUIDED"], mavlink2.MAV_STATE_ACTIVE
            )
            inject(stack, chunks)
        stack.orch.tick(stack.t)
    assert stack.orch.last_verdict.link_lost is True
    assert stack.orch.supervisor == "FAULT"


def test_x5_5_the_connected_vehicle_is_still_heard(stack):
    hovering(stack)
    assert stack.client.state.connected and stack.client.state.heartbeat_age(stack.t) < 1.5


# X5-6: failsafe parameters are protected -------------------------------------


@pytest.mark.parametrize(
    "name,value",
    [
        ("FS_GCS_ENABLE", 0),
        ("FS_OPTIONS", 0),
        ("FS_THR_VALUE", 0),
        ("FS_VIBE_ENABLE", 0),
        ("FS_DR_ENABLE", 0),
        ("BATT_FS_LOW_ACT", 0),
        ("BATT_FS_CRT_ACT", 0),
        ("BATT2_FS_CRT_ACT", 0),
        ("BATT_LOW_MAH", 0),
        ("BATT_CRT_MAH", 0),
        ("FENCE_ALT_MIN", -100),
        ("FENCE_TOTAL", 0),
        ("EK3_SRC_OPTIONS", 1),
        ("ARMING_OPTIONS", 1),
        ("RC_OPTIONS", 1),
        ("RC_OVERRIDE_TIME", -1),
        ("GPS_TYPE", 0),
        ("GPS1_TYPE", 0),
        ("SCR_ENABLE", 1),
        ("AVOID_ENABLE", 0),
        ("SYSID_MYGCS", 42),
    ],
)
def test_x5_6_failsafe_switches_cannot_be_written(name, value):
    with pytest.raises(ParamWriteRejected) as refused:
        check_write(name, value, armed=False, known=True)
    assert (refused.value.code, refused.value.status) == ("BLOCKED", 403)


@pytest.mark.parametrize("name,value", [("FENCE_RADIUS", 40.0), ("FENCE_ALT_MAX", 20.0), ("FS_EKF_THRESH", 0.8), ("RTL_ALT", 1500.0), ("EK3_FLOW_DELAY", 10.0)])
def test_x5_6_tuning_inside_its_window_stays_editable(name, value):
    assert check_write(name, value, armed=False, known=True) == value


def test_x5_6_battery_failsafe_cannot_be_switched_off_through_the_api(stack, tmp_path):
    stack.run(2.0)
    with authed_client(console_app(stack, tmp_path)) as client:
        assert client.post("/api/params/refresh").status_code == 200
        before = stack.sim.params["BATT_FS_CRT_ACT"]
        response = client.post("/api/params/set", json={"name": "BATT_FS_CRT_ACT", "value": 0})
        assert response.status_code == 403 and response.json()["code"] == "BLOCKED"
        assert client.put("/api/params/BATT_FS_LOW_ACT", json={"value": 0}).status_code == 403
    stack.run(1.0)
    assert stack.sim.params["BATT_FS_CRT_ACT"] == before


# X5-7: no caller-supplied tile upstream ----------------------------------------


def test_x5_7_prefetch_request_cannot_name_an_upstream():
    assert "upstream" not in TilePrefetchRequest.model_fields


def test_x5_7_prefetch_does_not_fetch_a_caller_supplied_url(stack, tmp_path):
    seen = []

    class Handler(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            seen.append(self.path)
            self.send_response(204)
            self.end_headers()

        def log_message(self, *args):
            pass

    server = http.server.HTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        target = "http://127.0.0.1:%d/admin/reboot?confirm=1&_={z}{x}{y}" % server.server_address[1]
        with authed_client(console_app(stack, tmp_path)) as client:
            response = client.post("/api/tiles/prefetch", json=dict(BOX, z_min=15, z_max=15, upstream=target))
    finally:
        server.shutdown()
        server.server_close()
        thread.join(5.0)
    assert response.status_code == 400
    assert seen == []
