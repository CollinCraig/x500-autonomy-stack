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

The tests named test_astra_* reproduce the six findings of the blind review
of the hardening commit (8c34c58): a GPS-denied visual landing that ignored
camera faults, an operator RTL that replaced a safety RTL and its LAND
fallback, operator mode requests retried against the pilot, a recorder fault
that blocked the LAND fallback, stale positions trusted after rejected NaN
updates, and an Origin check that ignored the scheme. Each one fails on
8c34c58 and passes with the fix.

The tests named test_astra2_* reproduce the five P1 findings of the second
blind review (of e526afa): a camera that returns no frame (None, NullCamera)
let the GPS-denied visual landing descend blind; a console GUIDED or LOITER
cancelled a safety RTL or LAND; a delayed RTL report after an escalation to
LAND was taken for a pilot override and dropped the LAND; the loop failsafe
recorded LOOP_ERROR before it sent its mode command; and a guided takeoff
ignored a safety RTL or LAND and an invalid or stale position. The
reproductions fail on e526afa and pass with the fix; the positive controls
(the pilot's transmitter still wins, the flow return leg still flies without
the camera, the demo takeoff still waits for its position) pass on both.

The tests named test_astra3_* reproduce the three P1 findings of the third
blind review (of 28fba24): a delayed RTL reported within MODE_CHANGE_GRACE_S
of a confirmed LAND fallback, but more than that after the RTL was last sent,
ended the safety LAND; the mode the vehicle was in before the safety request
(AUTO) stayed tolerated after the vehicle had left it, so the pilot's switch
back to AUTO was overridden by the LAND retries; and a stale local position
that still read 0 m let the console disarm an airborne vehicle. Each one
fails on 28fba24 and passes with the fix; the ordinary disarm on the ground
is a positive control that passes on both.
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

from gcs_helpers import WireTap, armed_on_ground, ground_ready, latlon, start_mission
from helpers import events_of, make_state, new_stack
from x500_companion import cli
from x500_companion.cli import build_parser
from x500_companion.console.models import TilePrefetchRequest
from x500_companion.console.options import ConsoleOptions
from x500_companion.console.security import ConsoleSecurity
from x500_companion.console.server import STATIC_DIR, create_app
from x500_companion.orchestrator import MODE_CHANGE_GRACE_S, SAFETY_MODE_RESEND_S
from x500_companion.param_inspector import ParamWriteRejected, check_write
from x500_companion.perception.camera import NullCamera
from x500_companion.safety import SafetyAction, SafetyEnvelope, Setpoint
from x500_companion.sim.loopback import mavlink2
from x500_companion.telemetry import MODE_NUMBERS, TelemetryStore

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


# Astra review of 8c34c58 --------------------------------------------------------


def mode_filter(stack, ignore=(), deny=()):
    """The bench autopilot drops (no ack) or refuses (DENIED ack) DO_SET_MODE for some modes.

    Returns a dict of switches: set filter["ignore"] or filter["deny"] to change them later.
    """
    switches = {"ignore": set(ignore), "deny": set(deny)}
    real = stack.sim._rx_command_long

    def rx(msg):
        if int(msg.command) == mavlink2.MAV_CMD_DO_SET_MODE:
            number = int(msg.param2)
            if number in {MODE_NUMBERS[name] for name in switches["ignore"]}:
                return
            if number in {MODE_NUMBERS[name] for name in switches["deny"]}:
                stack.sim._ack(int(msg.command), mavlink2.MAV_RESULT_DENIED)
                return
        real(msg)

    stack.sim._rx_command_long = rx
    return switches


def recorded_set_mode(monkeypatch, stack):
    """Record every mode the companion requests, and still send it."""
    calls = []
    real = stack.client.set_mode

    def set_mode(name):
        calls.append(name)
        real(name)

    monkeypatch.setattr(stack.client, "set_mode", set_mode)
    return calls


def run_like_real_loop(stack, seconds, dt=0.05):
    """Tick exactly like Orchestrator._run: a failed tick goes through _on_loop_error and the loop failsafe."""
    orch = stack.orch
    errors = []
    for _ in range(int(round(seconds / dt))):
        stack.t += dt
        stack.sim.advance_to(stack.t)
        try:
            orch.tick(stack.t)
        except Exception as exc:  # what Orchestrator._run does with a failed tick
            errors.append(exc)
            orch._on_loop_error(exc)
        else:
            orch._loop_errors = 0
            orch._loop_failsafe_active = False
    return errors


def disk_full(*args, **kwargs):
    raise OSError(28, "No space left on device")


class FullDisk:
    """A session file on a full SD card: every write and flush fails."""

    def write(self, data):
        disk_full()

    def flush(self):
        disk_full()

    def close(self):
        pass


def gps_denied_until(stack, phase):
    stack.airborne(18.0, 10.0, 4.0)
    assert stack.orch.command("gps_kill")["ok"]
    reached = stack.run(150.0, dt=0.1, until=lambda: stack.orch.gps_denied.state == phase)
    assert reached, "GPS-denied return never reached %s (%s)" % (phase, stack.orch.gps_denied.state)


def broken_camera(monkeypatch, stack):
    def broken_read():
        raise RuntimeError("CSI camera timeout")

    monkeypatch.setattr(stack.camera, "read", broken_read)


# Finding 1 (P1, X5-2): the camera fault HOLD covers the GPS-denied visual landing.


@pytest.mark.parametrize("phase", ["ACQUIRE_PAD", "CENTER", "DESCEND"])
def test_astra_x5_2_camera_errors_stop_the_gps_denied_visual_landing(stack, monkeypatch, phase):
    gps_denied_until(stack, phase)
    orch, sim = stack.orch, stack.sim
    descents = len(events_of(stack, "NO_VISUAL_LOCK")) + len(events_of(stack, "TOUCHDOWN_HANDOFF"))
    broken_camera(monkeypatch, stack)
    errors = run_like_control_loop(stack, 40.0, dt=0.1)
    assert errors == []
    assert orch.perception_faults >= 3
    # Stopped with HOLD after three camera faults, never flown on to touchdown blind.
    assert orch.active is None and orch.supervisor == "HOLD" and orch.fault_reason == "PERCEPTION_FAULT"
    assert orch.gps_denied.state == "HOLD"
    assert len(events_of(stack, "NO_VISUAL_LOCK")) + len(events_of(stack, "TOUCHDOWN_HANDOFF")) == descents
    assert sim.armed and sim.mode_name == "GUIDED" and sim.altitude_m > 0.5


def test_astra_x5_2_camera_errors_do_not_stop_the_flow_return_leg(stack, monkeypatch):
    # Positive control: the optical-flow return does not need the camera, only the visual landing does.
    gps_denied_until(stack, "RETURN")
    broken_camera(monkeypatch, stack)
    assert run_like_control_loop(stack, 2.0, dt=0.1) == []
    assert stack.orch.perception_faults >= 3
    assert stack.orch.active is stack.orch.gps_denied and stack.orch.gps_denied.state == "RETURN"


# Finding 2 (P1, X5-3): an operator RTL or LAND never replaces a safety RTL or LAND.


@pytest.mark.parametrize("command,params", [("rtl", {}), ("set_mode", {"mode": "RTL"})])
def test_astra_x5_3_operator_rtl_keeps_the_safety_rtl_land_fallback(stack, command, params):
    hold_outside_fence(stack)
    orch, sim = stack.orch, stack.sim
    mode_filter(stack, ignore=("RTL",))  # the autopilot never acts on RTL
    stack.run(0.5)
    assert events_of(stack, "SAFETY_RTL") and orch.snapshot()["safety"]["mode_request"] == "RTL"
    assert orch.command(command, **params)["ok"]
    stack.run(8.0)
    assert sim.mode_name == "LAND", "the geofence RTL lost its LAND fallback"
    assert events_of(stack, "SAFETY_MODE_FALLBACK") and orch.supervisor == "FAULT"


@pytest.mark.parametrize("command,params", [("rtl", {}), ("set_mode", {"mode": "RTL"})])
def test_astra_x5_3_operator_rtl_never_downgrades_a_safety_land(stack, command, params):
    hovering(stack)
    orch, sim = stack.orch, stack.sim
    assert orch.command("hold")["ok"]
    switches = mode_filter(stack, ignore=("LAND",))  # LAND frames lost for now
    sim.battery_voltage_override = 12.0
    assert stack.run(5.0, until=lambda: orch.snapshot()["safety"]["mode_request"] == "LAND")
    result = orch.command(command, **params)
    assert result["ok"] is False and "LAND" in result["message"]
    modes = []
    stack.run(3.0, until=lambda: modes.append(sim.mode_name) is not None)
    assert "RTL" not in modes
    assert orch.snapshot()["safety"]["mode_request"] == "LAND" and orch.supervisor == "FAULT"
    switches["ignore"].clear()
    stack.run(3.0)
    assert sim.mode_name == "LAND"


def test_astra_x5_3_operator_land_during_a_safety_rtl_stays_a_safety_request(stack):
    # Positive control: LAND is the safer choice, so it may replace a safety RTL, still as a safety request.
    hold_outside_fence(stack)
    orch, sim = stack.orch, stack.sim
    mode_filter(stack, ignore=("RTL",))
    stack.run(0.5)
    assert orch.snapshot()["safety"]["mode_request"] == "RTL"
    assert orch.command("set_mode", mode="LAND")["ok"]
    stack.run(3.0)
    assert sim.mode_name == "LAND"
    assert orch.snapshot()["safety"]["mode_request"] == ""


@pytest.mark.parametrize("command", ["hold", "engage"])
def test_astra_x5_3_operator_hold_or_engage_cannot_cancel_a_pending_safety_rtl(stack, command):
    hold_outside_fence(stack)
    orch, sim = stack.orch, stack.sim
    mode_filter(stack, ignore=("RTL",))
    stack.run(0.5)
    assert orch.snapshot()["safety"]["mode_request"] == "RTL"
    assert orch.command(command)["ok"] is False
    assert orch.snapshot()["safety"]["mode_request"] == "RTL"
    stack.run(8.0)
    assert sim.mode_name == "LAND" and events_of(stack, "SAFETY_MODE_FALLBACK")


# Finding 3 (P1, X5-3): requests made while yielded to the pilot stop after the grace.


@pytest.mark.parametrize(
    "command,params,mode", [("rtl", {}, "RTL"), ("set_mode", {"mode": "RTL"}, "RTL"), ("set_mode", {"mode": "LAND"}, "LAND")]
)
def test_astra_x5_3_operator_request_while_yielded_stops_after_the_grace(stack, monkeypatch, command, params, mode):
    hovering(stack)
    orch, sim = stack.orch, stack.sim
    assert orch.command("hold")["ok"]
    stack.run(0.5)
    sim.set_mode_name("LOITER")
    assert stack.run(2.0, until=lambda: orch.safety.yielded)
    calls = lossy_set_mode(monkeypatch, stack, 10_000)  # the vehicle never hears a mode request
    assert orch.command(command, **params)["ok"]
    stack.run(15.0)
    assert calls and set(calls) == {mode}
    assert len(calls) <= int(MODE_CHANGE_GRACE_S / SAFETY_MODE_RESEND_S) + 1, calls
    assert orch.snapshot()["safety"]["mode_request"] == ""
    assert sim.mode_name == "LOITER" and orch.autonomy_state == "YIELDED_TO_PILOT"


# Finding 4 (P1, X5-3): a recorder failure can never block a failsafe mode request.


def test_astra_x5_3_recorder_failure_cannot_block_the_land_fallback(stack, monkeypatch):
    hovering(stack)
    orch, sim = stack.orch, stack.sim
    assert orch.command("hold")["ok"]
    stack.run(2.0)
    mode_filter(stack, deny=("RTL",))
    calls = recorded_set_mode(monkeypatch, stack)
    monkeypatch.setattr(orch.recorder, "event", disk_full)
    sim.place_airborne(80.0, 0.0, 8.0)
    errors = run_like_real_loop(stack, 8.0)
    assert sim.mode_name == "LAND", calls
    assert calls[:2] == ["RTL", "LAND"] and orch.supervisor == "FAULT"
    assert errors == [], "a recorder failure must not fail the control tick"


def test_astra_x5_3_full_sd_card_cannot_block_the_land_fallback(stack, monkeypatch):
    hovering(stack)
    orch, sim = stack.orch, stack.sim
    assert orch.command("hold")["ok"]
    stack.run(2.0)
    mode_filter(stack, deny=("RTL",))
    monkeypatch.setattr(orch.recorder, "_events_file", FullDisk())
    monkeypatch.setattr(orch.recorder, "_samples_file", FullDisk())
    sim.place_airborne(80.0, 0.0, 8.0)
    errors = run_like_real_loop(stack, 8.0)
    assert sim.mode_name == "LAND"
    assert errors == []
    # The events are still kept in memory for the console, and the write errors are counted.
    assert events_of(stack, "SAFETY_MODE_FALLBACK")
    assert orch.recorder.write_errors > 0


def test_astra_x5_3_loop_failsafe_lands_with_a_failing_recorder(stack, monkeypatch):
    hovering(stack)
    orch, sim = stack.orch, stack.sim
    assert orch.command("hold")["ok"]
    stack.run(0.5)
    mode_filter(stack, deny=("RTL",))

    def broken_evaluate(*args, **kwargs):
        raise RuntimeError("envelope bug")

    monkeypatch.setattr(orch.safety, "evaluate", broken_evaluate)
    monkeypatch.setattr(orch.recorder, "event", disk_full)
    errors = run_like_real_loop(stack, 8.0)
    assert errors, "the tick keeps failing, so the loop failsafe is what acts"
    assert sim.mode_name == "LAND" and orch.supervisor == "FAULT"


# Finding 5 (P1, X5-4): a rejected or missing position goes stale and fails closed.


@pytest.mark.parametrize("fault", ["nonfinite", "missing"])
def test_astra_x5_4_rejected_or_missing_position_fails_closed(stack, monkeypatch, fault):
    hovering(stack)
    orch = stack.orch
    assert orch.command("hold")["ok"]
    stack.run(2.0)
    store = stack.client.telemetry
    real_handle = store.handle

    def corrupt(msg, now):
        if msg.get_type() == "LOCAL_POSITION_NED":
            if fault == "missing":
                return msg.get_type()  # the position stream stops, the heartbeat goes on
            msg.x, msg.y = NAN, NAN
        return real_handle(msg, now)

    monkeypatch.setattr(store, "handle", corrupt)
    stack.sim.place_airborne(80.0, 0.0, 8.0)
    stack.run(10.0)  # about 100 position reports at 10 Hz
    state = stack.client.state
    if fault == "nonfinite":
        assert store.nonfinite_dropped.get("LOCAL_POSITION_NED", 0) >= 90
    assert state.heartbeat_age(stack.t) < 1.5
    assert state.dist_home_m < 1.0, "the store still holds the last finite position"
    verdict = orch.last_verdict
    assert verdict.position_invalid and "POSITION_INVALID" in verdict.reasons
    assert verdict.allow_setpoints is False
    assert orch.safety.can_start(state, stack.t)[0] is False
    assert orch.command("safe_land")["ok"] is False


def test_astra_x5_4_envelope_ages_the_position_separately_from_the_heartbeat():
    env = SafetyEnvelope()
    assert env.evaluate(make_state(now=100.0), 100.5, engaged=True).allow_setpoints
    # Heartbeat at 110 s, last accepted position at 100 s.
    stale = make_state(now=110.0, local_t=100.0)
    verdict = env.evaluate(stale, 110.0, engaged=True)
    assert verdict.position_invalid and not verdict.allow_setpoints
    assert env.can_start(stale, 110.0)[0] is False
    # A rejected NaN report invalidates the position at once, without waiting for it to age.
    store = TelemetryStore()
    store.state = make_state(now=100.0)
    store.handle(mavlink2.MAVLink_local_position_ned_message(1000, NAN, 0.0, -8.0, 0.0, 0.0, 0.0), 100.05)
    rejected = store.state
    verdict = env.evaluate(rejected, 100.1, engaged=True)
    assert verdict.position_invalid and not verdict.allow_setpoints
    assert env.can_start(rejected, 100.1)[0] is False
    stopped, notes = env.filter_setpoint(Setpoint.velocity(2.0, 0.0, 0.0), rejected)
    assert (stopped.vn, stopped.ve, stopped.vd) == (0.0, 0.0, 0.0) and "POSITION_INVALID_STOP" in notes
    # The next finite report makes it valid again.
    store.handle(mavlink2.MAVLink_local_position_ned_message(1100, 1.0, 0.0, -8.0, 0.0, 0.0, 0.0), 100.15)
    assert env.evaluate(store.state, 100.2, engaged=True).allow_setpoints


# Finding 6 (X5-1): the Origin must match the request scheme as well as host and port.


@pytest.mark.parametrize(
    "base,origin", [("http://127.0.0.1:8080", "https://127.0.0.1:8080"), ("https://127.0.0.1:8443", "http://127.0.0.1:8443")]
)
def test_astra_x5_1_origin_with_another_scheme_is_refused(stack, tmp_path, base, origin):
    hovering(stack)
    app = console_app(stack, tmp_path)
    with TestClient(app, base_url=base, headers={**BEARER, **CSRF, **JSON_TYPE}) as client:
        assert client.get("/api/state", headers={"Origin": origin}).status_code == 403
        # The console never takes the scheme from a client header.
        forwarded = {"Origin": origin, "X-Forwarded-Proto": origin.split(":", 1)[0]}
        assert client.get("/api/state", headers=forwarded).status_code == 403
        response = client.post("/api/command/set_mode", json={"mode": "LAND"}, headers={"Origin": origin})
        assert response.status_code == 403
        # Positive control: the same host and port with the request's own scheme is accepted.
        assert client.get("/api/state", headers={"Origin": base}).status_code == 200
    stack.run(1.0)
    assert stack.client.state.mode == "GUIDED"


def test_astra_x5_1_websocket_origin_with_another_scheme_is_refused(stack, tmp_path):
    hovering(stack)
    app = console_app(stack, tmp_path, allowed_hosts=("testserver",))
    with TestClient(app) as client:
        with pytest.raises(WebSocketDisconnect) as refused:
            with client.websocket_connect("/ws?token=" + TOKEN, headers={"Origin": "https://testserver:80"}) as socket:
                socket.send_text(json.dumps({"id": 1, "cmd": "set_mode", "params": {"mode": "LAND"}}))
                for _ in range(20):
                    if json.loads(socket.receive_text())["type"] == "ack":
                        break
        assert refused.value.code == 1008
        # Positive control: an http page may open the plain ws:// socket.
        with client.websocket_connect("/ws?token=" + TOKEN, headers={"Origin": "http://testserver"}) as socket:
            assert json.loads(socket.receive_text())["type"] == "state"
    stack.run(1.0)
    assert stack.client.state.mode == "GUIDED"


@pytest.mark.parametrize(
    "origin,host,scheme,allowed",
    [
        ("http://pi5.local:8080", "pi5.local:8080", "http", True),
        ("https://pi5.local:8080", "pi5.local:8080", "http", False),
        ("http://pi5.local:8443", "pi5.local:8443", "https", False),
        ("https://pi5.local", "pi5.local", "https", True),
        ("https://pi5.local:443", "pi5.local", "https", True),
        ("http://pi5.local", "pi5.local", "ws", True),
        ("https://pi5.local:80", "pi5.local", "ws", False),
        ("https://pi5.local", "pi5.local", "wss", True),
        ("http://pi5.local:443", "pi5.local", "wss", False),
    ],
)
def test_astra_x5_1_origin_check_compares_the_scheme(origin, host, scheme, allowed):
    assert ConsoleSecurity.origin_allowed(origin, host, scheme) is allowed


def test_astra_x5_1_server_trusts_no_forwarded_scheme_unless_configured():
    defaults = cli.uvicorn_options(build_parser().parse_args(["--demo-sim"]))
    assert defaults["proxy_headers"] is False
    proxied = cli.uvicorn_options(build_parser().parse_args(["--demo-sim", "--forwarded-allow-ips", "127.0.0.1"]))
    assert proxied["proxy_headers"] is True and proxied["forwarded_allow_ips"] == "127.0.0.1"


# Second Astra review (of e526afa) ------------------------------------------------


def no_frames(monkeypatch, stack, source):
    """The camera stops returning frames: no camera at all, or an unplugged CSI cable."""
    if source == "null_camera":
        monkeypatch.setattr(stack.orch, "camera", NullCamera(stack.config.camera))
    else:
        monkeypatch.setattr(stack.camera, "read", lambda: None)


def safety_request(stack):
    """The safety mode request the companion is following up, as the console shows it."""
    return stack.orch.snapshot()["safety"]["mode_request"]


def delayed_rtl(stack):
    """The autopilot holds every RTL request back until release() (a slow or queued
    link) and drops LAND requests while ctl["drop_land"] is set."""
    held = []
    ctl = {"drop_land": True, "hold_rtl": True}
    real = stack.sim._rx_command_long

    def rx(msg):
        if int(msg.command) == mavlink2.MAV_CMD_DO_SET_MODE:
            number = int(msg.param2)
            if number == MODE_NUMBERS["RTL"] and ctl["hold_rtl"]:
                held.append(msg)
                return
            if number == MODE_NUMBERS["LAND"] and ctl["drop_land"]:
                return
        real(msg)

    def release():
        ctl["hold_rtl"] = False
        for msg in held:
            real(msg)
        held.clear()

    stack.sim._rx_command_long = rx
    return ctl, release


def stop_position_stream(monkeypatch, stack, fault):
    """LOCAL_POSITION_NED stops ("missing") or turns to NaN ("nonfinite"); the heartbeat goes on.

    Returns a function that undoes it.
    """
    store = stack.client.telemetry
    real_handle = store.handle

    def corrupt(msg, now):
        if msg.get_type() == "LOCAL_POSITION_NED":
            if fault == "missing":
                return msg.get_type()
            msg.x, msg.y = NAN, NAN
        return real_handle(msg, now)

    monkeypatch.setattr(store, "handle", corrupt)
    return lambda: monkeypatch.setattr(store, "handle", real_handle)


def low_hover_with_safety_mode(stack, mode):
    """A GUIDED hover at 0.8 m (low enough for a takeoff) with a safety RTL or LAND
    pending that the autopilot does not act on."""
    orch, sim = stack.orch, stack.sim
    stack.airborne(0.0, 0.0, 0.8)
    assert orch.command("hold")["ok"]
    stack.run(1.0)
    mode_filter(stack, ignore=(mode,))
    if mode == "LAND":
        sim.battery_voltage_override = 12.0
    else:
        sim.place_airborne(80.0, 0.0, 0.8)
    assert stack.run(6.0, until=lambda: safety_request(stack) == mode)
    assert sim.mode_name == "GUIDED" and sim.armed and orch.state.alt_rel_home_m <= 1.0


# Finding 1 (P1, X5-2): a missing frame is a camera fault like an exception.


@pytest.mark.parametrize("source", ["null_camera", "unplugged"])
@pytest.mark.parametrize("phase", ["ACQUIRE_PAD", "CENTER", "DESCEND"])
def test_astra2_x5_2_missing_frames_stop_the_gps_denied_visual_landing(stack, monkeypatch, phase, source):
    gps_denied_until(stack, phase)
    orch, sim = stack.orch, stack.sim
    descents = len(events_of(stack, "NO_VISUAL_LOCK")) + len(events_of(stack, "TOUCHDOWN_HANDOFF"))
    no_frames(monkeypatch, stack, source)
    errors = run_like_control_loop(stack, 40.0, dt=0.1)
    assert errors == []
    # Stopped with HOLD after three missing frames, never flown on to a blind touchdown.
    assert orch.active is None and orch.supervisor == "HOLD" and orch.fault_reason == "PERCEPTION_FAULT"
    assert orch.gps_denied.state == "HOLD"
    assert len(events_of(stack, "NO_VISUAL_LOCK")) + len(events_of(stack, "TOUCHDOWN_HANDOFF")) == descents
    assert sim.armed and sim.mode_name == "GUIDED" and sim.altitude_m > 0.5
    assert orch.missing_frames >= 3


def test_astra2_x5_2_missing_frames_stop_the_slz_landing(stack, monkeypatch):
    hovering(stack)
    assert stack.orch.command("safe_land")["ok"]
    stack.run(1.0)
    assert stack.orch.active is not None and stack.orch.active.name == "slz_landing"
    no_frames(monkeypatch, stack, "unplugged")
    assert run_like_control_loop(stack, 2.0) == []
    assert stack.orch.active is None and stack.orch.supervisor == "HOLD"
    assert stack.orch.fault_reason == "PERCEPTION_FAULT"


@pytest.mark.parametrize("source", ["null_camera", "unplugged"])
def test_astra2_x5_2_missing_frames_do_not_stop_the_flow_return_leg(stack, monkeypatch, source):
    # Positive control: the optical-flow return leg needs no camera.
    gps_denied_until(stack, "RETURN")
    no_frames(monkeypatch, stack, source)
    assert run_like_control_loop(stack, 2.0, dt=0.1) == []
    assert stack.orch.active is stack.orch.gps_denied and stack.orch.gps_denied.state == "RETURN"


# Finding 2 (P1, X5-3): no console mode change cancels a safety RTL or LAND.


@pytest.mark.parametrize("mode", ["GUIDED", "LOITER", "ALT_HOLD", "POSHOLD", "BRAKE"])
def test_astra2_x5_3_console_mode_change_cannot_cancel_a_pending_safety_rtl(stack, mode):
    hold_outside_fence(stack)
    orch, sim = stack.orch, stack.sim
    mode_filter(stack, ignore=("RTL",))  # the autopilot never acts on RTL
    stack.run(0.5)
    assert safety_request(stack) == "RTL"
    result = orch.command("set_mode", mode=mode)
    assert result["ok"] is False and "safety RTL" in result["message"]
    stack.run(0.2)
    assert safety_request(stack) == "RTL" and sim.mode_name == "GUIDED"
    # The geofence RTL keeps its LAND fallback.
    assert stack.run(8.0, until=lambda: sim.mode_name == "LAND")
    assert events_of(stack, "SAFETY_MODE_FALLBACK")


def test_astra2_x5_3_console_loiter_over_http_cannot_cancel_a_pending_safety_rtl(stack, tmp_path):
    hold_outside_fence(stack)
    sim = stack.sim
    mode_filter(stack, ignore=("RTL",))
    stack.run(0.5)
    assert safety_request(stack) == "RTL"
    with authed_client(console_app(stack, tmp_path)) as client:
        response = client.post("/api/command/set_mode", json={"mode": "LOITER"}, headers={"Origin": LOCAL})
    assert response.status_code == 200 and response.json()["ok"] is False
    assert stack.run(8.0, until=lambda: sim.mode_name == "LAND")
    assert sim.mode_name == "LAND" and events_of(stack, "SAFETY_MODE_FALLBACK")


@pytest.mark.parametrize("mode", ["GUIDED", "LOITER"])
def test_astra2_x5_3_console_mode_change_cannot_cancel_a_pending_safety_land(stack, mode):
    hovering(stack)
    orch, sim = stack.orch, stack.sim
    assert orch.command("hold")["ok"]
    switches = mode_filter(stack, ignore=("LAND",))  # LAND frames lost for now
    sim.battery_voltage_override = 12.0
    assert stack.run(5.0, until=lambda: safety_request(stack) == "LAND")
    result = orch.command("set_mode", mode=mode)
    assert result["ok"] is False and "safety LAND" in result["message"]
    stack.run(1.0)
    assert safety_request(stack) == "LAND" and sim.mode_name == "GUIDED"
    switches["ignore"].clear()
    assert stack.run(3.0, until=lambda: sim.mode_name == "LAND")


@pytest.mark.parametrize("mode", ["GUIDED", "LOITER"])
def test_astra2_x5_3_console_mode_change_cannot_end_a_confirmed_safety_rtl(stack, mode):
    hold_outside_fence(stack)
    orch, sim = stack.orch, stack.sim
    assert stack.run(3.0, until=lambda: sim.mode_name == "RTL")
    stack.run(1.5)
    assert safety_request(stack) == ""  # reported: the follow-up ended, the RTL stays in force
    result = orch.command("set_mode", mode=mode)
    assert result["ok"] is False and "safety RTL" in result["message"]
    stack.run(2.0)
    assert sim.mode_name in ("RTL", "LAND")


def test_astra2_x5_3_the_transmitter_switch_still_cancels_a_safety_rtl(stack):
    # Positive control: the pilot outranks the envelope. A mode the vehicle
    # reports without a companion request is the pilot's, and it wins.
    hold_outside_fence(stack)
    orch, sim = stack.orch, stack.sim
    mode_filter(stack, ignore=("RTL",))
    stack.run(0.5)
    assert safety_request(stack) == "RTL"
    sim.set_mode_name("LOITER")
    stack.run(5.0)
    assert sim.mode_name == "LOITER" and orch.autonomy_state == "YIELDED_TO_PILOT"
    assert safety_request(stack) == "" and events_of(stack, "SAFETY_MODE_OVERRIDDEN")
    assert not events_of(stack, "SAFETY_MODE_FALLBACK")


# Finding 3 (P1, X5-3): a delayed RTL report never cancels the LAND that replaced it.


@pytest.mark.parametrize("escalation", ["operator_land", "rtl_fallback"])
def test_astra2_x5_3_delayed_rtl_report_keeps_the_escalated_land(stack, escalation):
    hold_outside_fence(stack)
    orch, sim = stack.orch, stack.sim
    ctl, release = delayed_rtl(stack)
    stack.run(0.5)
    assert safety_request(stack) == "RTL"
    if escalation == "operator_land":
        assert orch.command("set_mode", mode="LAND")["ok"]
        stack.run(0.3)
    else:
        assert stack.run(5.0, until=lambda: safety_request(stack) == "LAND")
        assert events_of(stack, "SAFETY_MODE_FALLBACK")
    assert safety_request(stack) == "LAND" and sim.mode_name == "GUIDED"
    # The RTL sent before LAND reaches the autopilot only now.
    release()
    assert stack.run(2.0, until=lambda: orch.state.mode == "RTL")
    stack.run(1.5)
    assert sim.mode_name == "RTL"
    assert not events_of(stack, "SAFETY_MODE_OVERRIDDEN"), "the late RTL was taken for the pilot"
    assert safety_request(stack) == "LAND", "the LAND retries stopped"
    ctl["drop_land"] = False
    assert stack.run(3.0, until=lambda: sim.mode_name == "LAND")
    stack.run(1.5)
    assert sim.mode_name == "LAND" and safety_request(stack) == ""


def test_astra2_x5_3_delayed_rtl_after_the_land_was_confirmed_is_not_the_pilot(stack):
    hold_outside_fence(stack)
    orch, sim = stack.orch, stack.sim
    ctl, release = delayed_rtl(stack)
    ctl["drop_land"] = False
    stack.run(0.5)
    assert safety_request(stack) == "RTL"
    assert orch.command("set_mode", mode="LAND")["ok"]
    assert stack.run(2.0, until=lambda: orch.state.mode == "LAND")
    stack.run(0.1)
    assert safety_request(stack) == ""  # LAND confirmed and latched
    # A reordered link delivers the RTL after the LAND.
    release()
    assert stack.run(2.0, until=lambda: orch.state.mode == "RTL")
    assert stack.run(3.0, until=lambda: sim.mode_name == "LAND"), "the late RTL ended the safety LAND"
    assert not events_of(stack, "SAFETY_MODE_OVERRIDDEN")


def test_astra2_x5_3_the_transmitter_still_cancels_an_escalated_land(stack):
    # Positive control: tolerating the earlier RTL is not a blanket. LOITER
    # was never requested by the companion, so it is the pilot's.
    hold_outside_fence(stack)
    orch, sim = stack.orch, stack.sim
    delayed_rtl(stack)
    stack.run(0.5)
    assert orch.command("set_mode", mode="LAND")["ok"]
    stack.run(0.3)
    assert safety_request(stack) == "LAND"
    sim.set_mode_name("LOITER")
    stack.run(3.0)
    assert sim.mode_name == "LOITER" and safety_request(stack) == ""
    assert events_of(stack, "SAFETY_MODE_OVERRIDDEN")


def test_astra2_x5_3_a_late_rtl_long_after_its_request_is_the_pilots(stack):
    # Positive control: a delayed command is bounded by the mode change grace.
    # An RTL reported long after the companion last sent one, while LAND is
    # in force, is the pilot's choice and ends the safety LAND.
    hold_outside_fence(stack)
    orch, sim = stack.orch, stack.sim
    ctl, _ = delayed_rtl(stack)
    ctl["drop_land"] = False
    stack.run(0.5)
    assert orch.command("set_mode", mode="LAND")["ok"]
    assert stack.run(2.0, until=lambda: orch.state.mode == "LAND")
    stack.run(MODE_CHANGE_GRACE_S + 1.0)
    sim.set_mode_name("RTL")
    stack.run(3.0)
    assert sim.mode_name == "RTL" and safety_request(stack) == ""


# Finding 4 (P1, X5-3): the loop failsafe commands before it records anything.


def test_astra2_x5_3_loop_failsafe_sends_its_mode_before_recording(stack, monkeypatch):
    hovering(stack)
    orch, sim = stack.orch, stack.sim
    assert orch.command("hold")["ok"]
    stack.run(0.5)
    mode_filter(stack, deny=("RTL",))  # the failsafe RTL is refused: LAND follows on a later failed tick
    journal = []
    real_set_mode = stack.client.set_mode
    real_event = orch.recorder.event

    def set_mode(name):
        journal.append(("mode", name))
        real_set_mode(name)

    def event(now, kind, message, data=None):
        journal.append(("record", kind))
        return real_event(now, kind, message, data)

    def broken_evaluate(*args, **kwargs):
        journal.append(("tick failed",))
        raise RuntimeError("envelope bug")

    monkeypatch.setattr(stack.client, "set_mode", set_mode)
    monkeypatch.setattr(orch.recorder, "event", event)
    monkeypatch.setattr(orch.safety, "evaluate", broken_evaluate)
    orch.pre_tick_hooks.append(lambda now: journal.append(("tick",)))
    errors = run_like_real_loop(stack, 8.0)
    assert errors and sim.mode_name == "LAND" and orch.supervisor == "FAULT"
    # What the loop did between each failed tick and the next tick: _on_loop_error.
    handlers, current = [], None
    for entry in journal:
        if entry == ("tick failed",):
            current = []
            handlers.append(current)
        elif entry == ("tick",):
            current = None
        elif current is not None:
            current.append(entry)
    commanded = [h for h in handlers if any(kind == "mode" for kind, *_ in h)]
    assert [name for h in commanded for kind, name in h if kind == "mode"][:2] == ["RTL", "LAND"]
    for handler in commanded:
        first_mode = next(i for i, (kind, *_) in enumerate(handler) if kind == "mode")
        assert not any(kind == "record" for kind, *_ in handler[:first_mode]), handler


def test_astra2_x5_3_stalled_recorder_cannot_delay_the_loop_failsafe(tmp_path, monkeypatch):
    stack = new_stack(tmp_path)
    hovering(stack)
    orch = stack.orch
    assert orch.command("hold")["ok"]
    stack.run(0.5)
    calls = recorded_set_mode(monkeypatch, stack)
    stall = threading.Event()
    real_event = orch.recorder.event

    def stalled_event(now, kind, message, data=None):
        if kind == "LOOP_ERROR" and (data or {}).get("consecutive", 0) >= 5:
            stall.wait(10.0)  # the SD card write hangs when the failsafe is due
        return real_event(now, kind, message, data)

    def advance(now):
        stack.t += 0.05
        stack.sim.advance_to(stack.t)

    def broken_evaluate(*args, **kwargs):
        raise RuntimeError("envelope bug")

    orch.pre_tick_hooks.append(advance)
    monkeypatch.setattr(orch.recorder, "event", stalled_event)
    monkeypatch.setattr(orch.safety, "evaluate", broken_evaluate)
    orch.start()
    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not {"RTL", "LAND"} & set(calls):
            time.sleep(0.02)
        sent_while_stalled = list(calls)
    finally:
        stall.set()
        orch.stop()
    assert {"RTL", "LAND"} & set(sent_while_stalled), "the stalled recorder held up the failsafe mode command"


# Finding 5 (P1, X5-4 and X5-3): takeoff and every other console command respect
# a safety RTL or LAND and an invalid or stale position.


@pytest.mark.parametrize("mode", ["RTL", "LAND"])
def test_astra2_x5_3_guided_takeoff_is_refused_during_a_safety_mode(stack, mode):
    low_hover_with_safety_mode(stack, mode)
    orch, sim = stack.orch, stack.sim
    tap = WireTap(stack)
    result = orch.command("guided_takeoff", alt_m=8.0)
    assert result["ok"] is False and ("safety %s" % mode) in result["message"]
    highest = []
    stack.run(2.0, until=lambda: highest.append(sim.altitude_m) is not None)
    assert tap.command_longs(mavlink2.MAV_CMD_NAV_TAKEOFF) == []
    assert max(highest) < 1.2, "the vehicle climbed away from the safety %s" % mode


@pytest.mark.parametrize("fault", ["missing", "nonfinite"])
def test_astra2_x5_4_guided_takeoff_is_refused_without_a_valid_position(stack, monkeypatch, fault):
    armed_on_ground(stack)
    orch, sim = stack.orch, stack.sim
    stop_position_stream(monkeypatch, stack, fault)
    stack.run(3.0)  # past the 2 s position timeout, the heartbeat goes on
    assert orch.state.heartbeat_age(stack.t) < 1.5 and orch.state.armed
    tap = WireTap(stack)
    result = orch.command("guided_takeoff", alt_m=8.0)
    assert result["ok"] is False and "POSITION_INVALID" in result["message"]
    stack.run(3.0)
    assert tap.command_longs(mavlink2.MAV_CMD_NAV_TAKEOFF) == []
    assert sim.altitude_m < 0.2


def test_astra2_x5_3_no_console_command_bypasses_a_pending_safety_rtl(stack):
    hold_outside_fence(stack)
    orch, sim = stack.orch, stack.sim
    mode_filter(stack, ignore=("RTL",))
    stack.run(0.5)
    assert safety_request(stack) == "RTL"
    lat, lon = latlon(stack, 5.0, 5.0)
    commands = [
        ("goto", {"lat": lat, "lon": lon, "alt_m": 8.0}),
        ("orbit", {}),
        ("safe_land", {}),
        ("gps_kill", {}),
        ("gps_restore", {}),
        ("mission_start", {}),
        ("guided_takeoff", {"alt_m": 8.0}),
        ("takeoff", {}),
        ("arm", {}),
        ("hold", {}),
        ("engage", {}),
    ] + [("set_mode", {"mode": mode}) for mode in ("GUIDED", "LOITER", "ALT_HOLD", "POSHOLD", "BRAKE")]
    tap = WireTap(stack)
    accepted = []
    for name, params in commands:
        mark = tap.mark()
        result = orch.command(name, **params)
        if result.get("ok") or tap.commands(mark):
            accepted.append((name, params, result.get("message")))
    assert accepted == [], "accepted during a safety RTL: %s" % accepted
    assert orch.active is None
    stack.run(0.2)
    assert safety_request(stack) == "RTL"
    assert stack.run(8.0, until=lambda: sim.mode_name == "LAND")


def test_astra2_x5_4_no_console_command_arms_or_flies_without_a_valid_position(stack, monkeypatch):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    restore = stop_position_stream(monkeypatch, stack, "missing")
    stack.run(3.0)
    tap = WireTap(stack)
    # Disarmed on the ground: ARM is refused.
    result = orch.command("arm")
    assert result["ok"] is False and "POSITION_INVALID" in result["message"]
    stack.run(1.0)
    assert not sim.armed and tap.command_longs(mavlink2.MAV_CMD_COMPONENT_ARM_DISARM) == []
    # Armed by hand (the transmitter): no manoeuvre starts on the stale position.
    sim.armed = True
    stack.run(1.0)
    lat, lon = latlon(stack, 5.0, 5.0)
    for name, params in [("goto", {"lat": lat, "lon": lon, "alt_m": 6.0}), ("orbit", {}), ("safe_land", {}), ("gps_kill", {})]:
        result = orch.command(name, **params)
        assert result["ok"] is False and "position" in result["message"], (name, result)
    assert orch.active is None
    # The simulation takeoff waits for a valid position before it climbs.
    assert orch.command("takeoff", alt_m=5.0)["ok"]
    stack.run(5.0)
    assert sim.altitude_m < 0.2 and tap.command_longs(mavlink2.MAV_CMD_NAV_TAKEOFF) == []
    # Positive control: once the position is back, the waiting takeoff goes on.
    restore()
    assert stack.run(30.0, dt=0.1, until=lambda: sim.altitude_m > 4.5)


# Third Astra review (of 28fba24) -------------------------------------------------


def timed_set_mode(monkeypatch, stack):
    """Record (time, mode) for every mode the companion requests, and still send it."""
    sends = []
    real = stack.client.set_mode

    def set_mode(name):
        sends.append((stack.t, name))
        real(name)

    monkeypatch.setattr(stack.client, "set_mode", set_mode)
    return sends


def auto_mission_outside_fence(stack):
    """An AUTO mission under supervision, then the vehicle is 80 m out (the geofence trips)."""
    start_mission(stack)
    assert stack.run(20.0, dt=0.1, until=lambda: stack.sim.altitude_m > 6.0)
    assert stack.sim.mode_name == "AUTO" and stack.orch.supervisor == "MISSION"
    stack.sim.north, stack.sim.east = 80.0, 0.0


# Finding 1 (P1, X5-3): a delayed RTL right after the LAND fallback was confirmed
# is the companion's own command, even when the RTL itself was sent more than
# MODE_CHANGE_GRACE_S earlier.


def test_astra3_x5_3_delayed_rtl_soon_after_a_confirmed_land_fallback_keeps_the_land(stack, monkeypatch):
    hold_outside_fence(stack)
    orch, sim = stack.orch, stack.sim
    sends = timed_set_mode(monkeypatch, stack)
    ctl, release = delayed_rtl(stack)
    stack.run(0.5)
    assert safety_request(stack) == "RTL"
    # RTL is never reported: the automatic fallback escalates to LAND.
    assert stack.run(5.0, until=lambda: safety_request(stack) == "LAND")
    assert events_of(stack, "SAFETY_MODE_FALLBACK")
    last_rtl = max(t for t, name in sends if name == "RTL")
    # LAND gets through and is confirmed (latched) about 1.1 s after the last RTL send.
    stack.run(0.6)
    ctl["drop_land"] = False
    assert stack.run(2.0, until=lambda: orch.state.mode == "LAND")
    land_confirmed = stack.t
    stack.run(0.1)
    assert safety_request(stack) == "" and orch._safety_mode_in_force() == "LAND"
    assert 0.5 < land_confirmed - last_rtl < MODE_CHANGE_GRACE_S
    # The held RTL arrives 3.2 s after LAND was confirmed: more than
    # MODE_CHANGE_GRACE_S after the RTL was sent, within it of the confirmation.
    stack.run(land_confirmed + 3.15 - stack.t)
    release()
    assert stack.run(1.0, until=lambda: orch.state.mode == "RTL")
    assert stack.t - last_rtl > MODE_CHANGE_GRACE_S
    assert stack.t - land_confirmed < MODE_CHANGE_GRACE_S
    assert stack.run(3.0, until=lambda: sim.mode_name == "LAND"), "the delayed RTL ended the confirmed safety LAND"
    stack.run(1.0)
    assert sim.mode_name == "LAND" and orch._safety_mode_in_force() == "LAND"
    assert not events_of(stack, "SAFETY_MODE_OVERRIDDEN")


# Finding 2 (P1, X5-3): the mode the vehicle was in before the safety request is
# tolerated only until the vehicle leaves it. Back in it afterwards, it is the pilot.


def test_astra3_x5_3_pilot_back_to_auto_after_the_vehicle_left_it_cancels_the_land_retries(stack):
    auto_mission_outside_fence(stack)
    orch, sim = stack.orch, stack.sim
    ctl, release = delayed_rtl(stack)
    assert stack.run(1.0, until=lambda: safety_request(stack) == "RTL")
    assert events_of(stack, "SAFETY_RTL") and sim.mode_name == "AUTO"
    assert stack.run(5.0, until=lambda: safety_request(stack) == "LAND")
    assert events_of(stack, "SAFETY_MODE_FALLBACK") and sim.mode_name == "AUTO"
    # The delayed RTL takes the vehicle out of AUTO; LAND frames stay lost for 5 s.
    release()
    assert stack.run(2.0, until=lambda: orch.state.mode == "RTL")
    stack.run(5.0)
    assert sim.mode_name == "RTL" and safety_request(stack) == "LAND"
    # The pilot flips the transmitter back to AUTO, and LAND delivery returns.
    sim.set_mode_name("AUTO")
    ctl["drop_land"] = False
    stack.run(5.0)
    assert sim.mode_name == "AUTO", "LAND was forced over the pilot's AUTO"
    assert safety_request(stack) == "" and orch._safety_mode_in_force() == ""
    assert events_of(stack, "SAFETY_MODE_OVERRIDDEN")


# Finding 3 (P1, X5-4): disarm needs a valid, fresh position.


def test_astra3_x5_4_stale_position_cannot_disarm_an_airborne_vehicle(stack, monkeypatch):
    armed_on_ground(stack)
    orch, sim = stack.orch, stack.sim
    assert orch.command("guided_takeoff", alt_m=8.0)["ok"]
    stop_position_stream(monkeypatch, stack, "missing")
    stack.run(6.0)
    assert sim.altitude_m > 5.0, "the bench vehicle did not climb"
    assert orch.state.alt_rel_home_m <= 0.5 and orch.state.heartbeat_age(stack.t) < 1.5
    tap = WireTap(stack)
    result = orch.command("disarm")
    assert result["ok"] is False and "POSITION_INVALID" in result["message"], result
    stack.run(1.0)
    assert sim.armed and tap.command_longs(mavlink2.MAV_CMD_COMPONENT_ARM_DISARM) == []


def test_astra3_x5_4_disarm_on_the_ground_with_a_fresh_position_still_works(stack):
    # Positive control: the position check does not block an ordinary disarm.
    armed_on_ground(stack)
    assert stack.orch.command("disarm")["ok"]
    stack.run(1.0)
    assert not stack.sim.armed
    assert stack.orch.command("disarm")["message"] == "already disarmed"
