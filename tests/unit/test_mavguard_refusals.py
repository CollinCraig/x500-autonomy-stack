"""Commands mavguard-rs refuses are reported as refusals, never as a green success.

Two layers are covered against the stepped bench vehicle:

- with ``--mavguard-config`` (StackConfig.guard) the console refuses up front,
  with the guard's own reason code, and sends nothing;
- without it, the console checks the COMMAND_ACK. The bench vehicle is made to
  answer like mavguard-rs does for a refused command (COMMAND_ACK DENIED, sent
  on behalf of the autopilot), and ARM and START MISSION come back ok false.
"""

import pytest

from gcs_helpers import WireTap, box_mission, fast_stack, ground_ready
from helpers import console_client
from x500_companion.cli import build_parser, stack_config
from x500_companion.console.options import ConsoleOptions
from x500_companion.console.server import create_app
from x500_companion.guard_policy import GuardPolicy, GuardPolicyError, load_policy, policy_from_toml
from x500_companion.sim.loopback import mavlink2

# The [commands] table of mavguard-rs config/x500_v2.toml (commit de9c6a5).
MAVGUARD_X500_V2 = """
[supervisor]
vehicle_sysid = 1

[commands]
allow = [
    "COMPONENT_ARM_DISARM",
    "NAV_TAKEOFF",
    "NAV_LAND",
    "NAV_RETURN_TO_LAUNCH",
    "DO_SET_MODE",
    "CONDITION_YAW",
    "REQUEST_MESSAGE",
    "SET_MESSAGE_INTERVAL",
]
allowed_modes = [5, 6, 9, 17]
allow_arm = false
allow_param_set = false
param_allowlist = []
passthrough_msg_ids = [4, 20, 21, 40, 43, 47, 51, 111]

[watchdog]
"""

ARM = mavlink2.MAV_CMD_COMPONENT_ARM_DISARM
MISSION_START = mavlink2.MAV_CMD_MISSION_START
SET_MODE = mavlink2.MAV_CMD_DO_SET_MODE
AUTO = 3


@pytest.fixture()
def options(tmp_path):
    return ConsoleOptions(tile_cache_dir=tmp_path / "tiles", sessions_root=tmp_path / "sessions")


@pytest.fixture()
def guarded(tmp_path):
    sim_stack = fast_stack(tmp_path / "sessions" / "guarded", guard=policy_from_toml(MAVGUARD_X500_V2))
    yield sim_stack
    sim_stack.orch.recorder.close()


@pytest.fixture()
def guarded_client(guarded, options):
    with console_client(create_app(guarded.orch, options=options)) as test_client:
        yield test_client


@pytest.fixture()
def stack(tmp_path):
    sim_stack = fast_stack(tmp_path / "sessions" / "acks")
    yield sim_stack
    sim_stack.orch.recorder.close()


@pytest.fixture()
def client(stack, options):
    with console_client(create_app(stack.orch, options=options)) as test_client:
        yield test_client


def answer_like_mavguard(stack, refuse, result=mavlink2.MAV_RESULT_DENIED):
    """Make the bench vehicle refuse some COMMAND_LONGs the way mavguard-rs does.

    refuse(msg) -> True means the command never reaches the autopilot and is
    answered with COMMAND_ACK result (DENIED by default), or not at all when
    result is None. Returns the list of refused commands.
    """
    sim = stack.sim
    original = sim._rx_command_long
    refused = []

    def guarded_rx(msg):
        if refuse(msg):
            refused.append(int(msg.command))
            if result is not None:
                sim._ack(int(msg.command), result)
            return
        original(msg)

    sim._rx_command_long = guarded_rx
    return refused


def is_arm(msg):
    return int(msg.command) == ARM and msg.param1 >= 0.5


def is_mission_start_or_auto(msg):
    command = int(msg.command)
    return command == MISSION_START or (command == SET_MODE and int(msg.param2) == AUTO)


def assert_blocked(result, code):
    assert result["ok"] is False, result
    assert result["code"] == code, result
    assert result["blocked_by"] == "mavguard-rs", result
    assert "mavguard-rs" in result["message"]


# The policy file ----------------------------------------------------------


def test_policy_reads_the_mavguard_commands_table():
    policy = policy_from_toml(MAVGUARD_X500_V2, "x500_v2.toml")
    assert policy.allow_arm is False and policy.allow_param_set is False
    assert policy.allowed_modes == (5, 6, 9, 17)
    assert "DO_SET_MODE" in policy.allowed_commands and policy.param_allowlist == ()
    described = policy.to_dict()
    assert described["allowed_modes"] == ["LOITER", "RTL", "LAND", "BRAKE"]
    assert described["mission_start"] is False and described["mission_write"] is False
    assert "source" not in described


@pytest.mark.parametrize(
    "text, fragment",
    [
        ("not toml [", "not valid TOML"),
        ("[supervisor]\nvehicle_sysid = 1\n", "no [commands] table"),
        ("[commands]\nallow_arm = 'no'\n", "allow_arm must be true or false"),
        ("[commands]\nallowed_modes = ['GUIDED']\n", "allowed_modes"),
        ("[commands]\nallow = [400]\n", "allow must be a list of names"),
    ],
)
def test_policy_refuses_a_broken_file(text, fragment):
    with pytest.raises(GuardPolicyError) as caught:
        policy_from_toml(text)
    assert fragment in str(caught.value)


def test_cli_loads_the_guard_policy(tmp_path):
    path = tmp_path / "x500_v2.toml"
    path.write_text(MAVGUARD_X500_V2, encoding="utf-8")
    config = stack_config(build_parser().parse_args(["--demo-sim", "--mavguard-config", str(path)]))
    assert config.guard == load_policy(path)
    assert stack_config(build_parser().parse_args(["--demo-sim"])).guard is None
    with pytest.raises(SystemExit) as caught:
        stack_config(build_parser().parse_args(["--demo-sim", "--mavguard-config", str(tmp_path / "missing.toml")]))
    assert "mavguard config error" in str(caught.value)


def test_a_policy_that_allows_arming_lets_arm_through():
    assert GuardPolicy(allow_arm=True).refuse_arm() is None
    assert GuardPolicy(allow_arm=True, allowed_commands=("DO_SET_MODE",)).refuse_arm()["code"] == "command_not_allowlisted"
    assert GuardPolicy().refuse_mode("RTL") is None
    assert GuardPolicy(allow_param_set=True, param_allowlist=("WPNAV_SPEED",)).refuse_param_write("WPNAV_SPEED") is None
    blocked = GuardPolicy(allow_param_set=True, param_allowlist=("WPNAV_SPEED",)).refuse_param_write("FENCE_ENABLE")
    assert blocked["code"] == "param_not_allowlisted"


# Up front, with --mavguard-config ----------------------------------------


def test_arm_is_refused_up_front_and_nothing_is_sent(guarded, guarded_client):
    ground_ready(guarded)
    tap = WireTap(guarded)
    response = guarded_client.post("/api/command/arm")
    assert response.status_code == 200
    body = response.json()
    assert_blocked(body, "arm_not_allowed")
    assert "RC switch" in body["message"]
    guarded.run(0.5)
    assert tap.command_longs(ARM) == [] and not guarded.sim.armed
    # The direct call and the event log say the same.
    assert_blocked(guarded.orch.command("arm"), "arm_not_allowed")
    log = [line["text"] for line in guarded.orch.console_log]
    assert any("arm: ARM blocked by mavguard-rs" in text for text in log)


def test_mission_start_is_refused_up_front(guarded, guarded_client):
    ground_ready(guarded)
    tap = WireTap(guarded)
    body = guarded_client.post("/api/mission/start").json()
    assert_blocked(body, "dangerous_command_blocked")
    assert "START MISSION" in body["message"]
    guarded.run(2.0)
    assert tap.command_longs(MISSION_START) == []
    assert guarded.orch.supervisor != "MISSION" and guarded.sim.mode_name == "GUIDED"


def test_mode_changes_follow_the_guard_mode_list(guarded, guarded_client):
    ground_ready(guarded)
    tap = WireTap(guarded)
    refused = guarded_client.post("/api/command/set_mode", json={"mode": "GUIDED"}).json()
    assert_blocked(refused, "mode_not_allowed")
    assert "LOITER, RTL, LAND, BRAKE" in refused["message"]
    assert tap.command_longs(SET_MODE) == []
    allowed = guarded_client.post("/api/command/set_mode", json={"mode": "LOITER"}).json()
    assert allowed["ok"] is True and allowed["ack"] == "ACCEPTED"


def test_mission_writes_are_refused_with_403(guarded, guarded_client):
    ground_ready(guarded)
    tap = WireTap(guarded)
    items = [item.to_dict() for item in box_mission(guarded)]
    for path, body in (
        ("/api/mission/upload", {"items": items}),
        ("/api/mission/clear", None),
        ("/api/mission/current", {"seq": 1}),
    ):
        response = guarded_client.post(path, json=body)
        assert response.status_code == 403, path
        assert_blocked(response.json(), "message_not_allowed")
    guarded.run(0.5)
    kinds = {msg.get_type() for msg in tap.messages()}
    assert not kinds & {"MISSION_COUNT", "MISSION_CLEAR_ALL", "MISSION_SET_CURRENT", "MISSION_ITEM_INT"}


def test_parameter_writes_are_refused_with_403(guarded, guarded_client):
    ground_ready(guarded)
    tap = WireTap(guarded)
    for response in (
        guarded_client.post("/api/params/set", json={"name": "WPNAV_SPEED", "value": 500}),
        guarded_client.put("/api/params/WPNAV_SPEED", json={"value": 500}),
    ):
        assert response.status_code == 403
        assert_blocked(response.json(), "param_set_disabled")
    guarded.run(0.5)
    assert tap.of("PARAM_SET") == []


def test_health_describes_the_guard(guarded_client, client):
    described = guarded_client.get("/api/health").json()["guard"]
    assert described["guard"] == "mavguard-rs" and described["allow_arm"] is False
    assert client.get("/api/health").json()["guard"] is None


# COMMAND_ACK, without --mavguard-config ----------------------------------


def test_arm_denied_by_the_link_is_not_reported_as_success(stack, client):
    ground_ready(stack)
    refused = answer_like_mavguard(stack, is_arm)
    body = client.post("/api/command/arm").json()
    assert body["ok"] is False, body
    assert body["code"] == "COMMAND_DENIED" and body["ack"] == "DENIED"
    assert "COMMAND_ACK DENIED" in body["message"] and "RC switch" in body["message"]
    assert refused == [ARM]
    stack.run(0.5)
    assert not stack.sim.armed and not stack.orch.state.armed


def test_arm_denied_over_the_websocket_too(stack, client):
    import json

    ground_ready(stack)
    answer_like_mavguard(stack, is_arm)
    with client.websocket_connect("/ws") as socket:
        socket.send_text(json.dumps({"id": "arm", "cmd": "arm"}))
        for _ in range(60):
            message = json.loads(socket.receive_text())
            if message["type"] == "ack":
                break
        assert message["id"] == "arm"
        assert message["result"]["ok"] is False and message["result"]["code"] == "COMMAND_DENIED"


def test_failed_arming_check_and_missing_ack_are_refusals(stack):
    ground_ready(stack)
    answer_like_mavguard(stack, is_arm, result=mavlink2.MAV_RESULT_FAILED)
    failed = stack.orch.submit("arm")
    assert failed["ok"] is False and failed["code"] == "COMMAND_FAILED" and failed["ack"] == "FAILED"

    stack.sim._rx_command_long = type(stack.sim)._rx_command_long.__get__(stack.sim)
    answer_like_mavguard(stack, is_arm, result=None)
    silent = stack.orch.submit("arm")
    assert silent["ok"] is False and silent["code"] == "NO_ACK" and silent["ack"] is None
    assert "no COMMAND_ACK" in silent["message"]
    assert not stack.sim.armed


def test_accepted_arm_is_reported_once_the_autopilot_accepts(stack):
    ground_ready(stack)
    result = stack.orch.submit("arm")
    assert result == {"ok": True, "code": "OK", "ack": "ACCEPTED", "message": "ARM accepted by the autopilot"}
    stack.run(0.5)
    assert stack.orch.state.armed


def test_mission_start_denied_by_the_link_stops_and_reports(stack, client):
    orch = stack.orch
    ground_ready(stack)
    assert orch.mission_upload(box_mission(stack))["ok"]
    assert orch.submit("arm")["ok"]
    stack.run(0.5)
    refused = answer_like_mavguard(stack, is_mission_start_or_auto)
    tap = WireTap(stack)
    body = client.post("/api/mission/start").json()
    assert body["ok"] is False, body
    assert body["code"] == "COMMAND_DENIED" and body["ack"] == "DENIED"
    assert body["message"].startswith("START MISSION refused") and "COMMAND_ACK DENIED" in body["message"]
    # One denied start, no retries and no fallback to an AUTO mode request.
    stack.run(MISSION_GRACE_AND_MARGIN_S)
    assert refused == [MISSION_START]
    assert len(tap.command_longs(MISSION_START)) == 1
    assert [m for m in tap.command_longs(SET_MODE) if int(m.param2) == AUTO] == []
    assert orch.supervisor == "IDLE" and orch.snapshot()["mission"]["active"] is False
    assert stack.sim.mode_name == "GUIDED"
    kinds = [event["kind"] for event in orch.recorder.events]
    assert "MISSION_REJECTED" in kinds and "MISSION_ACTIVE" not in kinds


MISSION_GRACE_AND_MARGIN_S = 8.0


def test_a_waiting_command_does_not_hold_up_hold_on_the_same_socket(stack, client, monkeypatch):
    """ARM waits for its COMMAND_ACK. A HOLD sent meanwhile is answered first."""
    import json
    import threading

    flying_stack = stack
    flying_stack.airborne(0.0, 0.0, 6.0)
    release = threading.Event()
    original = flying_stack.orch.submit

    def submit(name, **params):
        if name == "arm":
            assert release.wait(10.0), "the test never released ARM"
            return {"ok": False, "code": "COMMAND_DENIED", "message": "ARM refused"}
        return original(name, **params)

    monkeypatch.setattr(flying_stack.orch, "submit", submit)

    def next_ack(socket):
        for _ in range(200):
            message = json.loads(socket.receive_text())
            if message["type"] == "ack":
                return message
        raise AssertionError("no ack")

    with client.websocket_connect("/ws") as socket:
        socket.send_text(json.dumps({"id": "arm", "cmd": "arm"}))
        socket.send_text(json.dumps({"id": "hold", "cmd": "hold"}))
        first = next_ack(socket)
        assert first["id"] == "hold" and first["result"]["ok"] is True, first
        release.set()
        second = next_ack(socket)
        assert second["id"] == "arm" and second["result"]["ok"] is False
        # Malformed messages and pings are still answered in place.
        socket.send_text("not json")
        assert next_ack(socket)["result"]["ok"] is False
        socket.send_text(json.dumps({"type": "ping", "id": 7}))
        for _ in range(200):
            message = json.loads(socket.receive_text())
            if message["type"] == "pong":
                assert message["id"] == 7
                break
        else:
            raise AssertionError("no pong")
