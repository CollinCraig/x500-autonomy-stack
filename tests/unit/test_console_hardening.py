"""Console requests and telemetry that used to break an answer or the sign-in."""

import json
import math
from concurrent.futures import ThreadPoolExecutor
from concurrent.futures import TimeoutError as FutureTimeout  # its own class on Python 3.10

import pytest

from gcs_helpers import fast_stack
from helpers import console_client
from x500_companion.console.options import ConsoleOptions
from x500_companion.console.security import COOKIE_NAME, TokenError, check_token
from x500_companion.console.server import CommandError, create_app, validate_command
from x500_companion.sim.loopback import mavlink2


@pytest.fixture()
def stack(tmp_path):
    sim_stack = fast_stack(tmp_path / "session")
    yield sim_stack
    sim_stack.orch.recorder.close()


def messages_within(socket, count, wanted=lambda text: True, timeout_s=10.0):
    """The next count wanted messages, as text. Fails, never hangs, when one does not come."""
    messages = []

    def receive():
        while len(messages) < count:
            text = socket.receive_text()
            if wanted(text):
                messages.append(text)

    pool = ThreadPoolExecutor(1)
    try:
        pool.submit(receive).result(timeout_s)
    except FutureTimeout:
        socket.close()  # ends the pending receive, and with it the thread
        pytest.fail("only %d of %d messages within %.0f s" % (len(messages), count, timeout_s))
    finally:
        pool.shutdown(wait=False)
    return messages


def answers_within(socket, count):
    """The next count messages other than state."""
    return [json.loads(text) for text in messages_within(socket, count, lambda text: json.loads(text)["type"] != "state")]


def test_an_integer_beyond_the_float_range_is_refused_with_a_message(stack):
    with pytest.raises(CommandError, match="finite"):
        validate_command("goto", {"lat": 10**400, "lon": 8.0})
    stack.airborne(0.0, 0.0, 8.0)
    with console_client(create_app(stack.orch)) as client, client.websocket_connect("/ws") as socket:
        socket.send_text('{"id": 1, "cmd": "orbit", "params": {"radius_m": 1%s}}' % ("0" * 400))
        socket.send_text("[" * 100_000)
        socket.send_text(json.dumps({"type": "ping", "id": 9}))
        answers = answers_within(socket, 3)
    assert sorted(a["type"] for a in answers) == ["ack", "ack", "pong"]
    assert all(not a["result"]["ok"] for a in answers if a["type"] == "ack")


def test_a_nan_in_the_telemetry_does_not_blank_the_console(stack):
    stack.airborne(0.0, 0.0, 8.0)
    stack.sim._intervals.pop(mavlink2.MAVLINK_MSG_ID_EKF_STATUS_REPORT)
    stack.run(0.1)
    stack.orch.state.ekf_vel_var = math.nan
    stack.run(0.2)

    def strict(text):
        return json.loads(text, parse_constant=lambda name: pytest.fail("%s is not JSON" % name))

    with console_client(create_app(stack.orch)) as client:
        response = client.get("/api/state")
        assert response.status_code == 200 and strict(response.text)["vehicle"]["mode"] == "GUIDED"
        with client.websocket_connect("/ws") as socket:
            first = messages_within(socket, 1)[0]
            assert strict(first)["data"]["vehicle"]["mode"] == "GUIDED"


@pytest.mark.parametrize("foreign", ['prefs={"a":[1,2]}', "bad[name]=1", "novalue"])
def test_cookies_of_other_services_do_not_sign_the_console_out(stack, foreign):
    app = create_app(stack.orch, options=ConsoleOptions(token="regression-token-0123456789abcdef"))
    with console_client(app) as client:
        del client.headers["Authorization"]
        cookie = "%s; %s=%s" % (foreign, COOKIE_NAME, app.state.console_security.token)
        assert client.get("/api/health", headers={"Cookie": cookie}).status_code == 200
        assert client.get("/api/health", headers={"Cookie": foreign}).status_code == 401


def test_a_token_that_a_header_cannot_carry_is_refused_at_start_up():
    with pytest.raises(TokenError, match="ASCII"):
        check_token("p\u00e4ssword-with-an-umlaut")
