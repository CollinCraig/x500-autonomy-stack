"""A HOLD entered while the position is invalid is sent once it is valid again (X5-2)."""

from __future__ import annotations

from gcs_helpers import fast_stack, latlon
from helpers import events_of
from x500_companion.sim.loopback import mavlink2


def flying_to(stack, north: float) -> None:
    stack.airborne(0.0, 0.0, 10.0)
    lat, lon = latlon(stack, north, 0.0)
    assert stack.orch.command("goto", lat=lat, lon=lon, alt_m=10.0)["ok"]
    stack.run(3.0)


def position_stream(stack):
    """A switch for the vehicle's LOCAL_POSITION_NED reports."""
    gate = {"on": True}
    original = stack.sim._send_message

    def send(mid):
        if gate["on"] or mid != mavlink2.MAVLINK_MSG_ID_LOCAL_POSITION_NED:
            original(mid)

    stack.sim._send_message = send
    return gate


def assert_stopped(stack) -> None:
    stack.run(3.0)
    north = stack.sim.north
    stack.run(6.0)
    assert stack.orch.supervisor == "HOLD"
    assert abs(stack.sim.north - north) < 0.5 and stack.sim.north < 35.0


def test_safety_hold_reaches_the_vehicle_after_a_short_position_loss(tmp_path):
    stack = fast_stack(tmp_path / "session")
    flying_to(stack, 40.0)
    gate = position_stream(stack)
    gate["on"] = False
    stack.run(3.0)
    assert stack.orch.supervisor == "HOLD"
    stack.client.setpoint_log.clear()
    stack.run(1.0)
    # No target is sent on an untrusted position, only a stop, which needs none.
    sent = list(stack.client.setpoint_log)
    assert sent and all(sp.kind == "velocity" and (sp.vn, sp.ve, sp.vd) == (0.0, 0.0, 0.0) for sp in sent)
    gate["on"] = True
    assert_stopped(stack)


def test_operator_hold_during_a_position_loss_is_pending_and_then_sent(tmp_path):
    stack = fast_stack(tmp_path / "session")
    flying_to(stack, 40.0)
    gate = position_stream(stack)
    gate["on"] = False
    stack.run(2.5)
    result = stack.orch.command("hold")
    assert result["ok"] and "pending" in result["message"]
    stack.run(1.5)
    gate["on"] = True
    assert_stopped(stack)
    assert len(events_of(stack, "HOLD_SENT")) == 1
    # Once sent, the hold goes quiet again.
    sent = stack.client.setpoints_sent
    stack.run(2.0)
    assert stack.client.setpoints_sent == sent
