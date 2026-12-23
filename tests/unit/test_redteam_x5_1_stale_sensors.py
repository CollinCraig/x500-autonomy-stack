"""A rangefinder, flow or EKF stream that stops must not be trusted for ever (X5-1)."""

from __future__ import annotations

import pytest

from helpers import events_of, make_state, new_stack
from x500_companion.sim.loopback import mavlink2


def drop(stack, *message_ids) -> None:
    """The vehicle stops sending these messages. The heartbeat goes on."""
    original = stack.sim._send_message
    stack.sim._send_message = lambda mid: None if mid in message_ids else original(mid)


def test_stale_reports_are_marked_by_age():
    state = make_state(now=100.0, flow_t=100.0)
    state.age_sensors(101.0, 1.5)
    assert state.range_valid and not state.flow_stale and not state.ekf_stale
    state.age_sensors(102.0, 1.5)
    assert not state.range_valid and state.flow_stale and state.ekf_stale
    assert state.agl_m == pytest.approx(state.alt_rel_home_m)


def test_safe_land_holds_when_the_rangefinder_stops_in_the_descent_and_land_finishes(tmp_path):
    stack = new_stack(tmp_path)
    stack.airborne(0.0, -10.0, 6.0)
    orch = stack.orch
    assert orch.command("safe_land")["ok"]
    assert stack.run(40.0, dt=0.1, until=lambda: orch.autonomy_state == "DESCEND")
    drop(stack, mavlink2.MAVLINK_MSG_ID_DISTANCE_SENSOR)
    lost_at_m = stack.sim.altitude_m
    assert stack.run(1.6, dt=0.1, until=lambda: orch.autonomy_state == "HOLD"), orch.autonomy_state
    stack.run(5.0, dt=0.1)
    # At most 1.5 s of descent at 0.5 m/s, plus the stopping distance.
    assert stack.sim.altitude_m > lost_at_m - 1.0 and stack.sim.armed
    assert "rangefinder lost" in events_of(stack, "SLZ_FAILED")[-1]["message"]
    assert not events_of(stack, "TOUCHDOWN_HANDOFF")
    assert orch.command("set_mode", mode="LAND")["ok"]
    assert stack.run(40.0, dt=0.1, until=lambda: not stack.sim.armed), stack.sim.mode_name


def test_safe_land_holds_at_once_when_the_range_leaves_its_envelope_near_touchdown(tmp_path):
    stack = new_stack(tmp_path)
    stack.airborne(0.0, -10.0, 6.0)
    orch = stack.orch
    assert orch.command("safe_land")["ok"]
    assert stack.run(60.0, dt=0.05, until=lambda: orch.autonomy_state == "DESCEND" and orch.height_m <= 1.45)
    assert 1.35 < orch.height_m and orch.state.range_valid
    # Reports keep arriving, so nothing is stale, but 13 m is past the 12 m limit.
    stack.sim._range = lambda: 13.0
    assert stack.run(0.5, dt=0.05, until=lambda: not orch.state.range_valid)
    assert orch.state.range_m == pytest.approx(13.0) and not orch.state.range_stale
    assert stack.run(0.1, dt=0.05, until=lambda: orch.autonomy_state == "HOLD"), orch.autonomy_state
    stack.run(5.0, dt=0.05)
    assert orch.autonomy_state == "HOLD" and stack.sim.armed and stack.sim.altitude_m > 1.0
    assert "rangefinder lost" in events_of(stack, "SLZ_FAILED")[-1]["message"]
    assert not events_of(stack, "TOUCHDOWN_HANDOFF")
    assert orch.command("set_mode", mode="LAND")["ok"]
    assert stack.run(40.0, dt=0.1, until=lambda: not stack.sim.armed), stack.sim.mode_name


@pytest.mark.parametrize(
    "message_id, reason",
    [
        (mavlink2.MAVLINK_MSG_ID_DISTANCE_SENSOR, "RANGE_OUT_OF_ENVELOPE"),
        (mavlink2.MAVLINK_MSG_ID_OPTICAL_FLOW, "FLOW_STALE"),
        (mavlink2.MAVLINK_MSG_ID_EKF_STATUS_REPORT, "EKF_STALE"),
    ],
)
def test_gps_denied_return_holds_when_a_navigation_stream_stops(tmp_path, message_id, reason):
    stack = new_stack(tmp_path)
    stack.airborne(25.0, 0.0, 4.5)
    orch = stack.orch
    assert orch.command("gps_kill")["ok"]
    assert stack.run(30.0, dt=0.1, until=lambda: orch.autonomy_state == "RETURN")
    drop(stack, message_id)
    assert stack.run(5.0, dt=0.1, until=lambda: orch.autonomy_state == "DEGRADED_HOLD"), orch.autonomy_state
    assert reason in events_of(stack, "DEGRADED_FLOW")[-1]["data"]["reasons"]
