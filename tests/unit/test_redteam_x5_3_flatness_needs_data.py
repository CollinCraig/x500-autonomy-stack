"""A pad is not verified flat without rangefinder data (X5-3)."""

from __future__ import annotations

import pytest

from helpers import events_of, make_state, new_stack
from x500_companion.config import CameraConfig
from x500_companion.perception.slz_fusion import RangeFlatnessMonitor, SLZFusionEngine
from x500_companion.sim.loopback import mavlink2


def test_flatness_is_not_ready_without_recent_samples():
    monitor = RangeFlatnessMonitor()
    assert not monitor.ready(0.0)
    for index in range(10):
        monitor.push(index * 0.1, 0.0)
    assert monitor.ready(1.0)
    assert not monitor.ready(10.0)


def test_safe_land_does_not_verify_a_pad_without_a_rangefinder(tmp_path):
    stack = new_stack(tmp_path)
    original = stack.sim._send_message
    stack.sim._send_message = lambda mid: None if mid == mavlink2.MAVLINK_MSG_ID_DISTANCE_SENSOR else original(mid)
    stack.airborne(0.0, -10.0, 6.0)
    assert stack.orch.command("safe_land")["ok"]
    assert stack.run(60.0, dt=0.1, until=lambda: bool(events_of(stack, "SLZ_FAILED")))
    assert not events_of(stack, "SLZ_VERIFIED")
    assert stack.orch.autonomy_state == "HOLD"
    assert stack.sim.altitude_m > 5.0


def test_one_range_message_is_one_sample_however_many_ticks_read_it():
    engine = SLZFusionEngine(CameraConfig().intrinsics())
    state = make_state(100.0, down=-6.0, range_m=6.0)
    for tick in range(30):
        now = 100.0 + tick * 0.05
        state.age_sensors(now, 1.5)
        assert engine.update_range(state, now) == pytest.approx(6.0)
        assert not engine.flatness.ready(now) and not engine.flat_now(state, now)
    assert len(engine.flatness._samples) == 1
    # Six separate reports are enough.
    for report in range(1, 6):
        state.range_t = state.attitude_t = 101.0 + report * 0.1
        engine.update_range(state, state.range_t)
    assert engine.flat_now(state, 101.5)
    # The votes stay in the window, but a stale or out of range sensor is not flat now.
    state.range_stale = True
    assert not engine.flat_now(state, 101.5)
    state.range_stale, state.range_m = False, 50.0
    assert not engine.flat_now(state, 101.5)


def verifying(tmp_path):
    """A vehicle that has just started to verify the selected pad."""
    stack = new_stack(tmp_path)
    stack.airborne(0.0, -10.0, 6.0)
    orch = stack.orch
    assert orch.command("safe_land")["ok"]
    assert stack.run(40.0, dt=0.1, until=lambda: orch.autonomy_state == "EVAL_SLZ" and orch.slz.pad is not None)
    return stack


def never_descends(stack):
    assert stack.run(20.0, dt=0.1, until=lambda: stack.orch.autonomy_state in ("DESCEND", "HOLD"))
    assert stack.orch.autonomy_state == "HOLD"
    assert not events_of(stack, "SLZ_VERIFIED") and stack.sim.altitude_m > 5.0


@pytest.mark.parametrize("good_s", [0.3, 0.9])
def test_a_rangefinder_lost_during_verification_blocks_the_descent(tmp_path, good_s):
    stack = verifying(tmp_path)
    stack.run(good_s, dt=0.1)
    original = stack.sim._send_message
    stack.sim._send_message = lambda mid: None if mid == mavlink2.MAVLINK_MSG_ID_DISTANCE_SENSOR else original(mid)
    never_descends(stack)


def test_a_few_slow_range_messages_do_not_verify_a_pad(tmp_path):
    stack = verifying(tmp_path)
    stack.orch.fusion.flatness.reset()
    stack.sim._intervals[mavlink2.MAVLINK_MSG_ID_DISTANCE_SENSOR] = 1.4  # never stale, but one or two in the window
    never_descends(stack)
