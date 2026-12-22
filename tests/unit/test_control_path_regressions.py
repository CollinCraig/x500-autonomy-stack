"""Regression tests for the control path audit of 2026-12.

Each test runs one fault or operator sequence that the code before the audit
handled wrongly: stale data that was trusted, a console action that looked like
a pilot override, a limit that a special case skipped, or a cached mission that
no longer matched the vehicle.
"""

import math

import pytest

from gcs_helpers import box_mission, fast_stack, ground_ready, latlon, start_mission
from helpers import events_of, make_state, new_stack
from x500_companion.linkops import LinkOpError
from x500_companion.safety import SafetyAction, SafetyEnvelope, Setpoint
from x500_companion.sim.loopback import mavlink2

LOW_V = 14.2  # below the LiPo low threshold, above the critical one
CRITICAL_V = 13.0


@pytest.fixture()
def stack(tmp_path):
    sim_stack = fast_stack(tmp_path / "session")
    yield sim_stack
    sim_stack.orch.recorder.close()


# Safety envelope ----------------------------------------------------------


def test_a_global_target_without_a_home_is_stopped_not_passed_through():
    env = SafetyEnvelope()
    out, notes = env.filter_setpoint(Setpoint.global_position(47.0, 8.0, 10.0), make_state(home_known=False))
    assert notes == ("HOME_UNKNOWN_STOP",)
    assert out.kind == "velocity" and (out.vn, out.ve, out.vd) == (0.0, 0.0, 0.0)


@pytest.mark.parametrize("setpoint", [Setpoint.position(500.0, 0.0, -10.0), Setpoint.velocity(3.0, 0.0, 0.0)])
def test_a_nan_home_stops_the_vehicle_instead_of_switching_the_fence_off(setpoint):
    out, notes = SafetyEnvelope().filter_setpoint(setpoint, make_state(home_north=math.nan))
    assert "NONFINITE_SETPOINT" in notes
    assert out.kind == "velocity" and (out.vn, out.ve, out.vd) == (0.0, 0.0, 0.0)


def test_posvel_feed_forward_cannot_push_through_the_fence_or_the_ceiling():
    env = SafetyEnvelope()
    at_the_edge = make_state(north=48.0, down=-30.0)
    out, notes = env.filter_setpoint(Setpoint.posvel(60.0, 0.0, -40.0, 2.0, 1.0, -1.0), at_the_edge)
    assert {"GEOFENCE_VELOCITY_CLAMP", "CEILING_VELOCITY_CLAMP"} <= set(notes)
    assert out.vn == pytest.approx(0.0) and out.vd == 0.0
    assert out.ve == pytest.approx(1.0)  # along the fence is still allowed


def test_a_battery_debounce_does_not_span_the_time_the_pilot_had_control():
    env = SafetyEnvelope()
    env.evaluate(make_state(100.0, batt_voltage=CRITICAL_V), 100.0, engaged=True)
    for t in range(101, 150):  # the pilot flies and the voltage recovers
        env.evaluate(make_state(float(t), mode="LOITER"), float(t), engaged=True)
    assert env.request_engage(make_state(150.0), 150.0)[0]
    # One sagging sample after the re-engage must not command LAND.
    verdict = env.evaluate(make_state(150.1, batt_voltage=CRITICAL_V), 150.1, engaged=True)
    assert verdict.action == SafetyAction.NONE and not verdict.battery_critical


def test_a_pack_that_ran_empty_under_the_pilot_blocks_the_re_engage():
    env = SafetyEnvelope()
    for t in range(100, 160):
        env.evaluate(make_state(float(t), mode="LOITER", batt_voltage=CRITICAL_V), float(t), engaged=True)
    ok, why = env.request_engage(make_state(160.0, batt_voltage=CRITICAL_V), 160.0)
    assert not ok and "battery critical" in why


# RTL ownership ------------------------------------------------------------


def test_a_low_battery_takes_over_an_operator_rtl_that_the_autopilot_refuses(stack, monkeypatch):
    """The operator's RTL has no LAND fallback. A safety RTL has one and must not be skipped."""
    stack.airborne(20.0, 0.0, 8.0)
    send = stack.client.set_mode
    monkeypatch.setattr(stack.client, "set_mode", lambda name: None if name == "RTL" else send(name))
    assert stack.orch.command("rtl")["ok"]
    stack.sim.battery_voltage_override = LOW_V
    assert stack.run(20.0, until=lambda: stack.sim.mode_name == "LAND")
    assert "BATTERY_LOW" in stack.orch.fault_reason


def test_console_guided_ends_an_rtl_under_supervision(stack):
    stack.airborne(20.0, 0.0, 8.0)
    orch = stack.orch
    assert orch.command("rtl")["ok"]
    stack.run(1.0)
    assert orch.state.mode == "RTL"
    assert orch.command("set_mode", mode="GUIDED")["ok"]
    stack.run(2.0)
    assert orch.state.mode == "GUIDED" and orch.supervisor == "HOLD" and not orch.safety.yielded
    # The vehicle is protected again: a low battery brings it home.
    stack.sim.battery_voltage_override = LOW_V
    assert stack.run(20.0, until=lambda: stack.sim.mode_name == "RTL")


# Supervision of AUTO ------------------------------------------------------


def test_console_guided_during_a_mission_is_an_abort_not_a_pilot_override(stack):
    start_mission(stack)
    stack.run(4.0)
    assert stack.orch.command("set_mode", mode="GUIDED")["ok"]
    stack.run(2.0)
    assert stack.orch.supervisor == "HOLD" and not stack.orch.safety.yielded
    assert events_of(stack, "MISSION_ABORT") and not events_of(stack, "PILOT_OVERRIDE")


def test_the_pilot_still_wins_right_after_a_console_guided(stack):
    """The tolerated modes are the ones being left, nothing else."""
    stack.airborne(20.0, 0.0, 8.0)
    stack.orch.command("rtl")
    stack.run(1.0)
    stack.orch.command("set_mode", mode="GUIDED")
    stack.run(0.1)  # the vehicle takes the request, then the pilot moves the switch
    stack.sim.set_mode_name("AUTO")
    stack.run(1.5)
    assert stack.orch.safety.yielded and stack.orch.safety.yield_mode == "AUTO"


@pytest.mark.parametrize("mode", ["AUTO", "RTL"])
def test_gps_restore_does_not_turn_the_running_mode_into_a_pilot_override(stack, mode):
    if mode == "AUTO":
        start_mission(stack)
    else:
        stack.airborne(20.0, 0.0, 8.0)
        stack.orch.command("rtl")
    stack.run(2.0)
    before = stack.orch.supervisor
    assert stack.orch.command("gps_restore")["ok"]
    stack.run(1.0)
    assert not stack.orch.safety.yielded and stack.orch.supervisor == before and stack.sim.mode_name == mode


# Commands -----------------------------------------------------------------


def test_a_refused_new_target_keeps_the_running_goto(stack):
    stack.airborne(0.0, 0.0, 8.0)
    orch = stack.orch
    lat, lon = latlon(stack, 20.0, 0.0)
    assert orch.command("goto", lat=lat, lon=lon, alt_m=8.0)["ok"]
    stack.run(1.0)
    orch.state.local_nonfinite = True
    refused = orch.command("goto", lat=lat, lon=lon, alt_m=8.0)
    assert refused["code"] == "REFUSED" and orch.active is orch.goto and orch.goto.active


def test_disarm_is_refused_when_flying_below_the_home_height(stack):
    stack.airborne(10.0, 0.0, 8.0)
    stack.orch.state.home_down = -20.0  # took off from a hill 12 m above the vehicle
    assert not stack.orch.command("disarm")["ok"]
    stack.run(0.5)
    assert stack.sim.armed


class StalledLoop:
    """Stands in for the loop thread: alive, but not taking commands."""

    def is_alive(self):
        return True


def test_a_command_that_timed_out_never_runs_later(stack):
    stack.airborne(0.0, 0.0, 8.0)
    orch = stack.orch
    orch._run_thread = StalledLoop()
    late = orch.submit("safe_land", timeout_s=0.02)
    stop = orch.submit("rtl", timeout_s=0.02)
    orch._run_thread = None
    assert not late["ok"] and "withdrawn" in late["message"]
    assert not stop["ok"] and "stays queued" in stop["message"]
    stack.run(1.0)
    assert orch.active is None and stack.sim.mode_name == "RTL"


def test_a_profile_change_clears_a_latch_set_by_the_old_thresholds(stack):
    stack.sim.battery_voltage_override = 13.5  # empty for a LiPo, half full for the Li-ion pack
    ground_ready(stack)
    stack.run(15.0)
    assert stack.orch.safety.battery_critical
    assert stack.orch.command("set_battery_profile", profile="liion")["ok"]
    stack.run(1.0)
    assert not stack.orch.safety.battery_critical and not stack.orch.safety.battery_low


# Mission cache ------------------------------------------------------------


def test_a_failed_transfer_leaves_no_mission_that_could_be_started(stack):
    orch = stack.orch
    ground_ready(stack)
    assert orch.mission_upload(box_mission(stack))["ok"] and orch.vehicle_mission_verified
    # The new mission reaches the vehicle, the link drops during the readback.
    stack.sim.missions.drop["MISSION_REQUEST_LIST"] = 100
    with pytest.raises(LinkOpError):
        orch.mission_upload(box_mission(stack, alt_m=20.0))
    assert orch.vehicle_mission is None and not orch.vehicle_mission_verified
    stack.sim.missions.drop.clear()
    orch.command("arm")
    stack.run(1.0)
    assert orch.command("mission_start")["code"] == "NO_MISSION"
    assert orch.mission_download()["ok"]
    assert orch.vehicle_mission[0].alt_m == 20.0


def test_a_readback_mismatch_keeps_what_the_vehicle_holds(stack):
    orch = stack.orch
    ground_ready(stack)
    server = stack.sim.missions
    count = server.send_current

    def corrupt(*args, **kwargs):
        # The vehicle stores the takeoff above the ceiling.
        if len(server.items) > 1:
            server.items[1]["z"] = 45.0
        return count(*args, **kwargs)

    server.send_current = corrupt
    real_list = server._rx_mission_request_list
    server._rx_mission_request_list = lambda msg: (corrupt(), real_list(msg))
    result = orch.mission_upload(box_mission(stack))
    assert result["code"] == "READBACK_MISMATCH"
    assert orch.vehicle_mission[0].alt_m == 45.0 and not orch.vehicle_mission_verified
    orch.command("arm")
    stack.run(1.0)
    assert orch.command("mission_start")["code"] == "ALTITUDE_CEILING"


# Faults outside the control decision --------------------------------------


def test_a_console_snapshot_fault_does_not_stop_the_control_loop(stack, monkeypatch):
    stack.airborne(0.0, 0.0, 8.0)

    def broken(now):
        raise ValueError("cannot format telemetry")

    monkeypatch.setattr(stack.orch, "_publish", broken)
    lat, lon = latlon(stack, 10.0, 0.0)
    assert stack.orch.command("goto", lat=lat, lon=lon, alt_m=8.0)["ok"]
    stack.run(12.0)
    assert stack.sim.north == pytest.approx(10.0, abs=1.0) and stack.sim.mode_name == "GUIDED"


def test_a_landing_reaches_land_mode_when_the_rangefinder_goes_silent(tmp_path):
    stack = new_stack(tmp_path)
    stack.airborne(-14.0, 4.0, 6.0)
    assert stack.orch.command("safe_land")["ok"]
    assert stack.run(60.0, dt=0.1, until=lambda: stack.orch.slz.state == "DESCEND")
    stack.sim._intervals.pop(mavlink2.MAVLINK_MSG_ID_DISTANCE_SENSOR)
    assert stack.run(60.0, dt=0.1, until=lambda: not stack.sim.armed)
    stack.orch.recorder.close()


def test_flow_navigation_is_degraded_when_the_sensors_stop_reporting(stack):
    stack.airborne(10.0, 0.0, 4.0)
    orch = stack.orch
    assert orch.gps_denied.degraded_reasons(orch._context(stack.t, 0.1, None)) == ()
    for message in (mavlink2.MAVLINK_MSG_ID_OPTICAL_FLOW, mavlink2.MAVLINK_MSG_ID_DISTANCE_SENSOR):
        stack.sim._intervals.pop(message)
    stack.run(2.0)
    reasons = orch.gps_denied.degraded_reasons(orch._context(stack.t, 0.1, None))
    assert {"FLOW_QUALITY_LOW", "RANGE_OUT_OF_ENVELOPE"} <= set(reasons)
