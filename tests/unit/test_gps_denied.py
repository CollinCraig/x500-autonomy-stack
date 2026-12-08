"""GPS-kill supervisor on the kinematic bench vehicle.

The bench vehicle's flow-only position estimate drifts (scale error plus
bias), so the visual home lock has a real error to remove.
"""

import math
from dataclasses import replace

import pytest

from helpers import events_of, is_subsequence, new_stack, state_sequence
from x500_companion.config import GpsDeniedConfig, StackConfig
from x500_companion.controllers.base import SUPERVISOR_STATES, Action, InvalidTransition
from x500_companion.controllers.gps_denied_return import GpsDeniedReturnController
from x500_companion.sim.loopback import mavlink2

START = (18.0, 10.0)


def done(stack):
    orch = stack.orch
    return orch.gps_denied.completed or orch.supervisor in ("HOLD", "FAULT")


@pytest.fixture(scope="module")
def kill_run(tmp_path_factory):
    stack = new_stack(tmp_path_factory.mktemp("gps_kill"))
    stack.airborne(START[0], START[1], 4.0)
    orch, sim = stack.orch, stack.sim
    log = {"ticks": [], "source_trace": [], "nav_sources": set()}
    result = orch.command("gps_kill")

    def tick():
        log["source_trace"].append((sim.ekf_source, sim.gps_enabled))
        log["ticks"].append((orch.autonomy_state, sim.altitude_m, orch.state.gps_ok))
        log["nav_sources"].add(orch.state.nav_source)
        return done(stack)

    stack.run(200.0, dt=0.1, until=tick)
    log["result"] = result
    log["touchdown_truth"] = (sim.north, sim.east)
    log["touchdown_est"] = (sim.est_north, sim.est_east)
    yield stack, log
    orch.recorder.close()


def test_gps_kill_sequence(kill_run):
    stack, log = kill_run
    assert log["result"]["ok"] and "simulated GPS loss" in log["result"]["message"]
    seq = state_sequence(stack)
    assert is_subsequence(
        ["SWITCH_SRC2", "VERIFY_FLOW", "RETURN", "ACQUIRE_PAD", "CENTER", "DESCEND", "TOUCHDOWN", "IDLE"], seq
    )
    assert "DEGRADED_HOLD" not in seq and seq[-1] == "IDLE"


def test_gps_is_only_disabled_after_source_set_2_is_active(kill_run):
    _, log = kill_run
    trace = log["source_trace"]
    assert (1, True) in trace and (2, False) in trace
    assert (1, False) not in trace, "GPS was disabled while the EKF was still on source set 1"
    first_src2 = next(i for i, entry in enumerate(trace) if entry[0] == 2)
    first_kill = next(i for i, entry in enumerate(trace) if not entry[1])
    assert first_src2 <= first_kill


def test_source_switch_is_acknowledged_quickly(kill_run):
    stack, _ = kill_run
    events = events_of(stack, "SRC2_ACTIVE")
    assert len(events) == 1 and events[0]["data"]["ack_latency_s"] <= 1.0
    assert stack.orch.state.ekf_source_set == 2 and stack.orch.state.ekf_source_confirmed
    order = [e["kind"] for e in stack.orch.recorder.events if e["kind"] in ("EKF_SOURCE_REQUEST", "SRC2_ACTIVE", "SIM_GPS")]
    assert order[:3] == ["EKF_SOURCE_REQUEST", "SRC2_ACTIVE", "SIM_GPS"]


def test_flow_navigation_is_verified_without_gps(kill_run):
    stack, log = kill_run
    verified = events_of(stack, "FLOW_NAV_VERIFIED")[0]["data"]
    assert verified["pos_rel"] is True and verified["pos_abs"] is False
    assert verified["gps_fix_type"] < 3
    assert verified["flow_quality"] >= GpsDeniedConfig().min_flow_quality
    assert log["nav_sources"] == {"GPS M10 [EK3_SRC1]", "OPTFLOW + LIDAR [EK3_SRC2]"}


def test_return_is_flown_inside_the_flow_altitude_band(kill_run):
    _, log = kill_run
    cfg = GpsDeniedConfig()
    heights = [alt for state, alt, _ in log["ticks"] if state in ("VERIFY_FLOW", "RETURN", "ACQUIRE_PAD", "CENTER")]
    assert heights and min(heights) >= cfg.hold_alt_min_m - 0.2 and max(heights) <= cfg.hold_alt_max_m + 0.2
    assert all(not gps_ok for state, _, gps_ok in log["ticks"] if state in ("RETURN", "ACQUIRE_PAD", "CENTER", "DESCEND"))


def test_visual_lock_removes_the_dead_reckoning_drift(kill_run):
    stack, log = kill_run
    result = stack.orch.gps_denied.result
    assert result["visual_lock"] is True
    assert len(events_of(stack, "HOME_PAD_LOCK")) == 1
    # The flow estimate drifted measurably on the way home.
    assert result["drift_m"] > 0.2
    est_error = math.hypot(*log["touchdown_est"])
    truth_error = math.hypot(*log["touchdown_truth"])
    assert truth_error < 0.3
    assert est_error > truth_error + 0.15
    assert result["return_error_truth_m"] == pytest.approx(truth_error, abs=0.02)
    assert result["return_error_ekf_m"] == pytest.approx(est_error, abs=0.05)


def test_vehicle_lands_and_disarms_without_gps(kill_run):
    stack, _ = kill_run
    sim = stack.sim
    assert not sim.armed and sim.mode_name == "LAND" and not sim.gps_enabled
    assert sim.altitude_m == pytest.approx(0.0, abs=0.01)
    assert stack.orch.supervisor == "IDLE"


def test_summary_card_reports_the_gps_denied_return(kill_run):
    stack, _ = kill_run
    card = stack.orch.summary()["gps_denied"]
    assert card["gps_kill_switches"] == 1 and card["visual_home_locks"] == 1
    assert card["return_error_truth_m"] < 0.3 and card["degraded_flow_events"] == 0
    assert card["dead_reckoning_drift_m"] == [stack.orch.gps_denied.result["drift_m"]]


def test_transitions_follow_the_table(kill_run):
    stack, _ = kill_run
    for _, src, dst, _ in stack.orch.gps_denied.transitions:
        assert dst in GpsDeniedReturnController.TRANSITIONS.get(src, frozenset()) or dst in SUPERVISOR_STATES


def test_gps_restore_returns_to_source_set_1(kill_run):
    stack, _ = kill_run
    orch = stack.orch
    assert orch.command("gps_restore")["ok"]
    sent_before = orch.client.setpoints_sent
    assert stack.run(20.0, dt=0.1, until=lambda: orch.gps_denied.completed)
    assert stack.sim.gps_enabled and stack.sim.ekf_source == 1
    assert orch.state.ekf_source_set == 1 and orch.state.gps_ok
    assert orch.state.nav_source == "GPS M10 [EK3_SRC1]"
    assert len(events_of(stack, "SRC1_ACTIVE")) == 1
    # The restore supervisor never commands the vehicle.
    assert orch.client.setpoints_sent == sent_before
    assert orch.summary()["gps_denied"]["gps_restored"] is True


# Degraded flow ----------------------------------------------------------


def start_return(stack, north=22.0, east=12.0):
    stack.airborne(north, east, 4.0)
    assert stack.orch.command("gps_kill")["ok"]
    assert stack.run(30.0, dt=0.1, until=lambda: stack.orch.autonomy_state == "RETURN")
    stack.run(2.0, dt=0.1)


def test_degraded_flow_holds_then_lands_in_place(stack):
    start_return(stack)
    orch, sim = stack.orch, stack.sim
    sim.flow_quality_override = 5
    assert stack.run(3.0, dt=0.1, until=lambda: orch.autonomy_state == "DEGRADED_HOLD")
    hold_pos = (sim.north, sim.east)
    assert stack.run(10.0, dt=0.1, until=lambda: orch.autonomy_state == "TOUCHDOWN")
    held_for = orch.gps_denied.transitions[-1][0] - orch.gps_denied.transitions[-2][0]
    assert held_for == pytest.approx(GpsDeniedConfig().degraded_hold_s, abs=0.3)
    assert stack.run(40.0, dt=0.1, until=lambda: done(stack))
    assert not sim.armed and sim.mode_name == "LAND"
    # It stopped and came down where it was instead of navigating on.
    assert math.hypot(sim.north - hold_pos[0], sim.east - hold_pos[1]) < 2.5
    assert math.hypot(sim.north, sim.east) > 8.0
    assert len(events_of(stack, "DEGRADED_FLOW")) == 1 and len(events_of(stack, "DEGRADED_FLOW_LAND")) == 1
    assert "FLOW_QUALITY_LOW" in events_of(stack, "DEGRADED_FLOW")[0]["data"]["reasons"]
    assert orch.gps_denied.result["degraded_events"] == 1
    assert orch.summary()["gps_denied"]["degraded_flow_events"] == 1


def test_degraded_hold_sends_only_zero_velocity(stack):
    start_return(stack)
    orch = stack.orch
    stack.sim.flow_quality_override = 5
    assert stack.run(3.0, dt=0.1, until=lambda: orch.autonomy_state == "DEGRADED_HOLD")
    orch.client.setpoint_log.clear()
    stack.run(1.5, dt=0.1)
    sent = list(orch.client.setpoint_log)
    assert sent and all(sp.kind == "velocity" for sp in sent)
    assert all(abs(sp.vn) < 1e-9 and abs(sp.ve) < 1e-9 and abs(sp.vd) < 1e-9 for sp in sent)


def test_flow_recovery_resumes_the_return(stack):
    start_return(stack)
    orch, sim = stack.orch, stack.sim
    sim.flow_quality_override = 5
    assert stack.run(3.0, dt=0.1, until=lambda: orch.autonomy_state == "DEGRADED_HOLD")
    stack.run(1.0, dt=0.1)
    sim.flow_quality_override = None
    assert stack.run(4.0, dt=0.1, until=lambda: orch.autonomy_state == "RETURN")
    assert len(events_of(stack, "FLOW_RECOVERED")) == 1
    assert stack.run(200.0, dt=0.1, until=lambda: done(stack))
    assert orch.gps_denied.completed and not sim.armed
    assert math.hypot(sim.north, sim.east) < 0.3
    assert orch.gps_denied.result["degraded_events"] == 1 and orch.gps_denied.result["visual_lock"]


def test_range_out_of_envelope_is_a_degraded_condition(stack):
    start_return(stack)
    ctx = stack.orch._context(stack.t, 0.1, None)
    assert stack.orch.gps_denied.degraded_reasons(ctx) == ()
    stack.orch.state.range_m = 12.5
    assert "RANGE_OUT_OF_ENVELOPE" in stack.orch.gps_denied.degraded_reasons(ctx)
    stack.orch.state.range_m = 4.0
    stack.orch.state.ekf_pos_horiz_var = 0.95
    assert "EKF_VARIANCE_HIGH" in stack.orch.gps_denied.degraded_reasons(ctx)


# Refusals and failure paths ---------------------------------------------


def test_gps_kill_is_refused_when_the_flow_sensor_is_not_ready(stack):
    stack.airborne(START[0], START[1], 4.0)
    stack.sim.flow_quality_override = 0
    stack.run(1.0)
    result = stack.orch.command("gps_kill")
    assert not result["ok"] and "FLOW_QUALITY_LOW" in result["message"]
    stack.run(2.0)
    assert stack.sim.ekf_source == 1 and stack.sim.gps_enabled and stack.orch.autonomy_state == "IDLE"


def test_gps_kill_is_refused_above_the_rangefinder_envelope(stack):
    stack.airborne(START[0], START[1], 14.0)
    result = stack.orch.command("gps_kill")
    assert not result["ok"] and "RANGE_OUT_OF_ENVELOPE" in result["message"]
    assert stack.sim.ekf_source == 1 and stack.sim.gps_enabled


def test_unacknowledged_source_switch_never_disables_gps(stack):
    stack.airborne(START[0], START[1], 4.0)
    sim = stack.sim
    original = sim._rx_command_long

    def drop_source_switch(msg):
        if int(msg.command) != mavlink2.MAV_CMD_SET_EKF_SOURCE_SET:
            original(msg)

    sim._rx_command_long = drop_source_switch
    assert stack.orch.command("gps_kill")["ok"]
    stack.run(14.0, dt=0.1, until=lambda: stack.orch.supervisor == "HOLD")
    assert stack.orch.autonomy_state == "HOLD"
    assert len(events_of(stack, "EKF_SOURCE_REQUEST")) == 3
    assert len(events_of(stack, "SRC2_FAILED")) == 1 and events_of(stack, "GPS_KILL") == []
    assert sim.gps_enabled and sim.ekf_source == 1 and sim.armed and sim.mode_name == "GUIDED"
    assert math.hypot(sim.north - START[0], sim.east - START[1]) < 0.5


def test_no_visual_lock_lands_on_the_flow_estimate(tmp_path):
    config = StackConfig(gps_denied=replace(GpsDeniedConfig(), lock_timeout_s=6.0))
    stack = new_stack(tmp_path, config=config)
    stack.orch.tracker.min_score = 2.0  # the pad can never be recognised
    stack.airborne(START[0], START[1], 4.0)
    assert stack.orch.command("gps_kill")["ok"]
    assert stack.run(200.0, dt=0.1, until=lambda: done(stack))
    result = stack.orch.gps_denied.result
    assert result["visual_lock"] is False and result["drift_m"] is None
    assert len(events_of(stack, "NO_VISUAL_LOCK")) == 1 and events_of(stack, "HOME_PAD_LOCK") == []
    assert not stack.sim.armed
    # Without the visual fix the landing carries the whole flow drift.
    assert result["return_error_ekf_m"] < 0.5
    assert result["return_error_truth_m"] > 0.3
    assert result["return_error_truth_m"] < 4.0


def test_return_waits_until_the_ekf_reports_flow_aiding(stack):
    """ArduCopter keeps the absolute position flag for seconds after the switch."""
    sim, orch = stack.sim, stack.orch
    stack.airborne(START[0], START[1], 4.0)
    real_flags = sim._ekf_flags
    sim._ekf_flags = lambda: 0x37F  # still reporting GPS aiding
    assert orch.command("gps_kill")["ok"]
    stack.run(9.0, dt=0.1)
    assert orch.autonomy_state == "VERIFY_FLOW" and events_of(stack, "FLOW_NAV_VERIFIED") == []
    assert math.hypot(sim.north - START[0], sim.east - START[1]) < 0.5
    sim._ekf_flags = real_flags
    assert stack.run(10.0, dt=0.1, until=lambda: orch.autonomy_state == "RETURN")
    verified = events_of(stack, "FLOW_NAV_VERIFIED")[0]["data"]
    assert verified["pos_abs"] is False and verified["pos_rel"] is True
    assert verified["settle_s"] >= 9.0 + orch.config.gps_denied.flow_settle_s - 0.3


def test_unconfirmed_flow_navigation_holds_instead_of_returning(stack):
    sim, orch = stack.sim, stack.orch
    stack.airborne(START[0], START[1], 4.0)
    sim._ekf_flags = lambda: 0x37F
    assert orch.command("gps_kill")["ok"]
    timeout = orch.config.gps_denied.flow_verify_timeout_s
    assert stack.run(timeout + 10.0, dt=0.1, until=lambda: orch.supervisor == "HOLD")
    assert orch.autonomy_state == "HOLD"
    event = events_of(stack, "FLOW_NAV_UNCONFIRMED")
    assert len(event) == 1 and event[0]["data"]["pos_abs"] is True
    assert events_of(stack, "FLOW_NAV_VERIFIED") == []
    assert "RETURN" not in state_sequence(stack)
    assert sim.armed and sim.mode_name == "GUIDED"
    # The bench flow estimate drifts while the GPS is off, so allow for it.
    assert math.hypot(sim.north - START[0], sim.east - START[1]) < 1.5
    assert math.hypot(sim.est_north - START[0], sim.est_east - START[1]) < 0.5


def test_simulated_gps_control_is_ignored_outside_simulation(stack):
    stack.airborne(START[0], START[1], 4.0)
    orch = stack.orch
    orch.config = replace(orch.config, sim_commands=False)
    result = orch.command("gps_kill", simulate=True)
    assert result["ok"] and "EK3_SRC2" in result["message"]
    assert stack.run(30.0, dt=0.1, until=lambda: orch.autonomy_state == "RETURN")
    assert stack.sim.ekf_source == 2 and stack.sim.gps_enabled
    assert events_of(stack, "GPS_KILL") == [] and events_of(stack, "SIM_GPS") == []
    # Even a direct request is dropped by the orchestrator.
    orch._apply_action(Action("sim_gps", False), stack.t)
    stack.run(1.0)
    assert stack.sim.gps_enabled and len(events_of(stack, "SIM_GPS_IGNORED")) == 1


def test_illegal_transitions_raise():
    controller = GpsDeniedReturnController()
    with pytest.raises(InvalidTransition):
        controller._go("RETURN", 0.0)
    controller._go("SWITCH_SRC2", 0.0)
    with pytest.raises(InvalidTransition):
        controller._go("DESCEND", 0.0)
    controller._go("VERIFY_FLOW", 0.0)
    controller._go("RETURN", 0.0)
    with pytest.raises(InvalidTransition):
        controller._go("TOUCHDOWN", 0.0)  # must pass through DESCEND or DEGRADED_HOLD
    controller._go("DEGRADED_HOLD", 0.0)
    controller._go("TOUCHDOWN", 0.0)
    assert controller.expected_modes() == frozenset({"GUIDED", "LAND"})
