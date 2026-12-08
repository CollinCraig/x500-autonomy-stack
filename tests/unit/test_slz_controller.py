"""Safe landing zone controller on the kinematic bench vehicle.

These tests prove the state machine logic and the abort and replan decisions.
Flight behaviour is verified separately against ArduCopter SITL.
"""

import math
from dataclasses import replace

import pytest

from helpers import events_of, is_subsequence, new_stack, state_sequence
from x500_companion.config import SLZConfig, StackConfig
from x500_companion.controllers.base import SUPERVISOR_STATES, InvalidTransition
from x500_companion.controllers.slz_landing import SLZLandingController

SITE = (14.0, -8.0)


def land(stack, site=SITE, inject_at_agl=None, inject_offset=None, timeout_s=150.0):
    """Run a safe landing. Optionally place a crate on the pad mid-descent."""
    orch = stack.orch
    result = orch.command("safe_land", north=site[0], east=site[1])
    assert result["ok"], result
    injected = {"done": False, "agl": None}

    def tick():
        if inject_at_agl is not None and not injected["done"]:
            if orch.autonomy_state == "DESCEND" and orch.height_m < inject_at_agl:
                injected["done"] = True
                injected["agl"] = orch.height_m
                if inject_offset is None:
                    assert orch.command("inject_hazard")["ok"]
                else:
                    pad = orch.local_to_world(*orch.slz.pad)
                    assert orch.command(
                        "inject_hazard", north=pad[0] + inject_offset[0], east=pad[1] + inject_offset[1], size_m=0.6
                    )["ok"]
        return orch.slz.completed or orch.supervisor in ("HOLD", "FAULT")

    stack.run(timeout_s, dt=0.1, until=tick)
    return injected


@pytest.fixture(scope="module")
def abort_run(tmp_path_factory):
    stack = new_stack(tmp_path_factory.mktemp("slz_abort"))
    stack.airborne(10.0, -6.0, 8.0)
    injected = land(stack, inject_at_agl=3.6)
    yield stack, injected
    stack.orch.recorder.close()


@pytest.fixture(scope="module")
def nominal_run(tmp_path_factory):
    stack = new_stack(tmp_path_factory.mktemp("slz_nominal"))
    stack.airborne(10.0, -6.0, 8.0)
    land(stack)
    yield stack
    stack.orch.recorder.close()


# Nominal landing --------------------------------------------------------


def test_nominal_landing_sequence(nominal_run):
    seq = state_sequence(nominal_run)
    assert seq[0] == "APPROACH" and seq[-2:] == ["TOUCHDOWN", "IDLE"]
    assert "ABORT_CLIMB" not in seq and "REPLAN_OFFSET" not in seq
    assert is_subsequence(["APPROACH", "EVAL_SLZ", "DESCEND", "TOUCHDOWN", "IDLE"], seq)


def test_nominal_landing_touches_down_on_the_selected_pad(nominal_run):
    orch, sim = nominal_run.orch, nominal_run.sim
    assert not sim.armed and sim.mode_name == "LAND" and sim.altitude_m == pytest.approx(0.0, abs=0.01)
    assert orch.slz.aborts == [] and orch.slz.replans == []
    pad_world = orch.local_to_world(*orch.slz.pad)
    assert math.hypot(sim.north - pad_world[0], sim.east - pad_world[1]) < 0.5
    assert orch.slz.result["pad_error_m"] < 0.5
    # The pad is near the requested site and clear of every obstacle.
    assert math.hypot(orch.slz.pad[0] - SITE[0], orch.slz.pad[1] - SITE[1]) < 4.0
    assert nominal_run.world.nearest_obstacle_distance(sim.north, sim.east) > 1.0


def test_nominal_landing_reports_selection_and_verification(nominal_run):
    assert len(events_of(nominal_run, "SLZ_SELECTED")) == 1
    assert len(events_of(nominal_run, "SLZ_VERIFIED")) == 1
    assert len(events_of(nominal_run, "TOUCHDOWN_HANDOFF")) == 1
    assert len(events_of(nominal_run, "TOUCHDOWN")) == 1
    handoff = events_of(nominal_run, "TOUCHDOWN_HANDOFF")[0]
    assert handoff["data"]["agl_m"] <= SLZConfig().touchdown_handoff_alt_m + 0.05


def test_every_recorded_transition_is_in_the_table(nominal_run, abort_run):
    for stack in (nominal_run, abort_run[0]):
        for _, src, dst, _ in stack.orch.slz.transitions:
            assert dst in SLZLandingController.TRANSITIONS.get(src, frozenset()) or dst in SUPERVISOR_STATES


# Hazard abort, replan, touchdown ----------------------------------------


def test_hazard_abort_sequence(abort_run):
    stack, injected = abort_run
    assert injected["done"]
    seq = state_sequence(stack)
    assert is_subsequence(
        ["APPROACH", "EVAL_SLZ", "DESCEND", "ABORT_CLIMB", "REPLAN_OFFSET", "EVAL_SLZ", "DESCEND", "TOUCHDOWN", "IDLE"],
        seq,
    )
    assert seq.count("ABORT_CLIMB") == 1 and seq[-1] == "IDLE"


def test_abort_fires_quickly_after_the_hazard_appears(abort_run):
    stack, _ = abort_run
    injected_t = events_of(stack, "HAZARD_INJECTED")[0]["t"]
    abort = events_of(stack, "HAZARD_ABORT")[0]
    assert 0.0 <= abort["t"] - injected_t <= 1.0
    assert abort["data"]["trigger"] in ("vision", "flatness")
    assert abort["data"]["abort_agl_m"] > SLZConfig().touchdown_handoff_alt_m


def test_abort_climb_gains_the_configured_height(abort_run):
    stack, _ = abort_run
    record = stack.orch.slz.aborts[0]
    assert record["climb_delta_m"] >= SLZConfig().abort_climb_m - 0.5
    done = events_of(stack, "ABORT_CLIMB_DONE")[0]
    assert done["data"]["agl_m"] >= SLZConfig().reeval_alt_m - SLZConfig().arrive_vertical_m


def test_replan_moves_to_a_clear_patch_inside_the_limits(abort_run):
    stack, _ = abort_run
    orch = stack.orch
    cfg = SLZConfig()
    assert len(orch.slz.replans) == 1
    offset = orch.slz.replans[0]["offset_m"]
    assert cfg.min_replan_offset_m <= offset <= cfg.max_replan_offset_m
    assert orch.slz.aborted_pad is not None and orch.slz.pad != orch.slz.aborted_pad
    assert math.hypot(*orch.slz.pad) + cfg.pad_diameter_m / 2 <= 48.0


def test_touchdown_is_on_the_new_pad_and_clear_of_the_hazard(abort_run):
    stack, _ = abort_run
    orch, sim = stack.orch, stack.sim
    assert not sim.armed and sim.mode_name == "LAND"
    pad_world = orch.local_to_world(*orch.slz.pad)
    assert math.hypot(sim.north - pad_world[0], sim.east - pad_world[1]) < 0.5
    crate = stack.world.dynamic_obstacles()[0]
    assert math.hypot(sim.north - crate.north, sim.east - crate.east) > 2.0
    assert stack.world.nearest_obstacle_distance(sim.north, sim.east) > 1.0
    assert stack.world.height_at(sim.north, sim.east) == 0.0


def test_summary_card_reports_the_abort(abort_run):
    stack, _ = abort_run
    card = stack.orch.summary()["slz_landing"]
    assert card["hazard_aborts"] == 1 and card["touchdowns"] == 1
    assert card["abort_climb_delta_m"] == [stack.orch.slz.aborts[0]["climb_delta_m"]]
    assert card["replan_offset_m"] == [stack.orch.slz.replans[0]["offset_m"]]


# Trigger paths ----------------------------------------------------------


def run_with(tmp_path, **slz_overrides):
    config = StackConfig(slz=replace(SLZConfig(), **slz_overrides))
    stack = new_stack(tmp_path, config=config)
    stack.airborne(10.0, -6.0, 8.0)
    return stack


def test_vision_alone_triggers_the_abort(tmp_path):
    stack = run_with(tmp_path, use_flatness_abort=False)
    land(stack, inject_at_agl=3.6)
    assert [a["trigger"] for a in stack.orch.slz.aborts] == ["vision"]
    assert stack.orch.slz.completed and not stack.sim.armed


def test_range_flatness_alone_triggers_the_abort(tmp_path):
    stack = run_with(tmp_path, use_vision_abort=False)
    land(stack, inject_at_agl=3.6)
    aborts = stack.orch.slz.aborts
    assert [a["trigger"] for a in aborts] == ["flatness"]
    assert aborts[0]["range_variance_m2"] > SLZConfig().range_variance_limit_m2
    assert stack.orch.slz.completed and not stack.sim.armed


def test_off_axis_hazard_is_caught_by_vision_not_by_the_rangefinder(tmp_path):
    # The crate sits inside the pad but outside the rangefinder beam.
    stack = new_stack(tmp_path)
    stack.airborne(10.0, -6.0, 8.0)
    land(stack, inject_at_agl=3.6, inject_offset=(0.75, 0.0))
    aborts = stack.orch.slz.aborts
    assert len(aborts) == 1 and aborts[0]["trigger"] == "vision"
    assert aborts[0]["range_variance_m2"] <= SLZConfig().range_variance_limit_m2
    assert stack.orch.slz.completed and not stack.sim.armed


def test_with_both_abort_sources_disabled_nothing_aborts(tmp_path):
    stack = run_with(tmp_path, use_vision_abort=False, use_flatness_abort=False)
    land(stack, inject_at_agl=3.6)
    assert stack.orch.slz.aborts == []


# Site selection ---------------------------------------------------------


def test_blocked_site_is_replaced_by_a_clear_pad(tmp_path):
    stack = new_stack(tmp_path)
    stack.airborne(15.0, -8.0, 7.0)
    # The requested site is on top of a fixed crate.
    assert stack.world.height_at(17.5, -9.5) > 0.0
    land(stack, site=(17.5, -9.5))
    selected = events_of(stack, "SLZ_SELECTED")[0]["data"]
    assert selected["site_offset_m"] > 1.2
    assert stack.orch.slz.completed and not stack.sim.armed
    assert stack.world.nearest_obstacle_distance(stack.sim.north, stack.sim.east) > 1.0
    assert stack.orch.slz.aborts == []


def test_pad_stays_inside_the_geofence(tmp_path):
    stack = new_stack(tmp_path)
    stack.airborne(42.0, 0.0, 6.0)
    result = stack.orch.command("safe_land", north=60.0, east=0.0)
    assert result["ok"] and "inside the geofence" in result["message"]
    assert stack.orch.slz.site == pytest.approx((47.0, 0.0), abs=0.05)
    stack.run(150.0, dt=0.1, until=lambda: stack.orch.slz.completed or stack.orch.supervisor in ("HOLD", "FAULT"))
    assert stack.orch.slz.completed and not stack.sim.armed
    assert math.hypot(*stack.orch.slz.pad) + 1.0 <= 48.0 + 1e-6
    assert math.hypot(stack.sim.north, stack.sim.east) < 48.0


def test_default_site_is_the_current_position(tmp_path):
    stack = new_stack(tmp_path)
    stack.airborne(-20.0, 12.0, 6.0)
    assert stack.orch.command("safe_land")["ok"]
    assert stack.orch.slz.site == pytest.approx((-20.0, 12.0), abs=0.2)


# Refusals and supervisor overrides --------------------------------------


def test_start_is_refused_on_the_ground(stack):
    stack.run(2.0)
    result = stack.orch.command("safe_land")
    assert not result["ok"] and stack.orch.autonomy_state == "IDLE"


def test_start_is_refused_outside_guided(stack):
    stack.airborne(5.0, 5.0, 6.0)
    stack.sim.set_mode_name("LOITER")
    stack.run(1.0)
    result = stack.orch.command("safe_land")
    assert not result["ok"] and "GUIDED" in result["message"]
    assert stack.sim.setpoints_received == 0


def test_second_command_is_refused_while_busy(stack):
    stack.airborne(5.0, 5.0, 6.0)
    assert stack.orch.command("safe_land")["ok"]
    stack.run(1.0)
    again = stack.orch.command("safe_land")
    assert not again["ok"] and "busy" in again["message"]
    assert not stack.orch.command("orbit")["ok"]


def test_operator_hold_stops_the_descent(stack):
    stack.airborne(10.0, -6.0, 8.0)
    stack.orch.command("safe_land", north=SITE[0], east=SITE[1])
    assert stack.run(80.0, dt=0.1, until=lambda: stack.orch.autonomy_state == "DESCEND" and stack.orch.height_m < 4.0)
    assert stack.orch.command("hold")["ok"]
    assert stack.orch.slz.state == "HOLD" and stack.orch.autonomy_state == "HOLD"
    stack.run(4.0, dt=0.1)
    alt = stack.sim.altitude_m
    stack.run(4.0, dt=0.1)
    assert stack.sim.altitude_m == pytest.approx(alt, abs=0.05)
    assert stack.sim.armed and stack.sim.mode_name == "GUIDED"


# State machine strictness -----------------------------------------------


def test_illegal_transitions_raise():
    controller = SLZLandingController()
    with pytest.raises(InvalidTransition):
        controller._go("DESCEND", 0.0)
    controller._go("APPROACH", 0.0)
    for bad in ("DESCEND", "TOUCHDOWN", "ABORT_CLIMB", "REPLAN_OFFSET", "IDLE"):
        with pytest.raises(InvalidTransition):
            controller._go(bad, 1.0)
    controller._go("EVAL_SLZ", 1.0)
    controller._go("DESCEND", 2.0)
    with pytest.raises(InvalidTransition):
        controller._go("EVAL_SLZ", 3.0)


def test_only_supervisor_states_can_be_forced():
    controller = SLZLandingController()
    controller._go("APPROACH", 0.0)
    with pytest.raises(InvalidTransition):
        controller.force("DESCEND", 1.0)
    for name in ("HOLD", "RTL", "YIELDED_TO_PILOT", "FAULT"):
        fresh = SLZLandingController()
        fresh._go("APPROACH", 0.0)
        fresh.force(name, 1.0, "test")
        assert fresh.state == name and not fresh.active


def test_touchdown_expects_land_mode_and_other_states_only_guided():
    controller = SLZLandingController()
    assert controller.expected_modes() == frozenset({"GUIDED"})
    controller._go("APPROACH", 0.0)
    controller._go("EVAL_SLZ", 0.0)
    controller._go("DESCEND", 0.0)
    assert controller.expected_modes() == frozenset({"GUIDED"})
    controller._go("TOUCHDOWN", 0.0)
    assert controller.expected_modes() == frozenset({"GUIDED", "LAND"})
