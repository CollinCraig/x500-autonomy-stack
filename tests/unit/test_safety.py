import math

import pytest

from helpers import make_state
from x500_companion.config import SafetyConfig
from x500_companion.safety import GUIDED_ONLY, SafetyAction, SafetyEnvelope, Setpoint
from x500_companion.telemetry import COPTER_MODES

NON_GUIDED_MODES = sorted(name for name in COPTER_MODES.values() if name != "GUIDED")


def test_defaults_match_the_x500_bringup_envelope():
    cfg = SafetyConfig()
    assert cfg.alt_ceiling_m == 30.0
    assert cfg.geofence_radius_m == 50.0
    assert (cfg.batt_low_v, cfg.batt_critical_v) == (14.4, 14.0)
    liion = SafetyConfig.liion_4s()
    assert liion.batt_low_v < cfg.batt_low_v and liion.batt_critical_v < cfg.batt_critical_v


def test_healthy_guided_flight_allows_setpoints():
    env = SafetyEnvelope()
    verdict = env.evaluate(make_state(), 100.0, engaged=True)
    assert verdict.allow_setpoints and verdict.action == SafetyAction.NONE and verdict.reasons == ()


# Altitude ---------------------------------------------------------------


def test_position_target_above_the_ceiling_is_clamped_to_30_m():
    env = SafetyEnvelope()
    out, notes = env.filter_setpoint(Setpoint.position(5.0, 5.0, -45.0), make_state())
    assert out.down == pytest.approx(-30.0)
    assert "CEILING_CLAMP" in notes and env.clamp_count == 1


def test_ceiling_is_relative_to_home_height():
    env = SafetyEnvelope()
    state = make_state(home_down=2.0)
    out, _ = env.filter_setpoint(Setpoint.position(0.0, 0.0, -40.0), state)
    assert out.down == pytest.approx(2.0 - 30.0)


def test_position_target_below_the_floor_is_raised():
    env = SafetyEnvelope()
    out, notes = env.filter_setpoint(Setpoint.position(0.0, 0.0, -0.1), make_state())
    assert out.down == pytest.approx(-SafetyConfig().alt_floor_m)
    assert "FLOOR_CLAMP" in notes


def test_target_inside_the_envelope_is_untouched():
    env = SafetyEnvelope()
    sp = Setpoint.position(10.0, -10.0, -12.0, yaw=1.0)
    out, notes = env.filter_setpoint(sp, make_state())
    assert out == sp and notes == () and env.clamp_count == 0


def test_climb_velocity_is_removed_at_the_ceiling():
    env = SafetyEnvelope()
    out, notes = env.filter_setpoint(Setpoint.velocity(0.0, 0.0, -1.0), make_state(down=-30.5))
    assert out.vd == 0.0 and "CEILING_VELOCITY_CLAMP" in notes


def test_descent_velocity_is_removed_at_the_floor():
    env = SafetyEnvelope()
    out, notes = env.filter_setpoint(Setpoint.velocity(0.0, 0.0, 0.5), make_state(down=-0.5, range_m=0.5))
    assert out.vd == 0.0 and "FLOOR_VELOCITY_CLAMP" in notes


def test_vehicle_far_above_the_ceiling_forces_a_hold():
    env = SafetyEnvelope()
    verdict = env.evaluate(make_state(down=-33.0), 100.0, engaged=True)
    assert verdict.action == SafetyAction.HOLD and verdict.ceiling_breach
    assert "ALTITUDE_CEILING_BREACH" in verdict.reasons


# Geofence ---------------------------------------------------------------


def test_position_target_outside_the_fence_is_pulled_onto_it():
    env = SafetyEnvelope()
    out, notes = env.filter_setpoint(Setpoint.position(60.0, 80.0, -10.0), make_state())
    assert math.hypot(out.north, out.east) == pytest.approx(48.0)
    assert math.atan2(out.east, out.north) == pytest.approx(math.atan2(80.0, 60.0))
    assert "GEOFENCE_CLAMP" in notes


def test_fence_is_centred_on_home_not_on_the_ekf_origin():
    env = SafetyEnvelope()
    state = make_state(home_north=20.0, home_east=0.0)
    out, _ = env.filter_setpoint(Setpoint.position(100.0, 0.0, -10.0), state)
    assert out.north == pytest.approx(20.0 + 48.0)


def test_outward_velocity_is_removed_at_the_fence_but_inward_is_kept():
    env = SafetyEnvelope()
    at_fence = make_state(north=48.5, east=0.0)
    out, notes = env.filter_setpoint(Setpoint.velocity(2.0, 1.0, 0.0), at_fence)
    assert out.vn == pytest.approx(0.0, abs=1e-9) and out.ve == pytest.approx(1.0)
    assert "GEOFENCE_VELOCITY_CLAMP" in notes
    inward, notes = env.filter_setpoint(Setpoint.velocity(-2.0, 0.0, 0.0), at_fence)
    assert inward.vn == pytest.approx(-2.0) and notes == ()


def test_geofence_breach_commands_rtl_only_while_engaged():
    env = SafetyEnvelope()
    outside = make_state(north=51.0)
    idle = env.evaluate(outside, 100.0, engaged=False)
    assert idle.geofence_breach and idle.action == SafetyAction.NONE
    engaged = env.evaluate(outside, 100.0, engaged=True)
    assert engaged.action == SafetyAction.RTL and not engaged.allow_setpoints
    assert "GEOFENCE_BREACH" in engaged.reasons


def test_speed_and_vertical_rate_limits():
    env = SafetyEnvelope()
    out, notes = env.filter_setpoint(Setpoint.velocity(6.0, 8.0, -4.0), make_state())
    assert math.hypot(out.vn, out.ve) == pytest.approx(3.0)
    assert out.vd == pytest.approx(-1.5)
    assert {"SPEED_CLAMP", "CLIMB_RATE_CLAMP"} <= set(notes)
    out, notes = env.filter_setpoint(Setpoint.velocity(0.0, 0.0, 3.0), make_state())
    assert out.vd == pytest.approx(1.0) and "DESCENT_RATE_CLAMP" in notes


def test_posvel_target_gets_both_clamps():
    env = SafetyEnvelope()
    out, notes = env.filter_setpoint(Setpoint.posvel(90.0, 0.0, -50.0, 9.0, 0.0, 0.0, yaw=0.3), make_state())
    assert out.north == pytest.approx(48.0) and out.down == pytest.approx(-30.0) and out.vn == pytest.approx(3.0)
    assert out.yaw == pytest.approx(0.3)
    assert {"GEOFENCE_CLAMP", "CEILING_CLAMP", "SPEED_CLAMP"} <= set(notes)


# Battery ----------------------------------------------------------------


def test_low_battery_commands_rtl_after_the_debounce():
    env = SafetyEnvelope()
    assert env.evaluate(make_state(100.0, batt_voltage=14.3), 100.0, engaged=True).action == SafetyAction.NONE
    assert env.evaluate(make_state(102.0, batt_voltage=14.3), 102.0, engaged=True).action == SafetyAction.NONE
    verdict = env.evaluate(make_state(103.1, batt_voltage=14.3), 103.1, engaged=True)
    assert verdict.action == SafetyAction.RTL and verdict.battery_low and not verdict.allow_setpoints


def test_short_voltage_sag_does_not_trip_the_low_battery_guard():
    env = SafetyEnvelope()
    env.evaluate(make_state(100.0, batt_voltage=14.2), 100.0, engaged=True)
    env.evaluate(make_state(101.0, batt_voltage=15.6), 101.0, engaged=True)
    verdict = env.evaluate(make_state(103.5, batt_voltage=14.2), 103.5, engaged=True)
    assert verdict.action == SafetyAction.NONE and not env.battery_low


def test_critical_battery_commands_land_and_outranks_low():
    env = SafetyEnvelope()
    env.evaluate(make_state(100.0, batt_voltage=13.8), 100.0, engaged=True)
    verdict = env.evaluate(make_state(101.1, batt_voltage=13.8), 101.1, engaged=True)
    assert verdict.action == SafetyAction.LAND and verdict.battery_critical
    later = env.evaluate(make_state(104.0, batt_voltage=13.8), 104.0, engaged=True)
    assert later.action == SafetyAction.LAND and later.battery_low and later.battery_critical


def test_critical_battery_stays_latched_after_the_voltage_recovers():
    env = SafetyEnvelope()
    env.evaluate(make_state(100.0, batt_voltage=13.5), 100.0, engaged=True)
    env.evaluate(make_state(101.5, batt_voltage=13.5), 101.5, engaged=True)
    verdict = env.evaluate(make_state(110.0, batt_voltage=15.0), 110.0, engaged=True)
    assert verdict.battery_critical and verdict.action == SafetyAction.LAND


def test_missing_battery_telemetry_does_not_trip_the_guard():
    env = SafetyEnvelope()
    env.evaluate(make_state(100.0, batt_voltage=0.0, batt_t=-1.0), 100.0, engaged=True)
    verdict = env.evaluate(make_state(110.0, batt_voltage=0.0, batt_t=-1.0), 110.0, engaged=True)
    assert verdict.action == SafetyAction.NONE and verdict.allow_setpoints


# Heartbeat watchdog -----------------------------------------------------


def test_heartbeat_timeout_disengages_autonomy():
    env = SafetyEnvelope()
    state = make_state(now=100.0)
    assert env.evaluate(state, 101.9, engaged=True).allow_setpoints
    verdict = env.evaluate(state, 102.1, engaged=True)
    assert verdict.action == SafetyAction.DISENGAGE and not verdict.allow_setpoints and verdict.link_lost
    assert env.link_lost


def test_link_loss_stays_latched_until_the_operator_re_engages():
    env = SafetyEnvelope()
    env.evaluate(make_state(now=100.0), 103.0, engaged=True)
    back = make_state(now=104.0)
    verdict = env.evaluate(back, 104.1, engaged=True)
    assert not verdict.allow_setpoints and "LINK_LOST_LATCHED" in verdict.reasons
    assert env.can_start(back, 104.1)[0] is False
    ok, _ = env.request_engage(back, 104.1)
    assert ok and env.evaluate(back, 104.2, engaged=True).allow_setpoints


def test_never_connected_link_blocks_setpoints():
    env = SafetyEnvelope()
    verdict = env.evaluate(make_state(last_heartbeat_t=-1.0), 5.0, engaged=True)
    assert not verdict.allow_setpoints and verdict.link_lost


# Pilot override ---------------------------------------------------------


@pytest.mark.parametrize("mode", NON_GUIDED_MODES)
def test_every_non_guided_mode_yields_to_the_pilot_at_once(mode):
    env = SafetyEnvelope()
    assert env.evaluate(make_state(), 100.0, engaged=True).allow_setpoints
    verdict = env.evaluate(make_state(mode=mode), 100.05, engaged=True)
    assert verdict.action == SafetyAction.YIELD
    assert not verdict.allow_setpoints and verdict.yielded
    assert env.yielded and env.yield_mode == mode


@pytest.mark.parametrize("mode", ["LOITER", "ALT_HOLD", "STABILIZE", "RTL", "LAND", "BRAKE"])
def test_yield_latch_survives_the_return_to_guided(mode):
    env = SafetyEnvelope()
    env.evaluate(make_state(mode=mode), 100.0, engaged=True)
    for t in (100.1, 101.0, 105.0):
        verdict = env.evaluate(make_state(t), t, engaged=True)
        assert verdict.action == SafetyAction.YIELD and not verdict.allow_setpoints
    assert env.can_start(make_state(105.0), 105.0) == (False, "YIELDED_TO_PILOT: re-engage required")


def test_re_engage_is_refused_outside_guided_and_accepted_in_guided():
    env = SafetyEnvelope()
    loiter = make_state(mode="LOITER")
    env.evaluate(loiter, 100.0, engaged=True)
    ok, why = env.request_engage(loiter, 100.5)
    assert not ok and "LOITER" in why and env.yielded
    ok, _ = env.request_engage(make_state(101.0), 101.0)
    assert ok and not env.yielded and env.yield_mode is None
    assert env.evaluate(make_state(101.0), 101.1, engaged=True).allow_setpoints


def test_mode_change_while_idle_does_not_latch():
    env = SafetyEnvelope()
    verdict = env.evaluate(make_state(mode="LOITER"), 100.0, engaged=False)
    assert not env.yielded and verdict.action == SafetyAction.NONE and not verdict.allow_setpoints


def test_companion_requested_land_is_not_a_pilot_override():
    env = SafetyEnvelope()
    touchdown_modes = frozenset({"GUIDED", "LAND"})
    verdict = env.evaluate(make_state(mode="LAND"), 100.0, engaged=True, expected_modes=touchdown_modes)
    assert not env.yielded and verdict.action == SafetyAction.NONE
    # A pilot mode during the companion's LAND handoff still yields.
    verdict = env.evaluate(make_state(mode="LOITER"), 100.1, engaged=True, expected_modes=touchdown_modes)
    assert env.yielded and verdict.action == SafetyAction.YIELD


def test_default_expected_mode_is_guided_only():
    assert GUIDED_ONLY == frozenset({"GUIDED"})


# Start gate -------------------------------------------------------------


@pytest.mark.parametrize(
    "overrides,fragment",
    [
        ({"mode": "LOITER"}, "GUIDED"),
        ({"armed": False}, "disarmed"),
        ({"north": 55.0}, "geofence"),
        ({"last_heartbeat_t": 90.0}, "heartbeat"),
    ],
)
def test_start_gate_refusals(overrides, fragment):
    env = SafetyEnvelope()
    ok, why = env.can_start(make_state(**overrides), 100.0)
    assert not ok and fragment in why


def test_start_gate_accepts_a_healthy_guided_hover():
    assert SafetyEnvelope().can_start(make_state(), 100.0) == (True, "ok")
