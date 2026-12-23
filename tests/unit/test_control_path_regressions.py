"""Regression tests for the control path audit of 2026-12.

Each test runs one fault or operator sequence that the code before the audit
handled wrongly: stale data that was trusted, a console action that looked like
a pilot override, a limit that a special case skipped, or a cached mission that
no longer matched the vehicle.
"""

import math
import threading
from dataclasses import replace

import pytest

from gcs_helpers import box_mission, fast_stack, ground_ready, latlon, start_mission
from helpers import events_of, make_state, new_stack
from x500_companion.linkops import LinkOpError
from x500_companion.mission import MissionItem, items_match, mission_metrics, validate_mission
from x500_companion.safety import SafetyAction, SafetyEnvelope, Setpoint
from x500_companion.sim.loopback import mavlink2
from x500_companion.telemetry import MAV_LANDED_STATE_ON_GROUND, SENSOR_TIMEOUT_S, TelemetryStore

LOW_V = 14.2  # below the LiPo low threshold, above the critical one
CRITICAL_V = 13.0


@pytest.fixture()
def stack(tmp_path):
    sim_stack = fast_stack(tmp_path / "session")
    yield sim_stack
    sim_stack.orch.recorder.close()


def silence(stack, monkeypatch, *kinds):
    """These messages stop arriving, whatever rates the companion asks for. Returns the undo."""
    store = stack.client.telemetry
    real = store.handle
    monkeypatch.setattr(store, "handle", lambda msg, now: None if msg.get_type() in kinds else real(msg, now))
    return lambda: monkeypatch.setattr(store, "handle", real)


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


def test_a_command_that_timed_out_never_runs_later(stack, monkeypatch):
    stack.airborne(0.0, 0.0, 8.0)
    orch = stack.orch
    ran = []
    monkeypatch.setattr(orch, "_cmd_safe_land", lambda now, **params: ran.append(now) or {"ok": True})
    orch._run_thread = StalledLoop()
    late = orch.submit("safe_land", timeout_s=0.02)
    stop = orch.submit("rtl", timeout_s=0.02)
    orch._run_thread = None
    assert not late["ok"] and "withdrawn" in late["message"]
    assert not stop["ok"] and "stays queued" in stop["message"]
    stack.run(1.0)
    assert ran == [], "the withdrawn landing ran"
    assert stack.sim.mode_name == "RTL"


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


def test_a_landing_stops_when_the_rangefinder_goes_silent_and_land_finishes_it(tmp_path):
    stack = new_stack(tmp_path)
    stack.airborne(-14.0, 4.0, 6.0)
    assert stack.orch.command("safe_land")["ok"]
    assert stack.run(60.0, dt=0.1, until=lambda: stack.orch.slz.state == "DESCEND")
    stack.sim._intervals.pop(mavlink2.MAVLINK_MSG_ID_DISTANCE_SENSOR)
    assert stack.run(SENSOR_TIMEOUT_S + 0.2, dt=0.1, until=lambda: stack.orch.supervisor == "HOLD")
    assert events_of(stack, "SLZ_FAILED") and not events_of(stack, "TOUCHDOWN_HANDOFF") and stack.sim.armed
    assert stack.orch.command("land_now")["ok"]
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
    assert {"FLOW_STALE", "RANGE_OUT_OF_ENVELOPE"} <= set(reasons)


# Pilot authority ----------------------------------------------------------


@pytest.mark.parametrize("name, params", [("set_mode", {"mode": "GUIDED"}), ("rtl", {}), ("hold", {})])
def test_the_pilot_wins_over_a_command_queued_for_the_same_tick(stack, name, params):
    stack.airborne(0.0, 0.0, 8.0)
    lat, lon = latlon(stack, 30.0, 0.0)
    assert stack.orch.command("goto", lat=lat, lon=lon, alt_m=8.0)["ok"]
    stack.run(1.0)
    stack.sim.set_mode_name("LOITER")
    stack.sim._last_sent.pop(mavlink2.MAVLINK_MSG_ID_HEARTBEAT)  # reported in the next tick
    result = {}
    stack.orch._commands.put((name, params, threading.Event(), result))
    stack.run(0.05)
    assert stack.orch.safety.yielded and stack.orch.safety.yield_mode == "LOITER"
    assert not result["ok"] and result["code"] == "YIELDED_TO_PILOT"
    stack.run(3.0)
    assert stack.sim.mode_name == "LOITER" and len(events_of(stack, "PILOT_OVERRIDE")) == 1


# Disarm -------------------------------------------------------------------


@pytest.mark.parametrize(
    "landed, reported",
    [
        (True, {"range_m": 8.0}),  # the lidar sees the ground 8 m below
        (True, {"range_m": 13.0}),  # out of its window is high, not unknown
        (True, {"range_t": -1.0, "vd": 1.0}),
        (False, {"range_t": -1.0}),  # nothing says airborne, nothing says landed
    ],
)
def test_disarm_needs_a_landing_report_that_nothing_contradicts(stack, landed, reported):
    stack.airborne(0.0, 0.0, 8.0)
    state = stack.orch.state
    state.home_down = state.down  # the height above home has drifted to 0 m
    state.landed_state, state.landed_t = MAV_LANDED_STATE_ON_GROUND if landed else 0, stack.t
    for name, value in reported.items():
        setattr(state, name, value)
    assert state.alt_rel_home_m == 0.0 and state.ground_speed_ms < 0.1
    assert not stack.orch.command("disarm")["ok"]
    stack.run(0.5)
    assert stack.sim.armed


# HOLD verdicts under another flight mode ----------------------------------


def test_a_ceiling_breach_stops_an_auto_mission(stack):
    start_mission(stack)
    stack.run(4.0)
    stack.sim.down = -34.0
    stack.run(1.0)
    assert stack.sim.mode_name == "GUIDED" and stack.orch.supervisor == "HOLD"
    assert events_of(stack, "SAFETY_HOLD") and events_of(stack, "MISSION_ABORT")
    stack.run(6.0)  # and it comes back under the ceiling
    assert stack.sim.altitude_m <= 30.5 and not events_of(stack, "PILOT_OVERRIDE")


def test_a_lost_position_stops_a_mission_with_a_gps_restore_running(stack, monkeypatch):
    start_mission(stack)
    stack.run(4.0)
    silence(stack, monkeypatch, "LOCAL_POSITION_NED", "GPS_RAW_INT")
    assert stack.orch.command("gps_restore")["ok"]
    stack.run(6.0)
    assert stack.sim.mode_name == "GUIDED" and stack.orch.supervisor == "HOLD"
    assert not events_of(stack, "PILOT_OVERRIDE") and not stack.orch.safety.yielded


def test_a_lost_position_does_not_end_an_rtl_under_a_gps_restore(stack, monkeypatch):
    stack.airborne(30.0, 0.0, 8.0)
    assert stack.orch.command("rtl")["ok"]
    stack.run(1.0)
    silence(stack, monkeypatch, "LOCAL_POSITION_NED", "GPS_RAW_INT")
    assert stack.orch.command("gps_restore")["ok"]
    stack.run(6.0)
    assert stack.sim.mode_name == "RTL" and stack.orch.supervisor == "RTL"
    assert not events_of(stack, "PILOT_OVERRIDE")


@pytest.mark.parametrize("gps, mode", [(True, "RTL"), (False, "LAND")])
def test_a_mission_that_does_not_leave_auto_is_brought_down(stack, monkeypatch, gps, mode):
    start_mission(stack, box_mission(stack, size_m=30.0))
    stack.run(4.0)
    send = stack.client.set_mode
    monkeypatch.setattr(stack.client, "set_mode", lambda name: None if name == "GUIDED" else send(name))
    silence(stack, monkeypatch, "LOCAL_POSITION_NED", *([] if gps else ["GPS_RAW_INT"]))
    assert stack.run(8.0, until=lambda: stack.sim.mode_name == mode)
    stack.run(3.0)
    assert stack.sim.mode_name == mode and events_of(stack, "SAFETY_MODE_FALLBACK")
    assert not events_of(stack, "PILOT_OVERRIDE")


def test_a_position_lost_in_the_last_metre_leaves_the_landing_to_land(tmp_path, monkeypatch):
    stack = new_stack(tmp_path)
    stack.airborne(-14.0, 4.0, 6.0)
    assert stack.orch.command("safe_land")["ok"]
    assert stack.run(90.0, dt=0.1, until=lambda: stack.orch.slz.state == "TOUCHDOWN")
    silence(stack, monkeypatch, "LOCAL_POSITION_NED")
    stack.sim.down = -4.0  # high enough for the position to time out on the way down
    assert stack.run(20.0, dt=0.1, until=lambda: not stack.sim.armed)
    assert not events_of(stack, "PILOT_OVERRIDE") and events_of(stack, "SAFETY_LAND")
    stack.orch.recorder.close()


# Stale GPS ----------------------------------------------------------------


def test_a_gps_restore_waits_for_reports_that_keep_coming(stack, monkeypatch):
    stack.airborne(5.0, 0.0, 4.0)
    assert stack.orch.command("gps_restore")["ok"]
    stack.run(1.0)
    resume = silence(stack, monkeypatch, "GPS_RAW_INT")
    stack.run(8.0)
    assert stack.orch.state.gps_ok, "the last fix still reads good"
    assert not events_of(stack, "EKF_SOURCE_REQUEST")
    resume()
    assert stack.run(6.0, until=lambda: stack.orch.gps_denied.completed)
    assert len(events_of(stack, "SRC1_ACTIVE")) == 1


def test_a_gps_lost_after_the_switch_request_is_not_a_restored_gps(stack, monkeypatch):
    stack.airborne(5.0, 0.0, 4.0)
    monkeypatch.setattr(stack.client, "set_ekf_source_set", lambda source_set: None)  # no answer yet
    assert stack.orch.command("gps_restore")["ok"]
    assert stack.run(6.0, until=lambda: bool(events_of(stack, "EKF_SOURCE_REQUEST")))
    silence(stack, monkeypatch, "GPS_RAW_INT")
    stack.run(5.0)
    stack.orch.state.ekf_source_set, stack.orch.state.ekf_source_confirmed = 1, True  # the late answer
    stack.run(1.0)
    assert not events_of(stack, "SRC1_ACTIVE") and events_of(stack, "GPS_RESTORE_WAIT")


def test_a_low_battery_lands_when_the_gps_fix_is_old(stack, monkeypatch):
    stack.airborne(20.0, 0.0, 8.0)
    assert stack.orch.command("hold")["ok"]
    silence(stack, monkeypatch, "GPS_RAW_INT")
    stack.run(6.0)
    stack.sim.battery_voltage_override = LOW_V
    assert stack.run(10.0, until=lambda: stack.sim.mode_name in ("RTL", "LAND"))
    assert stack.sim.mode_name == "LAND"


# Battery reports ----------------------------------------------------------


@pytest.mark.parametrize("sys_millivolts", [65535, 0, None])
def test_battery_status_takes_over_when_sys_status_has_no_voltage(sys_millivolts):
    """After one good reading SYS_STATUS reports no voltage, or stops (None)."""
    store = TelemetryStore()

    def sys_status(millivolts, now):
        store.handle(mavlink2.MAVLink_sys_status_message(0, 0, 0, 0, millivolts, 1000, 50, 0, 0, 0, 0, 0, 0), now)

    sys_status(16000, 0.0)
    for tick in range(1, 23):
        now = tick * 0.5
        if sys_millivolts is not None:
            sys_status(sys_millivolts, now)
        cells = [13000] + [65535] * 9
        store.handle(mavlink2.MAVLink_battery_status_message(0, 0, 1, 32767, cells, 1000, 100, -1, 50), now)
    assert store.state.batt_voltage == pytest.approx(13.0) and store.state.batt_t == 11.0
    sys_status(12900, 11.1)  # and SYS_STATUS wins again once it has a voltage
    assert store.state.batt_voltage == pytest.approx(12.9)


@pytest.mark.parametrize("last_age_s", [0.0, 60.0])
def test_one_critical_sample_never_lands_the_vehicle(last_age_s):
    env = SafetyEnvelope()
    for tick in range(0, 200):
        now = 100.0 + 0.05 * tick
        env.evaluate(make_state(now, batt_voltage=CRITICAL_V, batt_t=100.0 - last_age_s), now, engaged=True)
    assert not env.battery_critical and not env.battery_low
    # Fresh reports of the same voltage do.
    for tick in range(0, 4):
        now = 120.0 + 0.5 * tick
        verdict = env.evaluate(make_state(now, batt_voltage=CRITICAL_V), now, engaged=True)
    assert verdict.action == SafetyAction.LAND


# Mission readback, transfers and home -------------------------------------


def store_differently(stack, change):
    """The vehicle keeps something else than it was sent: change(items) runs before each readback."""
    server = stack.sim.missions
    real = server._rx_mission_request_list
    server._rx_mission_request_list = lambda msg: (change(server.items), real(msg))


@pytest.mark.parametrize("stored_alt, code, start_code", [
    (math.nan, "READBACK_MISMATCH", "INVALID_PARAM"),
    (30.01, "READBACK_INVALID", "ALTITUDE_CEILING"),  # within the comparison tolerance of 30 m
])
def test_a_readback_outside_the_limits_is_never_verified(stack, stored_alt, code, start_code):
    orch = stack.orch
    ground_ready(stack)
    store_differently(stack, lambda items: items[1].update(z=stored_alt))
    result = orch.mission_upload(box_mission(stack, alt_m=30.0))
    assert not result["ok"] and result["code"] == code and not result["verified"]
    assert not result["validation"]["ok"] and not orch.vehicle_mission_verified
    assert orch.mission_download()["validation"]["ok"] is False and not orch.vehicle_mission_verified
    orch.command("arm")
    stack.run(1.0)
    assert orch.command("mission_start")["code"] == start_code
    stack.run(1.0)
    assert stack.sim.mode_name == "GUIDED"


def test_a_mission_drawn_on_the_ceiling_survives_the_wire(tmp_path):
    """30.1 is not a float32: the vehicle stores 30.1000004."""
    stack = fast_stack(tmp_path / "session")
    stack.orch.config = replace(stack.orch.config, safety=replace(stack.orch.config.safety, alt_ceiling_m=30.1))
    ground_ready(stack)
    assert stack.orch.mission_upload(box_mission(stack, alt_m=30.1))["verified"]
    stack.orch.recorder.close()


def test_two_missions_that_are_not_numbers_do_not_match():
    broken = [MissionItem("TAKEOFF", alt_m=math.nan)]
    assert items_match(broken, broken) == ["item 1: a field is not a finite number"]


class WatchedLock:
    """Wraps a lock and calls on_wait before a caller blocks on it."""

    def __init__(self, lock, on_wait):
        self._lock, self._on_wait = lock, on_wait
        self.release, self.locked = lock.release, lock.locked

    def acquire(self, timeout=-1):
        if self._lock.acquire(blocking=False):
            return True
        self._on_wait()
        return self._lock.acquire(timeout=timeout)


def test_a_slow_download_cannot_overwrite_a_newer_upload(stack, monkeypatch):
    orch = stack.orch
    ground_ready(stack)
    assert orch.mission_upload(box_mission(stack, alt_m=8.0))["ok"]
    # The deadlines only bound a failure. The upload settles when it waits for the download or is done.
    read, resume, settled = threading.Event(), threading.Event(), threading.Event()
    outcome = []
    transfer = orch.mission.download

    def paused_after_the_transfer():
        wire = transfer()
        if not read.is_set():
            read.set()
            assert resume.wait(60.0)
        return wire

    def settle(how):
        outcome.append(how)
        settled.set()

    def upload_newer():
        try:
            orch.mission_upload(box_mission(stack, alt_m=22.0))
        finally:
            settle("done")

    gate = orch._mission_gate
    monkeypatch.setattr(gate, "_lock", WatchedLock(gate._lock, lambda: settle("waiting")))
    monkeypatch.setattr(orch.mission, "download", paused_after_the_transfer)
    download = threading.Thread(target=orch.mission_download, daemon=True)
    upload = threading.Thread(target=upload_newer, daemon=True)
    download.start()
    try:
        assert read.wait(20.0)
        upload.start()
        assert settled.wait(20.0) and outcome[0] == "waiting", "the upload did not wait for the download"
    finally:
        resume.set()
    download.join(20.0)
    upload.join(20.0)
    assert not download.is_alive() and not upload.is_alive()
    assert stack.sim.missions.items[1]["z"] == 22.0
    assert orch.vehicle_mission[0].alt_m == 22.0 and orch.vehicle_mission_verified


def test_altitudes_above_sea_level_are_checked_against_the_home_of_now(stack):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    assert orch.mission_upload(box_mission(stack, alt_m=20.0))["ok"]
    for item in sim.missions.items[1:5]:
        item.update(frame=mavlink2.MAV_FRAME_GLOBAL, z=604.0)
    assert orch.mission_download()["validation"]["ok"] and orch.vehicle_mission_verified
    assert [item.alt_m for item in orch.vehicle_mission[:4]] == [20.0] * 4
    revision = orch.mission_revision
    sim.home_alt_m = 569.0
    orch.command("arm")
    stack.run(2.0)
    assert orch.state.home_alt_m == 569.0
    refused = orch.command("mission_start")
    assert refused["code"] == "ALTITUDE_CEILING" and "35.0 m" in refused["message"]
    assert not orch.mission_status()["verified"] and orch.mission_revision > revision
    # Home back up: the same mission is 20 m above it again.
    sim.home_alt_m = 584.0
    stack.run(2.0)
    assert orch.vehicle_mission_verified and orch.command("mission_start")["ok"]


def test_a_loiter_without_a_radius_is_estimated_on_the_circle_it_flies(stack):
    ground_ready(stack)
    home = stack.orch._home_point()
    lat, lon = latlon(stack, 12.0, 0.0)
    given = MissionItem("LOITER_TURNS", lat=lat, lon=lon, alt_m=8.0, turns=100.0, radius_m=10.0)
    default = replace(given, radius_m=0.0)
    metrics = mission_metrics([default], home)
    assert metrics == mission_metrics([given], home)
    assert metrics["horizontal_distance_m"] > 6000.0 and metrics["max_distance_from_home_m"] == pytest.approx(22.0, abs=0.1)
    assert not any(pack["within_endurance"] for pack in metrics["batteries"].values())
    # The fence measures the same circle (test_mission_planning.py covers when it refuses one).
    far = latlon(stack, 40.0, 0.0)
    (error,) = validate_mission([replace(default, lat=far[0], lon=far[1])], home).errors
    assert error["distance_m"] == pytest.approx(50.0, abs=0.1)


def test_the_bench_vehicle_flies_a_loiter_without_a_radius(stack):
    lat, lon = latlon(stack, 15.0, 0.0)
    start_mission(stack, [
        MissionItem("TAKEOFF", alt_m=5.0),
        MissionItem("LOITER_TURNS", lat=lat, lon=lon, alt_m=5.0, turns=1.0),
        MissionItem("RTL"),
    ])
    assert stack.run(40.0, until=lambda: stack.sim.missions.current == 2)
    began, radii = stack.t, []
    assert stack.run(60.0, until=lambda: radii.append(math.hypot(stack.sim.north - 15.0, stack.sim.east)) or stack.sim.missions.current == 3)
    assert stack.t - began > 15.0, "one turn of 63 m at 3 m/s"
    assert max(radii[-100:]) < 11.5 and min(radii[-100:]) > 7.0
