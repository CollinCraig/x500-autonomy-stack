"""Regression tests for the outside review of 2026-12: holds, mission aborts and safety retries.

Each test runs one fault that the code before the review handled wrongly: a
hold that did not stop the vehicle, an AUTO that flew on after its abort, a
retry on old data, or a mission that no longer matched its checks.
"""

import math
from dataclasses import replace

import pytest

from gcs_helpers import armed_on_ground, box_mission, fast_stack, ground_ready, latlon, start_mission
from helpers import events_of, make_state, new_stack
from x500_companion.mission import MissionItem, WireItem, item_to_wire, items_match
from x500_companion.safety import SafetyEnvelope, Setpoint
from x500_companion.sim.loopback import mavlink2
from x500_companion.telemetry import MODE_NUMBERS

LOW_V = 14.2  # below the LiPo low threshold, above the critical one
HEARTBEAT = mavlink2.MAVLINK_MSG_ID_HEARTBEAT


@pytest.fixture()
def stack(tmp_path):
    sim_stack = fast_stack(tmp_path / "session")
    yield sim_stack
    sim_stack.orch.recorder.close()


def silence(stack, monkeypatch, *kinds):
    """These messages stop arriving. Returns the undo."""
    store = stack.client.telemetry
    real = store.handle
    monkeypatch.setattr(store, "handle", lambda msg, now: None if msg.get_type() in kinds else real(msg, now))
    return lambda: monkeypatch.setattr(store, "handle", real)


def link_faults(stack, ignore=()):
    """The autopilot never sees DO_SET_MODE for the ignored modes, and MISSION_START waits for release()."""
    real = stack.sim._rx_command_long
    faults = {"ignore": set(ignore), "hold_start": False, "held": [], "deliver": real}

    def rx(msg):
        command = int(msg.command)
        if command == mavlink2.MAV_CMD_DO_SET_MODE and int(msg.param2) in {MODE_NUMBERS[m] for m in faults["ignore"]}:
            return
        if command == mavlink2.MAV_CMD_MISSION_START and faults["hold_start"]:
            faults["held"].append(msg)
            return
        real(msg)

    def release():
        faults["hold_start"] = False
        for msg in faults["held"][:1]:
            real(msg)

    stack.sim._rx_command_long = rx
    return faults, release


def sent_modes(stack, monkeypatch):
    """Every mode the companion requests, with the time."""
    calls = []
    real = stack.client.set_mode
    monkeypatch.setattr(stack.client, "set_mode", lambda name: (calls.append((stack.t, name)), real(name)))
    return calls


def goto_30m(stack):
    stack.airborne(0.0, 0.0, 8.0)
    lat, lon = latlon(stack, 30.0, 0.0)
    assert stack.orch.command("goto", lat=lat, lon=lon, alt_m=8.0)["ok"]
    stack.run(3.0)
    assert stack.sim.vn > 2.0


def pending_start(stack, items=None):
    """A mission start is sent from a hover, and the vehicle has not acted on it yet."""
    ground_ready(stack)
    assert stack.orch.mission_upload(items or box_mission(stack))["ok"]
    faults, release = link_faults(stack)
    faults["hold_start"] = True
    stack.airborne(0.0, 0.0, 8.0)
    assert stack.orch.command("mission_start")["ok"]
    stack.run(0.3)
    assert faults["held"] and stack.orch.state.mode == "GUIDED"
    return faults, release


def pending_safety_stop(stack, ignore=("GUIDED",)):
    """The envelope stops a mission in AUTO, and the vehicle does not leave AUTO."""
    start_mission(stack)
    stack.run(4.0)
    faults, _ = link_faults(stack, ignore)
    stack.sim.down = -34.0
    assert stack.run(1.0, until=lambda: stack.orch.supervisor == "HOLD")
    assert events_of(stack, "SAFETY_HOLD") and stack.sim.mode_name == "AUTO"
    return faults


# A hold without a position ------------------------------------------------


@pytest.mark.parametrize("operator_hold", [False, True])
@pytest.mark.parametrize("lost_frames", [0, 2])
def test_a_hold_without_a_position_stops_the_vehicle(stack, monkeypatch, operator_hold, lost_frames):
    goto_30m(stack)
    resume = silence(stack, monkeypatch, "LOCAL_POSITION_NED")
    real = stack.sim._rx_set_position_target_local_ned
    lost = []

    def lossy(msg):
        if len(lost) < lost_frames:
            lost.append(msg)
        else:
            real(msg)

    monkeypatch.setattr(stack.sim, "_rx_set_position_target_local_ned", lossy)
    # The operator taps HOLD in the last tick in which the old position still counts.
    timeout_s = stack.orch.config.safety.position_timeout_s
    assert stack.run(4.0, until=lambda: stack.orch.state.position_age(stack.t + 0.05) > timeout_s)
    if operator_hold:
        assert stack.orch.command("hold")["ok"]
    stack.run(4.0)
    assert stack.orch.supervisor == "HOLD" and stack.orch.last_verdict.position_invalid
    stopped = stack.sim.north
    assert math.hypot(stack.sim.vn, stack.sim.ve) < 0.05 and stopped < 25.0
    stack.run(5.0)
    assert stack.sim.north == pytest.approx(stopped, abs=0.05)
    # The position is back: the hold target is where the vehicle stands, not where it was.
    resume()
    stack.run(5.0)
    assert stack.client.setpoint_log[-1].kind == "position"
    assert stack.client.setpoint_log[-1].north == pytest.approx(stopped, abs=0.2)
    assert stack.sim.north == pytest.approx(stopped, abs=0.2)
    sent = stack.client.setpoints_sent
    stack.run(3.0)
    assert stack.client.setpoints_sent == sent, "an established hold goes quiet"


def test_an_established_hold_is_left_alone_when_the_position_stops(stack, monkeypatch):
    stack.airborne(0.0, 0.0, 8.0)
    assert stack.orch.command("hold")["ok"]
    stack.run(3.0)
    sent = stack.client.setpoints_sent
    silence(stack, monkeypatch, "LOCAL_POSITION_NED")
    stack.run(5.0)
    assert stack.orch.last_verdict.position_invalid and stack.client.setpoints_sent == sent
    assert stack.sim.target["kind"] == "position"


def test_a_gps_restore_does_not_hold_up_the_stop(stack, monkeypatch):
    goto_30m(stack)
    silence(stack, monkeypatch, "LOCAL_POSITION_NED", "GPS_RAW_INT")
    stack.run(1.8)
    assert stack.orch.command("hold")["ok"] and stack.orch.command("gps_restore")["ok"]
    stack.run(4.0)
    assert math.hypot(stack.sim.vn, stack.sim.ve) < 0.05 and stack.sim.north < 25.0


def test_a_stop_passes_the_envelope_without_a_position():
    env = SafetyEnvelope()
    stale = make_state(110.0, local_t=100.0)
    stop = Setpoint.velocity(0.0, 0.0, 0.0)
    assert env.filter_setpoint(stop, stale, 110.0) == (stop, ()) and env.clamp_count == 0


# Aborts of a mission ------------------------------------------------------


def test_an_old_guided_heartbeat_does_not_confirm_a_safety_stop(stack):
    faults, release = pending_start(stack)
    orch, sim = stack.orch, stack.sim
    faults["ignore"].add("GUIDED")
    sim.down = -34.0
    assert stack.run(1.0, until=lambda: orch.supervisor == "HOLD")
    # The last heartbeat says GUIDED, the next one comes after the settle time and says AUTO.
    period = sim._intervals.pop(HEARTBEAT)
    stack.run(1.0)
    release()
    stack.run(0.6)
    assert sim.mode_name == "AUTO" and orch.state.mode == "GUIDED"
    sim._intervals[HEARTBEAT] = period
    assert stack.run(3.0, until=lambda: sim.mode_name == "RTL"), orch.autonomy_state
    stack.run(5.0)
    assert orch.supervisor == "RTL" and not events_of(stack, "PILOT_OVERRIDE")


def test_a_late_auto_after_a_confirmed_abort_is_stopped_again(stack):
    _, release = pending_start(stack)
    orch, sim = stack.orch, stack.sim
    assert orch.command("hold")["ok"]
    stack.run(2.2)
    assert not orch._hold_wait_guided and orch.supervisor == "HOLD"
    release()
    assert stack.run(1.0, until=lambda: orch.state.mode == "AUTO")
    stack.run(6.0)
    assert sim.mode_name == "GUIDED" and orch.supervisor == "HOLD" and not orch.safety.yielded
    # That start is used up: AUTO from here on is the pilot's.
    sim.set_mode_name("AUTO")
    stack.run(1.0)
    assert orch.safety.yielded and sim.mode_name == "AUTO"


@pytest.mark.parametrize("name, params, accepted", [
    ("hold", {}, True), ("set_mode", {"mode": "GUIDED"}, True), ("engage", {}, False), ("safe_land", {}, False)
])
def test_no_command_after_a_hold_loses_a_start_that_is_still_on_its_way(stack, name, params, accepted):
    faults, release = pending_start(stack)
    assert stack.orch.command("hold")["ok"]
    stack.run(0.2)
    assert stack.orch.command(name, **params)["ok"] is accepted
    release()
    stack.run(6.0)
    assert stack.sim.mode_name == "GUIDED" and stack.orch.supervisor == "HOLD"
    assert not events_of(stack, "PILOT_OVERRIDE")


@pytest.mark.parametrize("name, params", [
    ("set_mode", {"mode": "LOITER"}), ("set_mode", {"mode": "GUIDED"}), ("engage", {}), ("gps_restore", {}),
    ("safe_land", {}), ("guided_takeoff", {}), ("takeoff", {}), ("mission_start", {}),
])
def test_no_console_command_cancels_a_safety_stop(stack, name, params):
    pending_safety_stop(stack, ignore=("GUIDED", "LOITER"))
    result = stack.orch.command(name, **params)
    assert not result["ok"], result
    assert stack.run(5.0, until=lambda: stack.sim.mode_name == "RTL"), stack.orch.supervisor
    assert stack.orch.supervisor == "RTL" and not events_of(stack, "PILOT_OVERRIDE")


@pytest.mark.parametrize("name, params, gps, mode", [
    ("rtl", {}, True, "RTL"),
    ("rtl", {}, False, "LAND"),
    ("set_mode", {"mode": "RTL"}, True, "RTL"),
    ("land_now", {}, True, "LAND"),
])
def test_an_operator_rtl_or_land_escalates_a_safety_stop(stack, monkeypatch, name, params, gps, mode):
    faults = pending_safety_stop(stack, ignore=("GUIDED", "RTL", "LAND"))
    if not gps:
        stack.orch.state.gps_t = -1.0
        silence(stack, monkeypatch, "GPS_RAW_INT")
    result = stack.orch.command(name, **params)
    assert result["ok"] and mode in result["message"]
    assert stack.orch._safety_mode_in_force() == mode, "followed up as a safety request"
    stack.run(1.5)
    faults["ignore"].clear()
    assert stack.run(2.0, until=lambda: stack.sim.mode_name == mode)
    assert not events_of(stack, "PILOT_OVERRIDE") and not events_of(stack, "SAFETY_MODE_OVERRIDDEN")


def test_the_pilot_still_wins_over_a_safety_stop(stack, monkeypatch):
    pending_safety_stop(stack)
    stack.sim.set_mode_name("LOITER")
    assert stack.run(1.0, until=lambda: stack.orch.safety.yielded)
    modes = sent_modes(stack, monkeypatch)
    stack.run(6.0)
    assert stack.sim.mode_name == "LOITER" and modes == [] and not stack.orch._safety_stop_pending()


def test_a_safety_stop_survives_a_link_loss(stack):
    pending_safety_stop(stack)
    orch, sim = stack.orch, stack.sim
    sim.silent = True
    assert stack.run(4.0, until=lambda: orch.fault_reason == "LINK_LOST")
    sim.set_mode_name("AUTO")
    sim.silent = False
    assert stack.run(5.0, until=lambda: sim.mode_name in ("RTL", "LAND"))
    assert orch.supervisor == "FAULT" and not events_of(stack, "SAFETY_MODE_OVERRIDDEN")


def test_a_late_auto_does_not_end_a_safety_rtl(stack):
    """The battery runs low between the start and the AUTO report."""
    faults, release = pending_start(stack)
    faults["ignore"] |= {"RTL", "LAND"}
    stack.orch.safety.battery_low = True
    stack.run(0.1)
    assert stack.orch._safety_mode_in_force() == "RTL"
    release()
    stack.run(1.5)
    assert stack.sim.mode_name == "AUTO" and stack.orch._safety_mode_in_force() == "RTL"
    faults["ignore"].clear()
    assert stack.run(3.0, until=lambda: stack.sim.mode_name in ("RTL", "LAND"))
    assert not events_of(stack, "PILOT_OVERRIDE") and not events_of(stack, "SAFETY_MODE_OVERRIDDEN")


# Starts and GUIDED requests that arrive one by one ------------------------


def two_starts_on_the_way(stack):
    """START and its first retry are sent and held back on the link, then the operator taps HOLD."""
    faults, _ = pending_start(stack)
    stack.run(1.0)
    assert len(faults["held"]) == 2
    assert stack.orch.command("hold")["ok"]
    stack.run(2.2)
    assert stack.orch.supervisor == "HOLD" and not stack.orch._hold_wait_guided
    return faults


def arrives(stack, faults, index):
    faults["deliver"](faults["held"][index])
    assert stack.sim.mode_name == "AUTO"
    assert stack.run(1.5, until=lambda: stack.orch.state.mode == "AUTO")


@pytest.mark.parametrize("gap_s", [2.5, 5.5])
def test_every_start_of_an_invalid_mission_is_stopped(stack, gap_s):
    amsl_mission(stack)
    orch, sim = stack.orch, stack.sim
    stack.airborne(0.0, 0.0, 8.0)
    faults, _ = link_faults(stack)
    faults["hold_start"] = True
    assert orch.command("mission_start")["ok"]
    stack.run(1.3)
    assert len(faults["held"]) == 2
    move_home(stack)
    faults["ignore"].add("GUIDED")  # not before AUTO has been reported
    assert stack.run(1.0, until=lambda: orch.supervisor == "HOLD")
    arrives(stack, faults, 0)
    faults["ignore"].clear()
    stack.run(gap_s)
    assert sim.mode_name == "GUIDED" and orch.supervisor == "HOLD"
    arrives(stack, faults, 1)
    stack.run(5.0)
    assert sim.mode_name == "GUIDED" and orch.supervisor == "HOLD" and not orch.safety.yielded
    assert not events_of(stack, "PILOT_OVERRIDE") and sim.altitude_m < 12.0


def test_a_late_start_stops_the_manoeuvre_that_was_begun_since(stack):
    faults = two_starts_on_the_way(stack)
    lat, lon = latlon(stack, 30.0, 0.0)
    assert stack.orch.command("goto", lat=lat, lon=lon, alt_m=8.0)["ok"]
    stack.run(1.0)
    arrives(stack, faults, 0)
    stack.run(4.0)
    assert stack.sim.mode_name == "GUIDED" and stack.orch.supervisor == "HOLD" and stack.orch.active is None
    assert not stack.orch.safety.yielded and stack.sim.north < 20.0


@pytest.mark.parametrize("operator", [False, True])
def test_an_rtl_goes_on_after_every_late_start(stack, operator):
    faults = two_starts_on_the_way(stack)
    orch, sim = stack.orch, stack.sim
    sim.north = 25.0
    if operator:
        assert orch.command("rtl")["ok"]
    else:
        orch.safety.battery_low = True
    assert stack.run(3.0, until=lambda: orch.state.mode == "RTL" and orch._safety_mode is None)
    for index in (0, 1):
        arrives(stack, faults, index)
        assert stack.run(3.0, until=lambda: orch.state.mode == "RTL" and orch._safety_mode is None)
    assert orch.supervisor == "RTL" and not events_of(stack, "PILOT_OVERRIDE")


def test_a_start_is_not_expected_for_ever(stack):
    two_starts_on_the_way(stack)
    stack.run(9.0)
    stack.sim.set_mode_name("AUTO")
    stack.run(3.0)
    assert stack.orch.safety.yielded and stack.sim.mode_name == "AUTO"


def test_a_denied_mission_start_keeps_tracking_an_earlier_in_flight_start(stack, monkeypatch):
    """A new mission start answered DENIED must not clear earlier aborted starts."""
    faults = two_starts_on_the_way(stack)
    orch, sim = stack.orch, stack.sim
    # Refuse the second mission start immediately with COMMAND_ACK DENIED.
    orig_start = stack.client.mission_start

    def deny_start():
        stack.client.acks.append((stack.t, 300, 2))  # MAV_CMD_MISSION_START, MAV_RESULT_DENIED

    monkeypatch.setattr(stack.client, "mission_start", deny_start)
    assert orch.command("mission_start")["ok"]
    assert stack.run(1.0, until=lambda: orch.supervisor == "IDLE")
    monkeypatch.setattr(stack.client, "mission_start", orig_start)
    # Earlier aborted start arrives 3.7 s after transmission: must still be stopped.
    stack.run(0.5)
    arrives(stack, faults, 0)
    stack.run(4.0)
    assert sim.mode_name == "GUIDED" and orch.supervisor == "HOLD" and not orch.safety.yielded


def test_pilot_guided_wins_after_four_seconds_even_during_renewed_land(stack, monkeypatch):
    """Expired GUIDED history must not be carried into a renewed LAND or kept past its deadline."""
    faults = two_starts_on_the_way(stack)
    orch, sim = stack.orch, stack.sim
    # Confirm safety LAND after a companion GUIDED request.
    orch.safety.battery_critical = True
    assert stack.run(3.0, until=lambda: orch.state.mode == "LAND" and orch._safety_mode is None)
    # Wait past the 4.0 s GUIDED grace, then let a delayed AUTO renew LAND.
    stack.run(4.4)
    faults["ignore"].add("LAND")
    arrives(stack, faults, 0)
    assert stack.run(1.0, until=lambda: orch._safety_mode is not None and orch._safety_mode["mode"] == "LAND")
    # Pilot selects GUIDED at ~4.6 s after first LAND confirmation: pilot must win.
    faults["ignore"].clear()
    sim.set_mode_name("GUIDED")
    stack.run(1.5)
    assert sim.mode_name == "GUIDED" and orch._safety_mode is None and not orch._safety_latch
    assert events_of(stack, "SAFETY_MODE_OVERRIDDEN")


def test_pilot_guided_wins_when_deadline_expires_during_pending_land_retry(stack):
    """A pending LAND retry started inside the 4 s window must still drop GUIDED once 4 s elapse."""
    faults = two_starts_on_the_way(stack)
    orch, sim = stack.orch, stack.sim
    orch.safety.battery_critical = True
    assert stack.run(3.0, until=lambda: orch.state.mode == "LAND" and orch._safety_mode is None)
    # Delayed AUTO arrives at 3.5 s (inside 4 s window), starting a pending LAND retry.
    stack.run(3.5)
    faults["ignore"].add("LAND")
    arrives(stack, faults, 0)
    assert stack.run(0.3, until=lambda: orch._safety_mode is not None and orch._safety_mode["mode"] == "LAND")
    # Wait past the original 4.0 s confirmation deadline while LAND is still pending.
    stack.run(0.8)
    faults["ignore"].clear()
    sim.set_mode_name("GUIDED")
    stack.run(1.5)
    assert sim.mode_name == "GUIDED" and orch._safety_mode is None and not orch._safety_latch
    assert events_of(stack, "SAFETY_MODE_OVERRIDDEN")


def test_a_delayed_guided_does_not_cancel_a_confirmed_land(stack):
    faults = pending_safety_stop(stack)
    orch, sim = stack.orch, stack.sim
    assert orch.command("land_now")["ok"]
    assert stack.run(2.0, until=lambda: orch.state.mode == "LAND" and orch._safety_mode is None)
    faults["ignore"].clear()
    sim.set_mode_name("GUIDED")  # the request of the stop arrives
    assert stack.run(1.5, until=lambda: orch.state.mode == "GUIDED")
    assert not orch.command("set_mode", mode="LOITER")["ok"]
    assert stack.run(3.0, until=lambda: orch.state.mode == "LAND")
    assert orch._safety_mode_in_force() == "LAND"
    stack.run(5.0)
    assert sim.mode_name == "LAND" and sim.altitude_m < 33.0 and not events_of(stack, "SAFETY_MODE_OVERRIDDEN")


def test_a_delayed_guided_retry_does_not_cancel_a_land_after_the_hold(stack):
    """The first GUIDED ended the mission, a copy of it arrives after the battery LAND."""
    start_mission(stack)
    stack.run(4.0)
    orch, sim = stack.orch, stack.sim
    assert orch.command("hold")["ok"]
    assert stack.run(2.0, until=lambda: not orch._hold_wait_guided)
    orch.safety.battery_critical = True
    assert stack.run(1.5, until=lambda: orch.state.mode == "LAND" and orch._safety_mode is None)
    sim.set_mode_name("GUIDED")
    assert stack.run(1.5, until=lambda: orch.state.mode == "GUIDED")
    assert stack.run(2.0, until=lambda: orch.state.mode == "LAND")
    assert orch._safety_mode_in_force() == "LAND"


def test_the_pilot_can_still_take_over_with_guided(stack):
    """The grace is counted from the first confirmation: LAND requested again does not extend it."""
    faults = pending_safety_stop(stack)
    orch, sim = stack.orch, stack.sim
    assert orch.command("land_now")["ok"]
    assert stack.run(2.0, until=lambda: orch.state.mode == "LAND" and orch._safety_mode is None)
    confirmed_t = stack.t
    faults["ignore"].clear()
    stack.run(2.0)
    sim.set_mode_name("GUIDED")
    assert stack.run(1.5, until=lambda: orch.state.mode == "GUIDED")
    assert stack.run(2.0, until=lambda: orch.state.mode == "LAND" and orch._safety_mode is None)
    stack.run(max(0.0, confirmed_t + 4.2 - stack.t))
    sim.set_mode_name("GUIDED")
    stack.run(3.0)
    assert sim.mode_name == "GUIDED" and orch._safety_mode_in_force() == ""


# Safety retries -----------------------------------------------------------


def test_a_safety_rtl_is_never_retried_on_an_old_gps_fix(stack, monkeypatch):
    stack.airborne(20.0, 0.0, 8.0)
    assert stack.orch.command("hold")["ok"]
    link_faults(stack, ignore=("RTL",))
    modes = sent_modes(stack, monkeypatch)
    silence(stack, monkeypatch, "GPS_RAW_INT")
    assert stack.run(4.0, until=lambda: stack.t - stack.orch.state.gps_t >= 2.4)
    last_fix = stack.orch.state.gps_t
    stack.orch.safety.battery_low = True
    assert stack.run(6.0, until=lambda: stack.sim.mode_name == "LAND")
    assert [name for _, name in modes] == ["RTL", "LAND"]
    assert modes[0][0] - last_fix <= 3.0 and modes[1][0] - modes[0][0] == pytest.approx(1.0, abs=0.1)
    assert "BATTERY_LOW" in stack.orch.fault_reason and "GPS" in stack.orch.fault_reason


# Mission readback ---------------------------------------------------------


def legacy_from(stack, first):
    """The vehicle answers MISSION_REQUEST_INT only before item `first`, so the rest is read as floats."""
    server = stack.sim.missions
    real = server._rx_mission_request_int
    server._rx_mission_request_int = lambda msg: real(msg) if int(msg.seq) < first else None


def edge_mission(stack):
    points = [latlon(stack, 47.9, 0.0), latlon(stack, 10.0, 10.0), latlon(stack, 0.0, 10.0)]
    items = [MissionItem("WAYPOINT", lat=lat, lon=lon, alt_m=8.0) for lat, lon in points]
    return [MissionItem("TAKEOFF", alt_m=8.0)] + items + [MissionItem("RTL")]


@pytest.mark.parametrize("first_legacy, code", [(4, "READBACK_MISMATCH"), (2, "READBACK_INVALID")])
def test_a_waypoint_stored_outside_the_fence_is_never_verified(stack, first_legacy, code):
    orch = stack.orch
    ground_ready(stack)
    legacy_from(stack, first_legacy)
    server = stack.sim.missions
    real = server._rx_mission_request_list
    outside = latlon(stack, 48.5, 0.0)[0]
    server._rx_mission_request_list = lambda msg: (server.items[2].update(x=int(round(outside * 1e7))), real(msg))
    result = orch.mission_upload(edge_mission(stack))
    assert orch.mission.stats["legacy_fallbacks"] == 1
    assert not result["ok"] and result["code"] == code and not result["verified"]
    assert orch.vehicle_mission[1].lat == pytest.approx(outside, abs=5e-6), "what the vehicle reported"
    orch.command("arm")
    stack.run(1.0)
    assert orch.command("mission_start")["code"] == "GEOFENCE"


def test_a_mixed_readback_inside_the_fence_is_verified(stack):
    ground_ready(stack)
    legacy_from(stack, 3)
    items = box_mission(stack)
    result = stack.orch.mission_upload(items)
    assert result["ok"] and result["verified"]
    exact = [items_match([sent], [back]) == [] for sent, back in zip(items, stack.orch.vehicle_mission)]
    assert exact[:2] == [True, True] and not all(exact), "the float items are kept as they were received"


def test_a_tolerance_per_item_only_widens_its_own_item():
    sent = [MissionItem("WAYPOINT", lat=-35.0, lon=149.0, alt_m=8.0)] * 2
    back = [replace(item, lat=-35.00001) for item in sent]
    assert len(items_match(sent, back)) == 2 and items_match(sent, back, 2e-5) == []
    assert [line[:6] for line in items_match(sent, back, [0.0, 2e-5])] == ["item 1"]
    wire = item_to_wire(sent[0], 1)
    legacy = mavlink2.MAVLink_mission_item_message(1, 1, 1, 3, 16, 0, 1, 0.0, 0.0, 0.0, 0.0, -35.0, 149.0, 8.0, 0)
    assert WireItem.from_message(legacy).legacy and not wire.legacy and WireItem.from_message(legacy) == wire


# Supervision of a run -----------------------------------------------------


def test_the_complete_of_the_last_mission_does_not_end_the_next_one(stack, monkeypatch):
    armed_on_ground(stack)
    assert stack.orch.mission_upload(box_mission(stack, rtl=False))["ok"]
    stack.orch.state.mission_state_id = 5  # COMPLETE, from the mission before
    resume = silence(stack, monkeypatch, "MISSION_CURRENT")
    assert stack.orch.command("mission_start")["ok"]
    stack.run(8.0)
    assert stack.sim.mode_name == "AUTO" and stack.orch.supervisor == "MISSION"
    assert not events_of(stack, "MISSION_COMPLETE")
    # The COMPLETE of this run ends it.
    resume()
    assert stack.run(90.0, dt=0.1, until=lambda: stack.orch.supervisor != "MISSION")
    done = events_of(stack, "MISSION_COMPLETE")
    assert len(done) == 1 and done[0]["message"].endswith("mission complete") and stack.sim.armed


def amsl_mission(stack):
    """20 m above a home at 584 m, stored as 604 m above sea level."""
    ground_ready(stack)
    assert stack.orch.mission_upload(box_mission(stack, alt_m=20.0))["ok"]
    for item in stack.sim.missions.items[1:5]:
        item.update(frame=mavlink2.MAV_FRAME_GLOBAL, z=604.0)
    assert stack.orch.mission_download()["validation"]["ok"]


def move_home(stack, alt_m=569.0):
    stack.sim.home_alt_m = alt_m
    stack.sim._last_sent.pop(mavlink2.MAVLINK_MSG_ID_HOME_POSITION, None)


@pytest.mark.parametrize("arrives", ["never", "late", "at once"])
def test_a_start_is_aborted_when_home_moves_the_mission_over_the_ceiling(stack, monkeypatch, arrives):
    amsl_mission(stack)
    orch, sim = stack.orch, stack.sim
    stack.airborne(0.0, 0.0, 8.0)
    faults, release = link_faults(stack)
    faults["hold_start"] = arrives != "at once"
    starts = []
    real_start = stack.client.mission_start
    monkeypatch.setattr(stack.client, "mission_start", lambda: (starts.append(stack.t), real_start()))
    assert orch.command("mission_start")["ok"]
    stack.run(0.5)
    assert len(starts) == 1
    modes = sent_modes(stack, monkeypatch)
    move_home(stack)
    assert stack.run(1.0, until=lambda: orch.supervisor != "MISSION")
    assert "35.0 m" in orch.fault_reason and events_of(stack, "MISSION_REJECTED")[0]["data"]["code"] == "ALTITUDE_CEILING"
    if arrives == "late":
        stack.run(0.5)
        release()
    stack.run(8.0)
    assert len(starts) == 1 and "AUTO" not in [name for _, name in modes]
    assert sim.mode_name == "GUIDED" and orch.supervisor == "HOLD" and not orch.safety.yielded
    assert orch.command("mission_start")["code"] == "ALTITUDE_CEILING"


def test_an_invalid_start_on_the_ground_stays_on_the_ground(stack):
    amsl_mission(stack)
    assert stack.orch.command("arm")["ok"]
    stack.run(0.5)
    faults, _ = link_faults(stack)
    faults["hold_start"] = True
    assert stack.orch.command("mission_start")["ok"]
    stack.run(0.5)
    move_home(stack)
    stack.run(6.0)
    assert stack.orch.supervisor == "HOLD" and stack.sim.mode_name == "GUIDED" and stack.sim.altitude_m < 0.05


def test_a_start_that_was_never_sent_is_simply_dropped(stack, monkeypatch):
    amsl_mission(stack)
    stack.airborne(0.0, 0.0, 8.0)
    modes = sent_modes(stack, monkeypatch)
    assert stack.orch.command("mission_start")["ok"]
    move_home(stack)
    stack.run(3.0)
    assert stack.orch.supervisor == "IDLE" and modes == [] and stack.sim.mode_name == "GUIDED"
    assert not events_of(stack, "MISSION_ACTIVE")


# Stale attitude -----------------------------------------------------------


def test_a_stale_attitude_gives_no_home_lock_and_no_overlay(tmp_path, monkeypatch):
    stack = new_stack(tmp_path)
    orch = stack.orch
    stack.airborne(0.0, 0.0, 4.0)
    assert orch.last_lock is not None and orch.snapshot()["overlay"]["home_lock"] is not None
    assert orch.command("orbit", north=6.0, east=0.0)["ok"]
    stack.run(0.2)
    assert orch.snapshot()["overlay"]["orbit_target"] is not None
    silence(stack, monkeypatch, "ATTITUDE")
    stack.run(1.5)
    locked_t = orch.last_lock_t
    assert orch.last_lock is None and orch.snapshot()["overlay"]["home_lock"] is None
    assert orch.snapshot()["overlay"]["orbit_target"] is None
    assert orch.command("hold")["ok"]
    stack.run(1.0)
    assert orch.last_lock_t == locked_t
    for name in ("orbit", "safe_land"):
        refused = orch.command(name)
        assert not refused["ok"] and "attitude" in refused["message"]
    orch.recorder.close()
