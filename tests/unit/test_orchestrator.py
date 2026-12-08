"""Orchestrator loop: safety verdicts, pilot yield, commands and records."""

import json
import math
from dataclasses import replace

import pytest

from helpers import events_of, state_sequence
from x500_companion.config import SafetyConfig
from x500_companion.sim.loopback import mavlink2

SITE = (14.0, -8.0)


def start_landing(stack, settle_s=3.0):
    stack.airborne(10.0, -6.0, 8.0)
    assert stack.orch.command("safe_land", north=SITE[0], east=SITE[1])["ok"]
    stack.run(settle_s)
    assert stack.sim.setpoints_received > 0


def start_orbit(stack, settle_s=4.0):
    stack.airborne(5.0, 2.0, 6.0)
    assert stack.orch.command("orbit")["ok"]
    stack.run(settle_s)


def start_gps_return(stack):
    stack.airborne(18.0, 10.0, 4.0)
    assert stack.orch.command("gps_kill")["ok"]
    assert stack.run(30.0, dt=0.1, until=lambda: stack.orch.autonomy_state == "RETURN")


# Pilot override ---------------------------------------------------------


@pytest.mark.parametrize("mode", ["STABILIZE", "ALT_HOLD", "LOITER", "POSHOLD", "RTL", "LAND", "BRAKE"])
def test_pilot_mode_switch_yields_and_stops_all_setpoints(stack, mode):
    start_landing(stack)
    orch, sim = stack.orch, stack.sim
    switch_t = stack.t
    sim.set_mode_name(mode)
    assert stack.run(2.0, until=lambda: orch.autonomy_state == "YIELDED_TO_PILOT")
    assert stack.t - switch_t <= 0.35, "yield took %.2f s" % (stack.t - switch_t)
    sent_at_yield = orch.client.setpoints_sent
    stack.run(0.2)
    received = sim.setpoints_received
    assert received == sent_at_yield
    stack.run(8.0, dt=0.1)
    # Wire-level check: the vehicle saw no further setpoint and no mode request.
    assert sim.setpoints_received == received and orch.client.setpoints_sent == sent_at_yield
    assert sim.mode_name == mode
    assert orch.slz.state == "YIELDED_TO_PILOT" and orch.active is None
    assert orch.safety.yield_mode == mode
    event = events_of(stack, "PILOT_OVERRIDE")
    assert len(event) == 1 and event[0]["data"]["mode"] == mode
    assert orch.summary()["safety"]["manual_override_count"] == 1


@pytest.mark.parametrize("starter", [start_orbit, start_gps_return])
def test_yield_applies_to_every_controller(stack, starter):
    starter(stack)
    orch, sim = stack.orch, stack.sim
    sim.set_mode_name("LOITER")
    assert stack.run(2.0, until=lambda: orch.autonomy_state == "YIELDED_TO_PILOT")
    stack.run(0.2)
    received = sim.setpoints_received
    source = sim.ekf_source
    stack.run(5.0, dt=0.1)
    assert sim.setpoints_received == received
    assert sim.ekf_source == source and sim.mode_name == "LOITER"


def test_yield_latches_until_an_explicit_engage_in_guided(stack):
    start_landing(stack)
    orch, sim = stack.orch, stack.sim
    sim.set_mode_name("ALT_HOLD")
    assert stack.run(2.0, until=lambda: orch.autonomy_state == "YIELDED_TO_PILOT")
    # Engage is refused while the pilot is still in a manual mode.
    refused = orch.command("engage")
    assert not refused["ok"] and "GUIDED" in refused["message"]
    # Going back to GUIDED alone does not hand authority back.
    sim.set_mode_name("GUIDED")
    stack.run(3.0)
    assert orch.autonomy_state == "YIELDED_TO_PILOT"
    received = sim.setpoints_received
    for name in ("safe_land", "orbit", "gps_kill", "hold"):
        result = orch.command(name)
        assert not result["ok"] and "YIELDED" in result["message"], name
    stack.run(2.0)
    assert sim.setpoints_received == received and sim.ekf_source == 1
    # Explicit re-engage in GUIDED clears the latch.
    assert orch.command("engage")["ok"]
    assert orch.autonomy_state == "IDLE" and not orch.safety.yielded
    assert orch.command("safe_land", north=SITE[0], east=SITE[1])["ok"]
    stack.run(2.0)
    assert sim.setpoints_received > received
    assert state_sequence(stack).count("YIELDED_TO_PILOT") == 1


def test_idle_stack_does_not_yield_or_command_in_manual_modes(stack):
    stack.airborne(5.0, 5.0, 6.0)
    stack.sim.set_mode_name("LOITER")
    stack.run(5.0, dt=0.1)
    assert stack.orch.autonomy_state == "IDLE" and not stack.orch.safety.yielded
    assert stack.sim.setpoints_received == 0
    assert stack.orch.summary()["safety"]["manual_override_count"] == 0


def test_touchdown_land_mode_is_not_treated_as_an_override(stack):
    stack.airborne(10.0, -6.0, 3.0)
    orch = stack.orch
    assert orch.command("safe_land")["ok"]
    assert stack.run(120.0, dt=0.1, until=lambda: orch.slz.completed)
    assert "YIELDED_TO_PILOT" not in state_sequence(stack)
    assert orch.summary()["safety"]["manual_override_count"] == 0
    assert not stack.sim.armed


def test_pilot_switch_during_touchdown_still_yields(stack):
    stack.airborne(10.0, -6.0, 3.0)
    orch, sim = stack.orch, stack.sim
    assert orch.command("safe_land")["ok"]
    assert stack.run(120.0, dt=0.1, until=lambda: orch.autonomy_state == "TOUCHDOWN" and sim.mode_name == "LAND")
    sim.set_mode_name("STABILIZE")
    assert stack.run(2.0, until=lambda: orch.autonomy_state == "YIELDED_TO_PILOT")
    stack.run(3.0)
    assert sim.mode_name == "STABILIZE"


# Link watchdog ----------------------------------------------------------


def test_heartbeat_loss_disengages_and_latches(stack):
    start_orbit(stack)
    orch, sim = stack.orch, stack.sim
    sim.silent = True
    lost_t = stack.t
    assert stack.run(5.0, until=lambda: orch.autonomy_state == "FAULT")
    timeout = SafetyConfig().heartbeat_timeout_s
    # Measured from the last heartbeat, which is up to one 5 Hz period old.
    assert timeout - 0.25 <= stack.t - lost_t <= timeout + 0.4
    sent = orch.client.setpoints_sent
    stack.run(3.0, dt=0.1)
    assert orch.client.setpoints_sent == sent
    assert orch.fault_reason == "LINK_LOST" and len(events_of(stack, "LINK_LOST")) == 1
    # The link coming back does not resume autonomy by itself.
    sim.silent = False
    stack.run(3.0, dt=0.1)
    assert orch.autonomy_state == "FAULT" and orch.client.setpoints_sent == sent
    refused = orch.command("orbit")
    assert not refused["ok"] and "re-engage" in refused["message"]
    assert orch.command("engage")["ok"] and orch.autonomy_state == "IDLE"
    assert orch.summary()["safety"]["link_losses"] == 1


def test_commands_are_refused_without_a_heartbeat(stack):
    stack.airborne(5.0, 5.0, 6.0)
    stack.sim.silent = True
    stack.run(3.0)
    for name in ("safe_land", "orbit", "rtl", "engage"):
        assert not stack.orch.command(name)["ok"], name


# Battery ----------------------------------------------------------------


def test_low_battery_commands_rtl(stack):
    start_orbit(stack)
    orch, sim = stack.orch, stack.sim
    sim.battery_voltage_override = 14.2
    low_t = stack.t
    assert stack.run(8.0, until=lambda: orch.supervisor == "RTL")
    debounce = SafetyConfig().batt_low_debounce_s
    assert debounce <= stack.t - low_t <= debounce + 1.2
    stack.run(1.0)
    assert sim.mode_name == "RTL" and orch.orbit.state == "RTL"
    event = events_of(stack, "SAFETY_RTL")
    assert len(event) == 1 and event[0]["data"]["reasons"] == ["BATTERY_LOW"]
    sent = orch.client.setpoints_sent
    assert stack.run(120.0, dt=0.1, until=lambda: not sim.armed)
    stack.run(1.0)
    assert orch.client.setpoints_sent == sent
    assert math.hypot(sim.north, sim.east) < 1.0 and orch.supervisor == "IDLE"
    assert "YIELDED_TO_PILOT" not in state_sequence(stack)


def test_critical_battery_commands_land(stack):
    start_orbit(stack)
    orch, sim = stack.orch, stack.sim
    sim.battery_voltage_override = 13.4
    assert stack.run(5.0, until=lambda: orch.supervisor == "FAULT")
    stack.run(1.0)
    assert sim.mode_name == "LAND" and "BATTERY_CRITICAL" in orch.fault_reason
    assert len(events_of(stack, "SAFETY_LAND")) >= 1
    assert orch.snapshot()["safety"]["battery_critical"] is True
    assert stack.run(60.0, dt=0.1, until=lambda: not sim.armed)
    # A critical battery also blocks a re-engage.
    sim.set_mode_name("GUIDED")
    stack.run(1.0)
    assert not orch.command("engage")["ok"]


def test_brief_voltage_dip_is_debounced(stack):
    start_orbit(stack)
    stack.sim.battery_voltage_override = 13.4
    stack.run(0.6)
    stack.sim.battery_voltage_override = None
    stack.run(5.0, dt=0.1)
    assert stack.orch.autonomy_state in ("TRANSIT", "ORBIT") and stack.sim.mode_name == "GUIDED"
    assert not stack.orch.safety.battery_low and not stack.orch.safety.battery_critical


def test_low_battery_without_gps_lands_instead_of_rtl(stack):
    start_gps_return(stack)
    orch, sim = stack.orch, stack.sim
    sim.battery_voltage_override = 14.2
    assert stack.run(8.0, until=lambda: orch.supervisor == "FAULT")
    stack.run(1.0)
    assert sim.mode_name == "LAND" and "GPS-denied" in orch.fault_reason
    assert events_of(stack, "SAFETY_RTL") == []


def test_battery_sag_and_minimum_are_tracked(stack):
    start_orbit(stack, settle_s=10.0)
    card = stack.orch.summary()["battery"]
    assert 14.0 < card["min_voltage_v"] < 16.8
    assert card["max_sag_v"] > 0.0
    vehicle = stack.orch.snapshot()["vehicle"]
    assert vehicle["battery"]["voltage"] == pytest.approx(stack.sim.battery_voltage, abs=0.05)
    assert vehicle["battery"]["sag"] >= 0.0 and vehicle["battery"]["current"] > 5.0


# Envelope ---------------------------------------------------------------


def test_setpoints_are_clamped_at_the_geofence(stack):
    stack.airborne(44.0, 0.0, 6.0)
    orch, sim = stack.orch, stack.sim
    # An orbit centred well inside the fence is fine, but force a target out.
    orch.safety.config = replace(orch.safety.config, geofence_radius_m=50.0)
    orch.command("hold")
    orch._hold_target = (60.0, 0.0, -6.0, 0.0)
    orch._hold_until = stack.t + 30.0
    stack.run(25.0, dt=0.1)
    assert math.hypot(sim.north, sim.east) <= 48.0 + 0.2
    assert sim.north == pytest.approx(48.0, abs=0.3)
    assert orch.safety.clamp_count > 0
    notes = {e["message"] for e in events_of(stack, "SAFETY_CLAMP")}
    assert "GEOFENCE_CLAMP" in notes
    assert orch.summary()["safety"]["setpoint_clamps"] == orch.safety.clamp_count


def test_setpoints_are_clamped_at_the_ceiling_and_floor(stack):
    stack.airborne(0.0, 5.0, 28.0)
    orch, sim = stack.orch, stack.sim
    orch.command("hold")
    orch._hold_target = (0.0, 5.0, -45.0, 0.0)
    orch._hold_until = stack.t + 20.0
    stack.run(15.0, dt=0.1)
    assert sim.altitude_m == pytest.approx(30.0, abs=0.2)
    orch._hold_target = (0.0, 5.0, 5.0, 0.0)
    orch._hold_until = stack.t + 60.0
    stack.run(50.0, dt=0.1)
    assert sim.altitude_m == pytest.approx(SafetyConfig().alt_floor_m, abs=0.15)
    notes = {e["message"] for e in events_of(stack, "SAFETY_CLAMP")}
    assert {"CEILING_CLAMP", "FLOOR_CLAMP"} <= notes


def test_geofence_breach_commands_rtl(stack):
    stack.airborne(51.5, 0.0, 6.0)
    orch, sim = stack.orch, stack.sim
    refused = orch.command("orbit", north=30.0, east=0.0)
    assert not refused["ok"] and "geofence" in refused["message"]
    # Engaged in HOLD outside the fence: the envelope sends the vehicle home.
    stack.sim.place_airborne(49.0, 0.0, 6.0)
    stack.run(1.0)
    assert orch.command("hold")["ok"]
    sim.north = 51.5
    assert stack.run(3.0, until=lambda: orch.supervisor == "RTL")
    stack.run(1.0)
    assert sim.mode_name == "RTL"
    assert events_of(stack, "SAFETY_RTL")[0]["data"]["reasons"] == ["GEOFENCE_BREACH"]


# Operator commands ------------------------------------------------------


def test_hold_stops_the_vehicle_and_then_goes_quiet(stack):
    start_orbit(stack, settle_s=12.0)
    orch, sim = stack.orch, stack.sim
    assert orch.command("hold")["ok"]
    assert orch.autonomy_state == "HOLD" and orch.orbit.state == "HOLD"
    stack.run(5.0, dt=0.1)
    assert math.hypot(sim.vn, sim.ve) < 0.1 and sim.mode_name == "GUIDED" and sim.armed
    sent = orch.client.setpoints_sent
    stack.run(3.0, dt=0.1)
    assert orch.client.setpoints_sent == sent
    position = (sim.north, sim.east)
    stack.run(3.0, dt=0.1)
    assert (sim.north, sim.east) == pytest.approx(position, abs=0.05)
    # A new manoeuvre can start from HOLD.
    assert orch.command("orbit")["ok"]


def test_hold_is_refused_outside_guided(stack):
    stack.airborne(5.0, 5.0, 6.0)
    stack.sim.set_mode_name("LOITER")
    stack.run(1.0)
    result = stack.orch.command("hold")
    assert not result["ok"] and "GUIDED" in result["message"]


def test_rtl_command_aborts_the_controller_and_switches_mode(stack):
    start_orbit(stack, settle_s=8.0)
    orch, sim = stack.orch, stack.sim
    assert orch.command("rtl")["ok"]
    stack.run(1.0)
    assert sim.mode_name == "RTL" and orch.autonomy_state == "RTL" and orch.orbit.state == "RTL"
    sent = orch.client.setpoints_sent
    assert stack.run(120.0, dt=0.1, until=lambda: not sim.armed)
    stack.run(1.0)
    assert orch.client.setpoints_sent == sent and orch.autonomy_state == "IDLE"
    assert "YIELDED_TO_PILOT" not in state_sequence(stack)


def test_unknown_command_is_rejected(stack):
    result = stack.orch.command("self_destruct")
    assert not result["ok"] and "unknown" in result["message"]


def test_command_errors_do_not_kill_the_loop(stack):
    stack.airborne(5.0, 5.0, 6.0)
    result = stack.orch.submit("orbit", north="not-a-number", east=2.0)
    assert not result["ok"] and "command failed" in result["message"]
    stack.run(1.0)
    assert stack.orch.tick_count > 0


def test_submit_runs_the_command_through_the_queue(stack):
    stack.airborne(5.0, 5.0, 6.0)
    result = stack.orch.submit("orbit")
    assert result["ok"] and stack.orch.autonomy_state == "TRANSIT"


def test_simulation_commands_are_gated(stack):
    orch = stack.orch
    orch.config = replace(orch.config, sim_commands=False)
    for name in ("takeoff", "inject_hazard", "clear_hazards", "land_now"):
        result = orch.command(name)
        assert not result["ok"] and "simulation" in result["message"], name
    stack.run(3.0)
    assert not stack.sim.armed and stack.world.dynamic_obstacles() == []


def test_simulation_takeoff_reaches_the_requested_height(stack):
    stack.run(2.0)
    orch, sim = stack.orch, stack.sim
    assert not sim.armed
    assert orch.command("takeoff", alt_m=5.0)["ok"]
    assert not orch.command("safe_land")["ok"]  # refused while taking off
    assert stack.run(40.0, dt=0.1, until=lambda: sim.altitude_m > 4.5)
    assert sim.armed and sim.mode_name == "GUIDED"
    stack.run(2.0, dt=0.1)
    assert orch.command("takeoff")["ok"] is False  # already airborne
    assert orch.command("safe_land")["ok"]


def test_hazard_injection_and_clear(stack):
    stack.airborne(-20.0, -20.0, 6.0)
    orch = stack.orch
    result = orch.command("inject_hazard", north=-19.0, east=-20.5, size_m=1.0, height_m=0.4)
    assert result["ok"] and result["obstacle"]["dynamic"] is True
    assert stack.world.height_at(-19.0, -20.5) == pytest.approx(0.4)
    stack.run(1.0)
    snap = orch.snapshot()
    assert snap["sim"]["injected_hazards"] == 1 and snap["perception"]["hazard_count"] >= 1
    assert len(snap["overlay"]["hazards"]) >= 1 and len(snap["radar"]["hazards"]) >= 1
    hazard = snap["radar"]["hazards"][0]
    assert math.hypot(hazard[0] + 19.0, hazard[1] + 20.5) < 0.5
    assert orch.command("clear_hazards")["ok"] and stack.world.dynamic_obstacles() == []


def test_land_now_lands_the_vehicle(stack):
    start_orbit(stack)
    assert stack.orch.command("land_now")["ok"]
    assert stack.run(60.0, dt=0.1, until=lambda: not stack.sim.armed)
    assert stack.orch.autonomy_state == "IDLE"


# Link housekeeping ------------------------------------------------------


def test_companion_heartbeat_is_sent_at_1hz_as_an_onboard_controller(stack):
    beats = []
    stack.sim._rx_heartbeat = beats.append
    stack.run(10.0)
    assert 9 <= len(beats) <= 11
    beat = beats[0]
    assert beat.type == mavlink2.MAV_TYPE_ONBOARD_CONTROLLER
    assert beat.autopilot == mavlink2.MAV_AUTOPILOT_INVALID
    assert beat.get_srcSystem() == 1 and beat.get_srcComponent() == mavlink2.MAV_COMP_ID_ONBOARD_COMPUTER


def test_streams_are_requested_and_telemetry_arrives(stack):
    stack.airborne(5.0, 5.0, 6.0)
    state = stack.orch.state
    assert state.connected and state.home_known and state.truth_known
    assert state.mode == "GUIDED" and state.armed
    assert state.north == pytest.approx(5.0, abs=0.05) and state.agl_m == pytest.approx(6.0, abs=0.1)
    # The heartbeat stream was raised to 5 Hz for fast override detection.
    assert stack.sim._intervals[mavlink2.MAVLINK_MSG_ID_HEARTBEAT] == pytest.approx(0.2)


def test_loop_rate_and_camera_rate(stack):
    stack.airborne(5.0, 5.0, 6.0)
    ticks, frames = stack.orch.tick_count, stack.orch.last_frame.seq
    stack.run(10.0)
    assert stack.orch.tick_count - ticks == 200
    assert 95 <= stack.orch.last_frame.seq - frames <= 101


# Console data and records -----------------------------------------------


def test_snapshot_is_json_serialisable_and_complete(stack):
    start_landing(stack, settle_s=6.0)
    snap = stack.orch.snapshot()
    text = json.dumps(snap)
    assert json.loads(text)["tick"] == snap["tick"]
    for key in ("t", "tick", "frame_seq", "autonomy", "vehicle", "safety", "perception", "overlay", "radar", "events", "sim"):
        assert key in snap, key
    assert snap["autonomy"]["state"] in ("APPROACH", "EVAL_SLZ") and snap["autonomy"]["controller"] == "slz_landing"
    assert snap["autonomy"]["engaged"] is True
    assert snap["vehicle"]["ekf"]["nav_source"] == "GPS M10 [EK3_SRC1]"
    assert snap["vehicle"]["ekf"]["healthy"] is True and snap["vehicle"]["mode"] == "GUIDED"
    assert snap["radar"]["fence_radius_m"] == 50.0
    assert snap["radar"]["vehicle"] == pytest.approx([stack.sim.north, stack.sim.east], abs=0.3)
    assert snap["perception"]["backend"] == "opencv" and snap["perception"]["candidate_count"] > 0
    assert all(len(c) == 5 and 0.0 <= c[0] <= 1.0 for c in snap["overlay"]["candidates"])
    assert snap["perception"]["range_variance_limit_m2"] == 0.01


def test_snapshot_shows_the_landing_target_and_home_lock(stack):
    stack.airborne(10.0, -6.0, 8.0)
    orch = stack.orch
    orch.command("safe_land", north=SITE[0], east=SITE[1])
    assert stack.run(80.0, dt=0.1, until=lambda: orch.autonomy_state == "DESCEND")
    stack.run(0.5)
    snap = orch.snapshot()
    target = snap["overlay"]["target"]
    assert target is not None and abs(target["u"] - 0.5) < 0.15 and abs(target["v"] - 0.5) < 0.2
    assert snap["radar"]["pad"] == pytest.approx(list(orch.slz.pad), abs=0.01)
    assert snap["overlay"]["home_lock"] is None and snap["perception"]["home_lock"] is False


def test_home_lock_indicator_over_the_home_pad(stack):
    stack.airborne(0.5, -0.4, 4.0)
    snap = stack.orch.snapshot()
    lock = snap["overlay"]["home_lock"]
    assert snap["perception"]["home_lock"] is True and lock is not None
    assert lock["score"] >= 0.55 and 0.3 < lock["u"] < 0.7 and 0.3 < lock["v"] < 0.7


def test_latest_jpeg_is_a_decodable_mono_frame(stack):
    import cv2
    import numpy as np

    stack.airborne(5.0, 5.0, 6.0)
    data, seq = stack.orch.latest_jpeg()
    assert data[:2] == b"\xff\xd8" and seq == stack.orch.last_frame.seq
    image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
    assert image.shape == (400, 640)


def test_session_files_are_written(stack):
    stack.airborne(10.0, -6.0, 3.0)
    orch = stack.orch
    orch.command("safe_land")
    assert stack.run(120.0, dt=0.1, until=lambda: orch.slz.completed)
    summary_path = orch.session_dir / "summary.json"
    events_path = orch.session_dir / "events.jsonl"
    assert summary_path.exists() and events_path.exists()
    card = json.loads(summary_path.read_text(encoding="ascii"))
    for section in ("session", "state_transitions", "slz_landing", "gps_denied", "orbit", "battery", "ekf", "safety"):
        assert section in card, section
    assert card["slz_landing"]["touchdowns"] == 1 and card["safety"]["setpoints_sent"] > 0
    lines = [json.loads(line) for line in events_path.read_text(encoding="ascii").splitlines()]
    kinds = [line["kind"] for line in lines]
    assert "COMMAND" in kinds and "TOUCHDOWN" in kinds and "STATE" in kinds
    assert card["state_transitions"]["sequence"][-1] == "IDLE"
