import json

from helpers import make_state
from x500_companion.recorder import FlightRecorder


def test_events_are_timestamped_relative_to_the_first_record():
    rec = FlightRecorder()
    first = rec.event(50.0, "A", "first")
    second = rec.event(52.5, "B", "second", {"value": 1.23456789, "path": (1, 2)})
    assert first["t"] == 0.0 and second["t"] == 2.5
    assert second["data"] == {"value": 1.2346, "path": [1, 2]}
    json.dumps(list(rec.events))


def test_state_transitions_are_logged_once_per_change():
    rec = FlightRecorder()
    state = make_state(0.0)
    for i, name in enumerate(["IDLE", "APPROACH", "APPROACH", "EVAL_SLZ", "EVAL_SLZ", "IDLE"]):
        state = make_state(float(i))
        rec.update(float(i), state, name, "slz_landing", "why")
    assert [t["to"] for t in rec.transitions] == ["APPROACH", "EVAL_SLZ", "IDLE"]
    assert [t["from"] for t in rec.transitions] == ["IDLE", "APPROACH", "EVAL_SLZ"]
    assert rec.transitions[0]["controller"] == "slz_landing" and rec.transitions[0]["reason"] == "why"
    assert len([e for e in rec.events if e["kind"] == "STATE"]) == 3


def test_flight_time_counts_armed_time_only():
    rec = FlightRecorder()
    rec.update(0.0, make_state(0.0, armed=False), "IDLE", None)
    rec.update(5.0, make_state(5.0, armed=True), "IDLE", None)
    rec.update(25.0, make_state(25.0, armed=True), "IDLE", None)
    card = rec.summary_card(make_state(25.0))
    assert card["session"]["duration_s"] == 25.0 and card["session"]["flight_time_s"] == 20.0
    rec.update(30.0, make_state(30.0, armed=False), "IDLE", None)
    rec.update(40.0, make_state(40.0, armed=False), "IDLE", None)
    card = rec.summary_card(make_state(40.0, armed=False))
    assert card["session"]["flight_time_s"] == 25.0 and card["session"]["duration_s"] == 40.0
    kinds = [e["kind"] for e in rec.events]
    assert kinds.count("ARMED") == 1 and kinds.count("DISARMED") == 1


def test_peak_ekf_variance_is_tracked_while_armed():
    rec = FlightRecorder()
    rec.update(0.0, make_state(0.0, ekf_vel_var=0.1, ekf_pos_horiz_var=0.2), "IDLE", None)
    rec.update(1.0, make_state(1.0, ekf_vel_var=0.6, ekf_pos_horiz_var=0.1, ekf_compass_var=0.3), "IDLE", None)
    rec.update(2.0, make_state(2.0, ekf_vel_var=0.2), "IDLE", None)
    rec.update(3.0, make_state(3.0, armed=False, ekf_vel_var=5.0), "IDLE", None)
    ekf = rec.summary_card(make_state(3.0))["ekf"]
    assert ekf["peak_vel_variance"] == 0.6 and ekf["peak_pos_horiz_variance"] == 0.2
    assert ekf["peak_compass_variance"] == 0.3 and ekf["peak_variance"] == 0.6


def test_summary_card_collects_controller_events():
    rec = FlightRecorder()
    rec.event(1.0, "HAZARD_ABORT", "x", {"trigger": "vision"})
    rec.event(2.0, "ABORT_CLIMB_DONE", "x", {"climb_delta_m": 3.1})
    rec.event(3.0, "REPLAN_OFFSET", "x", {"offset_m": 4.2})
    rec.event(4.0, "TOUCHDOWN", "x")
    rec.event(5.0, "SRC2_ACTIVE", "x", {"ack_latency_s": 0.2})
    rec.event(6.0, "HOME_PAD_LOCK", "x", {"drift_m": 0.7})
    rec.event(7.0, "GPS_DENIED_TOUCHDOWN", "x", {"return_error_ekf_m": 0.6, "return_error_truth_m": 0.1})
    for i in range(8):
        rec.event(8.0 + i, "ORBIT_FRAME", "x", {"index": i})
    rec.event(20.0, "ORBIT_COMPLETE", "x", {"radius_mean_m": 5.02, "radius_max_error_m": 0.2})
    rec.override_count = 2
    state = make_state(20.0, batt_min_voltage=15.1, batt_max_sag=0.42, batt_consumed_mah=312.0)
    card = rec.summary_card(state, setpoints_sent=900, clamp_count=3)
    assert card["slz_landing"] == {
        "hazard_aborts": 1,
        "abort_triggers": ["vision"],
        "abort_climb_delta_m": [3.1],
        "replan_offset_m": [4.2],
        "touchdowns": 1,
    }
    assert card["gps_denied"]["gps_kill_switches"] == 1 and card["gps_denied"]["src2_ack_latency_s"] == [0.2]
    assert card["gps_denied"]["return_error_truth_m"] == 0.1 and card["gps_denied"]["gps_restored"] is False
    assert card["orbit"] == {
        "orbits_completed": 1,
        "frames_captured": 8,
        "radius_mean_m": [5.02],
        "radius_max_error_m": [0.2],
    }
    assert card["battery"] == {"min_voltage_v": 15.1, "max_sag_v": 0.42, "consumed_mah": 312.0}
    assert card["safety"] == {"manual_override_count": 2, "link_losses": 0, "setpoint_clamps": 3, "setpoints_sent": 900}
    json.dumps(card)


def test_files_are_written_and_ascii(tmp_path):
    rec = FlightRecorder(tmp_path / "s1")
    rec.event(1.0, "A", "alpha", {"k": 1})
    rec.update(2.0, make_state(2.0), "HOLD", None, "operator HOLD")
    path = rec.save(make_state(2.0), 5, 0)
    rec.close()
    assert path is not None and json.loads(path.read_text(encoding="ascii"))["safety"]["setpoints_sent"] == 5
    lines = (tmp_path / "s1" / "events.jsonl").read_bytes().decode("ascii").splitlines()
    assert [json.loads(line)["kind"] for line in lines] == ["A", "STATE", "ARMED"]


def test_recorder_without_a_directory_keeps_events_in_memory():
    rec = FlightRecorder()
    rec.event(0.0, "A", "alpha")
    assert rec.save(make_state(0.0)) is None and len(rec.events) == 1
    rec.close()


def test_event_buffer_is_bounded():
    rec = FlightRecorder(max_events=50)
    for i in range(120):
        rec.event(float(i), "A", "x")
    assert len(rec.events) == 50 and rec.events[0]["t"] == 70.0
