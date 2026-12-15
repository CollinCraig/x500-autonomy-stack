"""MavguardLink and bench mode against a MAVLink protocol double.

FakeGuardServer speaks real MAVLink 2 over a real TCP socket, so these tests
cover the bench code path end to end as far as software can off the airframe:
framing, heartbeats, the probe and its COMMAND_ACK, the armed refusal and the
exit codes. They do not run mavguard-rs and they measure nothing about the
Raspberry Pi 5, the Hailo-8 or the Pixhawk 6C.
"""

import json
import socket

import pytest

from pipeline_helpers import FakeGuardServer, install_fake_pi
from x500_companion.pipeline import report as report_module
from x500_companion.pipeline.cli import main
from x500_companion.pipeline.guard import (
    MASK_BODY_VELOCITY,
    GuardLinkError,
    MavguardLink,
    VehicleArmed,
)
from x500_companion.pipeline.policy import PolicyOutput

TRACK = PolicyOutput("track", "offset", 0.5, -0.25, 0.0)


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def test_probe_round_trip_and_wire_content():
    with FakeGuardServer(guard_state=2) as server:
        link = MavguardLink(server.uri, ack_timeout_s=2.0)
        link.connect(timeout_s=5.0)
        try:
            assert link.vehicle_seen and link.guard_seen and not link.armed
            assert link.guard_state == "YIELDED_TO_PILOT"
            decisions = [link.submit(TRACK) for _ in range(5)]
        finally:
            link.close()
        assert [d.verdict for d in decisions] == ["ack_accepted"] * 5
        assert all(d.guard_state == "YIELDED_TO_PILOT" and d.setpoint_sent and not d.timed_out for d in decisions)
        assert (decisions[0].vx, decisions[0].vy, decisions[0].vz) == (0.5, -0.25, 0.0)
        assert server.probes == 5 and len(server.setpoints) == 5
        # Body-frame velocity only: frame 8, position, acceleration and yaw ignored.
        assert server.setpoints[0] == (8, MASK_BODY_VELOCITY, 0.5, -0.25, 0.0) and MASK_BODY_VELOCITY == 0x0DC7
        assert server.sources == {(1, 191)} and server.companion_heartbeats >= 1
        counters = link.counters.to_dict()
        assert counters["probes_sent"] == counters["acks"] == counters["setpoints_sent"] == 5
        assert counters["timeouts"] == 0 and counters["bad_frames"] == 0
        assert link.counters.guard_states == {"YIELDED_TO_PILOT": 5}
        described = link.describe()
        assert described["real_hardware"] is True and described["guard_heartbeat_seen"] is True
        assert "audit ring" in described["note"]


def test_probe_only_sends_no_setpoints():
    with FakeGuardServer() as server:
        link = MavguardLink(server.uri, send_setpoints=False, ack_timeout_s=2.0)
        link.connect(timeout_s=5.0)
        try:
            decision = link.submit(TRACK)
        finally:
            link.close()
        assert decision.verdict == "ack_accepted" and decision.setpoint_sent is False
        assert server.probes == 1 and server.setpoints == []


@pytest.mark.parametrize("result, verdict, reason", [(2, "ack_denied", "probe_denied"), (4, "ack_other", "mav_result_4")])
def test_ack_results_are_reported_as_they_arrive(result, verdict, reason):
    with FakeGuardServer(ack_result=result, guard_state=1) as server:
        link = MavguardLink(server.uri, ack_timeout_s=2.0)
        link.connect(timeout_s=5.0)
        try:
            decision = link.submit(TRACK)
        finally:
            link.close()
    assert (decision.verdict, decision.reason, decision.guard_state) == (verdict, reason, "ACTIVE")


def test_lost_ack_is_a_timeout_and_the_next_probe_still_works():
    with FakeGuardServer(drop_every=2) as server:
        link = MavguardLink(server.uri, ack_timeout_s=0.15)
        link.connect(timeout_s=5.0)
        try:
            verdicts = [link.submit(TRACK).verdict for _ in range(4)]
        finally:
            link.close()
    assert verdicts == ["ack_accepted", "timeout", "ack_accepted", "timeout"]
    assert link.counters.timeouts == 2 and link.counters.acks == 2 and link.counters.stray_acks == 0


def test_a_late_ack_is_not_taken_for_the_next_probe():
    # ACK after 0.3 s: later than the 0.2 s timeout, inside the 0.2 s settle window after it.
    with FakeGuardServer(ack_delay_s=0.3) as server:
        link = MavguardLink(server.uri, ack_timeout_s=0.2)
        link.connect(timeout_s=5.0)
        try:
            first = link.submit(TRACK)
            # The ACK of the first probe arrives while the link settles and is discarded.
            assert first.verdict == "timeout" and link.counters.stray_acks == 1
            link.ack_timeout_s = 2.0
            assert link.submit(TRACK).verdict == "ack_accepted"
        finally:
            link.close()
    assert link.counters.acks == 1 and server.probes == 2


def test_connect_refuses_an_armed_vehicle():
    with FakeGuardServer(armed=True) as server:
        link = MavguardLink(server.uri)
        with pytest.raises(VehicleArmed, match="only runs disarmed"):
            link.connect(timeout_s=5.0)
        link.close()
        assert server.probes == 0 and server.setpoints == []


def test_arming_during_the_run_stops_the_link():
    with FakeGuardServer(arm_after_probes=3) as server:
        link = MavguardLink(server.uri, ack_timeout_s=2.0)
        link.connect(timeout_s=5.0)
        try:
            with pytest.raises(VehicleArmed):
                for _ in range(50):
                    link.submit(TRACK)
        finally:
            link.close()
        assert 3 <= server.probes <= 4 and len(server.setpoints) == server.probes


def test_a_link_without_a_guard_heartbeat_is_refused_unless_allowed():
    with FakeGuardServer(guard_heartbeat=False) as server:
        link = MavguardLink(server.uri)
        with pytest.raises(GuardLinkError, match="no mavguard heartbeat"):
            link.connect(timeout_s=5.0, guard_wait_s=0.3)
        link.close()
        direct = MavguardLink(server.uri, require_guard=False, ack_timeout_s=2.0)
        direct.connect(timeout_s=5.0, guard_wait_s=0.3)
        try:
            decision = direct.submit(TRACK)
        finally:
            direct.close()
        assert decision.verdict == "ack_accepted" and decision.guard_state == "UNKNOWN"
        assert direct.describe()["real_hardware"] is False


def test_no_autopilot_heartbeat_and_no_listener_are_link_errors():
    with FakeGuardServer(vehicle_heartbeat=False) as server:
        link = MavguardLink(server.uri)
        with pytest.raises(GuardLinkError, match="no autopilot heartbeat"):
            link.connect(timeout_s=0.4)
        link.close()
    link = MavguardLink("tcp:127.0.0.1:%d" % free_port())
    with pytest.raises(GuardLinkError, match="could not open"):
        link.connect(timeout_s=1.0)
    with pytest.raises(GuardLinkError, match="not open"):
        link.submit(TRACK)


def test_a_dropped_connection_is_a_link_error():
    server = FakeGuardServer()
    with server:
        link = MavguardLink(server.uri, ack_timeout_s=1.0)
        link.connect(timeout_s=5.0)
        assert link.submit(TRACK).verdict == "ack_accepted"
    try:
        with pytest.raises(GuardLinkError):
            for _ in range(5):
                link.submit(TRACK)
    finally:
        link.close()


def test_udp_link_to_a_silent_port_times_out_at_connect():
    link = MavguardLink("udpout:127.0.0.1:%d" % free_port())
    with pytest.raises(GuardLinkError, match="no autopilot heartbeat"):
        link.connect(timeout_s=0.3)
    link.close()
    assert link.counters.heartbeats_sent >= 1


# Bench mode through the command line ----------------------------------------


def bench(capsys, server, *extra):
    argv = ["--mode", "bench", "--guard", server.uri, "--connect-timeout", "5", "--ack-timeout-ms", "2000", "--fps", "200"]
    code = main([*argv, *extra, "--json"])
    return code, json.loads(capsys.readouterr().out)


def test_partial_bench_with_stand_in_camera_and_detector(capsys):
    with FakeGuardServer() as server:
        code, report = bench(capsys, server, "--camera", "synthetic", "--detector", "mock", "--frames", "12")
        assert code == 0 and report["mode"] == "bench" and report["frames"]["processed"] == 12
        assert server.probes == 12 and len(server.setpoints) == 12
    prov = report["provenance"]
    assert prov["clock"] == "wall" and prov["measured_on_hardware"] is False
    assert "Partial bench run" in prov["statement"] and "frame_source, detector" in prov["statement"]
    assert prov["stages"]["guard"]["kind"] == "mavguard" and prov["stages"]["guard"]["real_hardware"] is True
    assert prov["stages"]["guard"]["counters"]["acks"] == 12
    assert report["decisions"]["verdicts"] == {"ack_accepted": 12}
    assert report["decisions"]["guard_states"] == {"YIELDED_TO_PILOT": 12}
    rtt = report["latency_ms"]["t_mavguard_rtt"]
    assert rtt["count"] == 12 and 0.0 < rtt["min_ms"] <= rtt["p99_ms"] < 2000.0
    assert report["digests"]["timing"] is None and report["dropped_frames"]["guard_timeouts"] == 0


def test_bench_code_path_with_stubbed_pi_modules(capsys, monkeypatch):
    """Drives picamera2 -> HailoRT -> guard link with stub modules.

    This proves the call sequence and the report labelling. The stubs are not
    devices, so the numbers in this report mean nothing and are not kept.
    """
    log = install_fake_pi(monkeypatch)
    with FakeGuardServer(guard_state=2) as server:
        # Off a Raspberry Pi even a complete set of stages is labelled partial.
        code, report = bench(capsys, server, "--hef", "model.hef", "--frames", "3", "--probe-only")
        assert code == 0 and report["provenance"]["measured_on_hardware"] is False
        assert "host (not a Raspberry Pi)" in report["provenance"]["statement"]
        monkeypatch.setattr(report_module, "board_model", lambda: "Raspberry Pi 5 Model B Rev 1.0")
        code, report = bench(capsys, server, "--hef", "model.hef", "--frames", "8", "--probe-only")
        assert code == 0 and report["frames"]["processed"] == 8
        assert server.probes == 11 and server.setpoints == []
    assert log.captures == 11 and log.infers == 11 and log.camera_closed and log.device_released
    stages = report["provenance"]["stages"]
    assert [stages[name]["kind"] for name in ("frame_source", "detector", "guard")] == ["picamera", "hailo", "mavguard"]
    assert report["provenance"]["measured_on_hardware"] is True
    assert report["dropped_frames"]["capture_gap_method"] == "timestamp_estimate"
    # A flat grey frame has no hazards, so the whole frame is clear and the policy tracks or descends.
    assert set(report["decisions"]["actions"]) <= {"track", "descend"}


def test_bench_exit_codes_for_guard_problems(capsys):
    argv = ["--mode", "bench", "--camera", "synthetic", "--detector", "mock", "--frames", "5"]
    code = main([*argv, "--guard", "tcp:127.0.0.1:%d" % free_port(), "--connect-timeout", "1", "--json"])
    report = json.loads(capsys.readouterr().out)
    assert code == 4 and report["status"] == "guard_unavailable" and "could not open" in report["error"]
    with FakeGuardServer(armed=True) as server:
        code, report = bench(capsys, server, *argv[2:])
        assert code == 5 and report["status"] == "safety_refused" and "armed" in report["error"]
        assert server.probes == 0
    with FakeGuardServer(arm_after_probes=2) as server:
        code, report = bench(capsys, server, *argv[2:], "--frames", "40")
        assert code == 5 and report["status"] == "safety_refused" and server.probes <= 3


def test_bench_without_a_guard_heartbeat(capsys):
    stand_ins = ["--camera", "synthetic", "--detector", "mock", "--frames", "4"]
    with FakeGuardServer(guard_heartbeat=False) as server:
        code, report = bench(capsys, server, *stand_ins)
        assert code == 4 and "no mavguard heartbeat" in report["error"]
        code, report = bench(capsys, server, *stand_ins, "--allow-no-guard")
        assert code == 0 and report["provenance"]["stages"]["guard"]["real_hardware"] is False
        assert "frame_source, detector, guard" in report["provenance"]["statement"]


def test_bench_timeouts_count_as_dropped_frames_and_can_fail_a_limit(capsys):
    with FakeGuardServer(drop_every=3) as server:
        argv = ["--mode", "bench", "--guard", server.uri, "--connect-timeout", "5", "--ack-timeout-ms", "120", "--fps", "200"]
        code = main([*argv, "--camera", "synthetic", "--detector", "mock", "--frames", "6", "--max-dropped", "0", "--json"])
        report = json.loads(capsys.readouterr().out)
    assert code == 1 and report["status"] == "check_failed"
    assert report["dropped_frames"]["guard_timeouts"] == 2 and report["latency_ms"]["t_mavguard_rtt"]["count"] == 4
    assert report["decisions"]["verdicts"] == {"ack_accepted": 4, "timeout": 2}
