"""Bench mode against a real mavguard-rs process on a development host.

Opt-in: set MAVGUARD_BIN to a built mavguard binary and run

    MAVGUARD_BIN=/path/to/mavguard pytest tests/integration -m mavguard

The test starts mavguard-rs with a temporary configuration whose flight
controller endpoint is a TCP double (FakeGuardServer without the guard
heartbeat, playing a disarmed autopilot), then runs `x500-latency --mode
bench` with the stand-in camera and detector through the real guard.

What it shows: the harness and mavguard-rs agree on the protocol. The guard
accepts the companion identity, forwards the read-only probe while it is not
ACTIVE, routes the COMMAND_ACK back, and its heartbeat carries the supervisor
state. What it does not show: anything about the Raspberry Pi 5, the serial
link or the Pixhawk 6C. The autopilot is a double and the host is a PC.
"""

import json
import os
import socket
import subprocess
import time

import pytest

from pipeline_helpers import FakeGuardServer
from x500_companion.pipeline.cli import main

pytestmark = pytest.mark.mavguard

CONFIG = """
[link]
fc = "tcp://127.0.0.1:{fc_port}"
companion = ["tcp-listen://127.0.0.1:{companion_port}"]

[limits]
min_alt_m = 2.0
max_alt_m = 30.0
max_radius_m = 100.0
max_horiz_speed_mps = 5.0
max_climb_rate_mps = 2.0
max_descent_rate_mps = 1.5
max_yaw_rate_rad_s = 1.0

[commands]
allow = ["COMPONENT_ARM_DISARM", "NAV_TAKEOFF", "NAV_LAND", "NAV_RETURN_TO_LAUNCH",
         "DO_SET_MODE", "CONDITION_YAW", "REQUEST_MESSAGE", "SET_MESSAGE_INTERVAL"]

[audit]
dir = "{audit_dir}"
"""


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


@pytest.fixture()
def mavguard(tmp_path):
    binary = os.environ.get("MAVGUARD_BIN")
    if not binary:
        pytest.skip("MAVGUARD_BIN does not name a mavguard binary")
    with FakeGuardServer(guard_heartbeat=False) as autopilot:
        companion_port = free_port()
        audit_dir = tmp_path / "audit"
        audit_dir.mkdir()
        config = tmp_path / "mavguard.toml"
        config.write_text(
            CONFIG.format(fc_port=autopilot.port, companion_port=companion_port, audit_dir=audit_dir.as_posix()),
            encoding="ascii",
        )
        process = subprocess.Popen([binary, "--config", str(config)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 10.0
            while True:
                try:
                    socket.create_connection(("127.0.0.1", companion_port), timeout=0.2).close()
                    break
                except OSError:
                    if process.poll() is not None or time.monotonic() > deadline:
                        output = process.stdout.read().decode("utf-8", "replace") if process.stdout else ""
                        pytest.fail("mavguard did not open its companion endpoint: %s" % output[-2000:])
                    time.sleep(0.05)
            yield autopilot, "tcp:127.0.0.1:%d" % companion_port, audit_dir
        finally:
            process.terminate()
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                process.kill()


def test_bench_probe_round_trip_through_real_mavguard(mavguard, capsys):
    autopilot, uri, audit_dir = mavguard
    argv = ["--mode", "bench", "--guard", uri, "--camera", "synthetic", "--detector", "mock"]
    code = main([*argv, "--fps", "50", "--frames", "100", "--connect-timeout", "10", "--json"])
    report = json.loads(capsys.readouterr().out)
    assert code == 0, report
    guard = report["provenance"]["stages"]["guard"]
    assert guard["guard_heartbeat_seen"] is True and guard["autopilot_heartbeat_seen"] is True
    assert guard["counters"]["probes_sent"] == 100 and guard["counters"]["bad_frames"] == 0
    # The double reports a disarmed vehicle that is not in GUIDED, so the guard
    # yields: it forwards the read-only probe and keeps the setpoints back.
    assert set(report["decisions"]["guard_states"]) == {"YIELDED_TO_PILOT"}
    assert report["decisions"]["verdicts"] == {"ack_accepted": 100}
    assert report["latency_ms"]["t_mavguard_rtt"]["count"] == 100
    assert autopilot.setpoints == []
    assert report["provenance"]["measured_on_hardware"] is False
    assert any(audit_dir.iterdir())
