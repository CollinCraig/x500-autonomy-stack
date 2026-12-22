"""x500-latency command line: offline runs, selftest, exit codes, JSON."""

import argparse
import json
import os
import subprocess
import sys

import numpy as np
import pytest

from x500_companion import __version__
from x500_companion.pipeline import selftest
from x500_companion.pipeline.cli import build_parser, main, parse_budget, resolve
from x500_companion.pipeline.clock import VirtualClock
from x500_companion.pipeline.detectors import MockTargetDetector, detection_to_record, write_detections
from x500_companion.pipeline.sources import SyntheticFrameSource, write_recording


def run_json(capsys, *argv):
    code = main([*argv, "--json"])
    return code, json.loads(capsys.readouterr().out)


def test_offline_json_run_is_reproducible(capsys):
    code, first = run_json(capsys, "--mode", "offline", "--frames", "60")
    assert code == 0 and first["status"] == "ok" and first["mode"] == "offline"
    assert first["frames"] == {"requested": 60, "processed": 60, "stop_reason": "frame_count_reached"}
    assert first["provenance"]["clock"] == "virtual" and first["provenance"]["measured_on_hardware"] is False
    assert first["provenance"]["latency_model"]["seed"] == 1
    assert {s["real_hardware"] for s in first["provenance"]["stages"].values()} == {False}
    assert first["config"]["processing_resolution"] == [640, 400]
    _, second = run_json(capsys, "--mode", "offline", "--frames", "60")
    assert second == first
    _, reseeded = run_json(capsys, "--mode", "offline", "--frames", "60", "--seed", "9")
    assert reseeded["digests"] != first["digests"]
    assert reseeded["latency_ms"]["t_infer"] != first["latency_ms"]["t_infer"]


def test_explicit_run_command_and_text_output(capsys):
    assert main(["run", "--mode", "offline", "--frames", "30", "--histograms"]) == 0
    out = capsys.readouterr().out
    assert out.startswith("x500-latency %s  mode=offline  clock=virtual" % __version__)
    assert "SYNTHETIC LATENCY MODEL, NOT A HARDWARE MEASUREMENT" in out
    assert "frames   processed 30 of 30" in out and "t_total (ms)" in out
    assert out.rstrip().endswith("status ok (exit 0)")
    for stage in ("t_capture", "t_infer", "t_policy", "t_mavguard_rtt", "t_process", "t_total"):
        assert any(line.startswith(stage + " ") for line in out.splitlines())


def test_dropped_frames_appear_at_a_high_frame_rate(capsys):
    code, report = run_json(capsys, "--mode", "offline", "--fps", "90", "--guard-timeout-every", "50")
    assert code == 0
    dropped = report["dropped_frames"]
    assert dropped["guard_timeouts"] == 6 and dropped["capture_gaps"] > 100 and dropped["deadline_misses"] > 0
    assert dropped["total"] == dropped["capture_gaps"] + dropped["capture_none"] + dropped["guard_timeouts"]
    assert report["latency_ms"]["t_mavguard_rtt"]["count"] == 294
    assert report["decisions"]["verdicts"] == {"allow": 294, "timeout": 6}


def test_budget_failure_exits_1(capsys):
    code, report = run_json(capsys, "--mode", "offline", "--frames", "40", "--budget", "infer=1", "--budget", "t_total=100000")
    assert code == 1 and report["status"] == "check_failed"
    assert [check["ok"] for check in report["checks"]] == [False, True]
    code, report = run_json(capsys, "--mode", "offline", "--fps", "90", "--frames", "40", "--max-dropped", "0")
    assert code == 1 and report["checks"][0]["name"] == "dropped frames <= 0"
    code, report = run_json(capsys, "--mode", "offline", "--frames", "40", "--budget", "total=100000", "--max-dropped", "0")
    assert code == 0 and all(check["ok"] for check in report["checks"])


def test_guard_state_option_denies_everything(capsys):
    code, report = run_json(capsys, "--mode", "offline", "--frames", "20", "--guard-state", "YIELDED_TO_PILOT")
    assert code == 0 and report["decisions"]["verdicts"] == {"deny": 20}
    assert report["decisions"]["guard_states"] == {"YIELDED_TO_PILOT": 20}


def test_out_file_matches_stdout(capsys, tmp_path):
    target = tmp_path / "report.json"
    code, report = run_json(capsys, "--mode", "offline", "--frames", "25", "--out", str(target))
    assert code == 0 and json.loads(target.read_text(encoding="ascii")) == report
    # Without --json the file is still written and stdout is the table.
    assert main(["--mode", "offline", "--frames", "25", "--out", str(target)]) == 0
    assert "latency in milliseconds" in capsys.readouterr().out
    assert json.loads(target.read_text(encoding="ascii")) == report


def test_an_unwritable_out_file_keeps_the_report_on_stdout(capsys, tmp_path):
    target = tmp_path / "missing" / "report.json"
    assert main(["--mode", "offline", "--frames", "10", "--json", "--out", str(target)]) == 2
    captured = capsys.readouterr()
    assert json.loads(captured.out)["frames"]["processed"] == 10
    assert "cannot write --out" in captured.err


def test_replay_run_uses_the_whole_recording(capsys, tmp_path):
    generator = SyntheticFrameSource(VirtualClock(), seed=1)
    frames = np.stack([generator.render(i) for i in range(45)])
    recording = write_recording(tmp_path / "bench.npz", frames)
    code, report = run_json(capsys, "--mode", "offline", "--replay", str(recording))
    assert code == 0 and report["frames"]["processed"] == 45 and report["frames"]["requested"] == 45
    assert report["provenance"]["stages"]["frame_source"] == {
        "kind": "replay", "real_hardware": False, "note": "45 recorded frames",
    }  # fmt: skip
    # Replayed synthetic frames give the decisions of the live synthetic source.
    _, live = run_json(capsys, "--mode", "offline", "--frames", "45")
    assert report["digests"] == live["digests"]
    # Asking for more frames than the recording holds ends at the recording.
    code, short = run_json(capsys, "--mode", "offline", "--replay", str(recording), "--frames", "80")
    assert code == 0 and short["frames"] == {"requested": 80, "processed": 45, "stop_reason": "source_exhausted"}


def test_replayed_detections_reproduce_the_mock_decisions(capsys, tmp_path):
    generator = SyntheticFrameSource(VirtualClock(), seed=1)
    mock = MockTargetDetector()
    records = [detection_to_record(i + 1, mock.detect(generator.render(i), 80)) for i in range(50)]
    path = write_detections(tmp_path / "detections.json", records)
    code, replayed = run_json(capsys, "--mode", "offline", "--frames", "50", "--detections", str(path))
    assert code == 0 and replayed["provenance"]["stages"]["detector"]["kind"] == "replay"
    _, live = run_json(capsys, "--mode", "offline", "--frames", "50")
    assert replayed["digests"] == live["digests"] and replayed["decisions"] == live["decisions"]


def test_offline_wall_clock_with_the_opencv_detector(capsys):
    code, report = run_json(
        capsys, "--mode", "offline", "--clock", "wall", "--detector", "opencv", "--fps", "200", "--frames", "5"
    )
    assert code == 0 and report["frames"]["processed"] == 5
    prov = report["provenance"]
    assert prov["clock"] == "wall" and prov["measured_on_hardware"] is False and "latency_model" not in prov
    assert "Not a measurement of the Raspberry Pi 5" in prov["statement"]
    assert report["digests"]["timing"] is None and report["latency_ms"]["t_infer"]["max_ms"] > 0.0


@pytest.mark.parametrize(
    "argv, message",
    [
        (["--mode", "offline", "--camera", "picamera"], "offline mode never opens hardware"),
        (["--mode", "offline", "--detector", "hailo", "--hef", "m.hef"], "offline mode never opens hardware"),
        (["--mode", "bench", "--hef", "m.hef", "--clock", "virtual"], "timed with the wall clock"),
        (["--mode", "bench"], "--detector hailo needs --hef"),
        (["--mode", "offline", "--camera", "replay"], "needs --replay"),
        (["--mode", "offline", "--detector", "replay"], "needs --detections"),
        (["--mode", "offline", "--frames", "0"], "--frames must be positive"),
        (["--mode", "offline", "--fps", "0"], "must be positive"),
        (["--mode", "offline", "--duration", "-1"], "--duration must be positive"),
        (["--mode", "offline", "--fps", "nan"], "must be positive"),
        (["--mode", "offline", "--fps", "1e300"], "usable range"),
        (["--mode", "offline", "--fps", "1e-310"], "too low"),
        (["--mode", "offline", "--height-m", "inf"], "must be positive"),
        (["--mode", "offline", "--ack-timeout-ms", "nan"], "must be positive"),
        (["--mode", "offline", "--duration", "nan"], "--duration must be positive"),
        (["--mode", "bench", "--detector", "mock", "--guard", "serial:/dev/ttyAMA0"], "guard link must look like"),
        (["--mode", "offline", "--replay", "does-not-exist.npz"], "recording not found"),
        (["--mode", "offline", "--detections", "does-not-exist.json"], "could not read detections"),
    ],
)
def test_usage_errors_exit_2(capsys, argv, message):
    code, report = run_json(capsys, *argv)
    assert code == 2 and report["status"] == "usage_error" and message in report["error"]
    with pytest.raises(SystemExit) as info:
        main(argv)
    assert info.value.code == 2 and message in capsys.readouterr().err


@pytest.mark.parametrize(
    "argv",
    [[], ["--mode", "flight"], ["--mode", "offline", "--budget", "warp=5"], ["--mode", "offline", "--budget", "total=fast"], ["fly"]],
)
def test_argparse_errors_exit_2(capsys, argv):
    with pytest.raises(SystemExit) as info:
        main(argv)
    assert info.value.code == 2
    capsys.readouterr()


def test_budget_parsing():
    assert parse_budget("total=50") == ("total", 50.0)
    assert parse_budget("t_mavguard_rtt=2.5") == ("mavguard_rtt", 2.5)
    for bad in ("total", "total=", "total=0", "total=-3", "nope=5", "total=nan", "total=inf"):
        with pytest.raises(argparse.ArgumentTypeError, match="STAGE=MILLISECONDS"):
            parse_budget(bad)


def test_resolve_defaults_per_mode():
    parser = build_parser()
    assert resolve(parser.parse_args(["--mode", "offline"])) == ("synthetic", "mock", "virtual")
    assert resolve(parser.parse_args(["--mode", "bench", "--hef", "m.hef"])) == ("picamera", "hailo", "wall")
    assert resolve(parser.parse_args(["--mode", "offline", "--replay", "r.npz", "--detections", "d.json"])) == (
        "replay", "replay", "virtual",
    )  # fmt: skip
    args = parser.parse_args(["--mode", "bench", "--hef", "m.hef"])
    assert args.guard == "tcp:127.0.0.1:5770" and args.ack_timeout_ms == 250.0 and not args.probe_only


def test_bench_without_the_pi_hardware_exits_3(capsys):
    assert "picamera2" not in sys.modules and "hailo_platform" not in sys.modules
    code, report = run_json(capsys, "--mode", "bench", "--hef", "model.hef")
    assert code == 3 and report["status"] == "hardware_unavailable"
    assert report["error"].startswith("camera: picamera2 is not available")
    # With a stand-in camera the next missing device is the Hailo-8.
    code, report = run_json(capsys, "--mode", "bench", "--camera", "synthetic", "--hef", "model.hef")
    assert code == 3 and report["error"].startswith("detector: hailo_platform (HailoRT) is not installed")
    assert main(["--mode", "bench", "--hef", "model.hef"]) == 3
    assert "hardware_unavailable" in capsys.readouterr().out


def test_selftest_passes_and_reports_json(capsys):
    assert main(["selftest", "--json"]) == 0
    document = json.loads(capsys.readouterr().out)
    assert document["schema"] == "x500.pipeline.latency/1/selftest"
    assert (document["status"], document["exit_code"], document["failed"]) == ("ok", 0, 0)
    names = [check["name"] for check in document["checks"]]
    assert names == [
        "percentiles", "histogram_buckets", "latency_model", "offline_reproducible",
        "sample_accounting", "target_policy", "guard_model", "mavlink_probe",
    ]  # fmt: skip
    assert document["passed"] == len(names) and all(check["ok"] and check["detail"] for check in document["checks"])
    env = document["environment"]
    assert env["picamera2_importable"] is False and env["hailo_platform_importable"] is False
    assert main(["selftest"]) == 0
    text = capsys.readouterr().out
    assert "8 passed, 0 failed: ok (exit 0)" in text and "PASS  percentiles" in text


def test_selftest_reports_a_failing_check(capsys, monkeypatch):
    def broken() -> str:
        raise AssertionError("p99 off by one")

    monkeypatch.setattr(selftest, "CHECKS", (("percentiles", broken),) + selftest.CHECKS[1:])
    assert main(["selftest", "--json"]) == 1
    document = json.loads(capsys.readouterr().out)
    assert (document["status"], document["failed"], document["passed"]) == ("check_failed", 1, 7)
    assert document["checks"][0] == {"name": "percentiles", "ok": False, "detail": "AssertionError: p99 off by one"}
    assert all(check["ok"] for check in document["checks"][1:])
    assert main(["selftest"]) == 1
    assert "FAIL  percentiles" in capsys.readouterr().out


def test_version_flag(capsys):
    with pytest.raises(SystemExit) as info:
        main(["--version"])
    assert info.value.code == 0 and capsys.readouterr().out.strip() == "x500-latency %s" % __version__


def test_module_entry_point_and_exit_status(repo_root):
    env = dict(os.environ)
    env["PYTHONPATH"] = str(repo_root / "src") + os.pathsep + env.get("PYTHONPATH", "")
    base = [sys.executable, "-m", "x500_companion.pipeline"]
    done = subprocess.run(base + ["--mode", "offline", "--frames", "30", "--json"], capture_output=True, text=True, timeout=120, env=env)
    assert done.returncode == 0 and json.loads(done.stdout)["frames"]["processed"] == 30
    failed = subprocess.run(
        base + ["--mode", "offline", "--frames", "30", "--budget", "infer=1"], capture_output=True, text=True, timeout=120, env=env
    )
    assert failed.returncode == 1 and "FAIL  p99 t_infer <= 1 ms" in failed.stdout
    selftested = subprocess.run(base + ["selftest", "--json"], capture_output=True, text=True, timeout=120, env=env)
    assert selftested.returncode == 0 and json.loads(selftested.stdout)["status"] == "ok"


def test_console_script_is_registered(repo_root):
    text = (repo_root / "pyproject.toml").read_text(encoding="ascii")
    assert 'x500-latency = "x500_companion.pipeline.cli:main"' in text
