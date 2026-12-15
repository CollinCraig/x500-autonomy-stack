"""The pipeline loop: sample accounting, dropped frames, determinism, reports."""

import json

import numpy as np
import pytest

from x500_companion.config import CameraConfig
from x500_companion.perception.camera import CameraFrame, NullCamera
from x500_companion.pipeline import Pipeline, PipelineConfig
from x500_companion.pipeline.clock import LatencyModel, VirtualClock, WallClock
from x500_companion.pipeline.detectors import MockTargetDetector
from x500_companion.pipeline.guard import OfflineGuardModel
from x500_companion.pipeline.policy import TargetPolicy
from x500_companion.pipeline import report as report_module
from x500_companion.pipeline.report import (
    EXIT_CHECK_FAILED,
    EXIT_INCOMPLETE,
    EXIT_OK,
    SCHEMA,
    build_report,
    error_report,
    provenance,
    render_text,
)
from x500_companion.pipeline.selftest import reference_run
from x500_companion.pipeline.sources import SyntheticFrameSource

FLAT = {
    "capture": (500_000, 0, 0, 0),
    "infer": (8_000_000, 0, 0, 0),
    "policy": (200_000, 0, 0, 0),
    "mavguard_rtt": (1_000_000, 0, 0, 0),
}
STAND_INS = {
    "frame_source": {"kind": "synthetic", "real_hardware": False},
    "detector": {"kind": "mock", "real_hardware": False},
    "guard": {"kind": "model", "real_hardware": False},
}
REAL = {
    "frame_source": {"kind": "picamera", "real_hardware": True},
    "detector": {"kind": "hailo", "real_hardware": True},
    "guard": {"kind": "mavguard", "real_hardware": True},
}


def build(frames=20, fps=10.0, stages=None, seed=1, guard_kwargs=None, duration_s=None, source=None):
    clock = VirtualClock(LatencyModel(seed, FLAT if stages is None else stages))
    source = source or SyntheticFrameSource(clock, CameraConfig(fps=fps), seed=seed)
    policy = TargetPolicy(source.intrinsics)
    guard = OfflineGuardModel(clock, **(guard_kwargs or {}))
    config = PipelineConfig(frames=frames, fps=fps, duration_s=duration_s)
    return Pipeline(source, MockTargetDetector(), policy, guard, clock, config), clock


def test_stage_samples_are_exact_on_a_flat_latency_model():
    pipeline, clock = build(frames=20)
    result = pipeline.run()
    assert result.processed == 20 and result.stop_reason == "frame_count_reached"
    stages = result.recorder.stages
    assert set(stages["infer"].samples_ns) == {8_000_000}
    assert set(stages["policy"].samples_ns) == {200_000}
    assert set(stages["mavguard_rtt"].samples_ns) == {1_000_000}
    assert set(stages["process"].samples_ns) == {9_200_000}
    # The first frame is ready at once, every later one after the rest of the 100 ms period.
    assert stages["capture"].samples_ns[0] == 500_000
    assert set(stages["capture"].samples_ns[1:]) == {100_000_000 - 9_700_000 + 500_000}
    assert set(stages["total"].samples_ns[1:]) == {100_000_000}
    assert result.dropped() == {
        "capture_gaps": 0,
        "capture_gap_method": "sequence",
        "capture_none": 0,
        "guard_timeouts": 0,
        "deadline_misses": 0,
        "total": 0,
    }
    assert clock.now_ns() == 19 * 100_000_000 + 9_700_000


def test_total_is_capture_plus_process_for_every_frame():
    result = reference_run(frames=200, seed=4)
    stages = result.recorder.stages
    for capture, infer, policy, process, total in zip(
        *(stages[name].samples_ns for name in ("capture", "infer", "policy", "process", "total"))
    ):
        assert capture + process == total and infer + policy < process


def test_a_slow_pipeline_drops_frames_and_counts_them():
    # 25 ms of work per frame against a 10 ms frame period.
    slow = dict(FLAT, infer=(23_300_000, 0, 0, 0))
    pipeline, _ = build(frames=10, fps=100.0, stages=slow)
    result = pipeline.run()
    assert result.processed == 10 and result.deadline_misses == 10
    # Work ends 25 ms into a cycle, so the frames at 10 and 20 ms are lost each time.
    assert result.capture_gaps == 9 * 2 and result.dropped_total == 18
    assert [record["seq"] for record in result.first_records] == [1, 4, 7, 10, 13]


def test_guard_timeouts_are_dropped_frames_without_an_rtt_sample():
    pipeline, _ = build(frames=12, guard_kwargs={"timeout_every": 4, "timeout_ns": 250_000_000})
    result = pipeline.run()
    assert result.guard_timeouts == 3 and result.verdicts == {"allow": 9, "timeout": 3}
    stages = result.recorder.stages
    assert len(stages["mavguard_rtt"]) == 9 and len(stages["total"]) == 12
    assert max(stages["mavguard_rtt"].samples_ns) == 1_000_000
    assert sorted(stages["process"].samples_ns)[-3:] == [258_200_000] * 3
    # Each 250 ms wait spans two more frame periods, so frames are lost at the
    # source too. The last timeout is the last frame of the run, so only the
    # first two are followed by a read that sees the gap.
    assert result.capture_gaps == 2 * 2 and result.deadline_misses == 3
    assert result.dropped_total == 2 * 2 + 3
    assert result.first_records[3]["stage_ns"]["mavguard_rtt"] is None


def test_decisions_follow_the_synthetic_scene():
    pipeline, _ = build(frames=120)
    result = pipeline.run()
    # Frames 41 to 44 and 81 to 84 carry a hazard, frames 55 and 110 have no target.
    assert result.reasons["hazard_on_target"] == 8 and result.reasons["no_target"] == 2
    assert result.actions["hold"] == 10 and sum(result.actions.values()) == 120
    assert result.verdicts == {"allow": 120} and result.guard_states == {"ACTIVE": 120}
    first = result.first_records[0]
    assert first["seq"] == 1 and first["verdict"] == "allow" and len(first["setpoint_body_ms"]) == 3
    assert first["stage_ns"] == {
        "capture": 500_000, "infer": 8_000_000, "policy": 200_000, "mavguard_rtt": 1_000_000, "total": 9_700_000,
    }  # fmt: skip


def test_a_guard_that_is_not_active_denies_every_setpoint():
    pipeline, _ = build(frames=15, guard_kwargs={"state": "YIELDED_TO_PILOT"})
    result = pipeline.run()
    assert result.verdicts == {"deny": 15} and result.guard_states == {"YIELDED_TO_PILOT": 15}
    assert len(result.recorder.stages["mavguard_rtt"]) == 15


def test_runs_are_reproducible_and_seed_dependent():
    one, two, other = reference_run(seed=1), reference_run(seed=1), reference_run(seed=2)
    assert one.decision_digest == two.decision_digest and one.timing_digest == two.timing_digest
    assert one.recorder.summary() == two.recorder.summary()
    assert other.decision_digest != one.decision_digest and other.timing_digest != one.timing_digest


def test_reference_run_matches_the_pinned_digests():
    """Known-answer test: any change to frames, policy or timing shows up here."""
    result = reference_run(frames=120, seed=1, fps=90.0, timeout_every=37)
    assert result.decision_digest == REFERENCE_DECISION_DIGEST
    assert result.timing_digest == REFERENCE_TIMING_DIGEST
    summary = result.recorder.summary()
    assert (summary["t_infer"]["p50_ms"], summary["t_infer"]["p99_ms"]) == REFERENCE_INFER_P50_P99
    assert (result.capture_gaps, result.guard_timeouts, result.deadline_misses) == REFERENCE_DROPS


REFERENCE_DECISION_DIGEST = "2c5cd489c0f42268e8b860ccbf37edd7a62073987bb61efd165efb309d7d866b"
REFERENCE_TIMING_DIGEST = "0d5228978f22db5dbefbc6afca468cb67a076c50820c9538e3870c36269a68f5"
REFERENCE_INFER_P50_P99 = (8.994886, 21.210748)
REFERENCE_DROPS = (127, 3, 24)


def test_duration_limit_stops_the_run():
    pipeline, clock = build(frames=1000, duration_s=1.0)
    result = pipeline.run()
    assert result.stop_reason == "duration_reached" and result.processed == 11
    assert clock.now_ns() >= 1_000_000_000


class ListSource:
    """Hands out prepared frames, then reports the end like a replay does."""

    gap_mode = "sequence"

    def __init__(self, frames):
        self.frames = list(frames)
        self.exhausted = False
        self.intrinsics = CameraConfig().intrinsics()

    def read(self):
        if not self.frames:
            self.exhausted = True
            return None
        return self.frames.pop(0)


def test_an_exhausted_source_ends_the_run_and_sequence_gaps_are_counted():
    image = np.full((400, 640), 100, dtype=np.uint8)
    frames = [CameraFrame(image, 0.1 * seq, seq) for seq in (1, 2, 5, 6, 10)]
    frames.insert(2, None)
    pipeline, _ = build(frames=50, source=ListSource(frames))
    result = pipeline.run()
    assert result.stop_reason == "source_exhausted" and result.processed == 5
    assert result.capture_gaps == 2 + 3 and result.capture_none == 1
    assert result.reasons == {"no_target": 5}


def test_a_camera_that_never_delivers_is_reported_as_stalled():
    clock = VirtualClock(LatencyModel(1, FLAT))
    camera = NullCamera()
    pipeline = Pipeline(
        camera, MockTargetDetector(), TargetPolicy(camera.intrinsics), OfflineGuardModel(clock), clock,
        PipelineConfig(frames=5, max_consecutive_empty_reads=7),
    )  # fmt: skip
    result = pipeline.run()
    assert result.stop_reason == "source_stalled" and result.processed == 0 and result.capture_none == 7
    assert result.gap_method == "timestamp_estimate" and clock.now_ns() == 6 * 1_000_000
    report = build_report(mode="offline", clock_kind="virtual", stages=STAND_INS, config={}, result=result)
    assert report["exit_code"] == EXIT_INCOMPLETE and report["status"] == "run_incomplete"
    assert report["latency_ms"]["t_total"] == {"count": 0}


class TimestampSource:
    """A camera without usable sequence numbers, like the picamera2 adapter."""

    def __init__(self, timestamps):
        self.timestamps = list(timestamps)
        self.exhausted = False
        self.intrinsics = CameraConfig().intrinsics()
        self._seq = 0

    def read(self):
        if not self.timestamps:
            self.exhausted = True
            return None
        self._seq += 1
        return CameraFrame(np.full((400, 640), 100, dtype=np.uint8), self.timestamps.pop(0), self._seq)


def test_gaps_are_estimated_from_timestamps_when_the_camera_has_no_sequence():
    # 10 frames per second: 0.1 s apart is consecutive, 0.3 s apart means two were lost.
    source = TimestampSource([5.00, 5.10, 5.20, 5.50, 5.61, 5.99])
    pipeline, _ = build(frames=50, source=source)
    result = pipeline.run()
    assert result.gap_method == "timestamp_estimate" and result.processed == 6
    assert result.capture_gaps == 2 + 3


def test_stop_request_interrupts_the_run():
    pipeline, _ = build(frames=50)
    original = pipeline.guard.submit

    def submit(out):
        if pipeline.guard.submitted == 3:
            pipeline.request_stop()
        return original(out)

    pipeline.guard.submit = submit
    result = pipeline.run()
    assert result.stop_reason == "interrupted" and result.processed == 4
    report = build_report(mode="offline", clock_kind="virtual", stages=STAND_INS, config={}, result=result)
    assert report["exit_code"] == EXIT_INCOMPLETE


def test_wall_clock_run_measures_real_time_and_has_no_timing_digest():
    clock = WallClock()
    source = SyntheticFrameSource(clock, CameraConfig(fps=200.0))
    pipeline = Pipeline(
        source, MockTargetDetector(), TargetPolicy(source.intrinsics), OfflineGuardModel(clock), clock,
        PipelineConfig(frames=6, fps=200.0),
    )  # fmt: skip
    result = pipeline.run()
    assert result.processed == 6 and result.timing_digest is None and result.decision_digest
    summary = result.recorder.summary()
    assert 0.0 < summary["t_infer"]["max_ms"] < 5000.0
    assert summary["t_total"]["min_ms"] >= summary["t_infer"]["min_ms"]


def test_pipeline_rejects_bad_configuration():
    with pytest.raises(ValueError):
        build(frames=0)
    with pytest.raises(ValueError):
        build(fps=0.0, source=SyntheticFrameSource(VirtualClock()))


# Reports -----------------------------------------------------------------


def test_report_shape_and_json_round_trip():
    result = reference_run()
    report = build_report(
        mode="offline", clock_kind="virtual", stages=STAND_INS, config={"frames": 120}, result=result,
        latency_model=LatencyModel(1).describe(),
    )  # fmt: skip
    assert report["schema"] == SCHEMA == "x500.pipeline.latency/1"
    assert (report["status"], report["exit_code"]) == ("ok", EXIT_OK)
    assert list(report["latency_ms"]) == [
        "t_capture", "t_infer", "t_policy", "t_mavguard_rtt", "t_process", "t_total",
    ]  # fmt: skip
    for stats in report["latency_ms"].values():
        assert {"count", "min_ms", "mean_ms", "p50_ms", "p95_ms", "p99_ms", "max_ms", "histogram"} == set(stats)
        assert stats["min_ms"] <= stats["p50_ms"] <= stats["p95_ms"] <= stats["p99_ms"] <= stats["max_ms"]
    assert report["frames"] == {"requested": 120, "processed": 120, "stop_reason": "frame_count_reached"}
    assert report["dropped_frames"]["total"] == result.dropped_total
    assert report["digests"] == {"decisions": result.decision_digest, "timing": result.timing_digest}
    assert report["provenance"]["latency_model"]["seed"] == 1
    assert json.loads(json.dumps(report)) == report


def test_offline_provenance_never_claims_hardware(monkeypatch):
    virtual = provenance("offline", "virtual", STAND_INS)
    assert virtual["measured_on_hardware"] is False and virtual["latency_source"] == "synthetic latency model"
    assert "Not a measurement of the Raspberry Pi 5" in virtual["statement"]
    wall = provenance("offline", "wall", STAND_INS)
    assert wall["measured_on_hardware"] is False and "wall clock of this host" in wall["statement"]
    monkeypatch.setattr(report_module, "board_model", lambda: "Raspberry Pi 5 Model B Rev 1.0")
    # Even on a Pi with every stage flagged real, an offline or virtual run is not a measurement.
    assert provenance("offline", "wall", REAL)["measured_on_hardware"] is False
    assert provenance("bench", "virtual", REAL)["measured_on_hardware"] is False
    assert set(virtual["host"]) == {"system", "machine", "python", "board"}


@pytest.fixture()
def on_a_pi(monkeypatch):
    monkeypatch.setattr(report_module, "board_model", lambda: "Raspberry Pi 5 Model B Rev 1.0")


def test_bench_provenance_needs_a_raspberry_pi_host():
    assert report_module.board_model() is None
    off_pi = provenance("bench", "wall", REAL)
    assert off_pi["measured_on_hardware"] is False and off_pi["host"]["board"] is None
    assert "Partial bench run" in off_pi["statement"] and "host (not a Raspberry Pi)" in off_pi["statement"]


def test_bench_provenance_needs_all_three_hardware_stages(on_a_pi):
    full = provenance("bench", "wall", REAL)
    assert full["host"]["board"] == "Raspberry Pi 5 Model B Rev 1.0"
    assert full["measured_on_hardware"] is True and "OV9281 through picamera2" in full["statement"]
    for missing in ("frame_source", "detector", "guard"):
        stages = dict(REAL)
        stages[missing] = dict(REAL[missing], real_hardware=False)
        partial = provenance("bench", "wall", stages)
        assert partial["measured_on_hardware"] is False
        assert "Partial bench run" in partial["statement"] and missing in partial["statement"]
        assert "not an end-to-end hardware measurement" in partial["statement"]


def test_budget_and_drop_checks_set_the_exit_code():
    result = reference_run()
    kwargs = dict(mode="offline", clock_kind="virtual", stages=STAND_INS, config={}, result=result)
    passing = build_report(budgets=[("total", 10_000.0), ("infer", 100.0)], max_dropped=10_000, **kwargs)
    assert passing["exit_code"] == EXIT_OK and [c["ok"] for c in passing["checks"]] == [True, True, True]
    tight = build_report(budgets=[("infer", 1.0)], **kwargs)
    assert tight["exit_code"] == EXIT_CHECK_FAILED and tight["status"] == "check_failed"
    assert tight["checks"][0]["name"] == "p99 t_infer <= 1 ms" and tight["checks"][0]["value_ms"] > 1.0
    drops = build_report(max_dropped=0, **kwargs)
    assert drops["exit_code"] == EXIT_CHECK_FAILED and drops["checks"][0]["value"] == result.dropped_total


def test_a_budget_on_a_stage_without_samples_fails():
    pipeline, _ = build(frames=3, guard_kwargs={"timeout_every": 1})
    result = pipeline.run()
    report = build_report(
        mode="offline", clock_kind="virtual", stages=STAND_INS, config={}, result=result, budgets=[("mavguard_rtt", 5.0)]
    )
    assert report["latency_ms"]["t_mavguard_rtt"] == {"count": 0}
    assert report["checks"][0]["ok"] is False and report["exit_code"] == EXIT_CHECK_FAILED


def test_text_rendering_labels_the_run(on_a_pi):
    result = reference_run()
    kwargs = dict(config={}, result=result, budgets=[("total", 1.0)])
    text = render_text(build_report(mode="offline", clock_kind="virtual", stages=STAND_INS, **kwargs), histograms=True)
    assert "SYNTHETIC LATENCY MODEL, NOT A HARDWARE MEASUREMENT" in text
    assert "frame_source  synthetic  stand-in" in text and "t_mavguard_rtt (ms)" in text
    assert "FAIL  p99 t_total <= 1 ms" in text and text.endswith("status check_failed (exit 1)")
    assert "capture gaps %d (sequence)" % result.capture_gaps in text
    partial = dict(REAL, detector={"kind": "opencv", "real_hardware": False})
    text = render_text(build_report(mode="bench", clock_kind="wall", stages=partial, **kwargs))
    assert "NOT AN END-TO-END HARDWARE MEASUREMENT" in text and "detector      opencv     stand-in" in text
    assert "HARDWARE BENCH MEASUREMENT" not in text.replace("NOT AN END-TO-END HARDWARE MEASUREMENT", "")
    text = render_text(build_report(mode="bench", clock_kind="wall", stages=REAL, **kwargs))
    assert "HARDWARE BENCH MEASUREMENT" in text and "guard         mavguard   hardware path" in text


def test_error_report():
    report = error_report("bench", 3, "camera: not there")
    assert report == {
        "schema": SCHEMA,
        "tool_version": report["tool_version"],
        "mode": "bench",
        "status": "hardware_unavailable",
        "exit_code": 3,
        "error": "camera: not there",
    }
    assert render_text(report) == "x500-latency hardware_unavailable: camera: not there (exit 3)"
