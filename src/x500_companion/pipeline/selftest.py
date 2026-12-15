"""Built-in self test of the harness: `x500-latency selftest [--json]`.

Checks the instrumentation arithmetic against known answers, that an offline
run is reproducible, the policy and guard model against hand-worked cases and
the MAVLink probe encoding. It needs no hardware and opens no socket.

The `environment` block reports whether the Pi 5 Python modules can be
imported on this machine. It is information for the operator and never makes
the self test fail.
"""

from __future__ import annotations

import importlib.util
from typing import Any, Callable

from .. import __version__
from ..config import CameraConfig
from ..perception.detector import ClearPatch, DetectionResult, HazardBox
from .clock import LatencyModel, VirtualClock
from .detectors import MockTargetDetector
from .guard import MASK_BODY_VELOCITY, PROBE_MESSAGE_ID, GuardLimits, OfflineGuardModel, mavlink2
from .latency import BUCKET_EDGES_US, StageSamples, percentile
from .policy import PolicyConfig, PolicyOutput, TargetPolicy
from .report import SCHEMA, board_model
from .runner import Pipeline, PipelineConfig, RunResult
from .sources import SyntheticFrameSource


def reference_run(frames: int = 120, seed: int = 1, fps: float = 90.0, timeout_every: int = 37) -> RunResult:
    """A complete offline run on the virtual clock with the default stand-ins."""
    clock = VirtualClock(LatencyModel(seed))
    config = CameraConfig(fps=fps)
    source = SyntheticFrameSource(clock, config, seed=seed)
    policy = TargetPolicy(source.intrinsics, PolicyConfig())
    guard = OfflineGuardModel(clock, timeout_every=timeout_every)
    return Pipeline(source, MockTargetDetector(), policy, guard, clock, PipelineConfig(frames=frames, fps=fps)).run()


def _check_percentiles() -> str:
    data = list(range(1, 101))
    got = [percentile(data, p) for p in (50, 95, 99, 100)]
    assert got == [50, 95, 99, 100], got
    assert percentile([7], 99) == 7
    assert [percentile([10, 20, 30, 40], p) for p in (25, 50, 75, 99)] == [10, 20, 30, 40]
    return "nearest rank on 1..100 gives 50, 95, 99, 100"


def _check_histogram() -> str:
    samples = StageSamples("x")
    for value_us in (50, 51, 1_000, 1_001, 2_000_000):
        samples.add(value_us * 1000)
    counts = [row["count"] for row in samples.buckets()]
    assert sum(counts) == 5 and counts[0] == 1 and counts[1] == 1 and counts[-1] == 1, counts
    assert counts[BUCKET_EDGES_US.index(1_000)] == 1 and counts[BUCKET_EDGES_US.index(2_000)] == 1, counts
    return "bucket edges are inclusive, overflow bucket catches 2 s"


def _check_latency_model() -> str:
    one, two, other = LatencyModel(5), LatencyModel(5), LatencyModel(6)
    first = [one.draw_ns("infer") for _ in range(200)]
    assert first == [two.draw_ns("infer") for _ in range(200)]
    assert first != [other.draw_ns("infer") for _ in range(200)]
    base, jitter, every, spike = LatencyModel.DEFAULT["infer"]
    assert all(base <= value <= base + jitter + spike for value in first)
    assert first[every - 1] >= base + spike
    return "same seed gives the same 200 draws, another seed does not"


def _check_reproducible() -> str:
    first, second = reference_run(), reference_run()
    assert first.processed == second.processed == 120
    assert first.decision_digest == second.decision_digest
    assert first.timing_digest == second.timing_digest and first.timing_digest
    assert reference_run(seed=2).timing_digest != first.timing_digest
    return "two runs of 120 frames agree on both digests (%s)" % first.timing_digest[:12]


def _check_accounting() -> str:
    result = reference_run()
    stages = result.recorder.stages
    assert len(stages["total"]) == len(stages["capture"]) == result.processed
    assert len(stages["mavguard_rtt"]) == result.processed - result.guard_timeouts
    assert result.guard_timeouts == result.verdicts.get("timeout", 0) == 120 // 37
    assert sum(result.actions.values()) == sum(result.verdicts.values()) == result.processed
    for capture, process, total in zip(
        stages["capture"].samples_ns, stages["process"].samples_ns, stages["total"].samples_ns
    ):
        assert capture + process == total
    assert result.capture_gaps > 0 and result.deadline_misses > 0
    return "stage samples add up, %d capture gaps and %d guard timeouts counted" % (
        result.capture_gaps,
        result.guard_timeouts,
    )


def _check_policy() -> str:
    intr = CameraConfig().intrinsics()
    policy = TargetPolicy(intr, PolicyConfig(height_m=4.0, gain_per_s=0.5, max_speed_ms=1.0))
    assert policy.decide(DetectionResult()).reason == "no_target"
    centred = policy.decide(DetectionResult(patches=[ClearPatch(intr.cx, intr.cy, 40.0, 1.0, 20.0)]))
    assert centred.action == "descend" and centred.vz > 0.0 and centred.vx == 0.0
    # Target to the right of and above the image centre: fly right and forward.
    patch = ClearPatch(intr.cx + intr.fx * 0.1, intr.cy - intr.fy * 0.05, 40.0, 1.0, 20.0)
    out = policy.decide(DetectionResult(patches=[patch]))
    assert out.action == "track" and abs(out.vy - 0.2) < 1e-9 and abs(out.vx - 0.1) < 1e-9, out
    blocked = policy.decide(DetectionResult(patches=[patch], hazards=[HazardBox(patch.cx, patch.cy, 5.0, 5.0, 1.0)]))
    assert blocked.action == "hold" and blocked.reason == "hazard_on_target"
    return "hold, descend, track and hazard cases match the hand-worked values"


def _check_guard_model() -> str:
    clock = VirtualClock()
    guard = OfflineGuardModel(clock, GuardLimits(max_horiz_speed_ms=5.0, max_descent_ms=1.5))
    assert guard.submit(PolicyOutput("track", "offset", 1.0, 0.0, 0.0)).verdict == "allow"
    clamped = guard.submit(PolicyOutput("track", "offset", 6.0, 8.0, 3.0))
    assert clamped.verdict == "clamp" and abs(clamped.vx - 3.0) < 1e-9 and abs(clamped.vy - 4.0) < 1e-9
    assert clamped.vz == 1.5
    assert guard.submit(PolicyOutput("track", "offset", float("nan"), 0.0, 0.0)).verdict == "deny"
    yielded = OfflineGuardModel(clock, state="YIELDED_TO_PILOT")
    assert yielded.submit(PolicyOutput("track", "offset", 1.0, 0.0, 0.0)).reason == "guard_state"
    return "allow, clamp to 5 m/s, deny non-finite and deny when not ACTIVE"


def _check_mavlink_probe() -> str:
    class Sink:
        def __init__(self) -> None:
            self.data = b""

        def write(self, data: bytes) -> int:
            self.data += bytes(data)
            return len(data)

    sink = Sink()
    sender = mavlink2.MAVLink(sink, srcSystem=1, srcComponent=191)
    sender.command_long_send(1, 1, mavlink2.MAV_CMD_REQUEST_MESSAGE, 0, float(PROBE_MESSAGE_ID), 0, 0, 0, 0, 0, 0)
    sender.set_position_target_local_ned_send(
        0, 1, 1, mavlink2.MAV_FRAME_BODY_NED, MASK_BODY_VELOCITY, 0, 0, 0, 0.5, -0.25, 0.0, 0, 0, 0, 0, 0
    )
    decoded = mavlink2.MAVLink(None).parse_buffer(sink.data) or []
    assert [m.get_type() for m in decoded] == ["COMMAND_LONG", "SET_POSITION_TARGET_LOCAL_NED"]
    assert decoded[0].command == 512 and decoded[0].param1 == 148.0
    assert decoded[1].type_mask == 0x0DC7 and decoded[1].coordinate_frame == 8 and decoded[1].vy == -0.25
    return "probe and body-frame velocity setpoint encode and decode as MAVLink 2"


CHECKS: tuple[tuple[str, Callable[[], str]], ...] = (
    ("percentiles", _check_percentiles),
    ("histogram_buckets", _check_histogram),
    ("latency_model", _check_latency_model),
    ("offline_reproducible", _check_reproducible),
    ("sample_accounting", _check_accounting),
    ("target_policy", _check_policy),
    ("guard_model", _check_guard_model),
    ("mavlink_probe", _check_mavlink_probe),
)


def environment() -> dict[str, Any]:
    """What the bench mode would find on this machine. Informational."""

    def importable(name: str) -> bool:
        try:
            return importlib.util.find_spec(name) is not None
        except (ImportError, ValueError):
            return False

    return {
        "board": board_model(),
        "picamera2_importable": importable("picamera2"),
        "hailo_platform_importable": importable("hailo_platform"),
        "note": "importable means the Python module was found, not that the device answers",
    }


def run_selftest() -> dict[str, Any]:
    checks = []
    for name, check in CHECKS:
        try:
            detail, ok = check(), True
        except Exception as exc:  # a failed check must not hide the others
            detail, ok = "%s: %s" % (type(exc).__name__, exc), False
        checks.append({"name": name, "ok": ok, "detail": detail})
    passed = all(check["ok"] for check in checks)
    return {
        "schema": SCHEMA + "/selftest",
        "tool_version": __version__,
        "status": "ok" if passed else "check_failed",
        "exit_code": 0 if passed else 1,
        "passed": sum(1 for check in checks if check["ok"]),
        "failed": sum(1 for check in checks if not check["ok"]),
        "checks": checks,
        "environment": environment(),
    }


def render_selftest(document: dict[str, Any]) -> str:
    lines = ["x500-latency selftest %s" % document["tool_version"], ""]
    for check in document["checks"]:
        lines.append("%-4s  %-22s %s" % ("PASS" if check["ok"] else "FAIL", check["name"], check["detail"]))
    env = document["environment"]
    lines += [
        "",
        "environment: board %s, picamera2 %s, hailo_platform %s"
        % (
            env["board"] or "not a Raspberry Pi",
            "importable" if env["picamera2_importable"] else "absent",
            "importable" if env["hailo_platform_importable"] else "absent",
        ),
        "",
        "%d passed, %d failed: %s (exit %d)"
        % (document["passed"], document["failed"], document["status"], document["exit_code"]),
    ]
    return "\n".join(lines)
