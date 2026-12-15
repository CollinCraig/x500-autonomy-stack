"""The pipeline loop and its run record.

One cycle:

    t0  source.read()             -> t_capture
    t1  detector.detect()         -> t_infer
    t2  policy.decide()           -> t_policy
    t3  guard.submit()            -> t_mavguard_rtt
    t4

t_process is t4 - t1 and t_total is t4 - t0. A cycle whose guard round trip
timed out has no t_mavguard_rtt sample (there was no round trip to time) and
is counted under dropped frames instead. Its t_process and t_total still go
into the histograms, because the cycle did take that long.

Dropped frames are reported in four separate counts:

capture_gaps     frames the source produced while the pipeline was busy
capture_none     reads that returned no frame
guard_timeouts   cycles with no decision from the guard in time
deadline_misses  cycles whose t_process exceeded one frame period
"""

from __future__ import annotations

import hashlib
from dataclasses import dataclass, field
from typing import Any

from .clock import Clock
from .guard import GuardDecision
from .latency import LatencyRecorder
from .policy import PolicyOutput, TargetPolicy

STOP_FRAMES = "frame_count_reached"
STOP_DURATION = "duration_reached"
STOP_EXHAUSTED = "source_exhausted"
STOP_STALLED = "source_stalled"
STOP_INTERRUPTED = "interrupted"


@dataclass(frozen=True)
class PipelineConfig:
    frames: int = 300
    duration_s: float | None = None
    fps: float = 10.0
    patch_px: int = 80
    max_consecutive_empty_reads: int = 50
    keep_records: int = 5


@dataclass
class RunResult:
    recorder: LatencyRecorder
    requested_frames: int
    processed: int = 0
    stop_reason: str = ""
    capture_gaps: int = 0
    capture_none: int = 0
    guard_timeouts: int = 0
    deadline_misses: int = 0
    gap_method: str = "sequence"
    actions: dict[str, int] = field(default_factory=dict)
    reasons: dict[str, int] = field(default_factory=dict)
    verdicts: dict[str, int] = field(default_factory=dict)
    guard_states: dict[str, int] = field(default_factory=dict)
    first_records: list[dict[str, Any]] = field(default_factory=list)
    decision_digest: str = ""
    timing_digest: str | None = None

    @property
    def dropped_total(self) -> int:
        return self.capture_gaps + self.capture_none + self.guard_timeouts

    def dropped(self) -> dict[str, object]:
        return {
            "capture_gaps": self.capture_gaps,
            "capture_gap_method": self.gap_method,
            "capture_none": self.capture_none,
            "guard_timeouts": self.guard_timeouts,
            "deadline_misses": self.deadline_misses,
            "total": self.dropped_total,
        }


def _bump(counts: dict[str, int], key: str) -> None:
    counts[key] = counts.get(key, 0) + 1


class Pipeline:
    def __init__(
        self,
        source: Any,
        detector: Any,
        policy: TargetPolicy,
        guard: Any,
        clock: Clock,
        config: PipelineConfig | None = None,
    ) -> None:
        self.source = source
        self.detector = detector
        self.policy = policy
        self.guard = guard
        self.clock = clock
        self.config = config or PipelineConfig()
        if self.config.frames <= 0:
            raise ValueError("frames must be positive")
        if self.config.fps <= 0.0:
            raise ValueError("fps must be positive")
        self.period_ns = int(round(1e9 / self.config.fps))
        self._stop = False

    def request_stop(self) -> None:
        self._stop = True

    def _gaps(self, frame: Any, last_seq: int | None, last_ts: float | None) -> int:
        if getattr(self.source, "gap_mode", "timestamp") == "sequence":
            return 0 if last_seq is None else max(0, int(frame.seq) - last_seq - 1)
        if last_ts is None:
            return 0
        periods = int(round((float(frame.timestamp) - last_ts) * 1e9 / self.period_ns))
        return max(0, periods - 1)

    def run(self) -> RunResult:
        cfg, clock = self.config, self.clock
        sequence_gaps = getattr(self.source, "gap_mode", "timestamp") == "sequence"
        result = RunResult(
            LatencyRecorder(), cfg.frames, gap_method="sequence" if sequence_gaps else "timestamp_estimate"
        )
        decisions = hashlib.sha256()
        timing = hashlib.sha256() if clock.kind == "virtual" else None
        begin_frame = getattr(self.detector, "begin_frame", None)
        start_ns = clock.now_ns()
        limit_ns = None if cfg.duration_s is None else int(cfg.duration_s * 1e9)
        last_seq: int | None = None
        last_ts: float | None = None
        empty_reads = 0
        while True:
            if self._stop:
                result.stop_reason = STOP_INTERRUPTED
                break
            if result.processed >= cfg.frames:
                result.stop_reason = STOP_FRAMES
                break
            if limit_ns is not None and clock.now_ns() - start_ns >= limit_ns:
                result.stop_reason = STOP_DURATION
                break

            t0 = clock.now_ns()
            frame = self.source.read()
            if frame is None:
                if getattr(self.source, "exhausted", False):
                    result.stop_reason = STOP_EXHAUSTED
                    break
                result.capture_none += 1
                empty_reads += 1
                if empty_reads >= cfg.max_consecutive_empty_reads:
                    result.stop_reason = STOP_STALLED
                    break
                clock.sleep_until_ns(clock.now_ns() + 1_000_000)
                continue
            empty_reads = 0
            clock.charge("capture")
            t1 = clock.now_ns()

            result.capture_gaps += self._gaps(frame, last_seq, last_ts)
            last_seq, last_ts = int(frame.seq), float(frame.timestamp)
            if begin_frame is not None:
                begin_frame(frame.seq)

            detection = self.detector.detect(frame.image, cfg.patch_px)
            clock.charge("infer")
            t2 = clock.now_ns()

            out: PolicyOutput = self.policy.decide(detection)
            clock.charge("policy")
            t3 = clock.now_ns()

            decision: GuardDecision = self.guard.submit(out)
            t4 = clock.now_ns()

            recorder = result.recorder
            recorder.add("capture", t1 - t0)
            recorder.add("infer", t2 - t1)
            recorder.add("policy", t3 - t2)
            if decision.timed_out:
                result.guard_timeouts += 1
            else:
                recorder.add("mavguard_rtt", t4 - t3)
            recorder.add("process", t4 - t1)
            recorder.add("total", t4 - t0)
            if t4 - t1 > self.period_ns:
                result.deadline_misses += 1

            result.processed += 1
            _bump(result.actions, out.action)
            _bump(result.reasons, out.reason)
            _bump(result.verdicts, decision.verdict)
            _bump(result.guard_states, decision.guard_state)
            line = "%d|%s|%s|%s|%.6f|%.6f|%.6f|%.6f|%.6f|%.6f\n" % (
                frame.seq, out.action, out.reason, decision.verdict,
                out.vx, out.vy, out.vz, decision.vx, decision.vy, decision.vz,
            )  # fmt: skip
            decisions.update(line.encode("ascii"))
            if timing is not None:
                timing.update(("%d|%d|%d|%d|%d\n" % (frame.seq, t1 - t0, t2 - t1, t3 - t2, t4 - t3)).encode("ascii"))
            if len(result.first_records) < cfg.keep_records:
                result.first_records.append(
                    {
                        "seq": int(frame.seq),
                        "action": out.action,
                        "reason": out.reason,
                        "setpoint_body_ms": [round(out.vx, 6), round(out.vy, 6), round(out.vz, 6)],
                        "verdict": decision.verdict,
                        "guard_state": decision.guard_state,
                        "stage_ns": {
                            "capture": t1 - t0,
                            "infer": t2 - t1,
                            "policy": t3 - t2,
                            "mavguard_rtt": None if decision.timed_out else t4 - t3,
                            "total": t4 - t0,
                        },
                    }
                )
        result.decision_digest = decisions.hexdigest()
        result.timing_digest = None if timing is None else timing.hexdigest()
        return result
