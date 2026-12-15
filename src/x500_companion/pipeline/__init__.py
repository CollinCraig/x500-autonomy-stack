"""Vision-to-safety pipeline with per-stage latency instrumentation.

    frame source -> detector -> target policy -> guard boundary -> decision

Two ways to run it (see cli.py):

offline  Synthetic or replayed frames, a deterministic detector, an in-process
         guard model and a virtual clock. Every number is reproducible bit for
         bit, which is what the unit suite and CI check. The latencies come
         from a seeded model and are not measurements of any hardware.
bench    The OV9281 through picamera2, the Hailo-8 through HailoRT and a
         running mavguard-rs in front of the Pixhawk 6C, timed with the
         monotonic clock of the Pi 5. Nothing falls back silently: a missing
         device ends the run with its own exit code.
"""

from .clock import LatencyModel, VirtualClock, WallClock
from .latency import STAGES, LatencyRecorder, StageSamples, percentile
from .runner import Pipeline, PipelineConfig, RunResult

__all__ = [
    "STAGES",
    "LatencyModel",
    "LatencyRecorder",
    "Pipeline",
    "PipelineConfig",
    "RunResult",
    "StageSamples",
    "VirtualClock",
    "WallClock",
    "percentile",
]
