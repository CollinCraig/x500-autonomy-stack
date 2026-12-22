"""Command line entry point: x500-latency / python -m x500_companion.pipeline.

    x500-latency --mode offline
        Deterministic run for CI: synthetic frames, mock detector, guard
        model, virtual clock. The same command prints the same numbers on
        every machine. The latencies come from a seeded model, not from
        hardware.

    x500-latency --mode bench --hef /path/to/model.hef
        Live run on the Raspberry Pi 5: OV9281 through picamera2, Hailo-8
        through HailoRT, mavguard-rs on tcp:127.0.0.1:5770 with the Pixhawk
        6C behind it. Bench only, disarmed, propellers off. A missing device
        ends the run with its own exit code, nothing falls back silently.

    x500-latency selftest [--json]
        Known-answer checks of the harness itself. No hardware.

--json prints one JSON document on stdout and nothing else. --out FILE also
writes it to a file.

Exit status:
    0  ok
    1  check failed (a --budget or --max-dropped limit, or a selftest check)
    2  usage error
    3  hardware unavailable (camera, HailoRT, Hailo device or HEF)
    4  guard unavailable (no link, no autopilot heartbeat, no mavguard heartbeat)
    5  safety refusal (the autopilot reports armed)
    6  run incomplete (source stalled, interrupted, or no frame processed)
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import sys
from typing import Any, Sequence

from .. import __version__
from ..config import CameraConfig
from ..perception.camera import CameraUnavailable, PiCameraOV9281Source
from ..perception.detector import OpenCVHazardDetector
from ..perception.hailo_adapter import HailoDetectorAdapter, HailoUnavailable
from .clock import Clock, LatencyModel, VirtualClock, WallClock
from .detectors import MockTargetDetector, ReplayDetector
from .guard import (
    GUARD_STATES,
    GuardLinkError,
    MavguardLink,
    OfflineGuardModel,
    VehicleArmed,
    check_timeout,
    parse_guard_uri,
)
from .latency import STAGES
from .policy import PolicyConfig, TargetPolicy
from .report import (
    EXIT_GUARD_UNAVAILABLE,
    EXIT_HARDWARE_UNAVAILABLE,
    EXIT_SAFETY_REFUSED,
    EXIT_USAGE,
    build_report,
    error_report,
    render_text,
)
from .runner import Pipeline, PipelineConfig
from .selftest import render_selftest, run_selftest
from .sources import ReplayError, ReplayFrameSource, SyntheticFrameSource

DEFAULT_GUARD_URI = "tcp:127.0.0.1:5770"
MAX_FPS = 1000.0
MAX_TIMEOUT_MS = 60_000.0
MAX_DURATION_S = 86_400.0


class UsageError(Exception):
    """A combination of options that makes no sense. Exit status 2."""


class StageUnavailable(Exception):
    """A stage could not be built. Carries the exit status."""

    def __init__(self, code: int, message: str) -> None:
        super().__init__(message)
        self.code = code


def parse_budget(text: str) -> tuple[str, float]:
    stage, sep, value = text.partition("=")
    stage = stage.strip()
    stage = stage[2:] if stage.startswith("t_") else stage
    try:
        limit = float(value)
    except ValueError:
        limit = -1.0
    if not sep or stage not in STAGES or not 0.0 < limit < math.inf:
        raise argparse.ArgumentTypeError(
            "budget must look like STAGE=MILLISECONDS with STAGE one of %s" % ", ".join(STAGES)
        )
    return stage, limit


def parse_connect_timeout(text: str) -> float:
    try:
        return check_timeout("timeout", float(text))
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from None


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="x500-latency",
        description="Vision-to-safety pipeline with per-stage latency histograms "
        "(OV9281 -> Hailo-8 -> mavguard-rs -> Pixhawk 6C).",
        epilog="Exit status: 0 ok, 1 check failed, 2 usage, 3 hardware unavailable, "
        "4 guard unavailable, 5 safety refusal (armed), 6 run incomplete.",
    )
    parser.add_argument("command", nargs="?", choices=("run", "selftest"), default="run")
    parser.add_argument("--version", action="version", version="x500-latency %s" % __version__)
    parser.add_argument("--mode", choices=("offline", "bench"), help="offline: deterministic, no hardware. bench: live Pi 5")
    parser.add_argument("--frames", type=int, help="frames to process (default 300, or the whole recording for a replay)")
    parser.add_argument("--duration", type=float, metavar="SECONDS", help="stop after this much pipeline time")
    parser.add_argument("--fps", type=float, default=10.0, help="camera frame rate (default 10)")
    parser.add_argument("--seed", type=int, default=1, help="seed of the synthetic frames and the latency model")
    parser.add_argument("--height-m", type=float, default=4.0, help="height above ground assumed by the policy")
    parser.add_argument("--camera", choices=("auto", "synthetic", "replay", "picamera"), default="auto")
    parser.add_argument("--replay", metavar="PATH", help=".npz recording or folder of greyscale images")
    parser.add_argument("--detector", choices=("auto", "mock", "replay", "opencv", "hailo"), default="auto")
    parser.add_argument("--detections", metavar="PATH", help="recorded detections (JSON) for --detector replay")
    parser.add_argument("--hef", metavar="PATH", help="Hailo HEF model for --detector hailo")
    parser.add_argument("--hef-format", choices=("nms", "mask"), default="nms", help="HEF output layout")
    parser.add_argument("--clock", choices=("virtual", "wall"), help="offline only: virtual (default) or wall")
    parser.add_argument("--guard", metavar="URI", default=DEFAULT_GUARD_URI, help="bench: mavguard-rs companion endpoint")
    parser.add_argument("--guard-state", choices=tuple(GUARD_STATES.values()), default="ACTIVE", help="offline guard model state")
    parser.add_argument("--guard-timeout-every", type=int, default=0, metavar="N", help="offline guard model: lose every Nth reply")
    parser.add_argument("--ack-timeout-ms", type=float, default=250.0, help="guard decision timeout (default 250)")
    parser.add_argument("--connect-timeout", type=parse_connect_timeout, default=10.0, metavar="SECONDS", help="bench: seconds to wait for the autopilot heartbeat")
    parser.add_argument("--probe-only", action="store_true", help="bench: send the round-trip probe but no setpoints")
    parser.add_argument("--allow-no-guard", action="store_true", help="bench: run without a mavguard heartbeat (partial bench)")
    parser.add_argument("--budget", type=parse_budget, action="append", default=[], metavar="STAGE=MS", help="fail when the p99 of a stage exceeds MS, repeatable")
    parser.add_argument("--max-dropped", type=int, metavar="N", help="fail when more than N frames are dropped")
    parser.add_argument("--json", action="store_true", help="print the report as JSON")
    parser.add_argument("--out", metavar="FILE", help="also write the JSON report to FILE")
    parser.add_argument("--histograms", action="store_true", help="add text histograms to the summary")
    return parser


def resolve(args: argparse.Namespace) -> tuple[str, str, str]:
    """Settle the camera, detector and clock choices. Raises UsageError."""
    offline = args.mode == "offline"
    camera = args.camera
    if camera == "auto":
        camera = "replay" if args.replay else ("synthetic" if offline else "picamera")
    detector = args.detector
    if detector == "auto":
        detector = "replay" if args.detections else ("mock" if offline else "hailo")
    clock = args.clock or ("virtual" if offline else "wall")
    if offline and camera == "picamera":
        raise UsageError("offline mode never opens hardware: --camera picamera needs --mode bench")
    if offline and detector == "hailo":
        raise UsageError("offline mode never opens hardware: --detector hailo needs --mode bench")
    if not offline and clock == "virtual":
        raise UsageError("bench mode is timed with the wall clock, --clock virtual is for offline mode")
    if camera == "replay" and not args.replay:
        raise UsageError("--camera replay needs --replay PATH")
    if detector == "replay" and not args.detections:
        raise UsageError("--detector replay needs --detections PATH")
    if detector == "hailo" and not args.hef:
        raise UsageError("--detector hailo needs --hef PATH (bench mode uses the Hailo-8 unless --detector says otherwise)")
    if args.frames is not None and args.frames <= 0:
        raise UsageError("--frames must be positive")
    # The comparisons are written so that NaN fails them too.
    if not (0.0 < args.fps <= MAX_FPS and 0.0 < args.height_m < math.inf and 0.0 < args.ack_timeout_ms <= MAX_TIMEOUT_MS):
        raise UsageError("--fps, --height-m and --ack-timeout-ms must be positive and in a usable range")
    # A tiny rate has a frame period that no clock can hold (1 / 1e-310 is infinite).
    if not 1.0 / args.fps <= MAX_DURATION_S:
        raise UsageError("--fps is too low: one frame would take more than %.0f s" % MAX_DURATION_S)
    if args.duration is not None and not 0.0 < args.duration <= MAX_DURATION_S:
        raise UsageError("--duration must be positive and at most %.0f s" % MAX_DURATION_S)
    if not offline:
        try:
            parse_guard_uri(args.guard)
        except ValueError as exc:
            raise UsageError(str(exc)) from exc
    return camera, detector, clock


def build_source(kind: str, args: argparse.Namespace, clock: Clock, config: CameraConfig) -> tuple[Any, dict[str, object]]:
    if kind == "synthetic":
        source = SyntheticFrameSource(clock, config, seed=args.seed)
        return source, {"kind": "synthetic", "real_hardware": False, "note": "seeded synthetic frames"}
    if kind == "replay":
        try:
            source = ReplayFrameSource(clock, args.replay, config)
        except ReplayError as exc:
            raise UsageError(str(exc)) from exc
        return source, {"kind": "replay", "real_hardware": False, "note": "%d recorded frames" % len(source)}
    try:
        camera = PiCameraOV9281Source(config)
    except CameraUnavailable as exc:
        raise StageUnavailable(EXIT_HARDWARE_UNAVAILABLE, "camera: %s" % exc) from exc
    return camera, {"kind": "picamera", "real_hardware": True, "note": "OV9281 through picamera2"}


def build_detector_stage(kind: str, args: argparse.Namespace) -> tuple[Any, dict[str, object]]:
    if kind == "mock":
        return MockTargetDetector(), {"kind": "mock", "real_hardware": False, "note": "threshold detector for synthetic frames"}
    if kind == "replay":
        try:
            return ReplayDetector(args.detections), {"kind": "replay", "real_hardware": False, "note": "recorded detections"}
        except ValueError as exc:
            raise UsageError(str(exc)) from exc
    if kind == "opencv":
        return OpenCVHazardDetector(), {"kind": "opencv", "real_hardware": False, "note": "OpenCV detector on the host CPU"}
    try:
        detector = HailoDetectorAdapter(args.hef, args.hef_format)
    except HailoUnavailable as exc:
        raise StageUnavailable(EXIT_HARDWARE_UNAVAILABLE, "detector: %s" % exc) from exc
    return detector, {"kind": "hailo", "real_hardware": True, "note": "HailoRT, %s" % args.hef}


def execute(args: argparse.Namespace) -> dict[str, Any]:
    """Build the stages, run the pipeline and return the report."""
    camera_kind, detector_kind, clock_kind = resolve(args)
    model = LatencyModel(args.seed) if clock_kind == "virtual" else None
    clock: Clock = VirtualClock(model) if model is not None else WallClock()
    camera_config = CameraConfig(fps=args.fps)
    closers = []
    try:
        source, source_info = build_source(camera_kind, args, clock, camera_config)
        closers.append(source.close)
        detector, detector_info = build_detector_stage(detector_kind, args)
        closers.append(getattr(detector, "close", lambda: None))
        if args.mode == "offline":
            guard: Any = OfflineGuardModel(
                clock,
                state=args.guard_state,
                timeout_every=args.guard_timeout_every,
                timeout_ns=int(args.ack_timeout_ms * 1e6),
            )
        else:
            guard = MavguardLink(
                args.guard,
                ack_timeout_s=args.ack_timeout_ms / 1000.0,
                send_setpoints=not args.probe_only,
                require_guard=not args.allow_no_guard,
                clock=clock,
            )
            closers.append(guard.close)
            try:
                guard.connect(timeout_s=args.connect_timeout)
            except GuardLinkError as exc:
                raise StageUnavailable(EXIT_GUARD_UNAVAILABLE, "guard: %s" % exc) from exc
            except VehicleArmed as exc:
                raise StageUnavailable(EXIT_SAFETY_REFUSED, str(exc)) from exc
        frames = args.frames
        if frames is None:
            frames = len(source) if camera_kind == "replay" else 300
        policy = TargetPolicy(source.intrinsics, PolicyConfig(height_m=args.height_m))
        pipeline = Pipeline(
            source, detector, policy, guard, clock, PipelineConfig(frames=frames, duration_s=args.duration, fps=args.fps)
        )
        previous = None
        try:
            previous = signal.signal(signal.SIGINT, lambda *_: pipeline.request_stop())
        except ValueError:  # not the main thread
            previous = None
        try:
            result = pipeline.run()
        except GuardLinkError as exc:
            raise StageUnavailable(EXIT_GUARD_UNAVAILABLE, "guard: %s" % exc) from exc
        except VehicleArmed as exc:
            raise StageUnavailable(EXIT_SAFETY_REFUSED, str(exc)) from exc
        finally:
            if previous is not None:
                signal.signal(signal.SIGINT, previous)
        config = {
            "frames": frames,
            "duration_s": args.duration,
            "fps": args.fps,
            "seed": args.seed,
            "height_m": args.height_m,
            "ack_timeout_ms": args.ack_timeout_ms,
            "processing_resolution": [camera_config.proc_width, camera_config.proc_height],
        }
        return build_report(
            mode=args.mode,
            clock_kind=clock_kind,
            stages={"frame_source": source_info, "detector": detector_info, "guard": guard.describe()},
            config=config,
            result=result,
            budgets=args.budget,
            max_dropped=args.max_dropped,
            latency_model=None if model is None else model.describe(),
        )
    finally:
        for close in reversed(closers):
            try:
                close()
            except Exception:
                pass


def emit(document: dict[str, Any], text: str, args: argparse.Namespace) -> int:
    """Print the report and write --out. Returns the exit status of the command."""
    encoded = json.dumps(document, indent=2)
    # Print first: a bench run must not be lost to a bad --out path.
    print(encoded if args.json else text)
    sys.stdout.flush()
    if args.out:
        try:
            with open(args.out, "w", encoding="ascii") as handle:
                handle.write(encoded + "\n")
        except OSError as exc:
            print("x500-latency: cannot write --out %s: %s" % (args.out, exc.strerror or exc), file=sys.stderr)
            return EXIT_USAGE
    return int(document["exit_code"])


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.command == "selftest":
        document = run_selftest()
        return emit(document, render_selftest(document), args)
    if args.mode is None:
        parser.error("--mode offline or --mode bench is required (or use the selftest command)")
    try:
        report = execute(args)
    except UsageError as exc:
        if args.json:
            return emit(error_report(args.mode, EXIT_USAGE, str(exc)), "", args)
        parser.error(str(exc))
    except StageUnavailable as exc:
        report = error_report(args.mode, exc.code, str(exc))
    return emit(report, render_text(report, args.histograms), args)


if __name__ == "__main__":
    raise SystemExit(main())
