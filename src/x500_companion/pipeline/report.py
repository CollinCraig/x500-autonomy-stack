"""Run report: one JSON document and a text rendering of it.

The provenance block is the part that keeps the numbers honest. It says which
clock timed the run, which stages were the real hardware path, and sets
`measured_on_hardware` only when the host is a Raspberry Pi, the frame source
was the OV9281 through picamera2, the detector was the Hailo-8 through HailoRT
and the guard link saw a mavguard-rs heartbeat with an autopilot behind it.
"""

from __future__ import annotations

import platform
from pathlib import Path
from typing import Any, Sequence

from .. import __version__
from .latency import format_histogram, format_table
from .runner import STOP_INTERRUPTED, STOP_STALLED, RunResult

SCHEMA = "x500.pipeline.latency/1"

EXIT_OK = 0
EXIT_CHECK_FAILED = 1
EXIT_USAGE = 2
EXIT_HARDWARE_UNAVAILABLE = 3
EXIT_GUARD_UNAVAILABLE = 4
EXIT_SAFETY_REFUSED = 5
EXIT_INCOMPLETE = 6

EXIT_NAMES = {
    EXIT_OK: "ok",
    EXIT_CHECK_FAILED: "check_failed",
    EXIT_USAGE: "usage_error",
    EXIT_HARDWARE_UNAVAILABLE: "hardware_unavailable",
    EXIT_GUARD_UNAVAILABLE: "guard_unavailable",
    EXIT_SAFETY_REFUSED: "safety_refused",
    EXIT_INCOMPLETE: "run_incomplete",
}

NOT_HARDWARE = "Not a measurement of the Raspberry Pi 5, the Hailo-8, mavguard-rs or the Pixhawk 6C."


def board_model() -> str | None:
    """The device tree model string on a Raspberry Pi, None elsewhere."""
    try:
        text = Path("/proc/device-tree/model").read_bytes().decode("ascii", "replace")
    except OSError:
        return None
    return text.strip("\x00 \n") or None


def host_info() -> dict[str, object]:
    return {
        "system": platform.system(),
        "machine": platform.machine(),
        "python": platform.python_version(),
        "board": board_model(),
    }


def provenance(mode: str, clock_kind: str, stages: dict[str, dict[str, object]]) -> dict[str, object]:
    host = host_info()
    not_real = [name for name, stage in stages.items() if not stage.get("real_hardware")]
    if "Raspberry Pi" not in str(host["board"] or ""):
        not_real.append("host (not a Raspberry Pi)")
    measured = mode == "bench" and clock_kind == "wall" and not not_real
    if clock_kind == "virtual":
        source = "synthetic latency model"
        statement = (
            "Offline run on a virtual clock. Every latency is a draw from a seeded synthetic model. " + NOT_HARDWARE
        )
    elif mode == "offline":
        source = "wall clock of the host that ran the offline pipeline"
        statement = (
            "Offline run timed with the wall clock of this host. The frames are synthetic or replayed "
            "and the guard is an in-process model. " + NOT_HARDWARE
        )
    elif measured:
        source = "monotonic clock of the bench host"
        statement = (
            "Bench run: OV9281 through picamera2, Hailo-8 through HailoRT and a mavguard-rs link with an "
            "autopilot behind it, timed with the monotonic clock of this host."
        )
    else:
        source = "monotonic clock of the bench host"
        statement = (
            "Partial bench run. These parts were not the hardware path: %s. "
            "This is not an end-to-end hardware measurement." % ", ".join(not_real)
        )
    return {
        "clock": clock_kind,
        "latency_source": source,
        "measured_on_hardware": measured,
        "statement": statement,
        "stages": stages,
        "host": host,
    }


def evaluate_checks(
    result: RunResult, latency: dict[str, dict[str, object]], budgets: Sequence[tuple[str, float]], max_dropped: int | None
) -> list[dict[str, object]]:
    checks: list[dict[str, object]] = []
    for stage, limit_ms in budgets:
        stats = latency.get("t_" + stage, {})
        value = stats.get("p99_ms")
        checks.append(
            {
                "name": "p99 t_%s <= %g ms" % (stage, limit_ms),
                "ok": value is not None and float(value) <= limit_ms,  # type: ignore[arg-type]
                "value_ms": value,
                "limit_ms": limit_ms,
            }
        )
    if max_dropped is not None:
        checks.append(
            {
                "name": "dropped frames <= %d" % max_dropped,
                "ok": result.dropped_total <= max_dropped,
                "value": result.dropped_total,
                "limit": max_dropped,
            }
        )
    return checks


def build_report(
    *,
    mode: str,
    clock_kind: str,
    stages: dict[str, dict[str, object]],
    config: dict[str, object],
    result: RunResult,
    budgets: Sequence[tuple[str, float]] = (),
    max_dropped: int | None = None,
    latency_model: dict[str, object] | None = None,
) -> dict[str, Any]:
    latency = result.recorder.summary()
    checks = evaluate_checks(result, latency, budgets, max_dropped)
    if result.processed == 0 or result.stop_reason in (STOP_STALLED, STOP_INTERRUPTED):
        code = EXIT_INCOMPLETE
    elif not all(check["ok"] for check in checks):
        code = EXIT_CHECK_FAILED
    else:
        code = EXIT_OK
    report: dict[str, Any] = {
        "schema": SCHEMA,
        "tool_version": __version__,
        "mode": mode,
        "status": EXIT_NAMES[code],
        "exit_code": code,
        "provenance": provenance(mode, clock_kind, stages),
        "config": config,
        "frames": {
            "requested": result.requested_frames,
            "processed": result.processed,
            "stop_reason": result.stop_reason,
        },
        "dropped_frames": result.dropped(),
        "decisions": {
            "actions": dict(sorted(result.actions.items())),
            "reasons": dict(sorted(result.reasons.items())),
            "verdicts": dict(sorted(result.verdicts.items())),
            "guard_states": dict(sorted(result.guard_states.items())),
        },
        "latency_ms": latency,
        "checks": checks,
        "digests": {"decisions": result.decision_digest, "timing": result.timing_digest},
        "first_frames": result.first_records,
    }
    if latency_model is not None:
        report["provenance"]["latency_model"] = latency_model
    return report


def error_report(mode: str | None, code: int, message: str) -> dict[str, Any]:
    return {
        "schema": SCHEMA,
        "tool_version": __version__,
        "mode": mode,
        "status": EXIT_NAMES[code],
        "exit_code": code,
        "error": message,
    }


def _counts(counts: dict[str, int]) -> str:
    return ", ".join("%s %d" % item for item in counts.items()) or "none"


def render_text(report: dict[str, Any], histograms: bool = False) -> str:
    """Human-readable summary of a report."""
    if "error" in report:
        return "x500-latency %s: %s (exit %d)" % (report["status"], report["error"], report["exit_code"])
    prov = report["provenance"]
    stages = prov["stages"]
    lines = [
        "x500-latency %s  mode=%s  clock=%s" % (report["tool_version"], report["mode"], prov["clock"]),
        "",
    ]
    if prov["measured_on_hardware"]:
        lines.append("HARDWARE BENCH MEASUREMENT")
    elif prov["clock"] == "virtual":
        lines.append("SYNTHETIC LATENCY MODEL, NOT A HARDWARE MEASUREMENT")
    else:
        lines.append("NOT AN END-TO-END HARDWARE MEASUREMENT")
    lines.append(prov["statement"])
    lines.append("")
    for name in ("frame_source", "detector", "guard"):
        stage = stages[name]
        lines.append(
            "  %-13s %-10s %s" % (name, stage.get("kind"), "hardware path" if stage.get("real_hardware") else "stand-in")
        )
    frames, dropped, decisions = report["frames"], report["dropped_frames"], report["decisions"]
    lines += [
        "",
        "frames   processed %d of %d (%s)" % (frames["processed"], frames["requested"], frames["stop_reason"]),
        "dropped  total %d: capture gaps %d (%s), empty reads %d, guard timeouts %d"
        % (
            dropped["total"],
            dropped["capture_gaps"],
            dropped["capture_gap_method"],
            dropped["capture_none"],
            dropped["guard_timeouts"],
        ),
        "         deadline misses %d (t_process longer than one frame period)" % dropped["deadline_misses"],
        "actions  %s" % _counts(decisions["actions"]),
        "verdicts %s" % _counts(decisions["verdicts"]),
        "guard    %s" % _counts(decisions["guard_states"]),
        "",
        "latency in milliseconds",
        format_table(report["latency_ms"]),
    ]
    if histograms:
        for name, stats in report["latency_ms"].items():
            lines += ["", format_histogram(name, stats)]
    if report["checks"]:
        lines.append("")
        for check in report["checks"]:
            lines.append("%-4s  %s" % ("PASS" if check["ok"] else "FAIL", check["name"]))
    lines += ["", "status %s (exit %d)" % (report["status"], report["exit_code"])]
    return "\n".join(lines)
