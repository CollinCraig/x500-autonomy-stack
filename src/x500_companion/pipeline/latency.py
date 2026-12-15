"""Per-stage latency samples, percentiles and histograms.

Stages, all in nanoseconds internally and milliseconds in reports:

capture       source.read(): waiting for the next frame plus readout and resize
infer         detector.detect() on that frame
policy        target selection and setpoint generation
mavguard_rtt  setpoint and probe sent to the guard until its decision is back
process       infer + policy + mavguard_rtt, the work done once a frame is in hand
total         start of the read until the decision, one whole cycle

Percentiles use the nearest-rank method on the stored samples, so a reported
p99 is always a latency that was actually observed, never an interpolation.
"""

from __future__ import annotations

from typing import Iterable, Sequence

STAGES: tuple[str, ...] = ("capture", "infer", "policy", "mavguard_rtt", "process", "total")

# Upper bucket edges in microseconds. A sample lands in the first bucket whose
# edge is greater than or equal to it. Anything above the last edge goes to
# the overflow bucket.
BUCKET_EDGES_US: tuple[int, ...] = (
    50, 100, 200, 500,
    1_000, 2_000, 5_000,
    10_000, 20_000, 50_000,
    100_000, 200_000, 500_000,
    1_000_000,
)  # fmt: skip


def percentile(sorted_ns: Sequence[int], pct: float) -> int:
    """Nearest-rank percentile of an ascending sequence. pct is in (0, 100]."""
    if not sorted_ns:
        raise ValueError("no samples")
    if not 0.0 < pct <= 100.0:
        raise ValueError("percentile must be in (0, 100]")
    count = len(sorted_ns)
    # ceil(pct / 100 * count) in exact integer arithmetic for the usual values.
    rank = -((-int(round(pct * 1000)) * count) // 100_000)
    return sorted_ns[min(count, max(1, rank)) - 1]


def ns_to_ms(value_ns: int | float) -> float:
    return round(float(value_ns) / 1e6, 6)


class StageSamples:
    """All samples of one stage."""

    def __init__(self, name: str) -> None:
        self.name = name
        self._samples: list[int] = []

    def add(self, value_ns: int) -> None:
        if value_ns < 0:
            raise ValueError("negative latency for stage %s: %d ns" % (self.name, value_ns))
        self._samples.append(int(value_ns))

    def __len__(self) -> int:
        return len(self._samples)

    @property
    def samples_ns(self) -> tuple[int, ...]:
        return tuple(self._samples)

    def buckets(self) -> list[dict[str, object]]:
        counts = [0] * (len(BUCKET_EDGES_US) + 1)
        for value in self._samples:
            for index, edge_us in enumerate(BUCKET_EDGES_US):
                if value <= edge_us * 1000:
                    counts[index] += 1
                    break
            else:
                counts[-1] += 1
        rows: list[dict[str, object]] = [
            {"le_ms": edge_us / 1000.0, "count": counts[index]} for index, edge_us in enumerate(BUCKET_EDGES_US)
        ]
        rows.append({"le_ms": None, "count": counts[-1]})
        return rows

    def summary(self) -> dict[str, object]:
        """Statistics in milliseconds. Empty stages report a count of 0 only."""
        if not self._samples:
            return {"count": 0}
        ordered = sorted(self._samples)
        return {
            "count": len(ordered),
            "min_ms": ns_to_ms(ordered[0]),
            "mean_ms": ns_to_ms(sum(ordered) // len(ordered)),
            "p50_ms": ns_to_ms(percentile(ordered, 50)),
            "p95_ms": ns_to_ms(percentile(ordered, 95)),
            "p99_ms": ns_to_ms(percentile(ordered, 99)),
            "max_ms": ns_to_ms(ordered[-1]),
            "histogram": self.buckets(),
        }


class LatencyRecorder:
    """Samples for every stage of a run."""

    def __init__(self, stages: Iterable[str] = STAGES) -> None:
        self.stages: dict[str, StageSamples] = {name: StageSamples(name) for name in stages}

    def add(self, stage: str, value_ns: int) -> None:
        self.stages[stage].add(value_ns)

    def summary(self) -> dict[str, dict[str, object]]:
        return {"t_" + name: samples.summary() for name, samples in self.stages.items()}


def format_table(summary: dict[str, dict[str, object]]) -> str:
    """Fixed-width table of the stage statistics, in milliseconds."""
    header = "%-16s %8s %10s %10s %10s %10s %10s %10s" % (
        "stage", "count", "min", "mean", "p50", "p95", "p99", "max",
    )  # fmt: skip
    lines = [header, "-" * len(header)]
    for name, stats in summary.items():
        if not stats.get("count"):
            lines.append("%-16s %8d %10s %10s %10s %10s %10s %10s" % ((name, 0) + ("-",) * 6))
            continue
        lines.append(
            "%-16s %8d %10.3f %10.3f %10.3f %10.3f %10.3f %10.3f"
            % (
                name,
                stats["count"],
                stats["min_ms"],
                stats["mean_ms"],
                stats["p50_ms"],
                stats["p95_ms"],
                stats["p99_ms"],
                stats["max_ms"],
            )
        )
    return "\n".join(lines)


def format_histogram(name: str, stats: dict[str, object], width: int = 40) -> str:
    """Text histogram of one stage. Empty buckets at both ends are left out."""
    rows = list(stats.get("histogram") or [])
    used = [index for index, row in enumerate(rows) if row["count"]]
    if not used:
        return "%s: no samples" % name
    rows = rows[used[0] : used[-1] + 1]
    peak = max(int(row["count"]) for row in rows)
    lines = ["%s (ms)" % name]
    for row in rows:
        label = "   > %7.2f" % (BUCKET_EDGES_US[-1] / 1000.0) if row["le_ms"] is None else "  <= %7.2f" % row["le_ms"]
        bar = "#" * max(1 if row["count"] else 0, int(round(width * int(row["count"]) / peak)))
        lines.append("%s  %-*s %d" % (label, width, bar, row["count"]))
    return "\n".join(lines)
