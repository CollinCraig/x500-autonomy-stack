"""Clocks for the pipeline.

The pipeline reads time through one small interface so the same
instrumentation code runs in both modes:

WallClock     time.perf_counter_ns(). Used on hardware. charge() does nothing
              because the work itself takes the time.
VirtualClock  A counter in nanoseconds that only moves when it is told to.
              charge() advances it by a draw from a LatencyModel, so an
              offline run produces the same samples on every machine.

All arithmetic on the virtual side is integer, including the random draws, so
results do not depend on the platform's floating point library.
"""

from __future__ import annotations

import time
from typing import Mapping, Protocol

_MASK64 = (1 << 64) - 1


def splitmix64(value: int) -> int:
    """One step of the SplitMix64 mixer. Pure integer, identical everywhere."""
    value = (value + 0x9E3779B97F4A7C15) & _MASK64
    value = ((value ^ (value >> 30)) * 0xBF58476D1CE4E5B9) & _MASK64
    value = ((value ^ (value >> 27)) * 0x94D049BB133111EB) & _MASK64
    return value ^ (value >> 31)


def stage_key(stage: str) -> int:
    """Stable 64-bit key for a stage name (FNV-1a, not Python's salted hash)."""
    key = 0xCBF29CE484222325
    for byte in stage.encode("ascii"):
        key = ((key ^ byte) * 0x100000001B3) & _MASK64
    return key


class LatencyModel:
    """Seeded synthetic stage latencies for offline runs.

    Each stage has (base_ns, jitter_ns, spike_every, spike_ns). A draw is
    base plus a uniform integer in [0, jitter], and every spike_every-th draw
    of that stage adds spike_ns, which gives the histograms a tail to report.

    These values are placeholders that exercise the instrumentation. They are
    not estimates of the Raspberry Pi 5, the Hailo-8 or mavguard-rs.
    """

    DEFAULT: Mapping[str, tuple[int, int, int, int]] = {
        "capture": (400_000, 200_000, 0, 0),
        "infer": (8_000_000, 2_000_000, 50, 12_000_000),
        "policy": (150_000, 50_000, 0, 0),
        "mavguard_rtt": (900_000, 600_000, 97, 6_000_000),
    }

    def __init__(self, seed: int = 1, stages: Mapping[str, tuple[int, int, int, int]] | None = None) -> None:
        self.seed = int(seed)
        self.stages = dict(self.DEFAULT if stages is None else stages)
        self._draws: dict[str, int] = {}

    def draw_ns(self, stage: str) -> int:
        if stage not in self.stages:
            raise KeyError("no latency model for stage %r" % stage)
        base, jitter, spike_every, spike = self.stages[stage]
        count = self._draws.get(stage, 0) + 1
        self._draws[stage] = count
        mixed = splitmix64((self.seed & _MASK64) ^ stage_key(stage) ^ splitmix64(count))
        value = base + (mixed % (jitter + 1) if jitter > 0 else 0)
        if spike_every > 0 and count % spike_every == 0:
            value += spike
        return value

    def describe(self) -> dict[str, object]:
        return {
            "seed": self.seed,
            "stages_ns": {
                name: {"base": base, "jitter": jitter, "spike_every": every, "spike": spike}
                for name, (base, jitter, every, spike) in sorted(self.stages.items())
            },
        }


class Clock(Protocol):
    kind: str

    def now_ns(self) -> int: ...

    def charge(self, stage: str) -> None: ...

    def sleep_until_ns(self, deadline_ns: int) -> None: ...


class WallClock:
    """Monotonic high-resolution host clock."""

    kind = "wall"

    def now_ns(self) -> int:
        return time.perf_counter_ns()

    def charge(self, stage: str) -> None:
        return None

    def sleep_until_ns(self, deadline_ns: int) -> None:
        remaining = deadline_ns - time.perf_counter_ns()
        if remaining > 0:
            time.sleep(remaining / 1e9)


class VirtualClock:
    """Deterministic clock: time moves only through charge() and sleeps."""

    kind = "virtual"

    def __init__(self, model: LatencyModel | None = None, start_ns: int = 0) -> None:
        self.model = model or LatencyModel()
        self._now = int(start_ns)

    def now_ns(self) -> int:
        return self._now

    def charge(self, stage: str) -> None:
        self._now += self.model.draw_ns(stage)

    def advance_ns(self, delta_ns: int) -> None:
        if delta_ns < 0:
            raise ValueError("a clock cannot run backwards")
        self._now += int(delta_ns)

    def sleep_until_ns(self, deadline_ns: int) -> None:
        if deadline_ns > self._now:
            self._now = int(deadline_ns)
