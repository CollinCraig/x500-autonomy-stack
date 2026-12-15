"""Clocks, the synthetic latency model, percentiles and histograms."""

import time

import pytest

from x500_companion.pipeline.clock import LatencyModel, VirtualClock, WallClock, splitmix64, stage_key
from x500_companion.pipeline.latency import (
    BUCKET_EDGES_US,
    STAGES,
    LatencyRecorder,
    StageSamples,
    format_histogram,
    format_table,
    ns_to_ms,
    percentile,
)


def test_splitmix64_matches_the_reference_sequence():
    # First outputs of SplitMix64 seeded with 0, from the reference implementation.
    state, got = 0, []
    for _ in range(3):
        got.append(splitmix64(state))
        state = (state + 0x9E3779B97F4A7C15) & ((1 << 64) - 1)
    assert got == [0xE220A8397B1DCDAF, 0x6E789E6AA1B965F4, 0x06C45D188009454F]


def test_stage_key_does_not_depend_on_the_python_hash_seed():
    assert len({stage_key(name) for name in ("capture", "infer", "policy", "mavguard_rtt")}) == 4
    # FNV-1a of the empty string is the offset basis.
    assert stage_key("") == 0xCBF29CE484222325


def test_latency_model_is_seeded_and_bounded():
    one, two = LatencyModel(9), LatencyModel(9)
    draws = [one.draw_ns("mavguard_rtt") for _ in range(300)]
    assert draws == [two.draw_ns("mavguard_rtt") for _ in range(300)]
    assert draws != [LatencyModel(10).draw_ns("mavguard_rtt") for _ in range(300)]
    base, jitter, every, spike = LatencyModel.DEFAULT["mavguard_rtt"]
    for index, value in enumerate(draws, start=1):
        extra = spike if index % every == 0 else 0
        assert base + extra <= value <= base + jitter + extra
    assert len(set(draws)) > 250


def test_latency_model_stages_are_independent_streams():
    interleaved = LatencyModel(3)
    mixed = []
    for _ in range(50):
        interleaved.draw_ns("capture")
        mixed.append(interleaved.draw_ns("infer"))
    alone = LatencyModel(3)
    assert mixed == [alone.draw_ns("infer") for _ in range(50)]


def test_latency_model_rejects_unknown_stage_and_describes_itself():
    model = LatencyModel(4, {"infer": (1000, 0, 2, 500)})
    assert [model.draw_ns("infer") for _ in range(4)] == [1000, 1500, 1000, 1500]
    with pytest.raises(KeyError):
        model.draw_ns("capture")
    assert model.describe() == {
        "seed": 4,
        "stages_ns": {"infer": {"base": 1000, "jitter": 0, "spike_every": 2, "spike": 500}},
    }


def test_virtual_clock_only_moves_when_charged():
    clock = VirtualClock(LatencyModel(1, {"infer": (700, 0, 0, 0)}), start_ns=10)
    assert clock.kind == "virtual" and clock.now_ns() == 10
    clock.charge("infer")
    assert clock.now_ns() == 710
    clock.sleep_until_ns(500)
    assert clock.now_ns() == 710
    clock.sleep_until_ns(2000)
    clock.advance_ns(5)
    assert clock.now_ns() == 2005
    with pytest.raises(ValueError):
        clock.advance_ns(-1)


def test_wall_clock_is_monotonic_and_charge_is_free():
    clock = WallClock()
    start = clock.now_ns()
    clock.charge("infer")
    clock.sleep_until_ns(start - 1)
    clock.sleep_until_ns(clock.now_ns() + 2_000_000)
    assert clock.kind == "wall" and clock.now_ns() - start >= 2_000_000
    assert clock.now_ns() - start < 2_000_000_000
    assert abs(time.perf_counter_ns() - clock.now_ns()) < 1_000_000_000


@pytest.mark.parametrize(
    "pct, expected",
    [(1, 1), (50, 50), (90, 90), (95, 95), (99, 99), (99.9, 100), (100, 100)],
)
def test_percentile_is_nearest_rank(pct, expected):
    assert percentile(list(range(1, 101)), pct) == expected


def test_percentile_small_samples_and_errors():
    assert percentile([42], 50) == 42 and percentile([42], 99) == 42
    assert [percentile([10, 20, 30], p) for p in (33, 34, 66, 67, 99)] == [10, 20, 20, 30, 30]
    # 1000 samples: p99 is the 990th, p95 the 950th.
    data = list(range(1000))
    assert percentile(data, 99) == 989 and percentile(data, 95) == 949 and percentile(data, 50) == 499
    with pytest.raises(ValueError):
        percentile([], 50)
    for bad in (0, -1, 100.5):
        with pytest.raises(ValueError):
            percentile([1], bad)


def test_stage_summary_in_milliseconds():
    samples = StageSamples("infer")
    for value_ms in (4, 1, 3, 2, 10):
        samples.add(value_ms * 1_000_000)
    stats = samples.summary()
    assert stats["count"] == 5 and len(samples) == 5
    assert (stats["min_ms"], stats["mean_ms"], stats["max_ms"]) == (1.0, 4.0, 10.0)
    assert (stats["p50_ms"], stats["p95_ms"], stats["p99_ms"]) == (3.0, 10.0, 10.0)
    assert sum(row["count"] for row in stats["histogram"]) == 5
    assert samples.samples_ns == (4_000_000, 1_000_000, 3_000_000, 2_000_000, 10_000_000)
    assert StageSamples("empty").summary() == {"count": 0}
    with pytest.raises(ValueError):
        samples.add(-1)


def test_histogram_bucket_edges_are_inclusive():
    samples = StageSamples("x")
    for edge_us in BUCKET_EDGES_US:
        samples.add(edge_us * 1000)
        samples.add(edge_us * 1000 + 1)
    rows = samples.buckets()
    assert len(rows) == len(BUCKET_EDGES_US) + 1 and rows[-1]["le_ms"] is None
    # Each edge value stays in its own bucket, the value one nanosecond above
    # it moves to the next one, the last of those lands in the overflow bucket.
    assert rows[0]["count"] == 1 and rows[-1]["count"] == 1
    assert all(row["count"] == 2 for row in rows[1:-1])
    assert [row["le_ms"] for row in rows[:4]] == [0.05, 0.1, 0.2, 0.5]
    assert list(BUCKET_EDGES_US) == sorted(BUCKET_EDGES_US)


def test_recorder_has_every_stage_and_prefixes_names():
    recorder = LatencyRecorder()
    recorder.add("total", 5_000_000)
    summary = recorder.summary()
    assert list(summary) == ["t_" + name for name in STAGES]
    assert list(summary) == ["t_capture", "t_infer", "t_policy", "t_mavguard_rtt", "t_process", "t_total"]
    assert summary["t_total"]["p99_ms"] == 5.0 and summary["t_infer"] == {"count": 0}
    with pytest.raises(KeyError):
        recorder.add("bogus", 1)


def test_table_and_histogram_rendering():
    recorder = LatencyRecorder()
    for value in (1_500_000, 2_500_000, 40_000_000):
        recorder.add("infer", value)
    summary = recorder.summary()
    table = format_table(summary).splitlines()
    assert table[0].split() == ["stage", "count", "min", "mean", "p50", "p95", "p99", "max"]
    infer = next(line for line in table if line.startswith("t_infer"))
    assert infer.split() == ["t_infer", "3", "1.500", "14.667", "2.500", "40.000", "40.000", "40.000"]
    empty = next(line for line in table if line.startswith("t_capture"))
    assert empty.split() == ["t_capture", "0", "-", "-", "-", "-", "-", "-"]
    text = format_histogram("t_infer", summary["t_infer"], width=10)
    lines = text.splitlines()
    assert lines[0] == "t_infer (ms)"
    assert lines[1].split()[:2] == ["<=", "2.00"] and lines[1].split()[-1] == "1"
    assert lines[-1].split()[:2] == ["<=", "50.00"] and lines[-1].split()[-1] == "1"
    assert format_histogram("t_capture", summary["t_capture"]) == "t_capture: no samples"
    samples = StageSamples("x")
    samples.add(3_000_000_000)
    assert ">" in format_histogram("x", samples.summary()).splitlines()[1]


def test_ns_to_ms_rounding():
    assert ns_to_ms(1_234_567) == 1.234567 and ns_to_ms(0) == 0.0
