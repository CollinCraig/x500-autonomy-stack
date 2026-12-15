"""Offline frame sources, deterministic detectors, target policy, guard model."""

import hashlib
import json
import math

import cv2
import numpy as np
import pytest

from x500_companion.config import CameraConfig
from x500_companion.perception.detector import ClearPatch, DetectionResult, HazardBox, OpenCVHazardDetector
from x500_companion.pipeline.clock import LatencyModel, VirtualClock
from x500_companion.pipeline.detectors import (
    MockTargetDetector,
    ReplayDetector,
    detection_to_record,
    write_detections,
)
from x500_companion.pipeline.guard import GuardLimits, OfflineGuardModel, parse_guard_uri
from x500_companion.pipeline.policy import PolicyConfig, PolicyOutput, TargetPolicy
from x500_companion.pipeline.sources import (
    HAZARD_LEVEL,
    TARGET_LEVEL,
    ReplayError,
    ReplayFrameSource,
    SyntheticFrameSource,
    load_recording,
    triangle,
    write_recording,
)

PERIOD_NS = 100_000_000  # 10 frames per second


def quiet_clock() -> VirtualClock:
    return VirtualClock(LatencyModel(1, {"mavguard_rtt": (1_000_000, 0, 0, 0)}))


# Frame sources -----------------------------------------------------------


def test_triangle_wave():
    assert [triangle(i, 8, 0, 4) for i in range(9)] == [0, 1, 2, 3, 4, 3, 2, 1, 0]
    assert {triangle(i, 240, 44, 596) for i in range(500)} <= set(range(44, 597))


def test_synthetic_frames_are_deterministic_mono_images():
    one = SyntheticFrameSource(quiet_clock(), seed=3)
    two = SyntheticFrameSource(quiet_clock(), seed=3)
    frame = one.read()
    assert frame.image.shape == (400, 640) and frame.image.dtype == np.uint8
    assert frame.seq == 1 and frame.timestamp == 0.0 and frame.pose is None
    assert one.intrinsics.width == 640 and one.kind == "synthetic" and one.gap_mode == "sequence"
    for index in (0, 7, 41, 54, 123):
        assert np.array_equal(one.render(index), two.render(index))
    assert not np.array_equal(one.render(5), SyntheticFrameSource(quiet_clock(), seed=4).render(5))
    # The pixels are pinned, so a change to the generator cannot go unnoticed.
    digest = hashlib.sha256(SyntheticFrameSource(quiet_clock(), seed=1).render(10).tobytes()).hexdigest()
    assert digest == SYNTHETIC_FRAME_10_SHA256


SYNTHETIC_FRAME_10_SHA256 = "1f0666c3fe79a15adfa5a622dc0f29d085f9a874339b15f33b5079c4013b0645"


def test_synthetic_scene_schedule():
    source = SyntheticFrameSource(quiet_clock(), seed=1, hazard_every=40, hazard_frames=4, blank_every=55)
    cx, cy = source.target_centre(10)
    image = source.render(10)
    assert image[cy, cx] == TARGET_LEVEL and int((image == TARGET_LEVEL).sum()) == 44 * 44
    assert image.max() == TARGET_LEVEL and 96 <= image.min() <= 118
    assert not source.has_hazard(10) and source.has_target(10)
    # No hazard in the first cycle, then 4 frames out of every 40.
    assert [i for i in range(100) if source.has_hazard(i)] == [40, 41, 42, 43, 80, 81, 82, 83]
    hazard = source.render(41)
    assert int((hazard == HAZARD_LEVEL).sum()) == 22 * 22
    assert [i for i in range(120) if not source.has_target(i)] == [54, 109]
    assert source.render(54).max() < 150
    for index in range(0, 600, 7):
        x, y = source.target_centre(index)
        assert 44 <= x <= 596 and 44 <= y <= 356


def test_paced_source_waits_for_the_next_frame_period():
    clock = quiet_clock()
    source = SyntheticFrameSource(clock, CameraConfig(fps=10.0))
    assert source.period_ns == PERIOD_NS
    assert [source.read().seq for _ in range(3)] == [1, 2, 3]
    assert clock.now_ns() == 2 * PERIOD_NS
    # A consumer that is busy for 2.5 periods loses the frames in between.
    clock.advance_ns(int(2.5 * PERIOD_NS))
    late = source.read()
    assert late.seq == 6 and late.timestamp == pytest.approx(0.5) and clock.now_ns() == 5 * PERIOD_NS
    # Exactly on a period boundary the frame of that period is still delivered.
    clock.advance_ns(PERIOD_NS)
    assert source.read().seq == 7
    with pytest.raises(ValueError):
        SyntheticFrameSource(clock, fps=0.0)
    assert source.close() is None


def test_replay_round_trip_from_npz(tmp_path):
    generator = SyntheticFrameSource(quiet_clock(), seed=2)
    frames = np.stack([generator.render(i) for i in range(6)])
    path = write_recording(tmp_path / "flight", frames)
    assert path.name == "flight.npz" and np.array_equal(load_recording(path), frames)
    clock = quiet_clock()
    source = ReplayFrameSource(clock, path, CameraConfig(fps=10.0))
    assert len(source) == 6 and source.kind == "replay"
    seen = []
    while True:
        frame = source.read()
        if frame is None:
            break
        seen.append(frame.seq)
        assert np.array_equal(frame.image, frames[frame.seq - 1])
    assert seen == [1, 2, 3, 4, 5, 6] and source.exhausted and source.read() is None


def test_replay_skips_recorded_frames_when_the_consumer_is_slow(tmp_path):
    frames = np.zeros((10, 400, 640), dtype=np.uint8)
    clock = quiet_clock()
    source = ReplayFrameSource(clock, write_recording(tmp_path / "r.npz", frames), CameraConfig(fps=10.0))
    assert source.read().seq == 1
    clock.advance_ns(int(3.2 * PERIOD_NS))
    assert source.read().seq == 5
    clock.advance_ns(20 * PERIOD_NS)
    assert source.read() is None and source.exhausted


def test_replay_from_an_image_folder_resizes_to_the_processing_resolution(tmp_path):
    for index in range(3):
        image = np.full((800, 1280), 40 * (index + 1), dtype=np.uint8)
        assert cv2.imwrite(str(tmp_path / ("frame_%03d.png" % index)), image)
    (tmp_path / "notes.txt").write_text("not a frame", encoding="ascii")
    source = ReplayFrameSource(quiet_clock(), tmp_path)
    values = [int(source.read().image[200, 320]) for _ in range(3)]
    assert values == [40, 80, 120] and source.frames.shape == (3, 800, 1280)
    assert source.read() is None


def test_bad_recordings_are_rejected(tmp_path):
    with pytest.raises(ReplayError, match="not found"):
        load_recording(tmp_path / "missing.npz")
    empty = tmp_path / "empty"
    empty.mkdir()
    with pytest.raises(ReplayError, match="no image files"):
        load_recording(empty)
    np.savez(tmp_path / "wrong_key.npz", images=np.zeros((2, 4, 4), dtype=np.uint8))
    with pytest.raises(ReplayError, match="no `frames` array"):
        load_recording(tmp_path / "wrong_key.npz")
    np.savez(tmp_path / "floats.npz", frames=np.zeros((2, 4, 4), dtype=np.float32))
    with pytest.raises(ReplayError, match="uint8"):
        load_recording(tmp_path / "floats.npz")
    (tmp_path / "garbage.npz").write_bytes(b"this is not a zip archive")
    with pytest.raises(ReplayError, match="could not read"):
        load_recording(tmp_path / "garbage.npz")
    with pytest.raises(ReplayError):
        write_recording(tmp_path / "x.npz", np.zeros((4, 4), dtype=np.uint8))
    mixed = tmp_path / "mixed"
    mixed.mkdir()
    cv2.imwrite(str(mixed / "a.png"), np.zeros((4, 4), dtype=np.uint8))
    cv2.imwrite(str(mixed / "b.png"), np.zeros((8, 8), dtype=np.uint8))
    with pytest.raises(ReplayError, match="differ in size"):
        load_recording(mixed)
    (mixed / "c.png").write_bytes(b"not a png")
    with pytest.raises(ReplayError, match="could not decode"):
        load_recording(mixed)


# Detectors ---------------------------------------------------------------


def test_mock_detector_finds_the_synthetic_target():
    source = SyntheticFrameSource(quiet_clock(), seed=1)
    detector = MockTargetDetector()
    for index in (0, 10, 33, 77):
        result = detector.detect(source.render(index), 80)
        cx, cy = source.target_centre(index)
        assert len(result.patches) == 1 and result.hazards == [] and result.backend == "mock"
        patch = result.patches[0]
        assert (patch.cx, patch.cy, patch.size_px, patch.score) == (float(cx), float(cy), 44.0, 1.0)
        assert result.patch_px == 80 and not result.mask.any()


def test_mock_detector_reports_the_hazard_and_the_missing_target():
    source = SyntheticFrameSource(quiet_clock(), seed=1)
    detector = MockTargetDetector()
    result = detector.detect(source.render(41), 80)
    cx, cy = source.target_centre(41)
    assert len(result.hazards) == 1 and len(result.patches) == 1
    box = result.hazards[0]
    assert (box.x, box.y, box.w, box.h, box.source) == (float(cx), float(cy - 11), 22.0, 22.0, "mock")
    assert (result.patches[0].cx, result.patches[0].cy) == (float(cx), float(cy))
    assert int((result.mask == 255).sum()) == 22 * 22
    blank = detector.detect(source.render(54), 80)
    assert blank.patches == [] and blank.hazards == []
    with pytest.raises(ValueError):
        detector.detect(np.zeros((4, 4, 3), dtype=np.uint8), 80)


def test_mock_detector_ignores_specks():
    image = np.full((400, 640), 100, dtype=np.uint8)
    image[10:14, 10:14] = 255
    image[50:53, 50:53] = 0
    result = MockTargetDetector().detect(image, 80)
    assert result.patches == [] and result.hazards == []


def test_replay_detector_round_trip(tmp_path):
    source = SyntheticFrameSource(quiet_clock(), seed=1)
    mock = MockTargetDetector()
    records = [detection_to_record(seq, mock.detect(source.render(seq - 1), 80)) for seq in (1, 2, 42)]
    path = write_detections(tmp_path / "detections.json", records)
    assert json.loads(path.read_text(encoding="ascii"))["detections"][2]["seq"] == 42
    replay = ReplayDetector(path)
    image = np.zeros((400, 640), dtype=np.uint8)
    replay.begin_frame(42)
    result = replay.detect(image, 80)
    live = mock.detect(source.render(41), 80)
    assert result.patches == live.patches and result.backend == "replay" and result.frame_seq == 42
    assert [(h.x, h.y, h.w, h.h) for h in result.hazards] == [(h.x, h.y, h.w, h.h) for h in live.hazards]
    assert result.hazards[0].source == "replay"
    replay.begin_frame(7)
    assert replay.detect(image, 80).patches == [] and replay.misses == 1


def test_replay_detector_rejects_bad_files(tmp_path):
    with pytest.raises(ValueError, match="could not read detections"):
        ReplayDetector(tmp_path / "missing.json")
    bad = tmp_path / "bad.json"
    bad.write_text("{\"frames\": []}", encoding="ascii")
    with pytest.raises(ValueError, match="could not read detections"):
        ReplayDetector(bad)
    bad.write_text("not json", encoding="ascii")
    with pytest.raises(ValueError):
        ReplayDetector(bad)


# Policy ------------------------------------------------------------------


def make_policy(**overrides) -> TargetPolicy:
    return TargetPolicy(CameraConfig().intrinsics(), PolicyConfig(**overrides))


def patch_at(right_m: float, forward_m: float, height_m: float = 4.0, score: float = 1.0) -> ClearPatch:
    intr = CameraConfig().intrinsics()
    return ClearPatch(intr.cx + right_m / height_m * intr.fx, intr.cy - forward_m / height_m * intr.fy, 40.0, score, 20.0)


def test_policy_holds_without_a_target():
    out = make_policy().decide(DetectionResult())
    assert (out.action, out.reason, out.vx, out.vy, out.vz) == ("hold", "no_target", 0.0, 0.0, 0.0)
    assert not out.is_motion and out.target_px is None


def test_policy_maps_image_offsets_to_body_velocity():
    policy = make_policy(gain_per_s=0.5, max_speed_ms=2.0)
    # Image right is body right (+y), image up is body forward (+x).
    out = policy.decide(DetectionResult(patches=[patch_at(right_m=1.0, forward_m=0.0)]))
    assert out.action == "track" and out.vy == pytest.approx(0.5) and out.vx == pytest.approx(0.0, abs=1e-12)
    out = policy.decide(DetectionResult(patches=[patch_at(right_m=0.0, forward_m=2.0)]))
    assert out.vx == pytest.approx(1.0) and out.vy == pytest.approx(0.0, abs=1e-12) and out.vz == 0.0
    out = policy.decide(DetectionResult(patches=[patch_at(right_m=-0.6, forward_m=-0.8)]))
    assert (out.vx, out.vy) == pytest.approx((-0.4, -0.3))
    assert out.offset_m == pytest.approx((-0.8, -0.6)) and out.is_motion


def test_policy_scales_height_and_limits_speed_keeping_direction():
    low = make_policy(height_m=2.0, gain_per_s=1.0, max_speed_ms=10.0)
    high = make_policy(height_m=8.0, gain_per_s=1.0, max_speed_ms=10.0)
    patch = patch_at(right_m=1.0, forward_m=0.0, height_m=4.0)
    assert low.decide(DetectionResult(patches=[patch])).vy == pytest.approx(0.5)
    assert high.decide(DetectionResult(patches=[patch])).vy == pytest.approx(2.0)
    limited = make_policy(gain_per_s=1.0, max_speed_ms=1.5)
    out = limited.decide(DetectionResult(patches=[patch_at(right_m=4.0, forward_m=3.0)]))
    assert math.hypot(out.vx, out.vy) == pytest.approx(1.5)
    assert out.vy / out.vx == pytest.approx(4.0 / 3.0)


def test_policy_descends_only_when_centred():
    policy = make_policy(centre_tolerance_m=0.25, descent_rate_ms=0.4)
    inside = policy.decide(DetectionResult(patches=[patch_at(right_m=0.15, forward_m=0.15)]))
    assert (inside.action, inside.reason, inside.vx, inside.vy, inside.vz) == ("descend", "centred", 0.0, 0.0, 0.4)
    outside = policy.decide(DetectionResult(patches=[patch_at(right_m=0.2, forward_m=0.2)]))
    assert outside.action == "track" and outside.vz == 0.0


def test_policy_holds_for_a_hazard_on_the_target_and_for_a_weak_patch():
    policy = make_policy()
    patch = patch_at(right_m=1.0, forward_m=1.0)
    on_target = HazardBox(patch.cx - 5.0, patch.cy - 5.0, 10.0, 10.0, 1.0)
    out = policy.decide(DetectionResult(patches=[patch], hazards=[on_target]))
    assert (out.action, out.reason) == ("hold", "hazard_on_target") and out.target_px == (patch.cx, patch.cy)
    elsewhere = HazardBox(patch.cx + 100.0, patch.cy, 10.0, 10.0, 1.0)
    assert policy.decide(DetectionResult(patches=[patch], hazards=[elsewhere])).action == "track"
    touching = HazardBox(patch.cx + 20.0, patch.cy, 10.0, 10.0, 1.0)
    assert policy.decide(DetectionResult(patches=[patch], hazards=[touching])).action == "track"
    weak = policy.decide(DetectionResult(patches=[patch_at(1.0, 1.0, score=0.1)]))
    assert (weak.action, weak.reason) == ("hold", "low_score")


def test_policy_takes_the_best_scoring_patch():
    policy = make_policy(gain_per_s=1.0, max_speed_ms=10.0)
    patches = [patch_at(1.0, 0.0, score=0.4), patch_at(-2.0, 0.0, score=0.9), patch_at(3.0, 0.0, score=0.5)]
    assert policy.decide(DetectionResult(patches=patches)).vy == pytest.approx(-2.0)
    with pytest.raises(ValueError):
        make_policy(height_m=0.0)


def test_policy_accepts_the_opencv_detector_output():
    image = np.full((400, 640), 118, dtype=np.uint8)
    image[150:230, 280:360] = 235
    result = OpenCVHazardDetector().detect(image, 80)
    out = make_policy().decide(result)
    assert out.action in ("track", "descend") and result.patches
    assert all(math.isfinite(v) for v in (out.vx, out.vy, out.vz))


# Guard model -------------------------------------------------------------


def test_guard_model_allows_within_limits_and_charges_the_clock():
    clock = quiet_clock()
    guard = OfflineGuardModel(clock)
    decision = guard.submit(PolicyOutput("track", "offset", 1.0, -2.0, 0.5))
    assert (decision.verdict, decision.reason) == ("allow", "") and not decision.timed_out
    assert (decision.vx, decision.vy, decision.vz) == (1.0, -2.0, 0.5)
    assert decision.guard_state == "ACTIVE" and decision.setpoint_sent
    assert clock.now_ns() == 1_000_000 and guard.submitted == 1
    assert guard.connect() is None and guard.close() is None
    assert guard.describe()["real_hardware"] is False and "not mavguard-rs" in guard.describe()["note"]


def test_guard_model_clamps_to_the_shipped_speed_limits():
    guard = OfflineGuardModel(quiet_clock())
    assert (guard.limits.max_horiz_speed_ms, guard.limits.max_climb_ms, guard.limits.max_descent_ms) == (5.0, 2.0, 1.5)
    fast = guard.submit(PolicyOutput("track", "offset", 6.0, 8.0, 0.0))
    assert (fast.verdict, fast.reason) == ("clamp", "speed_limit")
    assert (fast.vx, fast.vy) == pytest.approx((3.0, 4.0))
    assert guard.submit(PolicyOutput("descend", "centred", 0.0, 0.0, 3.0)).vz == 1.5
    climb = guard.submit(PolicyOutput("track", "offset", 0.0, 0.0, -9.0))
    assert climb.verdict == "clamp" and climb.vz == -2.0
    custom = OfflineGuardModel(quiet_clock(), GuardLimits(max_horiz_speed_ms=1.0))
    assert custom.submit(PolicyOutput("track", "offset", 0.0, 2.0, 0.0)).vy == pytest.approx(1.0)


def test_guard_model_denies_outside_active_and_non_finite_values():
    clock = quiet_clock()
    for state in ("AWAITING_VEHICLE", "YIELDED_TO_PILOT", "WATCHDOG_TRIPPED"):
        decision = OfflineGuardModel(clock, state=state).submit(PolicyOutput("track", "offset", 1.0, 0.0, 0.0))
        assert (decision.verdict, decision.reason, decision.guard_state) == ("deny", "guard_state", state)
        assert (decision.vx, decision.vy, decision.vz) == (0.0, 0.0, 0.0)
    guard = OfflineGuardModel(clock)
    for bad in (float("nan"), float("inf"), float("-inf")):
        assert guard.submit(PolicyOutput("track", "offset", 0.0, bad, 0.0)).reason == "non_finite"


def test_guard_model_scripted_timeouts_cost_the_timeout():
    clock = quiet_clock()
    guard = OfflineGuardModel(clock, timeout_every=3, timeout_ns=250_000_000)
    verdicts = [guard.submit(PolicyOutput("hold", "no_target")).verdict for _ in range(6)]
    assert verdicts == ["allow", "allow", "timeout", "allow", "allow", "timeout"]
    assert clock.now_ns() == 4 * 1_000_000 + 2 * 250_000_000


@pytest.mark.parametrize(
    "uri, expected",
    [
        ("tcp:127.0.0.1:5770", ("tcp", "127.0.0.1", 5770)),
        ("udpout:localhost:14550", ("udpout", "localhost", 14550)),
        (" tcp:pi5:1 ", ("tcp", "pi5", 1)),
    ],
)
def test_guard_uri_parsing(uri, expected):
    assert parse_guard_uri(uri) == expected


@pytest.mark.parametrize("uri", ["", "tcp", "tcp:5770", "tcp::5770", "serial:/dev/ttyAMA0:921600", "tcp:host:port", "udpin:0.0.0.0:1"])
def test_guard_uri_rejects_other_forms(uri):
    with pytest.raises(ValueError):
        parse_guard_uri(uri)
