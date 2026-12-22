import numpy as np
import pytest

from x500_companion.geometry import CameraPose, ground_to_pixel
from x500_companion.perception.camera import SyntheticOV9281Camera
from x500_companion.perception.detector import OpenCVHazardDetector, score_clear_patches
from x500_companion.sim.world import GroundWorld

CLEAR_SPOT = (-25.0, -25.0)


def frame_at(world, pose):
    cam = SyntheticOV9281Camera(world, lambda: pose)
    return cam, cam.read().image


def patch_px(cam, height_m, pad_m=2.0):
    return int(pad_m * cam.intrinsics.fx / height_m)


@pytest.mark.parametrize("height", [2.0, 4.0, 6.0, 10.0])
def test_open_ground_has_no_hazards_and_offers_landing_patches(height):
    world = GroundWorld()
    cam, image = frame_at(world, CameraPose(*CLEAR_SPOT, height))
    result = OpenCVHazardDetector().detect(image, patch_px(cam, height))
    assert result.hazards == []
    assert len(result.patches) >= 1
    assert result.mask.shape == image.shape and not result.mask.any()
    assert result.backend == "opencv" and result.latency_ms > 0.0


@pytest.mark.parametrize("height", [3.0, 5.0, 8.0])
@pytest.mark.parametrize("offset", [(0.0, 0.0), (1.5, -1.0), (-1.0, 2.0)])
def test_injected_crate_is_segmented_at_its_projected_location(height, offset):
    world = GroundWorld()
    pose = CameraPose(*CLEAR_SPOT, height)
    north, east = CLEAR_SPOT[0] + offset[0], CLEAR_SPOT[1] + offset[1]
    world.inject_obstacle(north, east, size_m=0.9, height_m=0.5)
    cam, image = frame_at(world, pose)
    result = OpenCVHazardDetector().detect(image, patch_px(cam, height))
    u, v = ground_to_pixel(cam.intrinsics, pose, north, east, 0.5)
    hits = [b for b in result.hazards if b.x <= u <= b.x + b.w and b.y <= v <= b.y + b.h]
    assert len(hits) == 1
    assert result.mask[int(v), int(u)] == 255
    # The box is about the size of the crate, not the whole frame.
    expected = 0.9 * cam.intrinsics.fx / height
    assert 0.8 * expected < hits[0].w < 3.5 * expected


def test_dark_and_bright_static_obstacles_are_both_found():
    world = GroundWorld()
    pose = CameraPose(14.0, -8.0, 9.0)
    cam, image = frame_at(world, pose)
    result = OpenCVHazardDetector().detect(image, patch_px(cam, 9.0))
    found = 0
    visible = 0
    for obstacle in world.obstacles():
        pix = ground_to_pixel(cam.intrinsics, pose, obstacle.north, obstacle.east, obstacle.height_m)
        if pix is None or not (20 < pix[0] < 620 and 20 < pix[1] < 380):
            continue
        visible += 1
        if result.mask[int(pix[1]), int(pix[0])] == 255:
            found += 1
    assert visible >= 4 and found == visible


def test_clear_patches_never_overlap_the_hazard_mask():
    world = GroundWorld()
    cam, image = frame_at(world, CameraPose(14.0, -8.0, 7.0))
    result = OpenCVHazardDetector().detect(image, patch_px(cam, 7.0))
    assert result.hazards and result.patches
    for patch in result.patches:
        half = int(patch.size_px // 2)
        x0, y0 = int(patch.cx) - half, int(patch.cy) - half
        window = result.mask[max(0, y0) : y0 + 2 * half, max(0, x0) : x0 + 2 * half]
        assert not window.any()
        assert 0.0 <= patch.score <= 1.0 and patch.clearance_px > 0


def test_patches_are_ranked_and_spread_out():
    world = GroundWorld()
    cam, image = frame_at(world, CameraPose(*CLEAR_SPOT, 8.0))
    result = OpenCVHazardDetector().detect(image, patch_px(cam, 8.0))
    scores = [p.score for p in result.patches]
    assert scores == sorted(scores, reverse=True)
    for i, a in enumerate(result.patches):
        for b in result.patches[i + 1 :]:
            assert abs(a.cx - b.cx) >= 0.75 * a.size_px or abs(a.cy - b.cy) >= 0.75 * a.size_px


def test_patch_size_follows_the_requested_pad_size():
    world = GroundWorld()
    cam, image = frame_at(world, CameraPose(*CLEAR_SPOT, 6.0))
    result = OpenCVHazardDetector().detect(image, 80)
    assert result.patch_px == 80 and all(p.size_px == 80 for p in result.patches)


def test_detection_is_deterministic():
    world = GroundWorld()
    _, image = frame_at(world, CameraPose(14.0, -8.0, 6.0))
    detector = OpenCVHazardDetector()
    a = detector.detect(image, 70)
    b = detector.detect(image, 70)
    assert a.hazards == b.hazards and len(a.patches) == len(b.patches)
    for first, second in zip(a.patches, b.patches):
        assert (first.cx, first.cy, first.size_px) == (second.cx, second.cy, second.size_px)
        # OpenCV's threaded filters are only repeatable to the last few bits.
        assert first.score == pytest.approx(second.score, abs=1e-6)
    assert np.array_equal(a.mask, b.mask)


def test_uniform_frame_gives_no_hazards():
    image = np.full((400, 640), 120, dtype=np.uint8)
    result = OpenCVHazardDetector().detect(image, 60)
    assert result.hazards == [] and result.patches


def test_small_speckle_is_rejected_as_noise():
    image = np.full((400, 640), 120, dtype=np.uint8)
    image[200, 300] = 255
    assert OpenCVHazardDetector().detect(image, 60).hazards == []


def test_score_clear_patches_handles_full_and_empty_masks():
    full = np.full((100, 160), 255, dtype=np.uint8)
    assert score_clear_patches(full, None, 40, 1.0) == []
    empty = np.zeros((100, 160), dtype=np.uint8)
    patches = score_clear_patches(empty, None, 40, 1.0)
    assert patches and all(p.size_px == 40 for p in patches)


def test_window_larger_than_the_frame_is_clamped():
    empty = np.zeros((100, 160), dtype=np.uint8)
    patches = score_clear_patches(empty, None, 400, 1.0)
    assert patches and patches[0].size_px <= 98
