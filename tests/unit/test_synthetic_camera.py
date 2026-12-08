import math

import numpy as np
import pytest

from helpers import make_state
from x500_companion.config import CameraConfig
from x500_companion.geometry import CameraPose, ground_to_pixel
from x500_companion.perception.camera import (
    CameraUnavailable,
    PiCameraOV9281Source,
    SyntheticOV9281Camera,
    telemetry_pose_provider,
)
from x500_companion.sim.world import GroundWorld


@pytest.fixture(scope="module")
def world():
    return GroundWorld()


def camera_at(world, pose, **kwargs):
    return SyntheticOV9281Camera(world, lambda: pose, **kwargs)


def test_frame_is_8_bit_mono_at_the_processing_resolution(world):
    cam = camera_at(world, CameraPose(-25.0, -25.0, 6.0))
    frame = cam.read()
    assert frame.image.shape == (400, 640) and frame.image.dtype == np.uint8
    assert frame.seq == 1 and cam.read().seq == 2
    assert cam.intrinsics.hfov_deg == pytest.approx(110.0, abs=0.01)


def test_rendering_is_deterministic_for_a_seed(world):
    pose = CameraPose(3.0, 2.0, 5.0, 0.02, -0.01, 0.4)
    a = camera_at(world, pose, seed=5).read().image
    b = camera_at(world, pose, seed=5).read().image
    c = camera_at(world, pose, seed=6).read().image
    assert np.array_equal(a, b)
    assert not np.array_equal(a, c)  # different read noise


def test_no_pose_means_no_frame(world):
    cam = SyntheticOV9281Camera(world, lambda: None)
    assert cam.read() is None


def test_ground_is_low_contrast_texture(world):
    image = camera_at(world, CameraPose(-25.0, -25.0, 6.0), noise_sigma=0.0, vignette=0.0).read().image
    assert 95 < image.mean() < 135
    assert 2.0 < image.std() < 20.0


def test_home_pad_appears_where_the_geometry_says(world):
    pose = CameraPose(1.0, -0.6, 4.0, 0.0, 0.0, 0.8)
    cam = camera_at(world, pose, noise_sigma=0.0, vignette=0.0)
    image = cam.read().image
    u, v = ground_to_pixel(cam.intrinsics, pose, 0.0, 0.0)
    # The centre of the pad is the bright crossbar of the H.
    assert image[int(round(v)), int(round(u))] > 200
    # Between the ring and the H the pad is dark.
    ring_gap = ground_to_pixel(cam.intrinsics, pose, 0.45, 0.0)
    assert image[int(round(ring_gap[1])), int(round(ring_gap[0]))] < 70


def test_vehicle_motion_moves_the_scene_the_right_way(world):
    cam_a = camera_at(world, CameraPose(0.0, 0.0, 5.0), noise_sigma=0.0, vignette=0.0)
    cam_b = camera_at(world, CameraPose(1.0, 0.0, 5.0), noise_sigma=0.0, vignette=0.0)
    ys_a, _ = np.nonzero(cam_a.read().image > 220)
    ys_b, _ = np.nonzero(cam_b.read().image > 220)
    # Flying north (nose up in the image) moves the pad down the image.
    assert ys_b.mean() > ys_a.mean() + 20


def test_tilt_shifts_the_image_consistently_with_the_projection(world):
    level = CameraPose(0.0, 0.0, 5.0)
    pitched = CameraPose(0.0, 0.0, 5.0, 0.0, math.radians(8), 0.0)
    intr = CameraConfig().intrinsics()
    v_level = ground_to_pixel(intr, level, 0.0, 0.0)[1]
    v_pitched = ground_to_pixel(intr, pitched, 0.0, 0.0)[1]
    image = camera_at(world, pitched, noise_sigma=0.0, vignette=0.0).read().image
    ys, _ = np.nonzero(image > 220)
    assert abs(v_pitched - v_level) > 20
    assert ys.mean() == pytest.approx(v_pitched, abs=6)


def test_injected_obstacle_is_rendered_and_removable():
    world = GroundWorld()
    pose = CameraPose(-25.0, -25.0, 5.0)
    cam = camera_at(world, pose, noise_sigma=0.0, vignette=0.0)
    before = cam.read().image
    obstacle = world.inject_obstacle(-24.5, -25.3, size_m=0.9, height_m=0.5)
    after = cam.read().image
    u, v = ground_to_pixel(cam.intrinsics, pose, obstacle.north, obstacle.east, obstacle.height_m)
    patch = np.abs(after.astype(int) - before.astype(int))
    assert patch[int(v) - 6 : int(v) + 6, int(u) - 6 : int(u) + 6].max() > 60
    assert patch.sum() > 50000
    assert world.height_at(-24.5, -25.3) == pytest.approx(0.5)
    assert world.height_at(-20.0, -25.0) == 0.0
    assert world.clear_dynamic() == 1
    assert np.array_equal(cam.read().image, before)


def test_obstacles_report_the_same_footprint_to_camera_and_rangefinder():
    world = GroundWorld(static_obstacles=False)
    obstacle = world.inject_obstacle(5.0, 5.0, size_m=1.0, height_m=0.4, yaw=0.0)
    assert obstacle.contains(5.4, 5.4) and not obstacle.contains(5.6, 5.0)
    assert world.height_at(5.4, 4.6) == pytest.approx(0.4)
    assert world.nearest_obstacle_distance(5.0, 8.0) < 3.0


def test_scene_contains_the_inspection_target_and_static_obstacles(world):
    labels = [o.label for o in world.obstacles()]
    assert labels.count("inspection_target") == 1 and len(labels) >= 10
    assert world.height_at(*world.inspection_target_ne) == pytest.approx(1.0)
    # The home pad itself is kept clear of obstacles.
    assert world.nearest_obstacle_distance(0.0, 0.0) > 4.0


def test_sensor_model_adds_vignetting_and_noise(world):
    pose = CameraPose(-25.0, -25.0, 6.0)
    ideal = camera_at(world, pose, noise_sigma=0.0, vignette=0.0).read().image.astype(float)
    real = camera_at(world, pose).read().image.astype(float)
    centre = (slice(180, 220), slice(300, 340))
    corner = (slice(0, 40), slice(0, 40))
    assert (ideal[corner] - real[corner]).mean() > (ideal[centre] - real[centre]).mean() + 5
    assert 0.5 < (real[centre] - ideal[centre]).std() < 4.0


def test_pose_provider_prefers_simulator_truth():
    state = make_state(north=5.0, east=5.0, down=-4.0)
    provider = telemetry_pose_provider(lambda: state)
    pose = provider()
    assert (pose.north, pose.east, pose.height_m) == pytest.approx((5.0, 5.0, 4.0))
    state.truth_known = True
    state.truth_north, state.truth_east, state.truth_alt_m, state.truth_yaw = 6.0, 4.5, 4.2, 0.3
    pose = provider()
    assert (pose.north, pose.east, pose.height_m, pose.yaw) == pytest.approx((6.0, 4.5, 4.2, 0.3))


def test_pose_provider_waits_for_position_telemetry():
    state = make_state(local_t=-1.0)
    assert telemetry_pose_provider(lambda: state)() is None


def test_picamera_adapter_raises_a_clean_error_off_the_pi():
    with pytest.raises(CameraUnavailable):
        PiCameraOV9281Source()
