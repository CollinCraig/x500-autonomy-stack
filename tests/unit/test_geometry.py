import math

import numpy as np
import pytest

from x500_companion.config import CameraConfig
from x500_companion.geometry import (
    CameraIntrinsics,
    CameraPose,
    ground_homography,
    ground_to_pixel,
    latlon_from_ne,
    ne_from_latlon,
    pixel_to_ground,
    pixel_to_ground_offset,
    project_points,
    rotation_body_to_ned,
    wrap_pi,
)


def test_ov9281_intrinsics_match_110_degree_lens():
    intr = CameraIntrinsics.from_hfov(1280, 800, 110.0)
    assert intr.hfov_deg == pytest.approx(110.0)
    assert intr.fx == pytest.approx(640.0 / math.tan(math.radians(55.0)))
    assert intr.vfov_deg == pytest.approx(83.5, abs=0.1)


def test_processing_intrinsics_keep_the_field_of_view():
    cfg = CameraConfig()
    intr = cfg.intrinsics()
    assert (intr.width, intr.height) == (640, 400)
    assert intr.hfov_deg == pytest.approx(110.0, abs=0.01)


def test_nadir_pixel_hits_the_ground_under_the_camera():
    intr = CameraConfig().intrinsics()
    offset = pixel_to_ground_offset(intr, 5.0, 0.0, 0.0, 0.0, intr.cx, intr.cy)
    assert offset == pytest.approx((0.0, 0.0), abs=1e-9)


def test_image_up_is_vehicle_forward_and_image_right_is_vehicle_right():
    intr = CameraConfig().intrinsics()
    up = pixel_to_ground_offset(intr, 5.0, 0.0, 0.0, 0.0, intr.cx, intr.cy - 100)
    right = pixel_to_ground_offset(intr, 5.0, 0.0, 0.0, 0.0, intr.cx + 100, intr.cy)
    assert up[0] > 0 and abs(up[1]) < 1e-9
    assert right[1] > 0 and abs(right[0]) < 1e-9
    # Facing east, image up is east.
    up_east = pixel_to_ground_offset(intr, 5.0, 0.0, 0.0, math.pi / 2, intr.cx, intr.cy - 100)
    assert up_east[1] > 0 and abs(up_east[0]) < 1e-9


@pytest.mark.parametrize("roll,pitch,yaw", [(0, 0, 0), (0.1, -0.05, 0.7), (-0.2, 0.15, -2.5), (0.05, 0.3, 3.0)])
def test_pixel_and_ground_projection_round_trip(roll, pitch, yaw):
    intr = CameraConfig().intrinsics()
    pose = CameraPose(12.0, -7.0, 6.5, roll, pitch, yaw)
    for north, east in [(12.0, -7.0), (14.5, -6.0), (10.0, -9.5)]:
        pix = ground_to_pixel(intr, pose, north, east)
        back = pixel_to_ground(intr, pose, *pix)
        assert back == pytest.approx((north, east), abs=1e-6)


def test_homography_agrees_with_point_projection():
    intr = CameraConfig().intrinsics()
    pose = CameraPose(3.0, 4.0, 8.0, 0.05, -0.1, 1.2)
    hom = ground_homography(intr, pose)
    pts = np.array([[3.0, 4.0], [5.0, 2.0], [0.0, 7.5]])
    pix, ok = project_points(intr, pose, pts)
    assert ok.all()
    for (north, east), expected in zip(pts, pix):
        vec = hom @ np.array([north, east, 1.0])
        assert vec[:2] / vec[2] == pytest.approx(expected, abs=1e-6)


def test_elevated_points_show_parallax_away_from_nadir():
    intr = CameraConfig().intrinsics()
    pose = CameraPose(0.0, 0.0, 6.0)
    ground = ground_to_pixel(intr, pose, 2.0, 0.0, 0.0)
    raised = ground_to_pixel(intr, pose, 2.0, 0.0, 1.0)
    assert raised[1] < ground[1]  # further up the image


def test_ray_above_the_horizon_has_no_ground_intersection():
    intr = CameraConfig().intrinsics()
    assert pixel_to_ground_offset(intr, 5.0, 0.0, math.radians(80), 0.0, intr.cx, 0.0) is None
    assert pixel_to_ground_offset(intr, 0.0, 0.0, 0.0, 0.0, intr.cx, intr.cy) is None


def test_rotation_matrix_is_orthonormal():
    rot = rotation_body_to_ned(0.3, -0.2, 1.1)
    assert rot @ rot.T == pytest.approx(np.eye(3), abs=1e-12)
    assert np.linalg.det(rot) == pytest.approx(1.0)


def test_wrap_pi():
    assert wrap_pi(3 * math.pi) == pytest.approx(-math.pi)
    assert wrap_pi(-0.5) == pytest.approx(-0.5)
    assert wrap_pi(2 * math.pi + 0.25) == pytest.approx(0.25)


def test_flat_earth_round_trip():
    lat0, lon0 = -35.363261, 149.165230
    lat, lon = latlon_from_ne(120.0, -45.0, lat0, lon0)
    assert ne_from_latlon(lat, lon, lat0, lon0) == pytest.approx((120.0, -45.0), abs=1e-6)
