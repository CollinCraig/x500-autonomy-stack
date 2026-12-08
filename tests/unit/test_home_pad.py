import math

import numpy as np
import pytest

from x500_companion.config import CameraConfig
from x500_companion.geometry import CameraPose
from x500_companion.perception.camera import SyntheticOV9281Camera
from x500_companion.perception.home_pad import HomePadSpec, HomePadTracker, home_pad_polygons
from x500_companion.sim.world import GroundWorld

INTR = CameraConfig().intrinsics()


@pytest.fixture(scope="module")
def world():
    return GroundWorld()


def locate(world, pose, tracker=None):
    tracker = tracker or HomePadTracker(INTR)
    image = SyntheticOV9281Camera(world, lambda: pose).read().image
    return tracker, tracker.locate(image, pose.height_m, pose.roll, pose.pitch, pose.yaw, 1.0)


@pytest.mark.parametrize("height", [1.0, 2.0, 4.0, 6.0, 10.0])
@pytest.mark.parametrize("yaw", [0.0, 1.0, -2.4])
def test_pad_is_located_across_height_and_heading(world, height, yaw):
    north, east = 0.25 * height * 0.3, -0.2 * height * 0.3
    pose = CameraPose(north, east, height, 0.0, 0.0, yaw)
    tracker, lock = locate(world, pose)
    assert lock is not None, "score %.2f" % tracker.last_score
    assert lock.score >= 0.55
    # The lock reports the vector from the vehicle to the pad.
    tolerance = 0.06 + 0.03 * height
    assert lock.north_offset_m == pytest.approx(-north, abs=tolerance)
    assert lock.east_offset_m == pytest.approx(-east, abs=tolerance)


def test_lock_holds_with_the_vehicle_tilted(world):
    pose = CameraPose(0.6, 0.4, 4.0, math.radians(6), math.radians(-5), 0.5)
    _, lock = locate(world, pose)
    assert lock is not None
    assert lock.north_offset_m == pytest.approx(-0.6, abs=0.25)
    assert lock.east_offset_m == pytest.approx(-0.4, abs=0.25)


def test_no_lock_over_open_ground(world):
    tracker, lock = locate(world, CameraPose(-25.0, -25.0, 4.0))
    assert lock is None and tracker.last_score < 0.55


def test_no_false_lock_on_crates_or_the_inspection_target(world):
    for north, east in [(17.5, -9.5), (12.0, 8.0), (15.5, -3.5), (-14.0, -6.0)]:
        tracker, lock = locate(world, CameraPose(north, east, 4.0))
        assert lock is None, "false lock at (%s, %s) score %.2f" % (north, east, tracker.last_score)


def test_pad_out_of_view_gives_no_lock(world):
    _, lock = locate(world, CameraPose(9.0, 0.0, 4.0))
    assert lock is None


def test_tracker_rejects_impossible_heights(world):
    tracker = HomePadTracker(INTR)
    image = np.full((400, 640), 118, dtype=np.uint8)
    assert tracker.locate(image, 0.0, 0.0, 0.0, 0.0) is None
    assert tracker.locate(image, 80.0, 0.0, 0.0, 0.0) is None  # pad smaller than 7 px


def test_wrong_heading_template_scores_lower(world):
    pose = CameraPose(0.0, 0.0, 4.0, 0.0, 0.0, 0.0)
    image = SyntheticOV9281Camera(world, lambda: pose).read().image
    tracker = HomePadTracker(INTR)
    right = tracker.locate(image, 4.0, 0.0, 0.0, 0.0)
    good = tracker.last_score
    tracker.locate(image, 4.0, 0.0, 0.0, math.pi / 2)
    assert right is not None and tracker.last_score < good - 0.1


def test_pad_spec_geometry():
    spec = HomePadSpec()
    assert spec.radius_m == pytest.approx(0.75)
    polygons = home_pad_polygons(spec, 2.0, 3.0)
    assert len(polygons) == 6
    disc, gray = polygons[0]
    assert gray == spec.dark
    assert np.hypot(disc[:, 0] - 2.0, disc[:, 1] - 3.0) == pytest.approx(np.full(len(disc), 0.75))
