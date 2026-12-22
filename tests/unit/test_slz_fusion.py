import math

import pytest

from helpers import make_state
from x500_companion.config import CameraConfig, SLZConfig, SafetyConfig
from x500_companion.geometry import CameraPose
from x500_companion.perception.camera import SyntheticOV9281Camera
from x500_companion.perception.detector import OpenCVHazardDetector
from x500_companion.perception.slz_fusion import RangeFlatnessMonitor, SLZFusionEngine
from x500_companion.sim.world import GroundWorld

INTR = CameraConfig().intrinsics()


def observe(world, engine, north, east, height, now, yaw=0.0, roll=0.0, pitch=0.0, frames=1):
    """Render, detect and fuse `frames` frames from one vehicle pose."""
    state = make_state(now, north=north, east=east, down=-height, range_m=height, roll=roll, pitch=pitch, yaw=yaw)
    pose = CameraPose(north, east, height, roll, pitch, yaw)
    cam = SyntheticOV9281Camera(world, lambda: pose)
    detector = OpenCVHazardDetector()
    solution = None
    for i in range(frames):
        t = now + 0.1 * i
        state.range_t = t
        h = engine.update_range(state, t)
        detection = detector.detect(cam.read().image, engine.patch_px(h))
        solution = engine.update(detection, state, t, h)
    return state, solution


@pytest.mark.parametrize("yaw,roll,pitch", [(0.0, 0.0, 0.0), (1.2, 0.0, 0.0), (-2.0, 0.05, -0.04)])
def test_hazard_is_projected_to_its_ground_position(yaw, roll, pitch):
    world = GroundWorld(static_obstacles=False)
    world.inject_obstacle(-23.5, -26.0, size_m=0.9, height_m=0.3)
    engine = SLZFusionEngine(INTR)
    _, solution = observe(world, engine, -25.0, -25.0, 6.0, 10.0, yaw, roll, pitch)
    assert len(solution.hazards) == 1
    hazard = solution.hazards[0]
    assert math.hypot(hazard.north + 23.5, hazard.east + 26.0) < 0.45
    assert 0.4 < hazard.radius_m < 1.6


def test_candidates_are_clear_ground_of_pad_size():
    world = GroundWorld()
    engine = SLZFusionEngine(INTR)
    _, solution = observe(world, engine, 14.0, -8.0, 6.0, 10.0)
    assert solution.valid and solution.candidates
    assert solution.height_m == pytest.approx(6.0, abs=0.05)
    for cand in solution.candidates:
        assert cand.size_m >= 0.9 * SLZConfig().pad_diameter_m
        # No real obstacle within the pad radius.
        assert world.nearest_obstacle_distance(cand.north, cand.east) > 1.0
        assert cand.dist_home_m == pytest.approx(math.hypot(cand.north, cand.east))


def test_candidates_outside_the_geofence_are_dropped():
    world = GroundWorld(static_obstacles=False)
    engine = SLZFusionEngine(INTR)
    _, solution = observe(world, engine, 46.5, 0.0, 6.0, 10.0)
    limit = SafetyConfig().geofence_radius_m - SafetyConfig().geofence_margin_m
    assert solution.candidates
    assert all(c.dist_home_m + 1.0 <= limit + 1e-6 for c in solution.candidates)
    # The same view well inside the fence offers more patches.
    engine2 = SLZFusionEngine(INTR)
    _, inside = observe(world, engine2, -25.0, -25.0, 6.0, 10.0)
    assert len(inside.candidates) > len(solution.candidates)


def test_pad_block_needs_confirmation_frames():
    world = GroundWorld(static_obstacles=False)
    engine = SLZFusionEngine(INTR)
    world.inject_obstacle(-24.6, -25.2, size_m=0.9, height_m=0.5)
    _, _ = observe(world, engine, -25.0, -25.0, 4.0, 10.0, frames=1)
    assert engine.pad_blocked(-25.0, -25.0, 10.0) is None  # one frame is not enough
    _, _ = observe(world, engine, -25.0, -25.0, 4.0, 10.1, frames=2)
    hazard = engine.pad_blocked(-25.0, -25.0, 10.3)
    assert hazard is not None and hazard.hits >= 2
    # A pad well away from the crate is not blocked.
    assert engine.pad_blocked(-25.0, -20.0, 10.3) is None
    # Stale tracks do not block.
    assert engine.pad_blocked(-25.0, -25.0, 12.0) is None


def test_hazard_leaves_the_track_list_when_it_disappears_from_view():
    world = GroundWorld(static_obstacles=False)
    engine = SLZFusionEngine(INTR)
    obstacle = world.inject_obstacle(-24.6, -25.2)
    observe(world, engine, -25.0, -25.0, 5.0, 10.0, frames=3)
    assert len(engine.tracks) == 1
    world.remove_obstacle(obstacle.oid)
    observe(world, engine, -25.0, -25.0, 5.0, 12.0, frames=3)
    assert engine.tracks == []


def test_hazards_out_of_view_are_remembered_and_block_candidates():
    world = GroundWorld(static_obstacles=False)
    engine = SLZFusionEngine(INTR)
    world.inject_obstacle(-25.0, -25.0)
    observe(world, engine, -25.0, -25.0, 6.0, 10.0, frames=3)
    assert len(engine.tracks) == 1
    # Fly far enough that the crate leaves the frame, and remove it from the
    # scene so only memory can account for it.
    world.clear_dynamic()
    state, solution = observe(world, engine, -25.0, -12.0, 6.0, 20.0, frames=3)
    assert len(engine.tracks) == 1
    assert engine.hazard_gap(-25.0, -24.0) < 1.0
    assert all(math.hypot(c.north + 25.0, c.east + 25.0) > 1.5 for c in solution.candidates)


def test_nearest_candidate_honours_offset_limits_and_hazard_clearance():
    world = GroundWorld(static_obstacles=False)
    engine = SLZFusionEngine(INTR)
    world.inject_obstacle(-25.0, -25.0)
    _, solution = observe(world, engine, -25.0, -25.0, 7.0, 10.0, frames=3)
    near = engine.nearest_candidate(solution, -25.0, -25.0)
    assert near is not None
    gap = engine.hazard_gap(near.north, near.east)
    assert gap >= 1.0 + SLZConfig().hazard_margin_m
    far = engine.nearest_candidate(solution, -25.0, -25.0, min_offset_m=4.0)
    assert far is not None and math.hypot(far.north + 25.0, far.east + 25.0) >= 4.0
    assert engine.nearest_candidate(solution, -25.0, -25.0, min_offset_m=40.0) is None
    assert engine.nearest_candidate(solution, -25.0, -25.0, max_offset_m=0.2) is None


def test_flatness_monitor_is_quiet_on_flat_ground():
    monitor = RangeFlatnessMonitor()
    for i in range(30):
        monitor.push(i * 0.1, 0.002 * ((-1) ** i))
    assert monitor.variance_m2 < 1e-4


def test_flatness_monitor_ignores_a_steady_ramp():
    monitor = RangeFlatnessMonitor()
    for i in range(30):
        monitor.push(i * 0.1, 0.05 * i * 0.1)
    assert monitor.variance_m2 < 1e-6


def test_flatness_monitor_spikes_on_a_step():
    monitor = RangeFlatnessMonitor()
    for i in range(12):
        monitor.push(i * 0.1, 0.0)
    for i in range(12, 16):
        monitor.push(i * 0.1, 0.5)
    assert monitor.variance_m2 > SLZConfig().range_variance_limit_m2
    # Once the whole window sits on the new level it settles again.
    for i in range(16, 40):
        monitor.push(i * 0.1, 0.5)
    assert monitor.variance_m2 < 1e-6


def test_flatness_monitor_needs_a_minimum_of_samples_and_monotonic_time():
    monitor = RangeFlatnessMonitor(min_samples=6)
    for i in range(5):
        assert monitor.push(i * 0.1, float(i)) == 0.0
    monitor.push(0.2, 99.0)  # stale timestamp is ignored
    assert monitor.variance_m2 == 0.0


def test_range_variance_flags_an_obstacle_under_the_beam():
    engine = SLZFusionEngine(INTR)
    t = 0.0
    for _ in range(15):
        engine.update_range(make_state(t, down=-4.0, range_m=4.0, range_t=t), t)
        t += 0.1
    assert engine.flatness.variance_m2 < 1e-4
    for _ in range(4):
        engine.update_range(make_state(t, down=-4.0, range_m=3.5, range_t=t), t)
        t += 0.1
    assert engine.flatness.variance_m2 > engine.slz.range_variance_limit_m2


def test_projection_height_ignores_a_brief_obstacle_under_the_beam():
    engine = SLZFusionEngine(INTR)
    t = 0.0
    for _ in range(30):
        height = engine.update_range(make_state(t, down=-4.0, range_m=4.0, range_t=t), t)
        t += 0.1
    assert height == pytest.approx(4.0, abs=0.01)
    for _ in range(3):
        height = engine.update_range(make_state(t, down=-4.0, range_m=3.5, range_t=t), t)
        t += 0.1
    assert height == pytest.approx(4.0, abs=0.01)


def test_height_falls_back_to_the_ekf_when_the_range_is_invalid():
    engine = SLZFusionEngine(INTR)
    state = make_state(1.0, down=-20.0, range_m=13.0, range_t=1.0)
    assert not state.range_valid
    assert engine.update_range(state, 1.0) == pytest.approx(20.0)


def test_height_follows_the_descent_when_the_rangefinder_stops_reporting():
    """A frozen range kept the height constant, so a landing never reached its LAND handoff."""
    engine = SLZFusionEngine(INTR)
    for i in range(20):
        t = 0.1 * i
        engine.update_range(make_state(t, down=-6.0, range_m=6.0, range_t=t), t)
    heights = []
    for i in range(80):  # the last report was at t=1.9
        t = 2.0 + 0.1 * i
        heights.append(engine.update_range(make_state(t, down=-6.0 + 0.05 * i, range_m=6.0, range_t=1.9), t))
    assert heights[-1] == pytest.approx(2.05, abs=0.6)


def test_range_override_feeds_the_flatness_monitor():
    engine = SLZFusionEngine(INTR)
    t = 0.0
    for i in range(20):
        override = 4.0 if i < 14 else 3.5  # world overlay reports a crate
        engine.update_range(make_state(t, down=-4.0, range_m=4.0, range_t=t), t, agl_m=override)
        t += 0.1
    assert engine.flatness.variance_m2 > engine.slz.range_variance_limit_m2


def test_patch_size_scales_with_height_and_is_bounded():
    engine = SLZFusionEngine(INTR)
    assert engine.patch_px(6.0) == int(2.0 * INTR.fx / 6.0)
    assert engine.patch_px(12.0) < engine.patch_px(6.0)
    assert engine.patch_px(0.1) <= 396 and engine.patch_px(100.0) >= 12


def test_reset_clears_tracks_and_flatness():
    world = GroundWorld(static_obstacles=False)
    engine = SLZFusionEngine(INTR)
    world.inject_obstacle(-25.0, -25.0)
    observe(world, engine, -25.0, -25.0, 5.0, 10.0, frames=3)
    engine.reset()
    assert engine.tracks == [] and engine.flatness.variance_m2 == 0.0 and not engine.last.valid
