"""Standoff orbit planning and the full orbit on the kinematic bench vehicle."""

import json
import math
from pathlib import Path

import cv2
import pytest

from helpers import events_of, make_state, new_stack, state_sequence
from x500_companion.config import CameraConfig, OrbitConfig, SafetyConfig
from x500_companion.controllers.base import ControlContext, InvalidTransition
from x500_companion.controllers.standoff_orbit import OrbitPlanError, StandoffOrbitController, plan_orbit
from x500_companion.geometry import wrap_pi
from x500_companion.perception.slz_fusion import SLZFusionEngine

INTR = CameraConfig().intrinsics()
CFG = OrbitConfig()
SAFETY = SafetyConfig()


def plan(north, east, **kwargs):
    return plan_orbit(north, east, make_state(), INTR, CFG, SAFETY, **kwargs)


def context(**state_overrides):
    state = make_state(10.0, **state_overrides)
    return ControlContext(
        now=10.0, dt=0.1, state=state, intrinsics=INTR, safety=SAFETY, fusion=SLZFusionEngine(INTR), height_m=-state.down
    )


# Planning ---------------------------------------------------------------


def test_default_plan_keeps_the_target_in_view():
    p = plan(12.0, 8.0)
    half_view = math.radians(INTR.vfov_deg / 2.0) * CFG.view_fraction
    assert p.radius_m == CFG.radius_m and p.speed_ms == CFG.speed_ms
    assert p.alt_agl_m == pytest.approx(CFG.radius_m / math.tan(half_view))
    assert CFG.min_clearance_m <= p.alt_agl_m <= CFG.max_alt_agl_m
    assert p.omega_rad_s == pytest.approx(CFG.speed_ms / CFG.radius_m)
    assert p.target_in_view and p.notes == () and p.direction == 1


def test_small_radius_uses_the_minimum_clearance():
    p = plan(12.0, 8.0, radius_m=2.0)
    assert p.alt_agl_m == CFG.min_clearance_m and p.target_in_view


def test_altitude_is_capped_below_the_rangefinder_limit():
    p = plan(5.0, 0.0, radius_m=9.0)
    assert p.alt_agl_m == CFG.max_alt_agl_m and "ALTITUDE_CAPPED" in p.notes and p.target_in_view
    wide = plan(5.0, 0.0, radius_m=12.0)
    assert wide.alt_agl_m == CFG.max_alt_agl_m and not wide.target_in_view


def test_radius_is_reduced_to_stay_inside_the_geofence():
    p = plan(45.0, 0.0)
    assert p.radius_m == pytest.approx(3.0) and "RADIUS_REDUCED_FOR_GEOFENCE" in p.notes
    assert 45.0 + p.radius_m <= SAFETY.geofence_radius_m - SAFETY.geofence_margin_m + 1e-9


def test_target_too_close_to_the_geofence_is_rejected():
    with pytest.raises(OrbitPlanError):
        plan(47.0, 0.0)
    with pytest.raises(OrbitPlanError):
        plan(80.0, 0.0)


def test_speed_is_limited_by_the_safety_envelope():
    assert plan(10.0, 0.0, speed_ms=9.0).speed_ms == SAFETY.max_horizontal_speed_ms
    with pytest.raises(OrbitPlanError):
        plan(10.0, 0.0, speed_ms=0.0)


def test_geofence_is_measured_from_home_not_from_the_local_origin():
    state = make_state(home_north=30.0, home_east=0.0)
    p = plan_orbit(70.0, 0.0, state, INTR, CFG, SAFETY)
    assert p.radius_m == CFG.radius_m


def test_tap_at_the_image_centre_is_the_point_below_the_vehicle():
    ctx = context(north=3.0, east=-4.0, down=-6.0, yaw=0.7)
    north, east = StandoffOrbitController.target_from_pixel(ctx, 0.5, 0.5)
    assert (north, east) == pytest.approx((3.0, -4.0), abs=0.03)


@pytest.mark.parametrize("yaw", [0.0, math.pi / 2, -2.0])
def test_tap_above_centre_is_ahead_of_the_nose(yaw):
    ctx = context(north=0.0, east=0.0, down=-6.0, yaw=yaw)
    north, east = StandoffOrbitController.target_from_pixel(ctx, 0.5, 0.25)
    dist = math.hypot(north, east)
    assert dist == pytest.approx(6.0 * (0.25 * 399) / INTR.fy, rel=0.03)
    assert wrap_pi(math.atan2(east, north) - yaw) == pytest.approx(0.0, abs=0.02)


def test_tap_outside_the_view_is_rejected():
    ctx = context()
    for u, v in [(-0.1, 0.5), (0.5, 1.2)]:
        with pytest.raises(OrbitPlanError):
            StandoffOrbitController.target_from_pixel(ctx, u, v)


def test_illegal_transitions_raise():
    controller = StandoffOrbitController()
    with pytest.raises(InvalidTransition):
        controller._go("ORBIT", 0.0)
    controller._go("TRANSIT", 0.0)
    with pytest.raises(InvalidTransition):
        controller._go("EXIT_HOVER", 0.0)


# Full orbit -------------------------------------------------------------


@pytest.fixture(scope="module")
def orbit_run(tmp_path_factory):
    stack = new_stack(tmp_path_factory.mktemp("orbit"))
    stack.airborne(5.0, 2.0, 6.0)
    orch = stack.orch
    result = orch.command("orbit")
    trace = []

    def tick():
        if orch.autonomy_state == "ORBIT":
            plan_ = orch.orbit.plan
            bearing = math.atan2(plan_.target_east - stack.sim.est_east, plan_.target_north - stack.sim.est_north)
            trace.append(
                (
                    math.hypot(stack.sim.north - 12.0, stack.sim.east - 8.0),
                    stack.sim.altitude_m,
                    abs(wrap_pi(stack.sim.yaw - bearing)),
                )
            )
        return orch.orbit.completed

    stack.run(200.0, dt=0.1, until=tick)
    stack.run(3.0, dt=0.1)
    yield stack, result, trace
    orch.recorder.close()


def test_orbit_command_reports_the_plan(orbit_run):
    _, result, _ = orbit_run
    assert result["ok"] and result["target"] == [12.0, 8.0]
    assert result["radius_m"] == CFG.radius_m and 4.0 <= result["alt_agl_m"] <= 11.0


def test_orbit_sequence(orbit_run):
    stack, _, _ = orbit_run
    assert state_sequence(stack) == ["TRANSIT", "ORBIT", "EXIT_HOVER", "IDLE"]
    assert stack.orch.orbit.completed and stack.orch.orbit.progress_deg >= 360.0


def test_eight_frames_are_captured_at_45_degree_steps(orbit_run):
    stack, _, _ = orbit_run
    frames = stack.orch.orbit.frames
    assert len(frames) == 8 and [f["index"] for f in frames] == list(range(8))
    for i, frame in enumerate(frames):
        assert frame["progress_deg"] == pytest.approx(45.0 * i, abs=6.0)
    steps = [(frames[i + 1]["azimuth_deg"] - frames[i]["azimuth_deg"]) % 360.0 for i in range(7)]
    assert all(step == pytest.approx(45.0, abs=7.0) for step in steps)
    assert len(events_of(stack, "ORBIT_FRAME")) == 8


def test_frames_are_saved_with_metadata(orbit_run):
    stack, _, _ = orbit_run
    directory = Path(stack.orch.orbit.session_dir)
    files = sorted(p.name for p in directory.glob("orbit_*.png"))
    assert len(files) == 8
    for meta in stack.orch.orbit.frames:
        assert meta["file"] in files
        image = cv2.imread(str(directory / meta["file"]), cv2.IMREAD_UNCHANGED)
        assert image is not None and image.shape == (400, 640)
        assert meta["flight_mode"] == "GUIDED" and meta["ekf_source_set"] == 1
        assert meta["target_local_ne"] == [12.0, 8.0] and 10.0 < meta["battery_v"] < 17.0
        assert len(meta["local_ned"]) == 3 and len(meta["attitude_rad"]) == 3
    doc = json.loads((directory / "orbit_metadata.json").read_text(encoding="ascii"))
    assert len(doc["frames"]) == 8 and doc["plan"]["radius_m"] == CFG.radius_m
    assert doc["summary"]["frames_captured"] == 8


def test_target_is_in_view_in_every_frame(orbit_run):
    stack, _, _ = orbit_run
    frames = stack.orch.orbit.frames
    assert all(f["target_in_view"] for f in frames)
    assert stack.orch.orbit.result["frames_with_target_in_view"] == 8
    # Nose-in: the target sits ahead of the vehicle, in the upper half.
    for frame in frames:
        u, v = frame["target_px"]
        assert abs(u - 320.0) < 110.0 and v < 200.0


def test_orbit_holds_radius_altitude_and_nose_in_heading(orbit_run):
    stack, _, trace = orbit_run
    result = stack.orch.orbit.result
    assert result["radius_mean_m"] == pytest.approx(CFG.radius_m, abs=0.4)
    assert result["radius_max_error_m"] < 1.0
    assert result["alt_mean_m"] == pytest.approx(result["alt_cmd_m"], abs=0.3)
    radii = [r for r, _, _ in trace]
    assert min(radii) > CFG.radius_m - 1.0 and max(radii) < CFG.radius_m + 1.0
    assert max(err for _, _, err in trace) < 0.35


def test_orbit_exits_to_a_hover(orbit_run):
    stack, _, _ = orbit_run
    sim, orch = stack.sim, stack.orch
    assert sim.armed and sim.mode_name == "GUIDED"
    assert math.hypot(sim.vn, sim.ve) < 0.2 and abs(sim.vd) < 0.1
    assert orch.autonomy_state == "IDLE" and orch.orbit.result["exit_speed_ms"] < CFG.exit_speed_ms
    assert math.hypot(sim.north - 12.0, sim.east - 8.0) == pytest.approx(CFG.radius_m, abs=0.6)
    # Once idle the companion stops sending setpoints.
    sent = orch.client.setpoints_sent
    stack.run(2.0, dt=0.1)
    assert orch.client.setpoints_sent == sent


def test_summary_card_reports_the_orbit(orbit_run):
    stack, _, _ = orbit_run
    card = stack.orch.summary()["orbit"]
    assert card["orbits_completed"] == 1 and card["frames_captured"] == 8
    assert card["radius_mean_m"] == [stack.orch.orbit.result["radius_mean_m"]]
    assert (stack.orch.session_dir / "summary.json").exists()


# Commands ---------------------------------------------------------------


def test_orbit_starts_only_after_dwelling_on_station(stack):
    stack.airborne(5.0, 2.0, 6.0)
    orch, sim = stack.orch, stack.sim
    assert orch.command("orbit", north=12.0, east=8.0)["ok"]
    seen = {}

    def tick():
        plan_ = orch.orbit.plan
        north, east = orch.orbit._circle_point(orch.orbit._entry_az)
        near = (
            math.hypot(sim.est_north - north, sim.est_east - east) < CFG.arrive_tolerance_m
            and abs(sim.altitude_m - plan_.alt_agl_m) < 0.3
        )
        if near and "arrived" not in seen:
            seen["arrived"] = stack.t
        return orch.autonomy_state == "ORBIT"

    assert stack.run(60.0, dt=0.05, until=tick)
    assert stack.t - seen["arrived"] >= CFG.settle_s - 0.1
    start = events_of(stack, "ORBIT_START")
    assert len(start) == 1


def test_tap_to_orbit_targets_the_tapped_ground_point(stack):
    stack.airborne(8.0, 4.0, 8.0)
    result = stack.orch.command("orbit", u=0.5, v=0.3)
    assert result["ok"] and "tap" in result["message"]
    target = result["target"]
    # Yaw is zero, so a tap above the centre is north of the vehicle.
    assert target[0] > 8.0 + 1.5 and target[1] == pytest.approx(4.0, abs=0.2)
    assert stack.orch.autonomy_state == "TRANSIT"
    stack.run(1.0)
    overlay = stack.orch.snapshot()["overlay"]["orbit_target"]
    assert overlay is not None and 0.0 <= overlay["u"] <= 1.0
    radar = stack.orch.snapshot()["radar"]["orbit"]
    assert radar["target"] == pytest.approx(target, abs=0.05) and radar["radius_m"] == CFG.radius_m


def test_orbit_by_coordinates_and_custom_radius(stack):
    stack.airborne(0.0, 0.0, 6.0)
    result = stack.orch.command("orbit", north=-10.0, east=5.0, radius_m=3.0, speed_ms=1.0)
    assert result["ok"] and result["radius_m"] == 3.0 and result["target"] == [-10.0, 5.0]
    assert stack.orch.orbit.plan.speed_ms == 1.0


def test_orbit_outside_the_geofence_is_refused(stack):
    stack.airborne(30.0, 0.0, 6.0)
    result = stack.orch.command("orbit", north=49.0, east=0.0)
    assert not result["ok"] and "geofence" in result["message"]
    assert stack.orch.autonomy_state == "IDLE"
    stack.run(1.0)
    assert stack.sim.setpoints_received == 0


def test_tap_outside_the_frame_is_refused(stack):
    stack.airborne(0.0, 0.0, 6.0)
    assert not stack.orch.command("orbit", u=1.4, v=0.5)["ok"]


def test_a_summary_that_cannot_be_saved_is_reported(tmp_path, monkeypatch):
    """The card fills up after the last frame: the orbit completes and says what is missing."""
    stack = new_stack(tmp_path)
    stack.airborne(0.0, 0.0, 4.0)
    real = Path.write_text

    def full_card(path, text, **kwargs):
        if path.name == "orbit_metadata.json" and json.loads(text)["summary"] is not None:
            raise OSError(28, "No space left on device")
        return real(path, text, **kwargs)

    monkeypatch.setattr(Path, "write_text", full_card)
    assert stack.orch.command("orbit", north=8.0, east=0.0, radius_m=5.0, speed_ms=1.5)["ok"]
    assert stack.run(120.0, dt=0.1, until=lambda: stack.orch.orbit.completed)
    failed = [event for event in events_of(stack, "ORBIT_SAVE_FAILED")]
    assert len(failed) == 1 and "summary" in failed[0]["message"]
    assert events_of(stack, "ORBIT_COMPLETE")
    stack.orch.recorder.close()
