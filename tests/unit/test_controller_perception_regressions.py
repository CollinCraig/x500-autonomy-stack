"""Regression tests for the controllers and perception on stale, sparse or broken input.

Each test feeds the controllers something the earlier code trusted: an EKF that
went silent, a pad detection in the wrong place, one range report seen many
times, or an old attitude.
"""

import math

import numpy as np
import pytest

from helpers import events_of, make_state, state_sequence
from x500_companion.battery_profiles import ZEEE_LIPO
from x500_companion.config import CameraConfig, SafetyConfig
from x500_companion.controllers.base import ControlContext, ControlOutput
from x500_companion.controllers.gps_denied_return import EKF_TIMEOUT_S, GpsDeniedReturnController
from x500_companion.controllers.slz_landing import SLZLandingController
from x500_companion.controllers.standoff_orbit import OrbitPlanError, StandoffOrbitController
from x500_companion.perception.detector import DetectionResult, HazardBox
from x500_companion.perception.home_pad import HomePadLock
from x500_companion.perception.slz_fusion import SLZFusionEngine
from x500_companion.preflight import preflight_report
from x500_companion.sim.loopback import mavlink2

INTR = CameraConfig().intrinsics()
SAFETY = SafetyConfig()
DT = 0.1


def silence(stack, monkeypatch, *kinds):
    """These messages stop arriving, whatever rates the companion asks for."""
    store = stack.client.telemetry
    real = store.handle
    monkeypatch.setattr(store, "handle", lambda msg, now: None if msg.get_type() in kinds else real(msg, now))


def context(now, height_m=4.0, home_lock=None, **state_overrides):
    base = dict(down=-height_m, range_m=height_m, flow_t=now)
    base.update(state_overrides)
    return ControlContext(
        now=now,
        dt=DT,
        state=make_state(now, **base),
        intrinsics=INTR,
        safety=SAFETY,
        fusion=SLZFusionEngine(INTR),
        height_m=height_m,
        home_lock=home_lock,
    )


def pad_at(north, east, now):
    """A pad detection seen from a vehicle at the local origin."""
    return HomePadLock(north, east, 0.9, 320.0, 200.0, 60.0, now)


def crate():
    """A detector result with one crate in the image centre."""
    box = HazardBox(300.0, 180.0, 40.0, 40.0, 0.9, "test")
    return DetectionResult([box], [], np.zeros((400, 640), dtype=np.uint8), 80, "test", 0.0)


# EKF reports ----------------------------------------------------------------


def start_gps_kill(stack):
    stack.airborne(22.0, 12.0, 4.0)
    assert stack.orch.command("gps_kill")["ok"]


def test_one_good_ekf_report_followed_by_silence_does_not_start_the_return(stack, monkeypatch):
    start_gps_kill(stack)
    orch = stack.orch
    on_flow = lambda: orch.autonomy_state == "VERIFY_FLOW" and orch.state.ekf_pos_rel and not orch.state.ekf_pos_abs  # noqa: E731
    assert stack.run(10.0, dt=DT, until=on_flow)
    silence(stack, monkeypatch, "EKF_STATUS_REPORT")
    stack.run(12.0, dt=DT)
    assert orch.state.ekf_has_position, "the last report still reads good"
    assert "RETURN" not in state_sequence(stack) and not events_of(stack, "FLOW_NAV_VERIFIED")
    assert "EKF_STALE" in events_of(stack, "DEGRADED_FLOW")[0]["data"]["reasons"]


def test_the_return_stops_when_the_ekf_goes_silent(stack, monkeypatch):
    start_gps_kill(stack)
    orch = stack.orch
    assert stack.run(30.0, dt=DT, until=lambda: orch.autonomy_state == "RETURN")
    silence(stack, monkeypatch, "EKF_STATUS_REPORT")
    assert stack.run(EKF_TIMEOUT_S + 1.0, dt=DT, until=lambda: orch.autonomy_state == "DEGRADED_HOLD")


def test_a_degraded_return_needs_new_ekf_reports_to_resume(stack, monkeypatch):
    start_gps_kill(stack)
    orch = stack.orch
    assert stack.run(30.0, dt=DT, until=lambda: orch.autonomy_state == "RETURN")
    stack.sim.flow_quality_override = 5
    assert stack.run(3.0, dt=DT, until=lambda: orch.autonomy_state == "DEGRADED_HOLD")
    stack.sim.flow_quality_override = None
    good = lambda: not orch.gps_denied.degraded_reasons(orch._context(stack.t, DT, None))  # noqa: E731
    assert stack.run(1.0, dt=DT, until=good)
    silence(stack, monkeypatch, "EKF_STATUS_REPORT")
    stack.run(6.0, dt=DT)
    assert not events_of(stack, "FLOW_RECOVERED") and events_of(stack, "DEGRADED_FLOW_LAND")


def test_a_slow_but_steady_ekf_stream_still_returns(stack):
    start_gps_kill(stack)
    stack.sim._intervals[mavlink2.MAVLINK_MSG_ID_EKF_STATUS_REPORT] = 1.0
    assert stack.run(15.0, dt=DT, until=lambda: stack.orch.autonomy_state == "RETURN")
    stack.run(3.0, dt=DT)
    assert not events_of(stack, "DEGRADED_FLOW")


@pytest.mark.parametrize("age_s, status", [(0.5, "ok"), (5.0, "bad")])
def test_preflight_does_not_trust_an_old_ekf_report(age_s, status):
    state = make_state(100.0, ekf_t=100.0 - age_s)
    report = preflight_report(state, 100.0, SAFETY, ZEEE_LIPO)
    ekf = next(item for item in report["items"] if item["id"] == "ekf")
    assert ekf["status"] == status
    if status == "bad":
        assert ekf["detail"].startswith("no report for 5.0 s")


# Home pad -------------------------------------------------------------------


def over_the_pad(state, now=100.0):
    """A GPS-denied return that has locked the pad at the local origin."""
    controller = GpsDeniedReturnController()
    controller.state, controller._state_t = state, now
    controller.pad_est, controller.visual_lock, controller._last_lock_t = (0.0, 0.0), True, now
    controller._descend_agl = 4.0
    return controller


def fly(controller, start, seconds, **kwargs):
    """Step the controller. Returns its events and the time after the last step."""
    events = []
    now = start
    for _ in range(int(round(seconds / DT))):
        now += DT
        lock = kwargs.get("lock")
        ctx = context(now, home_lock=pad_at(lock[0], lock[1], now) if lock else None, north=kwargs.get("north", 0.0))
        events += [event.kind for event in controller.step(ctx).events]
        if not controller.active:
            break
    return events, now


def test_a_rejected_pad_detection_does_not_count_as_a_lock():
    controller = over_the_pad("DESCEND")
    _, now = fly(controller, 100.0, 3.0, lock=(2.0, 0.0))
    assert controller.pad_est == (0.0, 0.0)
    paused_at = controller._descend_agl
    _, now = fly(controller, now, 3.0, lock=(2.0, 0.0))
    assert controller._descend_agl == paused_at, "the descent goes on without a lock"
    fly(controller, now, 1.0, lock=(0.1, 0.0))
    assert controller._descend_agl < paused_at


def test_a_centring_timeout_searches_for_the_pad_and_then_holds():
    controller = over_the_pad("CENTER")
    events, now = fly(controller, 100.0, 15.2, north=2.0)
    assert events == ["CENTER_TIMEOUT"] and controller.state == "ACQUIRE_PAD"
    # Found again, and the vehicle still does not get there: stop, never descend.
    events, now = fly(controller, now, 17.0, north=2.0, lock=(-2.0, 0.0))
    assert events == ["HOME_PAD_LOCK", "CENTER_FAILED"] and controller.state == "HOLD"
    assert "DESCEND" not in [entry[2] for entry in controller.transitions]


def test_a_pad_that_is_not_found_again_after_a_centring_timeout_holds():
    controller = over_the_pad("CENTER")
    _, now = fly(controller, 100.0, 15.2, north=2.0)
    events, _ = fly(controller, now, controller.cfg.lock_timeout_s + 0.5, north=2.0)
    assert events == ["CENTER_FAILED"] and controller.state == "HOLD"


# Range reports --------------------------------------------------------------


def test_one_range_report_seen_many_times_is_not_flat_ground():
    engine = SLZFusionEngine(INTR)
    detection = crate()
    assert not engine.update(detection, make_state(10.0), 10.0, 4.0).flat_ok  # no report at all
    for i in range(18):  # 0.9 s of a 20 Hz loop on one report
        now = 10.0 + 0.05 * i
        state = make_state(now, down=-4.0, range_m=4.0, range_t=10.0)
        solution = engine.update(detection, state, now, engine.update_range(state, now))
    assert not solution.flat_ok
    for i in range(10):  # a 10 Hz rangefinder
        now = 11.0 + 0.1 * i
        state = make_state(now, down=-4.0, range_m=4.0)
        solution = engine.update(detection, state, now, engine.update_range(state, now))
    assert solution.flat_ok
    state = make_state(14.0, down=-4.0, range_m=4.0, range_t=11.9)
    assert not engine.update(detection, state, 14.0, 4.0).flat_ok, "old reports still count"


def test_a_pad_is_not_verified_without_range_reports(stack, monkeypatch):
    stack.airborne(-14.0, 4.0, 6.0)
    silence(stack, monkeypatch, "DISTANCE_SENSOR")
    stack.run(3.0)
    orch = stack.orch
    assert orch.command("safe_land")["ok"]
    assert stack.run(60.0, dt=DT, until=lambda: orch.supervisor == "HOLD")
    assert events_of(stack, "SLZ_SELECTED") and events_of(stack, "SLZ_FAILED")
    assert not events_of(stack, "SLZ_VERIFIED") and "DESCEND" not in state_sequence(stack)


@pytest.mark.parametrize("comes_back", [False, True])
def test_a_pad_is_not_verified_on_range_reports_from_before_a_silence(stack, monkeypatch, comes_back):
    """The rangefinder stops 0.4 s into the verification: the clear frames seen until then are history."""
    stack.airborne(-14.0, 4.0, 6.0)
    stack.run(2.0)
    orch = stack.orch
    assert orch.command("safe_land")["ok"]
    assert stack.run(30.0, until=lambda: orch.slz.pad is not None and orch.slz.state == "EVAL_SLZ")
    stack.run(0.4)
    store = stack.client.telemetry
    real = store.handle
    silence(stack, monkeypatch, "DISTANCE_SENSOR")
    stack.run(4.0)
    assert orch.slz._verify_clear / orch.slz._verify_frames > 0.0
    assert not events_of(stack, "SLZ_VERIFIED") and orch.slz.state == "EVAL_SLZ"
    if comes_back:
        monkeypatch.setattr(store, "handle", real)
        assert stack.run(8.0, until=lambda: bool(events_of(stack, "SLZ_VERIFIED")))
        assert orch.fusion.flat_now(orch.state, stack.t)
    else:
        assert stack.run(10.0, until=lambda: orch.supervisor == "HOLD")
        assert events_of(stack, "SLZ_FAILED") and not events_of(stack, "SLZ_VERIFIED")


def test_the_console_does_not_show_unmeasured_ground_as_flat(stack, monkeypatch):
    stack.airborne(0.0, 0.0, 4.0)
    stack.run(2.0)
    assert stack.orch.snapshot()["perception"]["flat_ok"]
    silence(stack, monkeypatch, "DISTANCE_SENSOR")
    stack.run(3.0)
    assert not stack.orch.snapshot()["perception"]["flat_ok"]


# Attitude -------------------------------------------------------------------


def test_fusion_does_not_project_with_an_old_attitude():
    engine = SLZFusionEngine(INTR)
    state = make_state(10.0, down=-4.0, range_m=4.0, roll=0.7, attitude_t=8.0)
    solution = engine.update(crate(), state, 10.0, 4.0)
    assert not solution.valid and solution.hazards == [] and engine.tracks == []
    state.attitude_t = 10.0
    assert engine.update(crate(), state, 10.0, 4.0).valid and len(engine.tracks) == 1


def test_the_range_is_not_tilt_corrected_with_an_old_attitude():
    engine = SLZFusionEngine(INTR)
    state = make_state(10.0, down=-4.0, range_m=4.0, roll=0.7, attitude_t=8.0)
    assert engine.update_range(state, 10.0) == pytest.approx(4.0)
    assert engine.terrain_baseline_m == 0.0


def test_a_landing_stops_when_the_attitude_goes_silent(stack, monkeypatch):
    stack.airborne(-14.0, 4.0, 6.0)
    orch = stack.orch
    assert orch.command("safe_land")["ok"]
    assert stack.run(60.0, dt=DT, until=lambda: orch.slz.state == "DESCEND")
    silence(stack, monkeypatch, "ATTITUDE")
    assert stack.run(3.0, dt=DT, until=lambda: orch.supervisor == "HOLD")
    assert events_of(stack, "ATTITUDE_LOST")[0]["data"]["during"] == "DESCEND"
    assert stack.sim.armed and stack.sim.mode_name == "GUIDED"


def test_every_state_that_needs_the_attitude_may_hold():
    for state, targets in SLZLandingController.TRANSITIONS.items():
        assert "HOLD" in targets or state in ("IDLE", "TOUCHDOWN")


def test_gps_denied_navigation_is_degraded_without_a_recent_attitude():
    controller = GpsDeniedReturnController()
    assert controller.degraded_reasons(context(100.0)) == ()
    assert controller.degraded_reasons(context(100.0, attitude_t=98.0)) == ("ATTITUDE_STALE",)


def test_a_tap_is_refused_with_an_old_attitude():
    assert StandoffOrbitController.target_from_pixel(context(10.0), 0.5, 0.3)
    with pytest.raises(OrbitPlanError, match="attitude"):
        StandoffOrbitController.target_from_pixel(context(10.0, attitude_t=8.0), 0.5, 0.3)


@pytest.mark.parametrize("attitude_t, known", [(10.0, True), (8.0, False)])
def test_an_orbit_frame_has_no_target_pixel_with_an_old_attitude(tmp_path, attitude_t, known):
    orbit = StandoffOrbitController()
    ctx = context(10.0, height_m=6.0, attitude_t=attitude_t)
    orbit.start(ctx, 4.0, 0.0, tmp_path)
    ctx.frame = type("Frame", (), {"image": np.zeros((400, 640), dtype=np.uint8), "seq": 1})()
    orbit._capture(ctx, ControlOutput(), math.pi, 4.0)
    frame = orbit.frames[0]
    assert frame["file"] and frame["target_in_view"] is known
    assert (frame["target_px"] is not None) is known and (frame["attitude_rad"] is not None) is known
