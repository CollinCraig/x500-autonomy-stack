"""End-to-end tests against live ArduCopter SITL.

    export ARDUPILOT_HOME=/path/to/ardupilot
    pytest tests/sitl -m sitl

Every number these tests assert on is also written to the SITL summary JSON
(see conftest.py), so the published figures are the measured ones.
"""

from __future__ import annotations

import math
import time
from pathlib import Path

import pytest

from helpers import is_subsequence
from sitl_harness import ROOT
from x500_companion.config import GpsDeniedConfig, OrbitConfig, SLZConfig
from x500_companion.geometry import CameraPose, ground_to_pixel

pytestmark = pytest.mark.sitl

SITE_WORLD = (14.0, -8.0)
GPS_START_WORLD = (18.0, 10.0)
INSPECTION_TARGET_WORLD = (12.0, 8.0)


def r(value, digits=2):
    return None if value is None else round(float(value), digits)


def run_hazard_abort_landing(rig, record, hazard_offset=None, hazard_size_m=0.9):
    """Safe landing with a hazard injected mid-descent: abort, climb, replan, land.

    Without an offset the obstacle lands on the pad centre, under the
    rangefinder beam. With an offset it sits on the pad edge, where only the
    camera can see it.
    """
    orch = rig.orch
    cfg = SLZConfig()
    rig.takeoff(8.0)
    site = orch.world_to_local(*SITE_WORLD)
    started = orch.submit("safe_land", north=site[0], east=site[1])
    assert started["ok"], started

    rig.wait(lambda: orch.autonomy_state == "DESCEND" and orch.height_m < 3.6, 150.0, "descent below 3.6 m")
    first_pad_world = orch.local_to_world(*orch.slz.pad)
    inject_alt = rig.truth()[2]
    inject_t = time.monotonic()
    if hazard_offset is None:
        injected = orch.submit("inject_hazard")
    else:
        injected = orch.submit(
            "inject_hazard",
            north=first_pad_world[0] + hazard_offset[0],
            east=first_pad_world[1] + hazard_offset[1],
            size_m=hazard_size_m,
        )
    assert injected["ok"], injected
    hazard = (injected["obstacle"]["north"], injected["obstacle"]["east"])

    rig.wait(lambda: orch.autonomy_state == "ABORT_CLIMB" or len(orch.slz.aborts) > 0, 6.0, "hazard abort")
    abort_latency = time.monotonic() - inject_t
    abort_alt = rig.truth()[2]
    track = {"min_alt": abort_alt, "max_alt": abort_alt, "modes": set()}

    def tick():
        alt = rig.truth()[2]
        if orch.autonomy_state in ("ABORT_CLIMB", "REPLAN_OFFSET"):
            track["max_alt"] = max(track["max_alt"], alt)
        if orch.autonomy_state == "ABORT_CLIMB":
            track["min_alt"] = min(track["min_alt"], alt)
        track["modes"].add(rig.state.mode)

    rig.wait(lambda: orch.slz.completed or orch.supervisor in ("HOLD", "FAULT"), 300.0, "touchdown", tick=tick)
    time.sleep(1.0)
    truth_n, truth_e, _ = rig.truth()
    new_pad_world = orch.local_to_world(*orch.slz.pad)
    abort = orch.slz.aborts[0] if orch.slz.aborts else {}
    replan = orch.slz.replans[0] if orch.slz.replans else {}
    metrics = {
        "state_sequence": rig.sequence(),
        "abort_trigger": abort.get("trigger"),
        "hazard_offset_from_pad_centre_m": r(math.hypot(hazard[0] - first_pad_world[0], hazard[1] - first_pad_world[1])),
        "hazard_size_m": injected["obstacle"]["size_n"],
        "abort_latency_s": r(abort_latency, 3),
        "hazard_injected_at_agl_m": r(inject_alt),
        "abort_agl_m": abort.get("abort_agl_m"),
        "descent_overshoot_after_abort_m": r(abort_alt - track["min_alt"]),
        "abort_climb_delta_m": abort.get("climb_delta_m"),
        "abort_climb_delta_truth_m": r(track["max_alt"] - abort_alt),
        "replan_offset_m": replan.get("offset_m"),
        "replan_offset_world_m": r(math.hypot(new_pad_world[0] - first_pad_world[0], new_pad_world[1] - first_pad_world[1])),
        "touchdown_to_new_pad_m": r(math.hypot(truth_n - new_pad_world[0], truth_e - new_pad_world[1])),
        "touchdown_to_hazard_m": r(math.hypot(truth_n - hazard[0], truth_e - hazard[1])),
        "touchdown_nearest_obstacle_m": r(rig.world.nearest_obstacle_distance(truth_n, truth_e)),
        "touchdown_dist_home_m": r(math.hypot(truth_n, truth_e)),
        "hazard_aborts": len(orch.slz.aborts),
        "replans": len(orch.slz.replans),
        "flight_modes_seen": sorted(track["modes"]),
        "setpoints_on_wire": rig.wire.setpoints,
        "companion_mode_requests": rig.wire.mode_requests,
        "disarmed": not rig.state.armed,
    }
    record(metrics)

    assert orch.slz.completed and not rig.state.armed
    assert is_subsequence(
        ["APPROACH", "EVAL_SLZ", "DESCEND", "ABORT_CLIMB", "REPLAN_OFFSET", "EVAL_SLZ", "DESCEND", "TOUCHDOWN", "IDLE"],
        metrics["state_sequence"],
    )
    assert metrics["hazard_aborts"] == 1 and metrics["abort_trigger"] in ("vision", "flatness")
    if hazard_offset is not None:
        assert metrics["abort_trigger"] == "vision"
    assert metrics["abort_latency_s"] <= 1.5
    assert metrics["abort_climb_delta_truth_m"] >= cfg.abort_climb_m - 0.6
    assert cfg.min_replan_offset_m <= metrics["replan_offset_m"] <= cfg.max_replan_offset_m
    assert metrics["touchdown_to_new_pad_m"] <= 1.0
    assert metrics["touchdown_to_hazard_m"] >= 1.5
    assert metrics["touchdown_nearest_obstacle_m"] >= 0.5
    assert metrics["touchdown_dist_home_m"] <= 48.0
    assert set(metrics["flight_modes_seen"]) <= {"GUIDED", "LAND"}
    # The only mode change the companion ever asks for is LAND at the handoff.
    assert 1 <= metrics["companion_mode_requests"] <= 3


def test_1_slz_hazard_abort_offset_touchdown(rig, record):
    """Hazard on the pad centre during the descent."""
    run_hazard_abort_landing(rig, record)


def test_1b_slz_off_beam_hazard_vision_abort(rig, record):
    """Hazard on the pad edge, outside the rangefinder beam: the camera must catch it."""
    run_hazard_abort_landing(rig, record, hazard_offset=(1.0, 0.6), hazard_size_m=0.6)


def test_2_gps_kill_flow_return_visual_home_landing(rig, record):
    """EK3_SRC1 to EK3_SRC2, simulated GPS loss, flow return, visual home landing."""
    orch = rig.orch
    cfg = GpsDeniedConfig()
    rig.takeoff(cfg.cruise_alt_m)
    start = orch.world_to_local(*GPS_START_WORLD)
    rig.fly_to(start[0], start[1], cfg.cruise_alt_m)
    time.sleep(2.0)
    start_truth = rig.truth()
    started = orch.submit("gps_kill")
    assert started["ok"], started

    track = {"alts": [], "gps_ok_in_return": 0, "samples_in_return": 0, "max_var": 0.0, "min_flow_q": 255,
             "flags": set(), "sources": set(), "modes": set(), "fix_types": set()}

    def tick():
        s = rig.state
        state = orch.autonomy_state
        track["sources"].add(s.nav_source)
        track["modes"].add(s.mode)
        if state in ("RETURN", "ACQUIRE_PAD", "CENTER", "DESCEND"):
            track["samples_in_return"] += 1
            track["gps_ok_in_return"] += 1 if s.gps_ok else 0
            track["max_var"] = max(track["max_var"], s.ekf_max_variance)
            track["min_flow_q"] = min(track["min_flow_q"], s.flow_quality)
            track["flags"].add(s.ekf_flags)
            track["fix_types"].add(s.gps_fix_type)
        if state in ("VERIFY_FLOW", "RETURN", "ACQUIRE_PAD", "CENTER"):
            track["alts"].append(rig.truth()[2])

    began = time.monotonic()
    rig.wait(lambda: orch.gps_denied.completed or orch.supervisor in ("HOLD", "FAULT"), 400.0, "GPS-denied touchdown", tick=tick)
    duration = time.monotonic() - began
    time.sleep(1.0)
    truth_n, truth_e, _ = rig.truth()
    result = dict(orch.gps_denied.result)
    src2 = rig.events("SRC2_ACTIVE")
    verified = rig.events("FLOW_NAV_VERIFIED")
    order = [e["kind"] for e in list(orch.recorder.events) if e["kind"] in ("EKF_SOURCE_REQUEST", "SRC2_ACTIVE", "SIM_GPS")]

    # Bring the GPS back and return to source set 1.
    restore = orch.submit("gps_restore")
    restored = False
    if restore["ok"]:
        try:
            rig.wait(lambda: orch.gps_denied.completed and orch.gps_denied.result.get("restored", False), 90.0, "GPS restore")
            restored = True
        except AssertionError:
            restored = False

    metrics = {
        "state_sequence": rig.sequence(),
        "start_dist_home_truth_m": r(math.hypot(start_truth[0], start_truth[1])),
        "src2_ack_latency_s": src2[0]["data"].get("ack_latency_s") if src2 else None,
        "command_order": order[:3],
        "flow_nav_verified": verified[0]["data"] if verified else None,
        "gps_fix_types_during_return": sorted(track["fix_types"]),
        "gps_ok_samples_during_return": track["gps_ok_in_return"],
        "ekf_flags_during_return": sorted("0x%x" % f for f in track["flags"]),
        "peak_ekf_variance_during_return": r(track["max_var"], 3),
        "min_flow_quality_during_return": track["min_flow_q"],
        "return_alt_min_m": r(min(track["alts"])) if track["alts"] else None,
        "return_alt_max_m": r(max(track["alts"])) if track["alts"] else None,
        "visual_home_lock": result.get("visual_lock"),
        "dead_reckoning_drift_at_lock_m": result.get("drift_m"),
        "return_error_truth_m": r(math.hypot(truth_n, truth_e)),
        "return_error_ekf_m": result.get("return_error_ekf_m"),
        "degraded_flow_events": result.get("degraded_events"),
        "kill_to_touchdown_s": r(duration, 1),
        "nav_sources_seen": sorted(track["sources"]),
        "flight_modes_seen": sorted(track["modes"]),
        "gps_restored_to_src1": restored,
        "ekf_source_set_after_restore": rig.state.ekf_source_set,
        "disarmed": not rig.state.armed,
    }
    record(metrics)

    assert orch.supervisor not in ("HOLD", "FAULT"), orch.fault_reason
    assert not rig.state.armed
    assert is_subsequence(
        ["SWITCH_SRC2", "VERIFY_FLOW", "RETURN", "ACQUIRE_PAD", "CENTER", "DESCEND", "TOUCHDOWN", "IDLE"],
        metrics["state_sequence"],
    )
    # The source switch was acknowledged before the simulated GPS was disabled.
    assert metrics["command_order"] == ["EKF_SOURCE_REQUEST", "SRC2_ACTIVE", "SIM_GPS"]
    assert metrics["src2_ack_latency_s"] is not None and metrics["src2_ack_latency_s"] <= 2.0
    assert metrics["flow_nav_verified"]["pos_rel"] is True and metrics["flow_nav_verified"]["pos_abs"] is False
    assert metrics["gps_ok_samples_during_return"] == 0
    assert max(metrics["gps_fix_types_during_return"]) < 3
    assert "OPTFLOW + LIDAR [EK3_SRC2]" in metrics["nav_sources_seen"]
    assert cfg.hold_alt_min_m - 0.3 <= metrics["return_alt_min_m"] and metrics["return_alt_max_m"] <= cfg.hold_alt_max_m + 0.3
    assert metrics["visual_home_lock"] is True
    assert metrics["return_error_truth_m"] <= 1.0
    assert set(metrics["flight_modes_seen"]) <= {"GUIDED", "LAND"}
    assert metrics["gps_restored_to_src1"] and metrics["ekf_source_set_after_restore"] == 1


def test_3_tap_to_inspect_orbit(rig, record):
    """Tap a structure in the camera view, fly a nose-in orbit, save 8 tagged frames."""
    orch = rig.orch
    cfg = OrbitConfig()
    rig.takeoff(8.0)
    start = orch.world_to_local(8.0, 4.0)
    rig.fly_to(start[0], start[1], 8.0)
    time.sleep(2.0)

    # The operator taps the inspection structure where it appears in the video.
    s = rig.state
    truth_n, truth_e, _ = rig.truth()
    pose = CameraPose(truth_n, truth_e, orch.height_m, s.roll, s.pitch, s.yaw)
    pixel = ground_to_pixel(orch.intrinsics, pose, *INSPECTION_TARGET_WORLD)
    assert pixel is not None
    u = pixel[0] / (orch.intrinsics.width - 1)
    v = pixel[1] / (orch.intrinsics.height - 1)
    assert 0.0 < u < 1.0 and 0.0 < v < 1.0, "inspection target is not in view"
    started = orch.submit("orbit", u=round(u, 4), v=round(v, 4))
    assert started["ok"], started
    target_world = orch.local_to_world(*started["target"])
    tap_error = math.hypot(target_world[0] - INSPECTION_TARGET_WORLD[0], target_world[1] - INSPECTION_TARGET_WORLD[1])

    track = {"radii": [], "alts": [], "speeds": [], "modes": set()}

    def tick():
        track["modes"].add(rig.state.mode)
        if orch.autonomy_state == "ORBIT":
            n, e, alt = rig.truth()
            track["radii"].append(math.hypot(n - target_world[0], e - target_world[1]))
            track["alts"].append(alt)
            track["speeds"].append(rig.state.ground_speed_ms)

    rig.wait(lambda: orch.orbit.completed or orch.supervisor in ("HOLD", "FAULT"), 300.0, "orbit complete", tick=tick)
    time.sleep(2.0)
    result = dict(orch.orbit.result)
    frames = list(orch.orbit.frames)
    session_dir = Path(orch.orbit.session_dir)
    files = sorted(p.name for p in session_dir.glob("orbit_*.png"))
    radii = track["radii"] or [0.0]
    hover_speed = rig.state.ground_speed_ms
    sent_at_hover = rig.wire.setpoints
    time.sleep(2.0)
    metrics = {
        "state_sequence": rig.sequence(),
        "tap_uv": [round(u, 3), round(v, 3)],
        "tap_target_error_m": r(tap_error),
        "radius_cmd_m": result.get("radius_cmd_m"),
        "radius_mean_truth_m": r(sum(radii) / len(radii)),
        "radius_min_truth_m": r(min(radii)),
        "radius_max_truth_m": r(max(radii)),
        "radius_max_error_truth_m": r(max(abs(x - cfg.radius_m) for x in radii)),
        "radius_mean_ekf_m": result.get("radius_mean_m"),
        "alt_cmd_m": result.get("alt_cmd_m"),
        "alt_mean_truth_m": r(sum(track["alts"]) / max(len(track["alts"]), 1)),
        "orbit_speed_mean_ms": r(sum(track["speeds"]) / max(len(track["speeds"]), 1)),
        "orbit_duration_s": result.get("orbit_duration_s"),
        "progress_deg": r(orch.orbit.progress_deg, 1),
        "frames_captured": len(frames),
        "frame_files_on_disk": len(files),
        "frame_azimuths_deg": [f["azimuth_deg"] for f in frames],
        "frame_progress_deg": [f["progress_deg"] for f in frames],
        "frames_with_target_in_view": sum(1 for f in frames if f["target_in_view"]),
        "metadata_json": (session_dir / "orbit_metadata.json").exists(),
        "exit_hover_speed_ms": r(hover_speed),
        "setpoints_after_exit_hover": rig.wire.setpoints - sent_at_hover,
        "flight_modes_seen": sorted(track["modes"]),
        "armed_in_guided_after_exit": rig.state.armed and rig.state.mode == "GUIDED",
    }
    record(metrics)
    rig.land_and_disarm()

    assert orch.orbit.completed
    assert metrics["state_sequence"] == ["TRANSIT", "ORBIT", "EXIT_HOVER", "IDLE"]
    assert metrics["tap_target_error_m"] <= 0.75
    assert metrics["frames_captured"] == 8 and metrics["frame_files_on_disk"] == 8 and metrics["metadata_json"]
    for index, progress in enumerate(metrics["frame_progress_deg"]):
        assert abs(progress - 45.0 * index) <= 8.0, metrics["frame_progress_deg"]
    assert metrics["frames_with_target_in_view"] == 8
    assert metrics["progress_deg"] >= 360.0
    assert abs(metrics["radius_mean_truth_m"] - cfg.radius_m) <= 0.5
    assert metrics["radius_max_error_truth_m"] <= 1.2
    assert abs(metrics["alt_mean_truth_m"] - metrics["alt_cmd_m"]) <= 0.5
    assert metrics["exit_hover_speed_ms"] <= 0.5 and metrics["armed_in_guided_after_exit"]
    assert metrics["setpoints_after_exit_hover"] == 0
    assert metrics["flight_modes_seen"] == ["GUIDED"]


def test_4_rc_mode_switch_override_yield(rig, record):
    """The pilot flips the flight mode switch mid-manoeuvre. The companion goes silent."""
    orch = rig.orch
    pilot = rig.pilot
    # Establish the RC link with the mode switch in the AltHold position, then
    # let the ground station select GUIDED, as on the real vehicle.
    pilot.rc_override(ch1=1500, ch2=1500, ch3=1000, ch4=1500, ch6=1500, ch10=1100)
    time.sleep(3.0)
    rig.takeoff(6.0)
    pilot.rc_override(ch3=1500)
    time.sleep(2.0)
    assert rig.state.mode == "GUIDED"

    assert orch.submit("orbit")["ok"]
    rig.wait(lambda: orch.autonomy_state == "ORBIT" and orch.orbit.progress_deg > 60.0, 150.0, "orbit under way")
    sent_before = rig.wire.setpoints
    mode_requests_before = rig.wire.mode_requests
    assert sent_before > 50

    # Pilot override: channel 6 to the Loiter position.
    flip_t = time.monotonic()
    pilot.rc_override(ch6=1900)
    rig.wait(lambda: rig.state.mode != "GUIDED", 5.0, "autopilot mode change")
    mode_seen_t = time.monotonic()
    rig.wait(lambda: orch.autonomy_state == "YIELDED_TO_PILOT", 5.0, "companion yield")
    yield_t = time.monotonic()
    sent_at_yield = rig.wire.setpoints
    last_setpoint_after_flip = rig.wire.last_setpoint_t - flip_t
    override = rig.events("PILOT_OVERRIDE")

    # Ten seconds of pilot control: nothing may go out.
    time.sleep(10.0)
    quiet_setpoints = rig.wire.setpoints - sent_at_yield
    quiet_mode_requests = rig.wire.mode_requests - mode_requests_before
    mode_while_yielded = rig.state.mode
    refused = orch.submit("safe_land")

    # The pilot hands back GUIDED on channel 10. The latch must hold.
    pilot.rc_override(ch10=1900)
    rig.wait(lambda: rig.state.mode == "GUIDED", 5.0, "GUIDED on channel 10")
    time.sleep(3.0)
    latched_state = orch.autonomy_state
    latched_setpoints = rig.wire.setpoints - sent_at_yield
    refused_in_guided = orch.submit("orbit")

    # Explicit re-engage, then a command works again.
    engaged = orch.submit("engage")
    hold = orch.submit("hold")
    time.sleep(1.5)
    resumed_setpoints = rig.wire.setpoints - sent_at_yield

    metrics = {
        "pilot_mode": mode_while_yielded,
        "flip_to_autopilot_mode_change_s": r(mode_seen_t - flip_t, 3),
        "flip_to_companion_yield_s": r(yield_t - flip_t, 3),
        "mode_change_seen_to_yield_s": r(yield_t - mode_seen_t, 3),
        "last_setpoint_after_flip_s": r(last_setpoint_after_flip, 3),
        "last_setpoint_age_at_yield_s": override[0]["data"].get("last_setpoint_age_s") if override else None,
        "setpoints_before_override": sent_before,
        "setpoints_in_10s_after_yield": quiet_setpoints,
        "mode_requests_after_yield": quiet_mode_requests,
        "command_refused_while_yielded": refused,
        "state_after_pilot_returned_to_guided": latched_state,
        "setpoints_while_latched_in_guided": latched_setpoints,
        "command_refused_while_latched": refused_in_guided,
        "engage_result": engaged,
        "setpoints_after_engage_and_hold": resumed_setpoints,
        "manual_override_count": orch.summary()["safety"]["manual_override_count"],
        "state_sequence": rig.sequence(),
    }
    record(metrics)
    pilot.rc_override(ch10=1100)
    rig.land_and_disarm()

    assert metrics["pilot_mode"] == "LOITER"
    assert metrics["flip_to_companion_yield_s"] <= 1.0
    assert metrics["mode_change_seen_to_yield_s"] <= 0.25
    # A setpoint already in flight when the switch moved is allowed. Nothing after the yield is.
    assert metrics["last_setpoint_after_flip_s"] <= metrics["flip_to_companion_yield_s"]
    assert metrics["setpoints_in_10s_after_yield"] == 0
    assert metrics["mode_requests_after_yield"] == 0
    assert metrics["command_refused_while_yielded"]["ok"] is False
    assert metrics["state_after_pilot_returned_to_guided"] == "YIELDED_TO_PILOT"
    assert metrics["setpoints_while_latched_in_guided"] == 0
    assert metrics["command_refused_while_latched"]["ok"] is False
    assert metrics["engage_result"]["ok"] is True and hold["ok"] is True
    assert metrics["setpoints_after_engage_and_hold"] > 0
    assert metrics["manual_override_count"] == 1


def test_5_autonomy_parameter_names_exist_in_arducopter(rig, record):
    """Every name in the hardware parameter overlay is a real ArduCopter parameter."""
    path = ROOT / "params" / "x500_autonomy_ek3_src2.param"
    wanted: dict[str, float] = {}
    for line in path.read_text(encoding="ascii").splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        name, value = line.split(",")
        wanted[name] = float(value)
    pilot = rig.pilot
    deadline = time.monotonic() + 40.0
    while time.monotonic() < deadline and len(set(wanted) - set(pilot.params)) > 0:
        for name in sorted(set(wanted) - set(pilot.params)):
            pilot.param_read(name)
            time.sleep(0.03)
        time.sleep(1.0)
    missing = sorted(set(wanted) - set(pilot.params))
    # The SITL parameter file mirrors these values, so they must match in the running EKF.
    mirrored = [n for n in wanted if n.startswith(("EK3_SRC", "FENCE_RADIUS", "FENCE_ALT_MAX", "BATT_LOW_VOLT",
                                                   "BATT_CRT_VOLT", "RC9_OPTION", "RC10_OPTION", "GUID_TIMEOUT"))]
    mismatched = {n: [wanted[n], pilot.params.get(n)] for n in mirrored if n in pilot.params and abs(pilot.params[n] - wanted[n]) > 1e-6}
    metrics = {
        "names_in_file": len(wanted),
        "names_found_in_sitl": len(wanted) - len(missing),
        "names_missing_in_sitl": missing,
        "mirrored_values_checked": len(mirrored),
        "mirrored_values_mismatched": mismatched,
    }
    record(metrics)
    # MAV4_OPTIONS belongs to the fourth MAVLink port. That group only exists once
    # SERIAL4_PROTOCOL is MAVLink and the autopilot has rebooted, which is not the
    # case in this SITL configuration (SERIAL4 is the second simulated GPS).
    assert set(missing) <= {"MAV4_OPTIONS"}, missing
    assert mismatched == {}
