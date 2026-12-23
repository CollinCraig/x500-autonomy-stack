"""Where the configured sensor age limit, the fixed ones and the home checks meet."""

from __future__ import annotations

import pytest

from gcs_helpers import box_mission, fast_stack, ground_ready, latlon
from helpers import make_state
from x500_companion.battery_profiles import get_profile
from x500_companion.config import SafetyConfig
from x500_companion.mission import FRAME_GLOBAL, FRAME_GLOBAL_RELATIVE_ALT, WireItem, item_from_wire, item_to_wire
from x500_companion.preflight import preflight_report


@pytest.mark.parametrize(
    "age_s, configured_s, fresh",
    [(0.9, 1.5, True), (1.1, 1.5, False), (0.6, 0.5, False), (1.1, 10.0, False)],
)
def test_the_shorter_sensor_limit_counts_in_flight(age_s, configured_s, fresh):
    state = make_state(100.0 - age_s, flow_t=100.0 - age_s, attitude_t=100.0)
    state.age_sensors(100.0, configured_s)
    assert state.range_fresh(100.0) is fresh and state.flow_fresh(100.0) is fresh


def test_preflight_sees_a_silent_rangefinder_when_flow_never_reported():
    state = make_state(100.0, range_t=90.0, flow_t=-1.0)
    report = preflight_report(state, 100.0, SafetyConfig(), get_profile(None))
    item = next(entry for entry in report["items"] if entry["id"] == "mtf01p")
    assert item["status"] == "bad" and item["detail"] == "range reports stopped, no report for 10.0 s"


def test_a_goto_and_a_mission_wait_for_the_ekf_origin(tmp_path):
    stack = fast_stack(tmp_path / "session")
    ground_ready(stack)
    orch = stack.orch
    assert orch.mission_upload(box_mission(stack, alt_m=5.0))["verified"]
    lat, lon = latlon(stack, 5.0, 0.0)
    assert orch.command("arm")["ok"]
    stack.run(0.5)
    orch.state.origin_known = False
    for name, params in (("goto", {"lat": lat, "lon": lon, "alt_m": 5.0}), ("mission_start", {})):
        refused = orch.command(name, **params)
        assert not refused["ok"] and "HOME_UNKNOWN" in refused["message"]
    orch.state.origin_known = True
    assert orch.command("mission_start")["ok"]
    orch.recorder.close()


def test_an_altitude_above_sea_level_is_rewritten_only_for_a_known_home():
    wire = WireItem(seq=1, frame=FRAME_GLOBAL, command=16, x=-353632000, y=1491652000, z=594.0)
    item = item_from_wire(wire, 584.0)
    assert item.alt_m == 10.0
    assert item_to_wire(item, 1) == wire
    relative = item_to_wire(item, 1, 584.0)
    assert (relative.frame, relative.z) == (FRAME_GLOBAL_RELATIVE_ALT, 10.0)
