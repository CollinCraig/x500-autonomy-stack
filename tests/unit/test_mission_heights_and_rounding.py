"""Regression tests for mission heights and limits: altitudes above sea level and wire rounding.

An item stored above sea level has the height above the home that is given, not
above the one it was read with. The rounding of the wire format is allowed for
values that were read back, never for a plan.
"""

from dataclasses import replace

import pytest

from gcs_helpers import box_mission, fast_stack, ground_ready, latlon
from x500_companion.config import SafetyConfig
from x500_companion.mission import (
    FRAME_GLOBAL,
    FRAME_GLOBAL_RELATIVE_ALT,
    HomePoint,
    MissionItem,
    WireItem,
    fence_limit_m,
    from_wire,
    item_from_wire,
    mission_from_wpl,
    mission_metrics,
    mission_to_wpl,
    to_wire,
    validate_mission,
    with_home_altitude,
)
from x500_companion.sim.loopback import mavlink2

HOME = HomePoint(-35.363261, 149.165230, 584.0)


@pytest.fixture()
def stack(tmp_path):
    sim_stack = fast_stack(tmp_path / "session")
    yield sim_stack
    sim_stack.orch.recorder.close()


# Heights from the home that is given -----------------------------------


def amsl_items(z=604.0):
    wire = [
        WireItem(seq=1, frame=FRAME_GLOBAL, command=mavlink2.MAV_CMD_NAV_TAKEOFF, z=z),
        WireItem(seq=2, frame=FRAME_GLOBAL, command=mavlink2.MAV_CMD_NAV_WAYPOINT, x=-353632000, y=1491653000, z=z),
        WireItem(seq=3, frame=FRAME_GLOBAL_RELATIVE_ALT, command=mavlink2.MAV_CMD_NAV_RETURN_TO_LAUNCH),
    ]
    return [item_from_wire(entry, HOME.alt_m) for entry in wire]


def test_an_altitude_above_sea_level_is_converted_for_the_home_that_is_given():
    items = amsl_items()
    moved = replace(HOME, alt_m=569.0)
    assert [item.alt_m for item in items[:2]] == [20.0, 20.0]
    assert [(entry.frame, entry.z) for entry in to_wire(items, moved)[1:3]] == [(FRAME_GLOBAL_RELATIVE_ALT, 35.0)] * 2
    assert "\t35.00\t" in mission_to_wpl(items, moved)
    assert validate_mission(items, HOME).ok
    refused = validate_mission(items, moved)
    assert [(e["seq"], e["code"], e["alt_m"]) for e in refused.errors] == [
        (1, "ALTITUDE_CEILING", 35.0),
        (2, "ALTITUDE_CEILING", 35.0),
    ]
    metrics = mission_metrics(items, moved)
    assert metrics["max_alt_m"] == 35.0 and metrics["climb_m"] == 35.0 and not metrics["valid"]


# Wire rounding ---------------------------------------------------------


def codes(items):
    return [entry["code"] for entry in validate_mission(items, HOME).errors]


@pytest.mark.parametrize("item, code", [
    (MissionItem("TAKEOFF", alt_m=30.0005), "ALTITUDE_CEILING"),
    (MissionItem("TAKEOFF", alt_m=0.7995), "ALTITUDE_FLOOR"),
    (MissionItem("DO_CHANGE_SPEED", speed_ms=SafetyConfig().max_horizontal_speed_ms + 0.0005), "SPEED_LIMIT"),
])
def test_only_a_value_from_the_wire_gets_the_wire_rounding(item, code):
    assert codes([item]) == [code]
    _, back = from_wire(to_wire([item], HOME))
    assert codes(back) == [] and codes(with_home_altitude(back, HOME.alt_m)) == []


def test_only_a_position_from_the_wire_gets_the_wire_rounding(stack):
    ground_ready(stack)
    home = stack.orch._home_point()
    limit = fence_limit_m(SafetyConfig())
    for north, ok in ((limit - 0.001, True), (limit + 0.005, False)):
        lat, lon = latlon(stack, north, 0.0)
        items = [MissionItem("WAYPOINT", lat=lat, lon=lon, alt_m=8.0)]
        assert validate_mission(items, home).ok is ok
        assert validate_mission(from_wire(to_wire(items, home))[1], home).ok


@pytest.mark.parametrize("alt_m", [30.0005, 0.7995])
def test_an_upload_just_outside_a_limit_is_refused(stack, alt_m):
    ground_ready(stack)
    result = stack.orch.mission_upload(box_mission(stack, alt_m=alt_m))
    assert not result["ok"] and result["code"] == "VALIDATION" and stack.orch.vehicle_mission is None


def test_a_file_is_an_operator_input():
    row = "1\t0\t%d\t22\t0\t0\t0\t0\t0\t0\t%s\t1"
    head = "QGC WPL 110\n0\t1\t0\t16\t0\t0\t0\t0\t-35.3632610\t149.1652300\t584\t1\n"
    for frame, alt in ((FRAME_GLOBAL_RELATIVE_ALT, "30.0005"), (FRAME_GLOBAL, "614.0005")):
        _, items = mission_from_wpl(head + row % (frame, alt))
        assert codes(items) == ["ALTITUDE_CEILING"]
