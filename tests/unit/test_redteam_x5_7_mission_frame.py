"""An altitude that is not relative to home is not validated as if it were (X5-7)."""

from __future__ import annotations

from dataclasses import replace

import pytest

from x500_companion.mission import HomePoint, MissionItem, from_wire, item_to_wire, to_wire, validate_mission

HOME = HomePoint(-35.363261, 149.165230, 584.0)
ITEMS = [MissionItem("TAKEOFF", alt_m=10.0), MissionItem("WAYPOINT", lat=-35.3632, lon=149.1652, alt_m=10.0), MissionItem("RTL")]


def test_relative_items_round_trip():
    _, items = from_wire(to_wire(ITEMS, HOME))
    assert [i.command for i in items] == ["TAKEOFF", "WAYPOINT", "RTL"]
    assert validate_mission(items, HOME).ok


@pytest.mark.parametrize("frame", [0, 5, 10, 11])
def test_absolute_and_terrain_altitudes_are_refused(frame):
    wire = to_wire(ITEMS, HOME)
    wire[2] = replace(wire[2], frame=frame)
    _, items = from_wire(wire)
    result = validate_mission(items, HOME)
    assert not result.ok and result.violating_seqs == [2]
    # The item itself is not rewritten.
    assert item_to_wire(items[1], 2) == wire[2]
