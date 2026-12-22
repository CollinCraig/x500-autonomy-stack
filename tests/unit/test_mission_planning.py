"""Mission items, validation, metrics, QGC WPL 110 files and the survey grid."""

import math
from dataclasses import replace

import pytest

from x500_companion.battery_profiles import AULINE_LIION, PROFILE_LIION, PROFILE_LIPO, ZEEE_LIPO
from x500_companion.config import SafetyConfig
from x500_companion.geometry import latlon_from_ne, ne_from_latlon
from x500_companion.mission import (
    COMMAND_IDS,
    FRAME_GLOBAL,
    FRAME_GLOBAL_RELATIVE_ALT,
    MAX_MISSION_ITEMS,
    SUPPORTED_COMMANDS,
    WPL_HEADER,
    HomePoint,
    MissionItem,
    SurveyError,
    WireItem,
    WplError,
    default_test_box,
    distance_from_home_m,
    fence_limit_m,
    from_wire,
    home_wire_item,
    item_from_wire,
    item_to_wire,
    items_match,
    mission_from_wpl,
    mission_metrics,
    mission_to_wpl,
    parse_wpl,
    point_in_polygon,
    polygon_area_m2,
    serialize_wpl,
    survey_grid,
    survey_mission,
    to_wire,
    validate_mission,
)

HOME = HomePoint(-35.363261, 149.165230, 584.0)


def at(north: float, east: float) -> tuple[float, float]:
    """Latitude and longitude of a point north and east of home, in metres."""
    return latlon_from_ne(north, east, HOME.lat, HOME.lon)


def waypoint(north: float, east: float, alt_m: float = 10.0, **fields) -> MissionItem:
    lat, lon = at(north, east)
    return MissionItem("WAYPOINT", lat=lat, lon=lon, alt_m=alt_m, **fields)


def codes(validation) -> list[tuple[int, str]]:
    return [(entry["seq"], entry["code"]) for entry in validation.errors]


def square_mission() -> list[MissionItem]:
    return [
        MissionItem("TAKEOFF", alt_m=10.0),
        waypoint(20.0, 0.0),
        waypoint(20.0, 20.0),
        waypoint(0.0, 20.0),
        MissionItem("RTL"),
    ]


# Items and the wire form ---------------------------------------------------

ALL_COMMANDS = [
    MissionItem("TAKEOFF", alt_m=12.5),
    MissionItem("WAYPOINT", lat=-35.3631234, lon=149.1654321, alt_m=15.25, hold_s=3.5),
    MissionItem("LOITER_TURNS", lat=-35.3631234, lon=149.1654321, alt_m=14.0, turns=2.5, radius_m=6.0),
    MissionItem("LOITER_TIME", lat=-35.3631234, lon=149.1654321, alt_m=14.0, time_s=12.0),
    MissionItem("ROI", lat=-35.3633333, lon=149.1651111, alt_m=1.5),
    MissionItem("DO_CHANGE_SPEED", speed_ms=2.25),
    MissionItem("RTL"),
    MissionItem("LAND", lat=-35.3632222, lon=149.1652222),
    MissionItem("LAND"),
]


def test_supported_commands_cover_the_planner():
    assert set(SUPPORTED_COMMANDS) == {
        "TAKEOFF", "WAYPOINT", "LOITER_TURNS", "LOITER_TIME", "ROI", "DO_CHANGE_SPEED", "RTL", "LAND"
    }
    assert COMMAND_IDS == {
        "TAKEOFF": 22, "WAYPOINT": 16, "LOITER_TURNS": 18, "LOITER_TIME": 19,
        "ROI": 195, "DO_CHANGE_SPEED": 178, "RTL": 20, "LAND": 21,
    }


@pytest.mark.parametrize("item", ALL_COMMANDS, ids=lambda item: "%s-%s" % (item.command, "loc" if item.lat else "noloc"))
def test_every_command_survives_the_wire_round_trip(item):
    wire = item_to_wire(item, 7)
    assert wire.seq == 7 and wire.command == COMMAND_IDS[item.command]
    assert wire.frame == FRAME_GLOBAL_RELATIVE_ALT and wire.autocontinue == 1 and wire.current == 0
    back = item_from_wire(wire)
    assert back.command == item.command and back.raw is None
    assert items_match([item], [back]) == []
    assert (back.lat, back.lon) == pytest.approx((item.lat, item.lon), abs=5e-8)
    assert (back.alt_m, back.hold_s, back.radius_m, back.turns, back.time_s, back.speed_ms) == pytest.approx(
        (item.alt_m, item.hold_s, item.radius_m, item.turns, item.time_s, item.speed_ms)
    )


def test_wire_fields_follow_the_mavlink_command_definitions():
    takeoff, wp, turns, timed, roi, speed, rtl, land, land_here = [item_to_wire(item, 1) for item in ALL_COMMANDS]
    assert (takeoff.x, takeoff.y, takeoff.z) == (0, 0, 12.5)
    assert (wp.param1, wp.x, wp.y, wp.z) == (3.5, -353631234, 1491654321, 15.25)
    assert (turns.param1, turns.param3, turns.z) == (2.5, 6.0, 14.0)
    assert (timed.param1, timed.z) == (12.0, 14.0)
    assert (roi.command, roi.x, roi.z) == (195, -353633333, 1.5)
    # param1 1 selects ground speed, param2 is the speed.
    assert (speed.param1, speed.param2, speed.x, speed.y) == (1.0, 2.25, 0, 0)
    assert (rtl.x, rtl.y, rtl.z, rtl.param1) == (0, 0, 0.0, 0.0)
    assert (land.x, land.y, land.z) == (-353632222, 1491652222, 0.0)
    assert (land_here.x, land_here.y) == (0, 0)


def test_legacy_roi_command_decodes_as_roi():
    legacy = WireItem(seq=3, frame=3, command=201, x=-353630000, y=1491650000, z=2.0)
    item = item_from_wire(legacy)
    assert item.command == "ROI" and item.alt_m == 2.0
    assert (item.lat, item.lon) == pytest.approx((-35.363, 149.165))
    # It is written back with the current command id.
    assert item_to_wire(item, 3).command == 195


def test_unknown_commands_pass_through_unchanged():
    jump = WireItem(seq=4, frame=2, command=177, current=1, param1=2.0, param2=3.0, x=5, y=6, z=7.0)
    item = item_from_wire(jump)
    assert item.command == "CMD_177" and item.raw == jump
    again = item_to_wire(item, 9)
    assert again == replace(jump, seq=9, current=0)
    with pytest.raises(ValueError, match="unsupported mission command"):
        item_to_wire(MissionItem("CMD_177"), 1)
    with pytest.raises(ValueError):
        item_to_wire(MissionItem("FLY_SOMEWHERE"), 1)


def test_absolute_altitudes_become_heights_above_home():
    wire = [
        home_wire_item(HOME),
        WireItem(seq=1, frame=0, command=22, z=HOME.alt_m + 10.0),
        WireItem(seq=2, frame=5, command=16, x=-353632000, y=1491652000, z=HOME.alt_m + 12.5),
        WireItem(seq=3, frame=0, command=195, x=-353632000, y=1491652000, z=HOME.alt_m),
        WireItem(seq=4, frame=0, command=20, z=0.0),
    ]
    _, items = from_wire(wire)
    assert [item.command for item in items] == ["TAKEOFF", "WAYPOINT", "ROI", "RTL"]
    assert [item.alt_m for item in items] == pytest.approx([10.0, 12.5, 0.0, 0.0])
    assert validate_mission(items, HOME).ok
    # A few metres above sea level is far below a home at 584 m, not a low hover.
    _, low = from_wire([home_wire_item(HOME), WireItem(seq=1, frame=0, command=22, z=10.0)])
    assert codes(validate_mission(low, HOME)) == [(1, "ALTITUDE_FLOOR")]


@pytest.mark.parametrize("frame", [10, 11, 1, 2])
def test_an_altitude_in_a_terrain_or_unknown_frame_is_refused_not_reinterpreted(frame):
    wire = WireItem(seq=1, frame=frame, command=16, x=-353632000, y=1491652000, z=10.0)
    _, items = from_wire([home_wire_item(HOME), wire])
    assert items[0].command == "CMD_16" and items[0].raw == wire
    result = validate_mission(items, HOME)
    assert codes(result) == [(1, "UNSUPPORTED_FRAME")] and "altitude frame %d" % frame in result.errors[0]["message"]


def test_full_wire_mission_has_home_at_sequence_zero():
    wire = to_wire(ALL_COMMANDS, HOME)
    assert [entry.seq for entry in wire] == list(range(len(ALL_COMMANDS) + 1))
    first = wire[0]
    assert first == home_wire_item(HOME)
    assert (first.frame, first.command, first.x, first.y, first.z) == (FRAME_GLOBAL, 16, -353632610, 1491652300, 584.0)
    home, items = from_wire(wire)
    assert home.to_dict() == {"lat": -35.363261, "lon": 149.16523, "alt_m": 584.0}
    assert items_match(ALL_COMMANDS, items) == []
    assert from_wire([]) == (None, [])
    assert from_wire(wire[:1]) == (home, [])


def test_wire_item_from_int_and_legacy_messages():
    from x500_companion.sim.loopback import mavlink2 as m

    as_int = m.MAVLink_mission_item_int_message(1, 1, 5, 3, 16, 1, 1, 1.5, 0.0, 0.0, 0.0, -353631234, 1491654321, 12.0, 0)
    item = WireItem.from_message(as_int)
    assert (item.seq, item.frame, item.command, item.current, item.x, item.y, item.z) == (5, 3, 16, 1, -353631234, 1491654321, 12.0)
    assert (item.lat, item.lon) == pytest.approx((-35.3631234, 149.1654321))
    legacy = m.MAVLink_mission_item_message(1, 1, 5, 3, 16, 0, 1, 1.5, 0.0, 0.0, 0.0, -35.3631234, 149.1654321, 12.0, 0)
    converted = WireItem.from_message(legacy)
    assert (converted.x, converted.y) == (-353631234, 1491654321) and converted.param1 == 1.5
    assert item.to_dict()["command"] == 16 and set(item.to_dict()) == set(WireItem.__dataclass_fields__)


def test_mission_item_dict_form():
    item = MissionItem.from_dict({"command": "waypoint", "lat": -35.36, "lon": 149.16, "alt_m": 9, "hold_s": None, "seq": 4})
    assert item == MissionItem("WAYPOINT", lat=-35.36, lon=149.16, alt_m=9.0)
    data = item.to_dict(3)
    assert list(data)[0] == "seq" and data["seq"] == 3 and data["command"] == "WAYPOINT"
    assert set(item.to_dict()) == {"command", "lat", "lon", "alt_m", "hold_s", "radius_m", "turns", "time_s", "speed_ms"}
    assert MissionItem.from_dict(item.to_dict(1)) == item
    for bad in ({}, {"command": ""}, {"command": "WAYPOINT", "lat": "x"}, {"command": "WAYPOINT", "alt_m": True}, [1, 2]):
        with pytest.raises(ValueError):
            MissionItem.from_dict(bad)


def test_has_location():
    assert MissionItem("WAYPOINT").has_location and MissionItem("ROI").has_location
    assert not MissionItem("TAKEOFF", alt_m=5.0).has_location and not MissionItem("RTL").has_location
    assert not MissionItem("LAND").has_location and MissionItem("LAND", lat=1.0, lon=2.0).has_location


def test_items_match_reports_each_kind_of_difference():
    base = square_mission()
    assert items_match(base, list(base)) == []
    assert items_match(base, base[:-1]) == ["item count 5 != 4"]
    moved = list(base)
    moved[1] = replace(base[1], lat=base[1].lat + 2e-7)
    assert len(items_match(base, moved)) == 1 and "item 2: position" in items_match(base, moved)[0]
    # Half the wire resolution is not a difference.
    close = list(base)
    close[1] = replace(base[1], lat=round(base[1].lat, 7) + 3e-8)
    exact = list(base)
    exact[1] = replace(base[1], lat=round(base[1].lat, 7))
    assert items_match(exact, close) == []
    higher = list(base)
    higher[2] = replace(base[2], alt_m=10.02)
    assert items_match(base, higher) == ["item 3: altitude 10.00 != 10.02"]
    held = list(base)
    held[3] = replace(base[3], hold_s=1.0)
    assert items_match(base, held) == ["item 4: hold_s 0.000 != 1.000"]
    swapped = list(base)
    swapped[4] = MissionItem("LAND")
    assert items_match(base, swapped) == ["item 5: command RTL != LAND"]


# Validation ----------------------------------------------------------------


def test_a_sound_mission_passes_with_no_errors_or_warnings():
    result = validate_mission(square_mission(), HOME)
    assert result.ok and result.errors == [] and result.warnings == []
    assert result.to_dict() == {"ok": True, "errors": [], "warnings": [], "violating_seqs": []}


def test_fence_limit_is_the_radius_less_the_margin():
    assert fence_limit_m(SafetyConfig()) == 48.0
    assert fence_limit_m(SafetyConfig(geofence_radius_m=30.0, geofence_margin_m=5.0)) == 25.0
    assert fence_limit_m(SafetyConfig(geofence_radius_m=1.0, geofence_margin_m=5.0)) == 0.0
    lat, lon = at(30.0, 40.0)
    assert distance_from_home_m(lat, lon, HOME) == pytest.approx(50.0, abs=0.01)


@pytest.mark.parametrize("north,east", [(47.95, 0.0), (0.0, -47.95), (33.9, 33.9), (-20.0, 10.0)])
def test_points_just_inside_the_usable_fence_pass(north, east):
    mission = [MissionItem("TAKEOFF", alt_m=10.0), waypoint(north, east), MissionItem("RTL")]
    assert validate_mission(mission, HOME).ok


@pytest.mark.parametrize("north,east", [(48.05, 0.0), (0.0, -48.05), (34.0, 34.0), (49.5, 0.0), (300.0, 0.0)])
def test_points_outside_the_usable_fence_are_rejected(north, east):
    mission = [MissionItem("TAKEOFF", alt_m=10.0), waypoint(north, east), MissionItem("RTL")]
    result = validate_mission(mission, HOME)
    assert not result.ok and codes(result) == [(2, "GEOFENCE")]
    entry = result.errors[0]
    assert entry["limit_m"] == 48.0 and entry["distance_m"] == pytest.approx(math.hypot(north, east), abs=0.05)
    assert "item 2 (WAYPOINT)" in entry["message"] and "50 m geofence" in entry["message"]
    assert result.violating_seqs == [2]


def test_geofence_uses_the_configured_radius():
    small = SafetyConfig(geofence_radius_m=30.0, geofence_margin_m=2.0)
    mission = [MissionItem("TAKEOFF", alt_m=10.0), waypoint(29.0, 0.0), MissionItem("RTL")]
    assert validate_mission(mission, HOME).ok
    result = validate_mission(mission, HOME, small)
    assert codes(result) == [(2, "GEOFENCE")] and result.errors[0]["limit_m"] == 28.0


def test_geofence_counts_the_loiter_radius_and_land_points_but_not_roi():
    lat, lon = at(40.0, 0.0)
    circle = MissionItem("LOITER_TURNS", lat=lat, lon=lon, alt_m=10.0, turns=1.0, radius_m=10.0)
    assert codes(validate_mission([MissionItem("TAKEOFF", alt_m=10.0), circle, MissionItem("RTL")], HOME)) == [(2, "GEOFENCE")]
    tight = replace(circle, radius_m=7.5)
    assert validate_mission([MissionItem("TAKEOFF", alt_m=10.0), tight, MissionItem("RTL")], HOME).ok
    # Radius 0 is not a point: the autopilot flies its default 10 m circle.
    default = replace(circle, radius_m=0.0)
    assert codes(validate_mission([MissionItem("TAKEOFF", alt_m=10.0), default, MissionItem("RTL")], HOME)) == [(2, "GEOFENCE")]
    far = at(80.0, 0.0)
    land_far = MissionItem("LAND", lat=far[0], lon=far[1])
    assert codes(validate_mission([MissionItem("TAKEOFF", alt_m=10.0), land_far], HOME)) == [(2, "GEOFENCE")]
    assert validate_mission([MissionItem("TAKEOFF", alt_m=10.0), MissionItem("LAND")], HOME).ok
    # The camera may look at a point outside the fence: the vehicle does not fly there.
    roi = MissionItem("ROI", lat=far[0], lon=far[1], alt_m=0.0)
    assert validate_mission([MissionItem("TAKEOFF", alt_m=10.0), roi, waypoint(10.0, 0.0), MissionItem("RTL")], HOME).ok
    timed = MissionItem("LOITER_TIME", lat=far[0], lon=far[1], alt_m=10.0, time_s=5.0)
    assert codes(validate_mission([MissionItem("TAKEOFF", alt_m=10.0), timed, MissionItem("RTL")], HOME)) == [(2, "GEOFENCE")]


@pytest.mark.parametrize(
    "alt_m,code",
    [(30.0, None), (0.8, None), (15.0, None), (30.1, "ALTITUDE_CEILING"), (120.0, "ALTITUDE_CEILING"), (0.7, "ALTITUDE_FLOOR"), (0.0, "ALTITUDE_FLOOR"), (-5.0, "ALTITUDE_FLOOR")],
)
def test_altitude_ceiling_and_floor(alt_m, code):
    mission = [MissionItem("TAKEOFF", alt_m=10.0), waypoint(10.0, 0.0, alt_m=alt_m), MissionItem("RTL")]
    result = validate_mission(mission, HOME)
    if code is None:
        assert result.ok
        return
    assert codes(result) == [(2, code)]
    entry = result.errors[0]
    assert entry["alt_m"] == round(alt_m, 2)
    assert entry["limit_m"] == (30.0 if code == "ALTITUDE_CEILING" else 0.8)


def test_altitude_limits_apply_to_takeoff_and_loiter_items():
    lat, lon = at(5.0, 5.0)
    mission = [
        MissionItem("TAKEOFF", alt_m=45.0),
        MissionItem("LOITER_TIME", lat=lat, lon=lon, alt_m=0.2, time_s=3.0),
        MissionItem("LOITER_TURNS", lat=lat, lon=lon, alt_m=31.0, turns=1.0, radius_m=3.0),
        MissionItem("ROI", lat=lat, lon=lon, alt_m=0.0),
        MissionItem("RTL"),
    ]
    result = validate_mission(mission, HOME, SafetyConfig(alt_ceiling_m=25.0, alt_floor_m=1.0))
    assert codes(result) == [(1, "ALTITUDE_CEILING"), (2, "ALTITUDE_FLOOR"), (3, "ALTITUDE_CEILING")]
    assert result.violating_seqs == [1, 2, 3]
    assert [entry["limit_m"] for entry in result.errors] == [25.0, 1.0, 25.0]


def test_mission_level_errors():
    assert codes(validate_mission([], HOME)) == [(0, "EMPTY_MISSION")]
    assert codes(validate_mission([], None)) == [(0, "EMPTY_MISSION"), (0, "HOME_UNKNOWN")]
    many = [MissionItem("TAKEOFF", alt_m=10.0)] + [waypoint(1.0, 1.0)] * MAX_MISSION_ITEMS
    result = validate_mission(many, HOME)
    assert codes(result) == [(0, "TOO_MANY_ITEMS")] and result.errors[0]["limit"] == MAX_MISSION_ITEMS
    assert validate_mission(many[:MAX_MISSION_ITEMS] , HOME).errors == []
    assert codes(validate_mission(square_mission(), None)) == [(0, "HOME_UNKNOWN")]
    for bad_home in (HomePoint(95.0, 10.0), HomePoint(10.0, 190.0), HomePoint(float("nan"), 10.0)):
        assert codes(validate_mission(square_mission(), bad_home)) == [(0, "HOME_INVALID")]
    # Mission-level problems do not count as violating items.
    assert validate_mission([], None).violating_seqs == []


def test_without_a_home_the_other_checks_still_run():
    mission = [MissionItem("TAKEOFF", alt_m=99.0), waypoint(500.0, 0.0), MissionItem("DO_CHANGE_SPEED", speed_ms=9.0)]
    result = validate_mission(mission, None)
    assert codes(result) == [(0, "HOME_UNKNOWN"), (1, "ALTITUDE_CEILING"), (3, "SPEED_LIMIT")]


def test_item_level_error_codes():
    lat, lon = at(5.0, 5.0)
    mission = [
        MissionItem("TAKEOFF", alt_m=10.0),
        MissionItem("CMD_177", lat=lat, lon=lon),
        MissionItem("WAYPOINT", lat=lat, lon=lon, alt_m=float("nan")),
        MissionItem("WAYPOINT", lat=0.0, lon=0.0, alt_m=10.0),
        MissionItem("WAYPOINT", lat=91.0, lon=lon, alt_m=10.0),
        MissionItem("WAYPOINT", lat=lat, lon=lon, alt_m=10.0, hold_s=-1.0),
        MissionItem("LOITER_TURNS", lat=lat, lon=lon, alt_m=10.0, turns=0.0, radius_m=300.0),
        MissionItem("LOITER_TIME", lat=lat, lon=lon, alt_m=10.0, time_s=0.0),
        MissionItem("DO_CHANGE_SPEED", speed_ms=0.0),
        MissionItem("DO_CHANGE_SPEED", speed_ms=3.5),
        MissionItem("DO_CHANGE_SPEED", speed_ms=3.0),
        MissionItem("FLY"),
        MissionItem("RTL"),
    ]
    result = validate_mission(mission, HOME)
    assert codes(result) == [
        (2, "UNSUPPORTED_COMMAND"),
        (3, "INVALID_PARAM"),
        (4, "INVALID_COORDINATE"),
        (5, "INVALID_COORDINATE"),
        (6, "INVALID_PARAM"),
        (7, "GEOFENCE"),
        (7, "INVALID_PARAM"),
        (7, "INVALID_PARAM"),
        (8, "INVALID_PARAM"),
        (9, "INVALID_PARAM"),
        (10, "SPEED_LIMIT"),
        (12, "UNSUPPORTED_COMMAND"),
    ]
    assert result.violating_seqs == [2, 3, 4, 5, 6, 7, 8, 9, 10, 12]
    speed = [entry for entry in result.errors if entry["code"] == "SPEED_LIMIT"][0]
    assert speed["limit_ms"] == 3.0 and "3.5 m/s" in speed["message"]
    for entry in result.errors:
        assert set(entry) >= {"seq", "code", "message"} and entry["message"].startswith("item %d (" % entry["seq"])
    assert not result.ok and result.to_dict()["violating_seqs"] == result.violating_seqs


def test_warnings_do_not_fail_the_mission():
    result = validate_mission([waypoint(10.0, 0.0), waypoint(10.0, 10.0)], HOME)
    assert result.ok
    assert [(w["seq"], w["code"]) for w in result.warnings] == [(1, "NO_TAKEOFF"), (2, "NO_LANDING")]
    assert validate_mission([MissionItem("TAKEOFF", alt_m=5.0), MissionItem("LAND")], HOME).warnings == []
    only_rtl = validate_mission([waypoint(5.0, 5.0), MissionItem("RTL")], HOME)
    assert [w["code"] for w in only_rtl.warnings] == ["NO_TAKEOFF"]


# Metrics -------------------------------------------------------------------


def test_metrics_of_a_known_square():
    metrics = mission_metrics(square_mission(), HOME)
    assert metrics["item_count"] == 5 and metrics["waypoint_count"] == 3
    assert metrics["horizontal_distance_m"] == pytest.approx(80.0, abs=0.2)
    assert metrics["climb_m"] == 10.0 and metrics["descent_m"] == 10.0
    assert metrics["total_distance_m"] == pytest.approx(100.0, abs=0.2)
    assert metrics["max_alt_m"] == 10.0 and metrics["min_alt_m"] == 10.0 and metrics["dwell_s"] == 0.0
    assert metrics["max_distance_from_home_m"] == pytest.approx(math.hypot(20.0, 20.0), abs=0.1)
    assert metrics["valid"] is True
    assert metrics["geofence"] == {"compliant": True, "radius_m": 50.0, "limit_m": 48.0, "violations": [], "home_known": True}
    assert metrics["altitude"] == {"compliant": True, "ceiling_m": 30.0, "floor_m": 0.8, "violations": []}


def test_flight_time_differs_between_the_lipo_and_the_liion_profile():
    metrics = mission_metrics(square_mission(), HOME)
    lipo, liion = metrics["batteries"][PROFILE_LIPO], metrics["batteries"][PROFILE_LIION]
    assert set(metrics["batteries"]) == {"battery_zeee_lipo", "battery_auline_liion"}
    # Vertical: 10 m up at 1.5 m/s, 8 m down at 1 m/s, the last 2 m at 0.5 m/s.
    vertical = 10.0 / 1.5 + 8.0 / 1.0 + 2.0 / 0.5
    assert lipo["cruise_speed_ms"] == 3.0 and liion["cruise_speed_ms"] == 2.5
    assert lipo["flight_time_s"] == pytest.approx(80.0 / 3.0 + vertical, abs=0.2)
    assert liion["flight_time_s"] == pytest.approx(80.0 / 2.5 + vertical, abs=0.2)
    assert liion["flight_time_s"] > lipo["flight_time_s"]
    expected_mah = (80.0 / 3.0 * ZEEE_LIPO.cruise_current_a + vertical * ZEEE_LIPO.hover_current_a) / 3.6
    assert lipo["used_mah"] == pytest.approx(expected_mah, abs=1.5)
    assert lipo["used_pct"] == pytest.approx(100.0 * expected_mah / 5200.0, abs=0.1)
    assert lipo["usable_mah"] == 4160.0 and liion["usable_mah"] == 6800.0
    assert lipo["endurance_s"] == 832.0 and liion["endurance_s"] == round(AULINE_LIION.endurance_s())
    assert lipo["within_endurance"] and liion["within_endurance"]
    assert lipo["label"] == ZEEE_LIPO.label and liion["label"] == AULINE_LIION.label
    # The time on Li-ion is longer, the share of the pack that is used is smaller.
    assert liion["used_pct"] < lipo["used_pct"]


def test_metrics_follow_speed_changes_dwell_and_loiter_circles():
    lat, lon = at(20.0, 0.0)
    mission = [
        MissionItem("TAKEOFF", alt_m=10.0),
        MissionItem("DO_CHANGE_SPEED", speed_ms=1.0),
        MissionItem("WAYPOINT", lat=lat, lon=lon, alt_m=10.0, hold_s=7.0),
        MissionItem("LOITER_TIME", lat=lat, lon=lon, alt_m=10.0, time_s=13.0),
        MissionItem("LOITER_TURNS", lat=lat, lon=lon, alt_m=10.0, turns=2.0, radius_m=5.0),
        MissionItem("RTL"),
    ]
    metrics = mission_metrics(mission, HOME)
    circle = 2.0 * math.pi * 5.0 * 2.0
    assert metrics["horizontal_distance_m"] == pytest.approx(40.0 + circle, abs=0.2)
    assert metrics["dwell_s"] == 20.0 and metrics["waypoint_count"] == 3
    vertical = 10.0 / 1.5 + 8.0 + 4.0
    for pack in metrics["batteries"].values():
        # Both packs fly the commanded 1 m/s, so the times are the same.
        assert pack["flight_time_s"] == pytest.approx((40.0 + circle) / 1.0 + vertical + 20.0, abs=0.3)
    # A speed above the envelope limit is planned at the limit.
    fast = [MissionItem("TAKEOFF", alt_m=10.0), MissionItem("DO_CHANGE_SPEED", speed_ms=8.0), waypoint(30.0, 0.0), MissionItem("RTL")]
    capped = mission_metrics(fast, HOME)["batteries"][PROFILE_LIION]
    assert capped["flight_time_s"] == pytest.approx(60.0 / 3.0 + vertical, abs=0.2)


def test_metrics_altitude_changes_and_land_items():
    mission = [
        MissionItem("TAKEOFF", alt_m=5.0),
        waypoint(10.0, 0.0, alt_m=20.0),
        waypoint(10.0, 10.0, alt_m=8.0),
        MissionItem("LAND", lat=at(0.0, 10.0)[0], lon=at(0.0, 10.0)[1]),
    ]
    metrics = mission_metrics(mission, HOME)
    assert metrics["climb_m"] == 20.0 and metrics["descent_m"] == 20.0
    assert metrics["max_alt_m"] == 20.0 and metrics["min_alt_m"] == 5.0
    assert metrics["horizontal_distance_m"] == pytest.approx(30.0, abs=0.1)
    assert metrics["total_distance_m"] == pytest.approx(70.0, abs=0.1)


def test_metrics_report_fence_and_altitude_violations():
    mission = [MissionItem("TAKEOFF", alt_m=10.0), waypoint(10.0, 0.0), waypoint(60.0, 0.0, alt_m=40.0), waypoint(0.0, 70.0), MissionItem("RTL")]
    metrics = mission_metrics(mission, HOME)
    assert metrics["valid"] is False
    assert metrics["geofence"]["compliant"] is False and metrics["geofence"]["violations"] == [3, 4]
    assert metrics["altitude"]["compliant"] is False and metrics["altitude"]["violations"] == [3]
    assert metrics["max_distance_from_home_m"] == pytest.approx(70.0, abs=0.1)
    unknown = mission_metrics(square_mission(), None)
    assert unknown["geofence"] == {"compliant": False, "radius_m": 50.0, "limit_m": 48.0, "violations": [], "home_known": False}
    assert unknown["valid"] is False and unknown["max_distance_from_home_m"] == 0.0
    # Without a home the first leg has no start point: only the legs between waypoints count.
    assert unknown["horizontal_distance_m"] == pytest.approx(40.0, abs=0.1)


def test_metrics_flag_a_mission_beyond_the_usable_capacity():
    lat, lon = at(10.0, 0.0)
    mission = [MissionItem("TAKEOFF", alt_m=10.0), MissionItem("LOITER_TIME", lat=lat, lon=lon, alt_m=10.0, time_s=1100.0), MissionItem("RTL")]
    packs = mission_metrics(mission, HOME)["batteries"]
    assert packs[PROFILE_LIPO]["within_endurance"] is False
    assert packs[PROFILE_LIION]["within_endurance"] is True
    assert packs[PROFILE_LIPO]["used_pct"] > 80.0
    only = mission_metrics(mission, HOME, profiles=[AULINE_LIION])
    assert list(only["batteries"]) == [PROFILE_LIION]
    empty = mission_metrics([], HOME)
    assert empty["item_count"] == 0 and empty["total_distance_m"] == 0.0 and empty["valid"] is False


# QGC WPL 110 ---------------------------------------------------------------


def test_wpl_round_trip_is_exact():
    text = mission_to_wpl(ALL_COMMANDS, HOME)
    lines = text.split("\n")
    assert lines[0] == WPL_HEADER == "QGC WPL 110" and text.endswith("\n") and lines[-1] == ""
    assert len(lines) == len(ALL_COMMANDS) + 3
    for index, line in enumerate(lines[1:-1]):
        fields = line.split("\t")
        assert len(fields) == 12 and int(fields[0]) == index and fields[1] == ("1" if index == 0 else "0")
    assert lines[1].split("\t") == ["0", "1", "0", "16", "0", "0", "0", "0", "-35.3632610", "149.1652300", "584.00", "1"]
    assert lines[3].split("\t") == ["2", "0", "3", "16", "3.5", "0", "0", "0", "-35.3631234", "149.1654321", "15.25", "1"]
    home, items = mission_from_wpl(text)
    assert (home.lat, home.lon, home.alt_m) == pytest.approx((-35.363261, 149.16523, 584.0), abs=1e-9)
    assert items_match(ALL_COMMANDS, items) == []
    # Parsing and writing again gives the same bytes.
    assert serialize_wpl(parse_wpl(text)) == text
    assert mission_to_wpl(items, home) == text


def test_wpl_parser_tolerates_spacing_and_line_endings():
    text = mission_to_wpl(square_mission(), HOME)
    crlf = text.replace("\n", "\r\n")
    spaced = "\n\n" + text.replace("\t", "   ").replace("\n", "\n\n") + "   \n"
    old_mac = text.replace("\n", "\r")
    padded = text.replace("\n", "  \n").replace(WPL_HEADER, "  " + WPL_HEADER)
    for variant in (crlf, spaced, old_mac, padded):
        home, items = mission_from_wpl(variant)
        assert (home.lat, home.lon, home.alt_m) == pytest.approx((HOME.lat, HOME.lon, HOME.alt_m), abs=1e-9)
        assert items_match(square_mission(), items) == []
    # A file from another planner: scientific notation and a current flag on a later row.
    other = "QGC WPL 110\n0 0 0 16 0 0 0 0 -35.363261 149.16523 584 1\n1 1 3 22 0.0 0.0 0.0 0.0 0.0 0.0 1.0e1 1\n"
    wire = parse_wpl(other)
    assert [(entry.seq, entry.current, entry.command, entry.z) for entry in wire] == [(0, 0, 16, 584.0), (1, 1, 22, 10.0)]


GOOD_ROW = "1\t0\t3\t16\t0\t0\t0\t0\t-35.3630000\t149.1650000\t10.00\t1"
HOME_ROW = "0\t1\t0\t16\t0\t0\t0\t0\t-35.3632610\t149.1652300\t584.00\t1"


@pytest.mark.parametrize(
    "text,line,reason",
    [
        ("", 0, "file is empty"),
        ("\n  \n", 0, "file is empty"),
        ("QGC WPL 120\n" + HOME_ROW, 1, "missing header"),
        ("\n\n" + HOME_ROW + "\n", 3, "missing header"),
        ("QGC WPL 110\n" + HOME_ROW + "\n1\t0\t3\t16\t0\t0\n", 3, "expected 12 fields, found 6"),
        ("QGC WPL 110\n" + HOME_ROW + "\t7\n", 2, "expected 12 fields, found 13"),
        ("QGC WPL 110\n" + HOME_ROW + "\n" + GOOD_ROW.replace("149.1650000", "east") + "\n", 3, "non-numeric field"),
        ("QGC WPL 110\n" + HOME_ROW + "\n" + GOOD_ROW.replace("10.00", "nan") + "\n", 3, "non-finite number"),
        ("QGC WPL 110\n" + HOME_ROW + "\n\n" + GOOD_ROW.replace("1\t0\t3", "2\t0\t3", 1) + "\n", 4, "index 2 out of order, expected 1"),
        ("QGC WPL 110\n" + GOOD_ROW + "\n", 2, "index 1 out of order, expected 0"),
        ("QGC WPL 110\n" + HOME_ROW + "\n" + GOOD_ROW.replace("-35.3630000", "-95.0") + "\n", 3, "latitude or longitude out of range"),
        ("QGC WPL 110\n" + HOME_ROW + "\n" + GOOD_ROW.replace("\t16\t", "\t16.5\t") + "\n", 3, "command must be a non-negative integer"),
        ("QGC WPL 110\n" + HOME_ROW + "\n" + GOOD_ROW.replace("\t3\t16", "\t-3\t16") + "\n", 3, "frame must be a non-negative integer"),
        ("QGC WPL 110\n" + HOME_ROW + "\n" + GOOD_ROW.replace("\t16\t", "\t70000\t") + "\n", 3, "command or frame out of range"),
    ],
)
def test_malformed_wpl_files_name_the_line(text, line, reason):
    with pytest.raises(WplError) as caught:
        parse_wpl(text)
    error = caught.value
    assert error.line == line and reason in error.reason
    assert str(error) == ("line %d: %s" % (line, error.reason) if line else error.reason)
    assert isinstance(error, ValueError)


def test_wpl_rejects_non_text_and_oversized_files():
    with pytest.raises(WplError) as caught:
        parse_wpl(b"QGC WPL 110")
    assert caught.value.line == 0
    rows = [HOME_ROW] + [GOOD_ROW.replace("1\t0\t3", "%d\t0\t3" % index, 1) for index in range(1, MAX_MISSION_ITEMS + 2)]
    with pytest.raises(WplError, match="too many items"):
        parse_wpl("QGC WPL 110\n" + "\n".join(rows) + "\n")
    assert len(parse_wpl("QGC WPL 110\n" + "\n".join(rows[:-1]) + "\n")) == MAX_MISSION_ITEMS + 1
    assert parse_wpl("QGC WPL 110\n") == []


# Survey grid ---------------------------------------------------------------


def local(grid_point: tuple[float, float], polygon) -> tuple[float, float]:
    """A grid point in metres north and east of the polygon centroid."""
    lat0 = sum(corner[0] for corner in polygon) / len(polygon)
    lon0 = sum(corner[1] for corner in polygon) / len(polygon)
    return ne_from_latlon(grid_point[0], grid_point[1], lat0, lon0)


def local_polygon(polygon) -> list[tuple[float, float]]:
    return [local(corner, polygon) for corner in polygon]


def assert_inside(grid, polygon) -> None:
    shape = local_polygon(polygon)
    for point in grid.waypoints:
        north, east = local(point, polygon)
        assert point_in_polygon(north, east, shape, tolerance_m=0.05), (north, east)
    for a, b in grid.transects:
        middle = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0)
        north, east = local(middle, polygon)
        assert point_in_polygon(north, east, shape, tolerance_m=0.05)


def test_polygon_helpers():
    square = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    assert polygon_area_m2(square) == 100.0 and polygon_area_m2(list(reversed(square))) == 100.0
    assert polygon_area_m2([(0.0, 0.0), (4.0, 0.0), (0.0, 3.0)]) == 6.0
    assert point_in_polygon(5.0, 5.0, square) and not point_in_polygon(15.0, 5.0, square)
    assert not point_in_polygon(-0.02, 5.0, square)
    assert point_in_polygon(-0.02, 5.0, square, tolerance_m=0.05)
    assert not point_in_polygon(-0.2, 5.0, square, tolerance_m=0.05)


def test_survey_of_a_known_box_north_south_lanes():
    box = default_test_box(HOME, 40.0)
    grid = survey_grid(box, alt_m=12.0, spacing_m=10.0, angle_deg=0.0)
    assert grid.lanes == 4 and len(grid.transects) == 4 and len(grid.waypoints) == 8
    assert grid.area_m2 == pytest.approx(1600.0, rel=1e-3)
    assert grid.transect_length_m == pytest.approx(160.0, abs=0.1)
    assert grid.path_length_m == pytest.approx(160.0 + 3 * 10.0, abs=0.1)
    assert (grid.spacing_m, grid.angle_deg, grid.alt_m) == (10.0, 0.0, 12.0)
    points = [local(point, box) for point in grid.waypoints]
    # Lanes run north-south, 10 m apart and centred on the box.
    easts = [round(points[i][1], 2) for i in range(0, 8, 2)]
    assert easts == pytest.approx([-15.0, -5.0, 5.0, 15.0], abs=0.02)
    for lane in range(4):
        start, end = points[2 * lane], points[2 * lane + 1]
        assert start[1] == pytest.approx(end[1], abs=0.02)
        assert abs(end[0] - start[0]) == pytest.approx(40.0, abs=0.05)
    # Boustrophedon: the direction alternates and each turn is one lane wide.
    directions = [math.copysign(1.0, points[2 * lane + 1][0] - points[2 * lane][0]) for lane in range(4)]
    assert directions == [directions[0], -directions[0], directions[0], -directions[0]]
    for lane in range(3):
        end, start = points[2 * lane + 1], points[2 * lane + 2]
        assert math.hypot(start[0] - end[0], start[1] - end[1]) == pytest.approx(10.0, abs=0.05)
    assert_inside(grid, box)


def test_survey_angle_ninety_gives_east_west_lanes():
    box = default_test_box(HOME, 40.0)
    grid = survey_grid(box, 12.0, 8.0, angle_deg=90.0)
    assert grid.lanes == 5
    points = [local(point, box) for point in grid.waypoints]
    norths = sorted({round(points[i][0], 1) for i in range(0, len(points), 2)})
    assert norths == pytest.approx([-16.0, -8.0, 0.0, 8.0, 16.0], abs=0.05)
    for lane in range(grid.lanes):
        start, end = points[2 * lane], points[2 * lane + 1]
        assert start[0] == pytest.approx(end[0], abs=0.02) and abs(end[1] - start[1]) == pytest.approx(40.0, abs=0.05)
    assert_inside(grid, box)


@pytest.mark.parametrize("angle", [15.0, 30.0, 45.0, 120.0, -60.0, 275.0])
def test_rotated_lanes_are_clipped_to_the_box(angle):
    box = default_test_box(HOME, 40.0)
    grid = survey_grid(box, 10.0, 6.0, angle_deg=angle)
    assert_inside(grid, box)
    theta = math.radians(angle)
    across = []
    for a, b in grid.transects:
        an, ae = local(a, box)
        bn, be = local(b, box)
        # Every transect runs along the requested compass direction.
        heading = math.atan2(be - ae, bn - an)
        assert abs(math.sin(heading - theta)) < 1e-3
        across.append(-an * math.sin(theta) + ae * math.cos(theta))
    gaps = [abs(b - a) for a, b in zip(across, across[1:])]
    assert gaps == pytest.approx([6.0] * len(gaps), abs=0.02)
    # A rotated lane through a square is shorter near the corners.
    lengths = [math.hypot(*(p - q for p, q in zip(local(a, box), local(b, box)))) for a, b in grid.transects]
    assert min(lengths) < max(lengths) and max(lengths) <= 40.0 * math.sqrt(2.0) + 0.05
    assert grid.lanes == len(grid.transects)


def test_survey_of_a_non_rectangular_quadrilateral():
    # A trapezoid: 40 m wide in the south, 16 m wide in the north.
    corners_ne = [(-15.0, -20.0), (-15.0, 20.0), (15.0, 8.0), (15.0, -8.0)]
    polygon = [at(north, east) for north, east in corners_ne]
    grid = survey_grid(polygon, 10.0, 5.0, angle_deg=90.0)
    assert_inside(grid, polygon)
    assert grid.area_m2 == pytest.approx(0.5 * (40.0 + 16.0) * 30.0, rel=2e-3)
    lengths = [math.hypot(*(p - q for p, q in zip(local(a, polygon), local(b, polygon)))) for a, b in grid.transects]
    norths = [local(a, polygon)[0] for a, _ in grid.transects]
    # East-west lanes get shorter towards the narrow northern edge.
    ordered = [length for _, length in sorted(zip(norths, lengths))]
    assert ordered == sorted(ordered, reverse=True) and ordered[0] > 35.0 and ordered[-1] < 20.0
    assert grid.lanes == 6
    north_south = survey_grid(polygon, 10.0, 5.0, angle_deg=0.0)
    assert_inside(north_south, polygon)
    assert north_south.lanes == 8


def test_survey_of_a_triangle_and_a_concave_polygon():
    triangle = [at(-20.0, -20.0), at(-20.0, 20.0), at(20.0, 0.0)]
    grid = survey_grid(triangle, 8.0, 4.0, angle_deg=90.0)
    assert_inside(grid, triangle)
    assert grid.area_m2 == pytest.approx(800.0, rel=2e-3)
    # An L shape: lanes that cross the notch are split in two pieces, both inside.
    l_shape = [at(-20.0, -20.0), at(-20.0, 20.0), at(0.0, 20.0), at(0.0, 0.0), at(20.0, 0.0), at(20.0, -20.0)]
    notch = survey_grid(l_shape, 8.0, 5.0, angle_deg=0.0)
    assert_inside(notch, l_shape)
    assert notch.area_m2 == pytest.approx(1200.0, rel=2e-3)
    u_shape = [at(-20.0, -20.0), at(-20.0, 20.0), at(20.0, 20.0), at(20.0, 10.0), at(-10.0, 10.0), at(-10.0, -10.0), at(20.0, -10.0), at(20.0, -20.0)]
    split = survey_grid(u_shape, 8.0, 10.0, angle_deg=90.0)
    assert_inside(split, u_shape)
    assert len(split.transects) > split.lanes


def test_survey_spacing_wider_than_the_box_gives_one_centred_lane():
    box = default_test_box(HOME, 20.0)
    grid = survey_grid(box, 10.0, 50.0)
    assert grid.lanes == 1 and len(grid.waypoints) == 2
    for point in grid.waypoints:
        assert local(point, box)[1] == pytest.approx(0.0, abs=0.02)
    assert grid.path_length_m == pytest.approx(20.0, abs=0.05)


def test_survey_rejects_degenerate_input():
    box = default_test_box(HOME, 40.0)
    cases = [
        (box[:2], 10.0, 5.0, 0.0, "at least 3 corners"),
        ([at(0.0, 0.0), at(10.0, 0.0), at(20.0, 0.0)], 10.0, 5.0, 0.0, "degenerate"),
        ([at(0.0, 0.0), at(0.5, 0.0), at(0.0, 0.5)], 10.0, 5.0, 0.0, "degenerate"),
        (box, 10.0, 0.1, 0.0, "at least 0.5 m"),
        (box, 10.0, 0.0, 0.0, "at least 0.5 m"),
        (box, 10.0, -4.0, 0.0, "at least 0.5 m"),
        (box, float("nan"), 5.0, 0.0, "finite"),
        (box, 10.0, 5.0, float("inf"), "finite"),
        ([(95.0, 10.0)] + box[1:], 10.0, 5.0, 0.0, "not a valid coordinate"),
        ([(float("nan"), 10.0)] + box[1:], 10.0, 5.0, 0.0, "not a valid coordinate"),
    ]
    for polygon, alt, spacing, angle, message in cases:
        with pytest.raises(SurveyError, match=message):
            survey_grid(polygon, alt, spacing, angle)
    assert issubclass(SurveyError, ValueError)


def test_survey_lane_limit():
    big = default_test_box(HOME, 400.0)
    with pytest.raises(SurveyError, match="800 lanes, the limit is 200"):
        survey_grid(big, 10.0, 0.5)
    box = default_test_box(HOME, 40.0)
    with pytest.raises(SurveyError, match="the limit is 3"):
        survey_grid(box, 10.0, 10.0, max_lanes=3)
    assert survey_grid(box, 10.0, 10.0, max_lanes=4).lanes == 4
    assert survey_grid(box, 10.0, 0.5).lanes == 80


def test_survey_grid_dict_form():
    grid = survey_grid(default_test_box(HOME, 40.0), 12.0, 10.0)
    data = grid.to_dict()
    assert set(data) == {
        "waypoints", "transects", "lanes", "spacing_m", "angle_deg", "alt_m", "transect_length_m", "path_length_m", "area_m2"
    }
    assert len(data["waypoints"]) == 8 and len(data["transects"]) == 4
    assert all(len(point) == 2 for point in data["waypoints"])
    assert data["transects"][0][0] == data["waypoints"][0] and data["transects"][0][1] == data["waypoints"][1]
    assert data["path_length_m"] == 190.0 and data["area_m2"] == pytest.approx(1600.0, abs=1.0)


def test_survey_mission_items():
    grid = survey_grid(default_test_box(HOME, 40.0), 12.0, 10.0)
    items = survey_mission(grid)
    assert [item.command for item in items] == ["TAKEOFF"] + ["WAYPOINT"] * 8 + ["RTL"]
    assert items[0].alt_m == 12.0 and all(item.alt_m == 12.0 for item in items[1:-1])
    assert [(item.lat, item.lon) for item in items[1:-1]] == grid.waypoints
    with_speed = survey_mission(grid, speed_ms=2.0)
    assert [item.command for item in with_speed[:3]] == ["TAKEOFF", "DO_CHANGE_SPEED", "WAYPOINT"]
    assert with_speed[1].speed_ms == 2.0
    bare = survey_mission(grid, takeoff=False, rtl=False, speed_ms=0.0)
    assert [item.command for item in bare] == ["WAYPOINT"] * 8


def test_default_test_box_fits_the_default_fence_and_validates():
    box = default_test_box(HOME)
    assert len(box) == 4
    distances = [distance_from_home_m(lat, lon, HOME) for lat, lon in box]
    assert distances == pytest.approx([math.hypot(20.0, 20.0)] * 4, abs=0.05)
    assert max(distances) < fence_limit_m(SafetyConfig())
    for spacing, angle in ((8.0, 0.0), (5.0, 30.0), (10.0, 90.0)):
        items = survey_mission(survey_grid(box, 10.0, spacing, angle))
        result = validate_mission(items, HOME)
        assert result.ok and result.warnings == []
        assert mission_metrics(items, HOME)["geofence"]["compliant"] is True
    shifted = default_test_box(HOME, 20.0, offset_north_m=15.0, offset_east_m=-10.0)
    centre = (sum(c[0] for c in shifted) / 4.0, sum(c[1] for c in shifted) / 4.0)
    assert ne_from_latlon(centre[0], centre[1], HOME.lat, HOME.lon) == pytest.approx((15.0, -10.0), abs=0.05)
    # A box that reaches past the fence is caught by the validator, not by the generator.
    too_big = survey_mission(survey_grid(default_test_box(HOME, 80.0), 10.0, 10.0))
    assert not validate_mission(too_big, HOME).ok
