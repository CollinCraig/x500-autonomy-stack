"""Behaviours pinned after the live SITL runs and the review of the ground station code.

* MISSION_CURRENT.total leaves out the home slot, so the mission start check is exact.
* A mission start that is accepted late is taken under supervision instead of flying unsupervised.
* A stale PARAM_VALUE does not fail a parameter write, a wrong readback still does.
* Parameter values over HTTP must be JSON numbers.
* A readback through the legacy float mission items is compared with a float32 tolerance.
* The breadcrumb trail has a height on a link that only carries GLOBAL_POSITION_INT.
* Longitude labels of a generated map tile never overlap.
"""

import xml.etree.ElementTree as ET

import pytest
from fastapi.testclient import TestClient

from gcs_helpers import armed_on_ground, box_mission, fast_stack, ground_ready
from helpers import events_of
from test_gcs_telemetry_link import global_position, heartbeat
from test_param_inspector import ScriptedVehicle
from x500_companion.console.options import ConsoleOptions
from x500_companion.console.server import create_app
from x500_companion.mission import MissionItem, items_match
from x500_companion.orchestrator import LEGACY_READBACK_TOLERANCE_DEG, MISSION_LATE_START_S, MISSION_START_GRACE_S
from x500_companion.param_inspector import ParamWriteRejected
from x500_companion.telemetry import TelemetryStore
from x500_companion.tiles import _LABEL_CHAR_PX, TILE_SIZE, render_svg_tile, tile_for


@pytest.fixture()
def stack(tmp_path):
    sim_stack = fast_stack(tmp_path / "sessions" / "run")
    yield sim_stack
    sim_stack.orch.recorder.close()


# Mission count and start --------------------------------------------------------


def test_mission_current_total_leaves_out_the_home_slot(stack):
    orch, sim = stack.orch, stack.sim
    ground_ready(stack)
    items = box_mission(stack)
    assert orch.mission_upload(items)["ok"]
    stack.run(1.5)
    # The vehicle stores home plus the items and reports the items only, like ArduPilot.
    assert len(sim.missions.items) == len(items) + 1
    assert orch.state.mission_total == len(items)
    snap = orch.snapshot()
    assert snap["mission"]["mission_count"] == len(items) and snap["mission"]["vehicle_count"] == len(items)


def test_one_extra_item_on_the_vehicle_is_detected(stack):
    orch, sim = stack.orch, stack.sim
    armed_on_ground(stack)
    items = box_mission(stack)
    assert orch.mission_upload(items)["ok"]
    extra = dict(sim.missions.items[-1])
    extra["seq"] = len(sim.missions.items)
    sim.missions.items.append(extra)
    stack.run(2.0)
    assert orch.state.mission_total == len(items) + 1
    refused = orch.command("mission_start")
    assert refused["ok"] is False and refused["code"] == "MISSION_CHANGED"


def _give_up_a_start(stack):
    """Start a mission the vehicle ignores and wait until the companion gives the start up."""
    orch, sim = stack.orch, stack.sim
    armed_on_ground(stack)
    assert orch.mission_upload(box_mission(stack))["ok"]
    stored = list(sim.missions.items)
    del sim.missions.items[:]
    orch.state.mission_total = -1
    orch.state.mission_t = -1.0
    assert orch.command("mission_start")["ok"] is True
    stack.run(MISSION_START_GRACE_S + 0.5, dt=0.1)
    assert orch.supervisor == "IDLE" and len(events_of(stack, "MISSION_REJECTED")) == 1
    return stored


def test_a_mission_that_starts_late_is_taken_under_supervision(stack):
    orch, sim = stack.orch, stack.sim
    stored = _give_up_a_start(stack)
    # The autopilot starts the mission after all.
    sim.missions.items.extend(stored)
    stack.client.mission_start()
    assert stack.run(5.0, dt=0.1, until=lambda: orch.supervisor == "MISSION"), sim.mode_name
    assert sim.mode_name == "AUTO" and orch.autonomy_state == "MISSION" and not orch.safety.yielded
    assert "late" in events_of(stack, "MISSION_ACTIVE")[-1]["message"]
    # It is a supervised mission like any other: the operator can abort it.
    assert orch.command("hold")["ok"] is True
    stack.run(4.0, dt=0.1)
    assert sim.mode_name == "GUIDED" and orch.autonomy_state == "HOLD" and not orch.safety.yielded


def test_the_late_start_watch_ends_by_itself(stack):
    orch, sim = stack.orch, stack.sim
    stored = _give_up_a_start(stack)
    stack.run(MISSION_LATE_START_S + 1.0, dt=0.1)
    # AUTO after the watch has ended is somebody else's decision: the companion stays out of it.
    sim.missions.items.extend(stored)
    stack.client.mission_start()
    stack.run(3.0, dt=0.1)
    assert orch.supervisor == "IDLE" and orch.autonomy_state == "IDLE" and not orch.safety.yielded
    assert events_of(stack, "MISSION_ACTIVE") == []


def test_another_manoeuvre_ends_the_late_start_watch(stack):
    orch, sim = stack.orch, stack.sim
    _give_up_a_start(stack)
    assert orch.command("disarm")["ok"] is True
    stack.run(1.0, dt=0.1)
    assert orch.supervisor == "IDLE" and not orch.state.armed
    stack.run(MISSION_LATE_START_S, dt=0.1)
    assert orch.autonomy_state == "IDLE" and not orch.safety.yielded


# Parameters ---------------------------------------------------------------------


def test_a_stale_param_value_does_not_fail_a_write():
    vehicle = ScriptedVehicle()
    vehicle.inspector.refresh()
    answer = vehicle._handle

    def with_stale_report(msg):
        # A report of the old value, asked for by another ground station, arrives first.
        if msg.get_type() == "PARAM_SET":
            vehicle._value(vehicle.names().index("P010"))
        answer(msg)

    vehicle._handle = with_stale_report
    result = vehicle.inspector.write("P010", 12.0, armed_check=lambda: False)
    assert result["verified"] is True and result["value"] == 12.0 and result["previous"] == 10.0
    assert vehicle.params["P010"] == 12.0 and vehicle.inspector.get("P010") == 12.0
    assert vehicle.inspector.stats["param_set_sent"] == 1 and vehicle.inspector.stats["writes"] == 1


def test_a_wrong_readback_fails_after_the_reply_window():
    vehicle = ScriptedVehicle()
    vehicle.inspector.refresh()
    vehicle.readback["P010"] = 10.0
    start = vehicle.t
    with pytest.raises(ParamWriteRejected) as caught:
        vehicle.inspector.write("P010", 12.0, armed_check=lambda: False)
    assert caught.value.code == "READBACK_MISMATCH" and caught.value.status == 502
    # The write waits for one reply window, it does not send PARAM_SET again.
    assert vehicle.t - start >= vehicle.inspector.timeout_s - 0.1
    assert vehicle.inspector.stats["param_set_sent"] == 1 and not vehicle.inspector.busy


@pytest.mark.parametrize("value", [True, False, "1200", None, [1200.0], {"v": 1}])
def test_a_parameter_value_over_http_must_be_a_json_number(stack, tmp_path, value):
    options = ConsoleOptions(tile_cache_dir=tmp_path / "tiles", sessions_root=tmp_path / "sessions")
    with TestClient(create_app(stack.orch, options=options)) as client:
        ground_ready(stack)
        assert client.post("/api/params/refresh").status_code == 200
        before = stack.sim.params["RTL_ALT"]
        posted = client.post("/api/params/set", json={"name": "RTL_ALT", "value": value})
        put = client.put("/api/params/RTL_ALT", json={"value": value})
        for response in (posted, put):
            assert response.status_code == 400
            assert response.json()["ok"] is False and response.json()["code"] == "INVALID_REQUEST"
        assert stack.sim.params["RTL_ALT"] == before
        # A whole number and a decimal number are both accepted.
        assert client.post("/api/params/set", json={"name": "RTL_ALT", "value": 1200}).status_code == 200
        assert client.put("/api/params/RTL_ALT", json={"value": 1250.5}).status_code == 200
        assert stack.sim.params["RTL_ALT"] == 1250.5


# Mission readback ---------------------------------------------------------------


def test_readback_tolerance_for_legacy_float_items():
    sent = [MissionItem("WAYPOINT", lat=-35.3632610, lon=149.1652300, alt_m=10.0)]
    # float32 degrees at this longitude are about 1.5e-5 degrees apart.
    back = [MissionItem("WAYPOINT", lat=-35.3632618, lon=149.1652374, alt_m=10.0)]
    assert len(items_match(sent, back)) == 1
    assert items_match(sent, back, LEGACY_READBACK_TOLERANCE_DEG) == []
    far = [MissionItem("WAYPOINT", lat=-35.3632610, lon=149.1652600, alt_m=10.0)]
    assert len(items_match(sent, far, LEGACY_READBACK_TOLERANCE_DEG)) == 1
    # The tolerance is for the position only.
    higher = [MissionItem("WAYPOINT", lat=-35.3632610, lon=149.1652300, alt_m=10.5)]
    assert len(items_match(sent, higher, LEGACY_READBACK_TOLERANCE_DEG)) == 1


# Telemetry ----------------------------------------------------------------------


def test_trail_height_comes_from_the_global_position_without_a_local_one():
    store = TelemetryStore()
    store.handle(heartbeat(armed=True), 0.0)
    store.handle(global_position(north=0.0, alt_rel=7.5), 0.1)
    store.handle(global_position(north=3.0, alt_rel=9.0), 0.6)
    assert [point[2] for point in store.state.trail] == pytest.approx([7.5, 9.0], abs=0.01)


# Map tiles ----------------------------------------------------------------------


@pytest.mark.parametrize("z", range(10, 22))
def test_generated_tile_labels_do_not_overlap(z):
    x0, y0 = tile_for(-35.363261, 149.165230, z)
    labelled = 0
    for dx in range(-2, 3):
        for dy in range(-1, 2):
            root = ET.fromstring(render_svg_tile(z, x0 + dx, y0 + dy))
            texts = [node for node in root.iter("{http://www.w3.org/2000/svg}text") if node.attrib.get("y") == "11"]
            spans = sorted((float(node.attrib["x"]), float(node.attrib["x"]) + _LABEL_CHAR_PX * len(node.text)) for node in texts)
            assert all(node.attrib.get("text-anchor") is None for node in texts)
            for (_, end), (start, _) in zip(spans, spans[1:]):
                assert start >= end + 4.0, (z, dx, dy, spans)
            assert all(0.0 <= start and end <= TILE_SIZE for start, end in spans)
            labelled += len(spans)
    # Most tiles still carry a longitude label.
    assert labelled >= 8
