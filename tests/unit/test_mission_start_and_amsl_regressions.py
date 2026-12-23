"""Regression tests for the second outside review of 2026-12: late starts, aborts and altitudes above sea level.

Each test repeats one reviewed fault: a mission start that arrives after it was
denied, given up or replaced by a LAND, an abort that a second command got
around, or a height above home taken from the wrong home.
"""

import pytest

from gcs_helpers import WireTap, armed_on_ground, box_mission, fast_stack, ground_ready, latlon, start_mission
from helpers import console_client, events_of
from test_mission_supervision_regressions import amsl_mission, arrives, link_faults, move_home, pending_start, silence
from x500_companion import orchestrator as orchestrator_module
from x500_companion.console.options import ConsoleOptions
from x500_companion.console.server import create_app
from x500_companion.linkops import LinkOpError
from x500_companion.mission import FRAME_GLOBAL, FRAME_GLOBAL_RELATIVE_ALT, mission_from_wpl
from x500_companion.sim.loopback import mavlink2

START_ACK = (mavlink2.MAV_CMD_MISSION_START, mavlink2.MAV_RESULT_DENIED)


@pytest.fixture()
def stack(tmp_path):
    sim_stack = fast_stack(tmp_path / "session")
    yield sim_stack
    sim_stack.orch.recorder.close()


def stopped_in_guided(stack):
    """The vehicle has left AUTO for a supervised hold, and nobody took that for the pilot."""
    orch = stack.orch
    return (
        stack.sim.mode_name == "GUIDED"
        and orch.supervisor == "HOLD"
        and not orch.safety.yielded
        and not events_of(stack, "PILOT_OVERRIDE")
    )


def given_up_start(stack, prepare=None):
    """Every copy of a start is held on the link until the companion has given the start up.

    prepare puts the mission on the vehicle, by default the 8 m box.
    """
    if prepare is not None:
        prepare(stack)
        stack.airborne(0.0, 0.0, 8.0)
        faults, _ = link_faults(stack)
        faults["hold_start"] = True
        assert stack.orch.command("mission_start")["ok"]
    else:
        faults, _ = pending_start(stack)
    faults["ignore"].add("AUTO")  # the later copies ask for the mode instead
    assert stack.run(8.0, until=lambda: stack.orch.supervisor == "IDLE")
    assert "not accepted" in stack.orch.fault_reason
    return faults


# 1. A denied copy of a start ----------------------------------------------


def test_a_denied_retry_leaves_the_first_start_of_the_run_expected(stack):
    amsl_mission(stack)
    orch, sim = stack.orch, stack.sim
    stack.airborne(0.0, 0.0, 8.0)
    faults, _ = link_faults(stack)
    faults["hold_start"] = True
    assert orch.command("mission_start")["ok"]
    assert stack.run(2.0, until=lambda: len(faults["held"]) == 2)
    sim._ack(*START_ACK)  # the retry is refused, the first copy is still on its way
    assert stack.run(1.0, until=lambda: orch.supervisor == "IDLE")
    move_home(stack)
    stack.run(1.0)
    assert orch.state.home_alt_m == 569.0
    arrives(stack, faults, 0)
    stack.run(4.0)
    assert stopped_in_guided(stack) and sim.altitude_m < 12.0
    # Both copies are accounted for: AUTO from here on is the pilot's.
    sim.set_mode_name("AUTO")
    stack.run(1.5)
    assert orch.safety.yielded and sim.mode_name == "AUTO"


def test_a_start_with_one_copy_is_over_when_it_is_denied(stack):
    faults, _ = pending_start(stack)
    stack.sim._ack(*START_ACK)
    assert stack.run(0.5, until=lambda: stack.orch.supervisor == "IDLE")
    assert len(faults["held"]) == 1 and not stack.orch._start_in_flight(stack.t)


# 2. A start that was given up ---------------------------------------------


def replaced(stack):
    assert stack.orch.mission_upload(box_mission(stack, alt_m=22.0))["ok"]


def failed_upload(stack):
    def fail(wire):
        raise LinkOpError("TIMEOUT", "the vehicle did not answer")

    real, stack.orch.mission.upload = stack.orch.mission.upload, fail
    with pytest.raises(LinkOpError):
        stack.orch.mission_upload(box_mission(stack, alt_m=22.0))
    stack.orch.mission.upload = real


def replaced_by_another_station(stack):
    for item in stack.sim.missions.items[1:5]:
        item.update(z=22.0)
    assert stack.orch.mission_download()["ok"]


def shortened_by_another_station(stack):
    """Nothing was downloaded: only the count in MISSION_CURRENT gives it away."""
    del stack.sim.missions.items[-1]
    stack.run(1.5)


def stored_in_another_frame(stack):
    """592 m above sea level is the same 8 m, until home moves."""
    for item in stack.sim.missions.items[1:5]:
        item.update(frame=mavlink2.MAV_FRAME_GLOBAL, z=592.0)
    assert stack.orch.mission_download()["ok"]


def stored_with_another_parameter(stack):
    stack.sim.missions.items[2].update(param2=5.0)  # the acceptance radius, which the planner does not show
    assert stack.orch.mission_download()["ok"]


def over_the_ceiling(stack):
    move_home(stack)
    stack.run(1.0)


@pytest.mark.parametrize("change", [
    replaced, failed_upload, replaced_by_another_station, shortened_by_another_station, stored_in_another_frame,
    stored_with_another_parameter, over_the_ceiling
])
def test_a_given_up_start_never_flies_another_mission(stack, change):
    faults = given_up_start(stack, prepare=amsl_mission if change is over_the_ceiling else None)
    change(stack)
    arrives(stack, faults, 0)
    stack.run(4.0)
    assert stopped_in_guided(stack) and stack.sim.altitude_m < 12.0
    assert not events_of(stack, "MISSION_ACTIVE")


def test_a_given_up_start_is_expected_for_as_long_as_its_last_copy(stack):
    """A replaced mission is still stopped late in the window, when the first copies are too old."""
    faults = given_up_start(stack)
    replaced(stack)
    sent = stack.orch._starts_sent[-1][0]
    stack.run(sent + 9.0 - stack.t)
    arrives(stack, faults, 0)
    stack.run(4.0)
    assert stopped_in_guided(stack)


@pytest.mark.parametrize("download", [False, True])
def test_a_given_up_start_of_the_same_mission_is_supervised_again(stack, download):
    faults = given_up_start(stack)
    if download:
        assert stack.orch.mission_download()["ok"]
    arrives(stack, faults, 0)
    stack.run(1.0)
    assert stack.orch.supervisor == "MISSION" and stack.sim.mode_name == "AUTO"
    assert len(events_of(stack, "MISSION_ACTIVE")) == 1


def test_a_given_up_start_is_stopped_while_a_download_runs(stack, monkeypatch):
    """The cache still holds the old mission then, and the vehicle may hold another one."""
    faults = given_up_start(stack)
    orch = stack.orch
    for item in stack.sim.missions.items[1:5]:
        item.update(z=22.0)
    real = orch.mission.download

    def download():
        wire = real()
        arrives(stack, faults, 0)
        stack.run(2.0)
        return wire

    monkeypatch.setattr(orch.mission, "download", download)
    assert orch.mission_download()["ok"]
    stack.run(3.0)
    assert stopped_in_guided(stack) and stack.sim.altitude_m < 12.0
    assert not events_of(stack, "MISSION_ACTIVE")


def test_a_given_up_start_is_stopped_after_a_download_that_failed(stack, monkeypatch):
    faults = given_up_start(stack)
    orch, server = stack.orch, stack.sim.missions
    for item in server.items[1:5]:
        item.update(z=22.0)
    revision, real = orch.mission_revision, server._send_item
    monkeypatch.setattr(server, "_send_item", lambda seq, as_int: real(seq, as_int) if seq < 2 else None)
    with pytest.raises(LinkOpError):
        orch.mission_download()
    assert not orch.vehicle_mission_verified and orch.mission_revision > revision
    assert orch._start_in_flight(stack.t), "the start can still arrive"
    arrives(stack, faults, 0)
    stack.run(4.0)
    assert stopped_in_guided(stack) and stack.sim.altitude_m < 12.0
    assert not events_of(stack, "MISSION_ACTIVE")


def test_a_height_that_is_rounded_on_the_wire_is_still_the_same_mission(stack):
    """8.1 m comes back as 8.100000381469727 m: the upload is cached the way it was sent."""

    def without_a_readback(stack):
        ground_ready(stack)
        assert stack.orch.mission_upload(box_mission(stack, alt_m=8.1), verify=False)["ok"]

    faults = given_up_start(stack, prepare=without_a_readback)
    assert stack.orch.mission_download()["ok"]
    assert stack.orch.vehicle_mission[0].alt_m == 8.100000381469727
    arrives(stack, faults, 0)
    stack.run(1.0)
    assert stack.orch.supervisor == "MISSION" and stack.sim.mode_name == "AUTO"


@pytest.mark.parametrize("changed", [False, True])
def test_a_resumed_mission_is_compared_again_after_a_download(stack, changed):
    faults = given_up_start(stack)
    orch, sim = stack.orch, stack.sim
    if changed:
        for item in sim.missions.items[1:5]:
            item.update(z=22.0)
    arrives(stack, faults, 0)
    assert orch.supervisor == "MISSION"
    assert orch.mission_download()["ok"]
    stack.run(3.0)
    if changed:
        assert stopped_in_guided(stack) and "has changed" in orch.fault_reason and sim.altitude_m < 14.0
    else:
        assert orch.supervisor == "MISSION" and sim.mode_name == "AUTO"


def test_emptying_the_mission_cache_advances_the_revision(stack):
    ground_ready(stack)
    assert stack.orch.mission_upload(box_mission(stack))["ok"]
    revision = stack.orch.mission_revision
    failed_upload(stack)
    assert stack.orch.vehicle_mission is None and stack.orch.mission_revision > revision


# 3. A readback above sea level ---------------------------------------------


def stored_above_sea_level(stack, z, home_z=None):
    """The vehicle keeps its altitudes above sea level, and may report another home with them."""
    server = stack.sim.missions
    real = server._rx_mission_request_list

    def answer(msg):
        for item in server.items[1:5]:
            item.update(frame=mavlink2.MAV_FRAME_GLOBAL, z=z)
        if home_z is not None:
            server.items[0].update(z=home_z)
        real(msg)

    server._rx_mission_request_list = answer


def test_a_readback_is_compared_at_the_home_of_now(stack):
    ground_ready(stack)
    stored_above_sea_level(stack, 604.0, home_z=594.0)
    result = stack.orch.mission_upload(box_mission(stack, alt_m=10.0))
    assert result["code"] == "READBACK_MISMATCH" and not result["ok"] and not result["verified"]
    assert "altitude 10.00 != 20.00" in result["differences"][0]
    assert stack.orch.vehicle_mission[0].alt_m == 20.0 and not stack.orch.vehicle_mission_verified


def test_the_match_with_the_plan_follows_a_moved_home(stack):
    ground_ready(stack)
    stored_above_sea_level(stack, 594.0)
    orch = stack.orch
    assert orch.mission_upload(box_mission(stack, alt_m=10.0))["verified"]
    move_home(stack, 580.0)
    stack.run(1.0)
    # 14 m is inside the limits, and it is not the 10 m that were asked for.
    assert orch.vehicle_mission[0].alt_m == 14.0 and orch.mission_status()["validation"]["ok"]
    assert not orch.vehicle_mission_verified
    move_home(stack, 584.0)
    stack.run(1.0)
    assert orch.vehicle_mission_verified


@pytest.mark.parametrize("source", ["upload", "download"])
def test_nothing_is_verified_without_a_home(stack, monkeypatch, source):
    ground_ready(stack)
    orch = stack.orch
    assert orch.mission_upload(box_mission(stack))["verified"]
    if source == "download":
        orch.mission_download()
    assert orch.vehicle_mission_verified
    revision = orch.mission_revision
    resume = silence(stack, monkeypatch, "HOME_POSITION")
    orch.state.home_known = False
    stack.run(0.2)
    assert not orch.vehicle_mission_verified and not orch.mission_status()["verified"]
    assert orch.mission_revision == revision + 1, "reported once, not on every tick"
    resume()
    move_home(stack, 584.0)
    stack.run(1.0)
    assert orch.vehicle_mission_verified


def amsl_file(alt_m=604):
    """A file with its altitudes above sea level."""
    rows = ["QGC WPL 110", "0\t1\t0\t16\t0\t0\t0\t0\t-35.3632610\t149.1652300\t584\t1"]
    rows.append("1\t0\t0\t22\t0\t0\t0\t0\t0\t0\t%d\t1" % alt_m)
    rows.append("2\t0\t0\t16\t0\t0\t0\t0\t-35.3632000\t149.1653000\t%d\t1" % alt_m)
    rows.append("3\t0\t3\t20\t0\t0\t0\t0\t0\t0\t0\t1")
    return mission_from_wpl("\n".join(rows))[1]


def test_an_upload_is_encoded_for_the_home_it_was_checked_with(stack, monkeypatch):
    ground_ready(stack)
    orch = stack.orch
    real = orchestrator_module.mission_metrics

    def home_moves_after_the_checks(*args, **kwargs):
        monkeypatch.setattr(orchestrator_module, "mission_metrics", real)
        move_home(stack)
        stack.run(1.0)
        assert orch.state.home_alt_m == 569.0
        return real(*args, **kwargs)

    monkeypatch.setattr(orchestrator_module, "mission_metrics", home_moves_after_the_checks)
    result = orch.mission_upload(amsl_file())
    assert result["ok"] and result["home"]["alt_m"] == 584.0
    sent = stack.sim.missions.items[1:3]
    assert [(item["frame"], item["z"]) for item in sent] == [(FRAME_GLOBAL_RELATIVE_ALT, 20.0)] * 2


def test_a_readback_is_compared_with_what_was_sent(stack):
    """The file says 604 m, 20 m above home was sent, and the vehicle turned that into 604 m again."""
    ground_ready(stack)
    server, orch = stack.sim.missions, stack.orch
    real = server._rx_mission_request_list

    def answer(msg):
        for item in server.items[1:3]:
            item.update(frame=FRAME_GLOBAL, z=604.0)
        real(msg)

    server._rx_mission_request_list = answer
    assert orch.mission_upload(amsl_file())["verified"]
    move_home(stack, 579.0)
    stack.run(1.0)
    assert orch.vehicle_mission[0].alt_m == 25.0 and orch.mission_status()["validation"]["ok"]
    assert not orch.vehicle_mission_verified
    move_home(stack, 584.0)
    stack.run(1.0)
    assert orch.vehicle_mission_verified


def test_an_upload_without_a_readback_is_cached_as_it_was_sent(stack):
    ground_ready(stack)
    orch = stack.orch
    assert orch.mission_upload(amsl_file(), verify=False)["ok"]
    move_home(stack, 579.0)
    stack.run(1.0)
    assert [item.alt_m for item in orch.vehicle_mission[:2]] == [20.0, 20.0], "sent as a height above home"


def test_a_cleared_mission_is_not_verified_without_a_home(stack, monkeypatch):
    ground_ready(stack)
    orch = stack.orch
    assert orch.mission_clear()["ok"] and orch.vehicle_mission_verified
    resume = silence(stack, monkeypatch, "HOME_POSITION")
    orch.state.home_known = False
    stack.run(0.2)
    assert not orch.vehicle_mission_verified and not orch.mission_status()["verified"]
    assert orch.mission_clear()["ok"] and not orch.vehicle_mission_verified
    resume()
    move_home(stack, 584.0)
    stack.run(1.0)
    assert orch.vehicle_mission_verified


# 4. An abort that is not confirmed ----------------------------------------


@pytest.mark.parametrize("commands", [
    [("hold", {}), ("set_mode", {"mode": "LOITER"})],
    [("set_mode", {"mode": "LOITER"})],
    [("hold", {}), ("rtl", {}), ("set_mode", {"mode": "ALT_HOLD"})],
])
def test_no_start_before_a_heartbeat_confirms_the_abort(stack, commands):
    faults, release = pending_start(stack)
    orch = stack.orch
    faults["ignore"] |= {"LOITER", "ALT_HOLD", "RTL"}
    for name, params in commands:
        assert orch.command(name, **params)["ok"]
    for name in ("mission_start", "engage"):
        refused = orch.command(name)
        assert not refused["ok"] and "abort of the mission is not confirmed" in refused["message"]
    # A heartbeat from before the settle time still proves nothing.
    stack.run(0.7)
    assert not orch.command("mission_start")["ok"]
    # The first start arrives: it is stopped, not taken for a new mission.
    release()
    stack.run(5.0)
    assert stopped_in_guided(stack)
    assert orch.command("mission_start")["ok"]


@pytest.mark.parametrize("name", ["guided_takeoff", "takeoff"])
def test_no_takeoff_before_a_heartbeat_confirms_the_abort(stack, name):
    armed_on_ground(stack)
    orch = stack.orch
    assert orch.mission_upload(box_mission(stack))["ok"]
    faults, _ = link_faults(stack, ignore=("LOITER",))
    faults["hold_start"] = True
    assert orch.command("mission_start")["ok"]
    stack.run(0.3)
    tap = WireTap(stack)
    assert orch.command("hold")["ok"] and orch.command("set_mode", mode="LOITER")["ok"]
    refused = orch.command(name)
    assert not refused["ok"] and "abort of the mission is not confirmed" in refused["message"]
    stack.run(0.5)
    assert tap.command_longs(mavlink2.MAV_CMD_NAV_TAKEOFF) == [] and orch._takeoff is None
    # A heartbeat after the settle time has shown GUIDED: the abort is over.
    stack.run(2.5)
    assert orch.command(name)["ok"]
    stack.run(1.5)
    assert tap.command_longs(mavlink2.MAV_CMD_NAV_TAKEOFF)


def test_a_flown_mission_can_still_be_held_after_a_lost_loiter(stack):
    start_mission(stack)
    stack.run(3.0)
    orch = stack.orch
    faults, _ = link_faults(stack, ignore=("LOITER",))
    assert orch.command("set_mode", mode="LOITER")["ok"]
    stack.run(2.0)
    assert stack.sim.mode_name == "AUTO" and orch._can_start(stack.t)[1].startswith("the abort")
    assert orch.command("hold")["ok"]
    stack.run(3.0)
    assert stopped_in_guided(stack)


def test_a_confirmed_loiter_ends_the_abort(stack):
    start_mission(stack)
    stack.run(3.0)
    assert stack.orch.command("set_mode", mode="LOITER")["ok"]
    assert stack.run(2.0, until=lambda: stack.orch.state.mode == "LOITER")
    stack.sim.set_mode_name("GUIDED")
    assert stack.run(2.0, until=lambda: stack.orch.state.mode == "GUIDED")
    assert stack.orch.command("mission_start")["ok"]


# 5. An operator LAND and the starts before it -----------------------------


@pytest.mark.parametrize("name, params", [("land_now", {}), ("set_mode", {"mode": "LAND"})])
def test_a_late_start_does_not_end_an_operator_land(stack, name, params):
    faults, _ = pending_start(stack)
    orch, sim = stack.orch, stack.sim
    assert stack.run(2.0, until=lambda: len(faults["held"]) == 2)
    assert orch.command(name, **params)["ok"]
    assert stack.run(3.0, until=lambda: orch.state.mode == "LAND" and orch._safety_mode is None)
    for index in (0, 1):
        arrives(stack, faults, index)
        assert stack.run(3.0, until=lambda: orch.state.mode == "LAND" and orch._safety_mode is None)
    assert stack.run(40.0, until=lambda: not sim.armed), "the landing goes on to the ground"
    assert "GUIDED" not in orch.autonomy_state and orch.supervisor != "HOLD"
    assert not events_of(stack, "PILOT_OVERRIDE")


def test_a_late_start_does_not_end_a_land_after_a_link_loss(stack):
    """The operator sends LAND from FAULT: that is newer than the fault, and it is kept."""
    faults, _ = pending_start(stack)
    orch, sim = stack.orch, stack.sim
    sim.silent = True
    assert stack.run(5.0, until=lambda: orch.fault_reason == "LINK_LOST")
    sim.silent = False
    stack.run(0.5)
    assert orch.command("land_now")["ok"]
    assert stack.run(2.0, until=lambda: orch.state.mode == "LAND" and orch._safety_mode is None)
    arrives(stack, faults, 0)
    assert stack.run(3.0, until=lambda: orch.state.mode == "LAND" and orch._safety_mode is None)
    stack.run(2.0)
    assert sim.mode_name == "LAND" and orch.supervisor == "FAULT"


@pytest.mark.parametrize("taken_by", ["pilot", "operator"])
def test_a_landing_that_was_left_is_not_resumed(stack, taken_by):
    faults, _ = pending_start(stack)
    orch, sim = stack.orch, stack.sim
    assert orch.command("land_now")["ok"]
    assert stack.run(3.0, until=lambda: orch.state.mode == "LAND" and orch._safety_mode is None)
    if taken_by == "pilot":
        sim.set_mode_name("LOITER")
    else:
        assert orch.command("set_mode", mode="LOITER")["ok"]
    assert stack.run(2.0, until=lambda: orch.state.mode == "LOITER")
    arrives(stack, faults, 0)
    stack.run(4.0)
    assert stopped_in_guided(stack)


# 6. A new GoTo target -----------------------------------------------------


@pytest.mark.parametrize("missing", ["origin_known", "home_known"])
def test_a_new_goto_target_needs_the_home_and_the_origin(stack, missing):
    stack.airborne(0.0, 0.0, 8.0)
    orch = stack.orch
    first, second = latlon(stack, 30.0, 0.0), latlon(stack, 0.0, 30.0)
    assert orch.command("goto", lat=first[0], lon=first[1], alt_m=8.0)["ok"]
    running = orch.goto.target
    setattr(orch.state, missing, False)
    refused = orch.command("goto", lat=second[0], lon=second[1], alt_m=8.0)
    assert not refused["ok"] and "HOME_UNKNOWN" in refused["code"] + refused["message"]
    assert orch.active is orch.goto and orch.goto.active and orch.goto.target == running, "the running GoTo goes on"
    setattr(orch.state, missing, True)
    assert orch.command("goto", lat=second[0], lon=second[1], alt_m=8.0)["ok"]
    assert orch.goto.target != running


# 7. The heights an import shows --------------------------------------------


def test_an_import_shows_the_heights_it_was_checked_with(stack, tmp_path):
    ground_ready(stack)
    options = ConsoleOptions(tile_cache_dir=tmp_path / "tiles", sessions_root=tmp_path / "sessions")
    text = "\n".join([
        "QGC WPL 110",
        "0\t1\t0\t16\t0\t0\t0\t0\t-35.3632610\t149.1652300\t579.00\t1",
        "1\t0\t0\t22\t0\t0\t0\t0\t0\t0\t599.00\t1",
        "2\t0\t3\t20\t0\t0\t0\t0\t0\t0\t0\t1",
    ])
    with console_client(create_app(stack.orch, options=options)) as client:
        body = client.post("/api/mission/import", json={"text": text}).json()
    # 599 m above sea level is 20 m above the home in the file and 15 m above the real one.
    assert body["items"][0]["alt_m"] == 15.0 and body["metrics"]["max_alt_m"] == 15.0
    assert body["validation"]["ok"] and body["file_home"]["alt_m"] == 579.0


# 8. What HOLD says --------------------------------------------------------


@pytest.mark.parametrize("position", [True, False])
def test_an_abort_is_pending_until_guided_is_reported(stack, monkeypatch, position):
    start_mission(stack)
    stack.run(3.0)
    link_faults(stack, ignore=("GUIDED",))
    if not position:
        silence(stack, monkeypatch, "LOCAL_POSITION_NED")
        stack.orch.state.local_t = -1.0
    result = stack.orch.command("hold")
    assert result["ok"] and "pending" in result["message"] and "not confirmed" in result["message"]
    assert "holding position" not in result["message"]
    assert ("position is not valid" in result["message"]) is not position
    assert stack.sim.mode_name == "AUTO"
