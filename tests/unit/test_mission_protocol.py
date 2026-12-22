"""MAVLink mission protocol state machine against a scripted vehicle.

The rig wires MissionProtocol to the loopback VehicleMissionServer through real
MAVLink 2 frames. Time is stepped, so timeouts and retries run in milliseconds
of CPU.
"""

import threading
import time

import pytest

from x500_companion.linkops import LinkBusy, LinkOpError, LinkTimeout
from x500_companion.mavlink_client import MavlinkClient
from x500_companion.mission import (
    HomePoint,
    MissionItem,
    MissionProtocol,
    MissionProtocolError,
    from_wire,
    items_match,
    to_wire,
)
from x500_companion.sim.kinematic_vehicle import KinematicVehicleSim
from x500_companion.sim.loopback import LoopbackConnection, VehicleMissionServer, mavlink2 as m

HOME = HomePoint(-35.363261, 149.165230, 584.0)
GCS = (1, 191)  # system and component id of the companion


def sample_items(extra_waypoints: int = 0) -> list[MissionItem]:
    items = [
        MissionItem("TAKEOFF", alt_m=10.0),
        MissionItem("DO_CHANGE_SPEED", speed_ms=2.5),
        MissionItem("WAYPOINT", lat=-35.3631610, lon=149.1652300, alt_m=10.0, hold_s=2.0),
        MissionItem("LOITER_TURNS", lat=-35.3631610, lon=149.1653400, alt_m=12.0, turns=2.0, radius_m=5.0),
        MissionItem("LOITER_TIME", lat=-35.3632610, lon=149.1653400, alt_m=12.0, time_s=4.0),
        MissionItem("ROI", lat=-35.3632000, lon=149.1652000, alt_m=0.0),
    ]
    for index in range(extra_waypoints):
        items.append(MissionItem("WAYPOINT", lat=-35.3632 - 1e-5 * index, lon=149.1652 + 1e-5 * index, alt_m=9.0))
    items.append(MissionItem("RTL"))
    return items


class Rig:
    """Companion client, mission protocol and a scripted vehicle on one stepped clock."""

    def __init__(self, **protocol_options):
        self.t = 0.0
        self.conn = LoopbackConnection()
        self.client = MavlinkClient(connection=self.conn, clock=lambda: self.t)
        self.vehicle_mav = m.MAVLink(self.conn.from_vehicle, srcSystem=1, srcComponent=1)
        self.server = VehicleMissionServer(self.vehicle_mav, lambda: self.t)
        self._parser = m.MAVLink(None)
        self._parser.robust_parsing = True
        self.vehicle_rx: list = []
        self.on_vehicle_rx = None
        protocol_options.setdefault("waiter", self.pump)
        self.proto = MissionProtocol(self.client, lambda: self.t, **protocol_options)
        self.client.listeners.append(self.proto.handle)
        self._tick_lock = threading.Lock()

    def tick(self, dt: float = 0.05) -> None:
        with self._tick_lock:
            self.t += dt
            data = self.conn.to_vehicle.read_all()
            for msg in self._parser.parse_buffer(data) or []:
                self.vehicle_rx.append(msg)
                self.server.handle(msg)
                if self.on_vehicle_rx is not None:
                    self.on_vehicle_rx(msg)
            self.server.step()
            self.client.poll()
            self.proto.step(self.t)

    def pump(self, event: threading.Event, timeout_s: float) -> bool:
        end = self.t + timeout_s
        while self.t < end and not event.is_set():
            self.tick()
        return event.is_set()

    def received(self, kind: str) -> list:
        return [msg for msg in self.vehicle_rx if msg.get_type() == kind]

    def wire_kinds(self, direction: str) -> list[str]:
        return [entry[2] for entry in self.proto.wire_log if entry[1] == direction]

    def run_loop(self, stop: threading.Event) -> threading.Thread:
        """Drive the rig from a loop thread, as the orchestrator does in service."""

        def loop() -> None:
            while not stop.is_set():
                self.tick()
                time.sleep(0.0005)

        thread = threading.Thread(target=loop, daemon=True)
        thread.start()
        return thread


@pytest.fixture()
def rig():
    return Rig()


def stored(rig: Rig) -> list[MissionItem]:
    """The mission in the vehicle store, in operator form."""
    from x500_companion.mission import WireItem

    wire = [WireItem(**{key: item[key] for key in WireItem.__dataclass_fields__ if key in item}) for item in rig.server.items]
    return from_wire(wire)[1]


# Upload --------------------------------------------------------------------


def test_upload_uses_the_int_handshake_and_stores_every_item(rig):
    items = sample_items()
    wire = to_wire(items, HOME)
    result = rig.proto.upload(wire)
    assert result == {"count": len(wire)}
    assert rig.server.uploads_completed == 1 and len(rig.server.items) == len(wire)
    assert items_match(items, stored(rig)) == []
    # Sequence 0 on the wire is home in the absolute frame.
    assert rig.server.items[0]["frame"] == 0 and rig.server.items[0]["x"] == round(HOME.lat * 1e7)
    assert rig.proto.stats["uploads"] == 1 and rig.proto.stats["request_int_seen"] == len(wire)
    assert rig.proto.stats["request_legacy_seen"] == 0 and rig.proto.stats["retries"] == 0
    assert rig.proto.last_op["kind"] == "upload" and rig.proto.last_op["ok"] is True
    assert rig.proto.last_op["code"] == "OK" and rig.proto.last_op["items"] == len(wire)
    assert rig.proto.last_op["retries"] == 0
    assert not rig.proto.busy


def test_upload_wire_order_is_count_request_item_ack(rig):
    wire = to_wire(sample_items()[:2], HOME)
    rig.proto.upload(wire)
    log = [(direction, kind, seq) for _, direction, kind, seq in rig.proto.wire_log]
    assert log == [
        ("tx", "MISSION_COUNT", -1),
        ("rx", "MISSION_REQUEST_INT", 0),
        ("tx", "MISSION_ITEM_INT", 0),
        ("rx", "MISSION_REQUEST_INT", 1),
        ("tx", "MISSION_ITEM_INT", 1),
        ("rx", "MISSION_REQUEST_INT", 2),
        ("tx", "MISSION_ITEM_INT", 2),
        ("rx", "MISSION_ACK", -1),
    ]
    (count,) = rig.received("MISSION_COUNT")
    assert count.count == 3 and count.mission_type == 0
    assert count.get_srcSystem() == GCS[0] and count.get_srcComponent() == GCS[1]
    assert [msg.seq for msg in rig.received("MISSION_ITEM_INT")] == [0, 1, 2]


def test_upload_answers_the_legacy_mission_request_with_item_int(rig):
    rig.server.use_request_int = False
    items = sample_items()
    rig.proto.upload(to_wire(items, HOME))
    assert items_match(items, stored(rig)) == []
    assert rig.proto.stats["request_legacy_seen"] == len(items) + 1
    assert rig.proto.stats["request_int_seen"] == 0
    assert "MISSION_REQUEST" in rig.wire_kinds("rx") and "MISSION_REQUEST_INT" not in rig.wire_kinds("rx")
    # The reply to a legacy request is still the INT form.
    assert len(rig.received("MISSION_ITEM_INT")) == len(items) + 1 and not rig.received("MISSION_ITEM")


def test_upload_renumbers_the_wire_sequence(rig):
    wire = to_wire(sample_items()[:3], HOME)
    shuffled = [wire[0]] + [type(wire[1])(**{**wire[1].to_dict(), "seq": 9})] + wire[2:]
    rig.proto.upload(shuffled)
    assert [item["seq"] for item in rig.server.items] == [0, 1, 2, 3]


def test_upload_recovers_from_a_lost_mission_count(rig):
    rig.server.drop["MISSION_COUNT"] = 1
    items = sample_items()
    rig.proto.upload(to_wire(items, HOME))
    assert items_match(items, stored(rig)) == []
    assert len(rig.received("MISSION_COUNT")) == 2
    assert rig.proto.stats["retries"] == 1 and rig.proto.last_op["retries"] == 1
    assert rig.proto.last_op["ok"] is True


def test_upload_recovers_from_a_lost_item():
    # The companion timeout is shorter than the vehicle's own re-request period,
    # so the companion is the side that retransmits.
    rig = Rig(timeout_s=0.5)
    rig.server.drop["MISSION_ITEM_INT"] = 1
    items = sample_items()
    rig.proto.upload(to_wire(items, HOME))
    assert items_match(items, stored(rig)) == []
    assert [msg.seq for msg in rig.received("MISSION_ITEM_INT")][:2] == [0, 0]
    assert rig.proto.stats["retries"] >= 1 and rig.proto.last_op["retries"] >= 1


def test_upload_serves_a_repeated_request_from_the_vehicle(rig):
    # The vehicle loses an item and asks for it again on its own timer.
    rig.server.drop["MISSION_ITEM_INT"] = 1
    rig.proto.timeout_s = 3.0
    items = sample_items()
    rig.proto.upload(to_wire(items, HOME))
    assert items_match(items, stored(rig)) == []
    requests = [seq for _, direction, kind, seq in rig.proto.wire_log if direction == "rx" and kind == "MISSION_REQUEST_INT"]
    assert requests[:2] == [0, 0]
    assert rig.proto.stats["retries"] == 0


def test_upload_serves_duplicate_and_out_of_order_requests(rig):
    wire = to_wire(sample_items(), HOME)
    replayed = []

    def replay(msg):
        # After item 2 arrives the vehicle asks for item 1 again, then carries on.
        if msg.get_type() == "MISSION_ITEM_INT" and msg.seq == 2 and not replayed:
            replayed.append(True)
            rig.vehicle_mav.mission_request_int_send(GCS[0], GCS[1], 1, 0)

    rig.on_vehicle_rx = replay
    assert rig.proto.upload(wire) == {"count": len(wire)}
    sent = [msg.seq for msg in rig.received("MISSION_ITEM_INT")]
    assert sent.count(1) == 2
    assert len(rig.server.items) == len(wire)
    assert items_match(sample_items(), stored(rig)) == []


def test_upload_to_a_silent_vehicle_times_out_after_the_retry_budget():
    rig = Rig(timeout_s=0.5, max_retries=3)
    rig.server.silent = True
    rig.server.drop["MISSION_COUNT"] = 100
    with pytest.raises(LinkOpError) as caught:
        rig.proto.upload(to_wire(sample_items(), HOME))
    error = caught.value
    assert isinstance(error, LinkTimeout) and error.code == "TIMEOUT"
    assert error.detail == {"phase": "COUNT", "seq": 0, "retries": 3}
    assert error.to_dict()["ok"] is False and "timed out" in error.message
    # One original and three retransmissions, then the transfer is cancelled.
    assert len(rig.received("MISSION_COUNT")) == 4
    rig.tick()
    (cancel,) = rig.received("MISSION_ACK")
    assert cancel.type == m.MAV_MISSION_OPERATION_CANCELLED
    assert rig.proto.stats["failures"] == 1 and rig.proto.stats["retries"] == 4
    assert rig.proto.last_op["ok"] is False and rig.proto.last_op["code"] == "TIMEOUT"
    assert not rig.proto.busy


def test_upload_overall_timeout_fails_even_while_retries_remain():
    rig = Rig(timeout_s=1.0, max_retries=50)
    rig.server.drop["MISSION_COUNT"] = 1000
    with pytest.raises(LinkTimeout) as caught:
        rig.proto.upload(to_wire(sample_items(), HOME), timeout_s=3.0)
    assert caught.value.code == "TIMEOUT" and caught.value.detail["phase"] == "COUNT"
    assert rig.t < 4.0
    assert not rig.proto.busy and not rig.proto.gate.busy


@pytest.mark.parametrize(
    "result,name",
    [
        (m.MAV_MISSION_NO_SPACE, "NO_SPACE"),
        (m.MAV_MISSION_DENIED, "DENIED"),
        (m.MAV_MISSION_UNSUPPORTED_FRAME, "UNSUPPORTED_FRAME"),
        (m.MAV_MISSION_ERROR, "ERROR"),
    ],
)
def test_upload_rejected_by_the_vehicle_names_the_mission_result(rig, result, name):
    rig.server.reject_upload = result
    with pytest.raises(MissionProtocolError) as caught:
        rig.proto.upload(to_wire(sample_items(), HOME))
    error = caught.value
    assert error.code == "REJECTED" and error.detail["result"] == name and name in error.message
    assert error.to_dict() == {"ok": False, "code": "REJECTED", "message": error.message, "detail": error.detail}
    assert rig.server.items == [] and rig.server.uploads_completed == 0
    assert rig.proto.last_op["code"] == "REJECTED" and rig.proto.stats["failures"] == 1
    # The next upload works: the rejection left no state behind.
    rig.proto.upload(to_wire(sample_items(), HOME))
    assert rig.server.uploads_completed == 1


def test_upload_rejected_in_the_middle_of_the_transfer(rig):
    def reject(msg):
        if msg.get_type() == "MISSION_ITEM_INT" and msg.seq == 2:
            rig.server._receiving = False
            rig.vehicle_mav.mission_ack_send(GCS[0], GCS[1], m.MAV_MISSION_INVALID_PARAM5_X, 0)

    rig.on_vehicle_rx = reject
    with pytest.raises(MissionProtocolError) as caught:
        rig.proto.upload(to_wire(sample_items(), HOME))
    assert caught.value.code == "REJECTED"
    # The vehicle had already asked for item 3 when it gave up.
    assert caught.value.detail == {"result": "INVALID_PARAM5_X", "seq": 3}
    assert rig.server.uploads_completed == 0


def test_upload_fails_when_the_vehicle_acknowledges_too_early(rig):
    rig.server.drop["MISSION_COUNT"] = 1

    def early_ack(msg):
        if msg.get_type() == "MISSION_COUNT":
            rig.vehicle_mav.mission_ack_send(GCS[0], GCS[1], m.MAV_MISSION_ACCEPTED, 0)

    rig.on_vehicle_rx = early_ack
    with pytest.raises(MissionProtocolError) as caught:
        rig.proto.upload(to_wire(sample_items(), HOME))
    assert caught.value.code == "INCOMPLETE"
    assert "0 of 8" in caught.value.message


def test_upload_fails_when_the_vehicle_requests_an_item_that_does_not_exist(rig):
    rig.server.drop["MISSION_COUNT"] = 1

    def bad_request(msg):
        if msg.get_type() == "MISSION_COUNT":
            rig.vehicle_mav.mission_request_int_send(GCS[0], GCS[1], 99, 0)

    rig.on_vehicle_rx = bad_request
    with pytest.raises(MissionProtocolError) as caught:
        rig.proto.upload(to_wire(sample_items(), HOME))
    assert caught.value.code == "INVALID_SEQUENCE" and "99" in caught.value.message
    assert not rig.received("MISSION_ITEM_INT")


def test_empty_upload_is_refused_before_anything_is_sent(rig):
    with pytest.raises(MissionProtocolError) as caught:
        rig.proto.upload([])
    assert caught.value.code == "EMPTY_MISSION"
    rig.tick()
    assert rig.vehicle_rx == [] and len(rig.proto.wire_log) == 0


def test_messages_for_other_mission_types_are_ignored(rig):
    wire = to_wire(sample_items(), HOME)

    def fence_noise(msg):
        if msg.get_type() == "MISSION_ITEM_INT" and msg.seq == 1:
            # A fence transfer result must not end the mission upload.
            rig.vehicle_mav.mission_ack_send(GCS[0], GCS[1], m.MAV_MISSION_DENIED, 1)

    rig.on_vehicle_rx = fence_noise
    assert rig.proto.upload(wire) == {"count": len(wire)}


# Download ------------------------------------------------------------------


def test_download_reads_back_exactly_what_was_uploaded(rig):
    items = sample_items(extra_waypoints=20)
    wire = to_wire(items, HOME)
    rig.proto.upload(wire)
    back = rig.proto.download()
    assert [item.seq for item in back] == list(range(len(wire)))
    home, readback = from_wire(back)
    assert items_match(items, readback) == []
    assert (home.lat, home.lon, home.alt_m) == pytest.approx((HOME.lat, HOME.lon, HOME.alt_m), abs=1e-7)
    for sent, got in zip(wire, back):
        assert (got.frame, got.command, got.x, got.y, got.autocontinue) == (sent.frame, sent.command, sent.x, sent.y, 1)
        assert (got.param1, got.param2, got.param3, got.param4, got.z) == pytest.approx(
            (sent.param1, sent.param2, sent.param3, sent.param4, sent.z)
        )
    rig.tick()  # deliver the closing MISSION_ACK
    assert rig.proto.stats["downloads"] == 1 and rig.server.downloads_served == 1
    assert rig.proto.last_op["kind"] == "download" and rig.proto.last_op["items"] == len(wire)
    kinds = rig.wire_kinds("tx")
    assert kinds.count("MISSION_REQUEST_LIST") == 1 and kinds.count("MISSION_REQUEST_INT") == len(wire)
    assert kinds[-1] == "MISSION_ACK" and "MISSION_REQUEST" not in kinds


def test_download_of_an_empty_mission_returns_nothing_and_acknowledges(rig):
    assert rig.proto.download() == []
    rig.tick()
    (ack,) = rig.received("MISSION_ACK")
    assert ack.type == m.MAV_MISSION_ACCEPTED
    assert not rig.received("MISSION_REQUEST_INT")
    assert from_wire([]) == (None, [])


def test_download_recovers_from_lost_requests(rig):
    items = sample_items()
    rig.proto.upload(to_wire(items, HOME))
    rig.server.drop["MISSION_REQUEST_LIST"] = 1
    rig.server.drop["MISSION_REQUEST_INT"] = 1
    _, readback = from_wire(rig.proto.download())
    assert items_match(items, readback) == []
    assert len(rig.received("MISSION_REQUEST_LIST")) == 2
    assert rig.proto.last_op["retries"] == 2 and rig.proto.stats["legacy_fallbacks"] == 0
    # A single lost request does not switch the transfer to the legacy form.
    assert not rig.received("MISSION_REQUEST")


def test_download_falls_back_to_the_legacy_request():
    rig = Rig(timeout_s=0.5, int_fallback_after=2)
    items = sample_items()
    rig.proto.upload(to_wire(items, HOME))
    rig.server.answer_request_int = False
    back = rig.proto.download()
    assert len(back) == len(items) + 1
    assert rig.proto.stats["legacy_fallbacks"] == 1
    # Two INT requests went unanswered, every item then came through the legacy form.
    assert len(rig.received("MISSION_REQUEST_INT")) == 2
    assert [msg.seq for msg in rig.received("MISSION_REQUEST")] == list(range(len(back)))
    _, readback = from_wire(back)
    assert [item.command for item in readback] == [item.command for item in items]
    # MISSION_ITEM carries float32 degrees: positions agree to about a metre, not to 1e-7.
    for want, got in zip(items, readback):
        assert (got.lat, got.lon) == pytest.approx((want.lat, want.lon), abs=2e-5)
        assert (got.alt_m, got.hold_s, got.turns, got.radius_m, got.time_s, got.speed_ms) == pytest.approx(
            (want.alt_m, want.hold_s, want.turns, want.radius_m, want.time_s, want.speed_ms)
        )


def test_download_ignores_a_duplicate_item(rig):
    items = sample_items()
    rig.proto.upload(to_wire(items, HOME))
    repeated = []

    def duplicate(msg):
        if msg.get_type() == "MISSION_REQUEST_INT" and msg.seq == 2 and not repeated:
            repeated.append(True)
            first = rig.server.items[1]
            rig.vehicle_mav.mission_item_int_send(
                GCS[0], GCS[1], 1, first["frame"], first["command"], 0, 1, 0.0, 0.0, 0.0, 0.0, 1, 1, 99.0, 0
            )

    rig.on_vehicle_rx = duplicate
    back = rig.proto.download()
    assert repeated and len(back) == len(items) + 1
    assert items_match(items, from_wire(back)[1]) == []


def test_download_from_a_silent_vehicle_times_out():
    rig = Rig(timeout_s=0.5, max_retries=2)
    rig.server.silent = True
    with pytest.raises(LinkTimeout) as caught:
        rig.proto.download()
    assert caught.value.detail["phase"] == "LIST" and caught.value.detail["retries"] == 2
    assert len(rig.received("MISSION_REQUEST_LIST")) == 3
    assert rig.proto.last_op["kind"] == "download" and rig.proto.last_op["code"] == "TIMEOUT"


def test_download_that_stalls_between_items_times_out_with_the_sequence():
    rig = Rig(timeout_s=0.5, max_retries=2)
    rig.proto.upload(to_wire(sample_items(), HOME))

    def stall(msg):
        if msg.get_type() == "MISSION_REQUEST_INT" and msg.seq == 2:
            rig.server.silent = True

    rig.on_vehicle_rx = stall
    with pytest.raises(LinkTimeout) as caught:
        rig.proto.download()
    assert caught.value.detail["phase"] == "ITEMS" and caught.value.detail["seq"] == 3


def test_download_refuses_an_absurd_item_count(rig):
    rig.server.drop["MISSION_REQUEST_LIST"] = 1

    def huge(msg):
        if msg.get_type() == "MISSION_REQUEST_LIST":
            rig.vehicle_mav.mission_count_send(GCS[0], GCS[1], 5000, 0)

    rig.on_vehicle_rx = huge
    with pytest.raises(MissionProtocolError) as caught:
        rig.proto.download()
    assert caught.value.code == "TOO_MANY_ITEMS"


def test_download_refused_by_the_vehicle(rig):
    rig.server.drop["MISSION_REQUEST_LIST"] = 1

    def refuse(msg):
        if msg.get_type() == "MISSION_REQUEST_LIST":
            rig.vehicle_mav.mission_ack_send(GCS[0], GCS[1], m.MAV_MISSION_DENIED, 0)

    rig.on_vehicle_rx = refuse
    with pytest.raises(MissionProtocolError) as caught:
        rig.proto.download()
    assert caught.value.code == "REJECTED" and caught.value.detail["result"] == "DENIED"


# Clear and set current -----------------------------------------------------


def test_clear_erases_the_stored_mission(rig):
    rig.proto.upload(to_wire(sample_items(), HOME))
    assert rig.proto.clear() == {"cleared": True}
    assert rig.server.items == [] and rig.proto.stats["clears"] == 1
    assert rig.proto.download() == []
    assert rig.proto.last_op["kind"] == "download"


def test_clear_retries_a_lost_request(rig):
    rig.proto.upload(to_wire(sample_items(), HOME))
    rig.server.drop["MISSION_CLEAR_ALL"] = 2
    assert rig.proto.clear() == {"cleared": True}
    assert len(rig.received("MISSION_CLEAR_ALL")) == 3 and rig.proto.last_op["retries"] == 2
    assert rig.server.items == []


def test_clear_times_out_on_a_silent_vehicle():
    rig = Rig(timeout_s=0.5, max_retries=1)
    rig.server.silent = True
    with pytest.raises(LinkTimeout):
        rig.proto.clear()
    assert len(rig.received("MISSION_CLEAR_ALL")) == 2
    # A clear is not a transfer: no cancel acknowledgement goes out.
    rig.tick()
    assert not rig.received("MISSION_ACK")


def test_set_current_waits_for_mission_current(rig):
    rig.proto.upload(to_wire(sample_items(), HOME))
    assert rig.proto.set_current(3) == {"seq": 3}
    assert rig.server.current == 3 and rig.proto.stats["set_currents"] == 1
    (request,) = rig.received("MISSION_SET_CURRENT")
    assert request.seq == 3
    assert rig.proto.last_op["kind"] == "set_current" and rig.proto.last_op["ok"] is True


def test_set_current_beyond_the_mission_is_rejected_by_the_vehicle(rig):
    rig.proto.upload(to_wire(sample_items(), HOME))
    with pytest.raises(MissionProtocolError) as caught:
        rig.proto.set_current(50)
    assert caught.value.code == "REJECTED" and caught.value.detail["result"] == "INVALID_SEQUENCE"
    assert rig.server.current == 0


def test_upload_survives_an_invalid_sequence_answer_to_a_repeated_item(rig):
    """ArduPilot answers a repeated item with INVALID_SEQUENCE and keeps the upload open."""
    sent = []

    def answer(msg):
        if msg.get_type() == "MISSION_ITEM_INT" and msg.seq == 3 and not sent:
            sent.append(msg.seq)
            rig.vehicle_mav.mission_ack_send(GCS[0], GCS[1], m.MAV_MISSION_INVALID_SEQUENCE, 0)

    rig.on_vehicle_rx = answer
    wire = to_wire(sample_items(), HOME)
    assert rig.proto.upload(wire) == {"count": len(wire)}
    assert sent == [3] and len(rig.server.items) == len(wire)


def test_set_current_rejects_a_negative_sequence_locally(rig):
    with pytest.raises(MissionProtocolError) as caught:
        rig.proto.set_current(-1)
    assert caught.value.code == "INVALID_SEQUENCE"
    rig.tick()
    assert rig.vehicle_rx == []


def test_set_current_falls_back_to_the_command_form():
    """A vehicle that ignores MISSION_SET_CURRENT still takes MAV_CMD_DO_SET_MISSION_CURRENT."""
    sim = KinematicVehicleSim()
    clock = [0.0]
    client = MavlinkClient(connection=sim.link, clock=lambda: clock[0])

    def pump(event, timeout_s):
        end = clock[0] + timeout_s
        while clock[0] < end and not event.is_set():
            clock[0] += 0.05
            sim.advance_to(clock[0])
            client.poll()
            proto.step(clock[0])
        return event.is_set()

    proto = MissionProtocol(client, lambda: clock[0], timeout_s=0.5, waiter=pump)
    client.listeners.append(proto.handle)
    home = HomePoint(sim.home_lat, sim.home_lon, sim.home_alt_m)
    proto.upload(to_wire(sample_items(), home))
    assert len(sim.missions.items) == len(sample_items()) + 1
    sim.missions.drop["MISSION_SET_CURRENT"] = 100
    assert proto.set_current(4) == {"seq": 4}
    assert sim.missions.current == 4
    sent = [kind for _, direction, kind, _ in proto.wire_log if direction == "tx"]
    assert sent.count("MISSION_SET_CURRENT") == 2 and "COMMAND_LONG" in sent
    assert proto.last_op["retries"] >= 2


# Idle behaviour and serialization -----------------------------------------


def test_nothing_is_sent_while_no_operation_is_active(rig):
    for _ in range(5):
        rig.tick()
    # Unsolicited protocol traffic from the vehicle gets no answer.
    rig.vehicle_mav.mission_request_int_send(GCS[0], GCS[1], 0, 0)
    rig.vehicle_mav.mission_request_send(GCS[0], GCS[1], 1, 0)
    rig.vehicle_mav.mission_count_send(GCS[0], GCS[1], 4, 0)
    rig.vehicle_mav.mission_ack_send(GCS[0], GCS[1], m.MAV_MISSION_ERROR, 0)
    rig.vehicle_mav.mission_current_send(2)
    for _ in range(60):
        rig.tick()
    assert rig.vehicle_rx == []
    assert len(rig.proto.wire_log) == 0 and not rig.proto.busy
    assert rig.proto.stats["retries"] == 0 and rig.proto.stats["failures"] == 0
    assert rig.proto.last_op == {}
    # The telemetry store still saw the stream.
    assert rig.client.state.mission_seq == 2


def test_step_and_handle_are_inert_after_an_operation_finishes(rig):
    rig.proto.upload(to_wire(sample_items(), HOME))
    seen = len(rig.vehicle_rx)
    logged = len(rig.proto.wire_log)
    rig.vehicle_mav.mission_request_int_send(GCS[0], GCS[1], 0, 0)
    for _ in range(80):
        rig.tick()
    assert len(rig.vehicle_rx) == seen and len(rig.proto.wire_log) == logged


def test_concurrent_callers_are_serialized_and_never_interleave():
    rig = Rig(waiter=lambda event, timeout_s: event.wait(10.0))
    stop = threading.Event()
    loop = rig.run_loop(stop)
    missions = [sample_items(extra_waypoints=n) for n in (4, 9, 14)]
    results: dict[int, object] = {}
    start = threading.Barrier(len(missions) + 1)

    def uploader(index: int) -> None:
        start.wait(5.0)
        try:
            results[index] = rig.proto.upload(to_wire(missions[index], HOME))
        except Exception as exc:  # noqa: BLE001 - reported through the assertion below
            results[index] = exc

    def downloader() -> None:
        start.wait(5.0)
        try:
            results[99] = rig.proto.download()
        except Exception as exc:  # noqa: BLE001
            results[99] = exc

    threads = [threading.Thread(target=uploader, args=(i,)) for i in range(len(missions))]
    threads.append(threading.Thread(target=downloader))
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(20.0)
    stop.set()
    loop.join(5.0)
    assert not any(thread.is_alive() for thread in threads)

    for index, mission in enumerate(missions):
        assert results[index] == {"count": len(mission) + 1}
    assert isinstance(results[99], list)
    assert rig.proto.gate.max_concurrent == 1 and rig.proto.gate.entered == 4
    assert rig.proto.stats["uploads"] == 3 and rig.proto.stats["downloads"] == 1
    assert rig.proto.stats["failures"] == 0 and rig.server.uploads_completed == 3
    assert not rig.proto.busy and not rig.proto.gate.busy

    # Each transfer runs from its opening message to its closing message with
    # no message of another transfer in between.
    log = [(direction, kind) for _, direction, kind, _ in rig.proto.wire_log]
    opens = [i for i, entry in enumerate(log) if entry in (("tx", "MISSION_COUNT"), ("tx", "MISSION_REQUEST_LIST"))]
    assert len(opens) == 4
    for begin, end in zip(opens, opens[1:] + [len(log)]):
        block = log[begin:end]
        if block[0] == ("tx", "MISSION_COUNT"):
            assert block[-1] == ("rx", "MISSION_ACK")
            assert set(block[1:-1]) == {("rx", "MISSION_REQUEST_INT"), ("tx", "MISSION_ITEM_INT")}
        else:
            assert block[-1] == ("tx", "MISSION_ACK")
            assert set(block[1:-1]) <= {("rx", "MISSION_COUNT"), ("tx", "MISSION_REQUEST_INT"), ("rx", "MISSION_ITEM_INT")}
    # The vehicle holds one of the three missions, whole.
    assert len(rig.server.items) - 1 in {len(mission) for mission in missions}
    final = stored(rig)
    assert any(items_match(mission, final) == [] for mission in missions)


def test_a_caller_that_cannot_get_the_link_in_time_gets_busy():
    rig = Rig(waiter=lambda event, timeout_s: event.wait(10.0), timeout_s=5.0)
    rig.proto.gate.queue_timeout_s = 0.05
    rig.server.silent = True
    rig.server.drop["MISSION_COUNT"] = 100
    stop = threading.Event()
    loop = rig.run_loop(stop)
    first: dict[str, object] = {}

    def slow_upload() -> None:
        try:
            first["result"] = rig.proto.upload(to_wire(sample_items(), HOME))
        except LinkOpError as exc:
            first["result"] = exc

    thread = threading.Thread(target=slow_upload)
    thread.start()
    deadline = time.monotonic() + 5.0
    while not rig.proto.busy and time.monotonic() < deadline:
        time.sleep(0.001)
    assert rig.proto.busy and rig.proto.gate.busy
    with pytest.raises(LinkBusy) as caught:
        rig.proto.download()
    assert caught.value.code == "BUSY" and "mission protocol" in caught.value.message
    # Let the first transfer finish, then the link is free again.
    rig.server.silent = False
    rig.server.drop.clear()
    rig.proto.timeout_s = 0.2
    thread.join(20.0)
    assert not thread.is_alive()
    assert first["result"] == {"count": len(sample_items()) + 1}
    assert rig.proto.gate.max_concurrent == 1
    assert isinstance(rig.proto.download(), list)
    stop.set()
    loop.join(5.0)


def test_protocol_runs_on_the_bench_vehicle_through_the_stack(stack):
    """SimStack wiring: the orchestrator owns a MissionProtocol and pumps it while waiting."""
    stack.run(1.5)
    state = stack.orch.state
    home = HomePoint(state.home_lat, state.home_lon, state.home_alt_m)
    items = [
        MissionItem("TAKEOFF", alt_m=6.0),
        MissionItem("WAYPOINT", lat=home.lat + 1e-4, lon=home.lon, alt_m=6.0),
        MissionItem("RTL"),
    ]
    assert stack.orch.mission.upload(to_wire(items, home)) == {"count": 4}
    assert items_match(items, from_wire(stack.orch.mission.download())[1]) == []
    assert stack.orch.mission.clear() == {"cleared": True}
    assert stack.sim.missions.items == []
