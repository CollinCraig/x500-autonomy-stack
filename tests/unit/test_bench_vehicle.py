"""Ground-station features of the kinematic bench vehicle.

Mission storage and AUTO execution, global fly-to targets, speed changes, the
parameter table and the RC, vibration and global position streams. The bench
vehicle is a console preview model: these tests pin down that it behaves
consistently, not that it flies like an autopilot.
"""

import math
import threading

import pytest

from x500_companion.geometry import latlon_from_ne, ne_from_latlon, wrap_pi
from x500_companion.mavlink_client import MASK_POSITION, MavlinkClient
from x500_companion.mission import HomePoint, MissionItem, MissionProtocol, MissionProtocolError, to_wire
from x500_companion.rc import decode_rc
from x500_companion.sim.default_params import BENCH_PARAMS
from x500_companion.sim.kinematic_vehicle import KinematicVehicleSim
from x500_companion.sim.loopback import mavlink2 as m

MISSION_NO_MISSION, MISSION_NOT_STARTED, MISSION_ACTIVE, MISSION_COMPLETE = 1, 2, 3, 5


class Bench:
    """Bench vehicle, companion client and mission protocol on one stepped clock."""

    def __init__(self):
        self.t = 0.0
        self.sim = KinematicVehicleSim()
        self.home = HomePoint(self.sim.home_lat, self.sim.home_lon, self.sim.home_alt_m)
        self.client = MavlinkClient(connection=self.sim.link, clock=lambda: self.t)
        self.proto = MissionProtocol(self.client, lambda: self.t, waiter=self.pump)
        self.client.listeners.append(self.proto.handle)
        self.log: list[tuple[float, object]] = []
        self.client.listeners.append(lambda msg, now: self.log.append((now, msg)))
        self.track: list[tuple[float, float, float, float, float]] = []

    def tick(self, dt: float = 0.05) -> None:
        self.t += dt
        self.sim.advance_to(self.t)
        self.client.poll()
        self.proto.step(self.t)
        sim = self.sim
        self.track.append((self.t, sim.north, sim.east, sim.altitude_m, math.hypot(sim.vn, sim.ve)))

    def pump(self, event: threading.Event, timeout_s: float) -> bool:
        end = self.t + timeout_s
        while self.t < end and not event.is_set():
            self.tick()
        return event.is_set()

    def run(self, seconds: float, until=None) -> bool:
        end = self.t + seconds
        while self.t < end - 1e-9:
            self.tick()
            if until is not None and until():
                return True
        return False

    def at(self, north: float, east: float) -> tuple[float, float]:
        return latlon_from_ne(north, east, self.home.lat, self.home.lon)

    def waypoint(self, north: float, east: float, alt_m: float, **fields) -> MissionItem:
        lat, lon = self.at(north, east)
        return MissionItem("WAYPOINT", lat=lat, lon=lon, alt_m=alt_m, **fields)

    def upload(self, items: list[MissionItem]) -> None:
        self.proto.upload(to_wire(items, self.home))

    def messages(self, kind: str) -> list:
        return [msg for _, msg in self.log if msg.get_type() == kind]

    def times(self, kind: str, **fields) -> list[float]:
        return [
            t for t, msg in self.log
            if msg.get_type() == kind and all(getattr(msg, name) == value for name, value in fields.items())
        ]

    def ack(self, command: int) -> int | None:
        results = [result for _, cmd, result in self.client.acks if cmd == command]
        return results[-1] if results else None

    def texts(self) -> list[str]:
        return [text for _, _, text in self.client.state.statustext]

    def nearest(self, north: float, east: float) -> float:
        return min(math.hypot(n - north, e - east) for _, n, e, _, _ in self.track)

    def start_mission(self) -> None:
        self.client.arm()
        self.run(0.2)
        self.client.mission_start()
        self.run(0.2)


@pytest.fixture()
def bench():
    rig = Bench()
    rig.run(1.2)
    return rig


def distinct(values: list) -> list:
    out: list = []
    for value in values:
        if not out or out[-1] != value:
            out.append(value)
    return out


# Streams -------------------------------------------------------------------


def test_ground_station_streams_at_their_default_rates(bench):
    start = len(bench.log)
    bench.run(10.0)
    counts: dict[str, int] = {}
    for _, msg in bench.log[start:]:
        counts[msg.get_type()] = counts.get(msg.get_type(), 0) + 1
    for kind, rate in (("GLOBAL_POSITION_INT", 5.0), ("VFR_HUD", 5.0), ("RC_CHANNELS", 5.0), ("MISSION_CURRENT", 2.0), ("VIBRATION", 2.0)):
        assert counts[kind] == pytest.approx(10.0 * rate, abs=2), kind
    # The companion can change a rate.
    bench.client.set_message_interval(m.MAVLINK_MSG_ID_VIBRATION, 10.0)
    bench.client.set_message_interval(m.MAVLINK_MSG_ID_RC_CHANNELS, 0.0)
    bench.run(0.5)
    start = len(bench.log)
    bench.run(5.0)
    kinds = [msg.get_type() for _, msg in bench.log[start:]]
    assert kinds.count("VIBRATION") == pytest.approx(50, abs=3) and kinds.count("RC_CHANNELS") == 0


def test_global_position_and_hud_follow_the_vehicle(bench):
    bench.sim.place_airborne(12.0, -7.0, 6.0, yaw=1.0)
    bench.run(1.0)
    position = bench.messages("GLOBAL_POSITION_INT")[-1]
    lat, lon = bench.at(12.0, -7.0)
    assert (position.lat * 1e-7, position.lon * 1e-7) == pytest.approx((lat, lon), abs=2e-7)
    assert position.relative_alt == pytest.approx(6000, abs=20) and position.alt == pytest.approx(590000, abs=20)
    assert position.hdg == pytest.approx(math.degrees(1.0) * 100.0, abs=2)
    hud = bench.messages("VFR_HUD")[-1]
    assert hud.heading == 57 and hud.alt == pytest.approx(590.0, abs=0.05) and hud.groundspeed == pytest.approx(0.0, abs=0.01)
    assert hud.climb == pytest.approx(0.0, abs=0.01) and 30 <= hud.throttle <= 45
    state = bench.client.state
    assert state.position_known and state.latlon == pytest.approx((lat, lon), abs=2e-7)
    assert state.alt_msl_m == pytest.approx(590.0, abs=0.05) and state.heading_deg == pytest.approx(math.degrees(1.0), abs=0.5)
    north, east = ne_from_latlon(state.latlon[0], state.latlon[1], bench.home.lat, bench.home.lon)
    assert (north, east) == pytest.approx((12.0, -7.0), abs=0.03)
    # The breadcrumb trail has started.
    assert len(state.trail) >= 1


def test_hud_throttle_is_zero_on_the_ground(bench):
    hud = bench.messages("VFR_HUD")[-1]
    assert hud.throttle == 0 and hud.alt == pytest.approx(584.0, abs=0.01)
    heading = bench.messages("GLOBAL_POSITION_INT")[-1].hdg
    assert heading == 0


def test_rc_channels_stream_and_decode(bench):
    rc = bench.messages("RC_CHANNELS")[-1]
    assert rc.chancount == 8 and rc.rssi == 255
    assert [getattr(rc, "chan%d_raw" % i) for i in range(1, 19)] == [1500, 1500, 1000, 1500, 1165, 1000, 1500, 1500] + [0] * 10
    state = bench.client.state
    assert state.rc_channels == [1500, 1500, 1000, 1500, 1165, 1000, 1500, 1500] and state.to_dict(bench.t)["rc_valid"]
    decoded = decode_rc(state.rc_channels, bench.sim.params)
    assert decoded["mapping_source"] == "parameters"
    assert decoded["mode_switch"] == {"channel": 5, "pwm": 1165, "position": 1, "positions": 6, "mode": "STABILIZE"}
    assert decoded["kill_switch"] == {"channel": 6, "pwm": 1000, "active": False, "state": "SAFE"}
    # The pilot moves the mode switch and pulls the kill switch.
    bench.sim.rc[4] = 1685
    bench.sim.rc[5] = 1900
    bench.run(0.5)
    decoded = decode_rc(bench.client.state.rc_channels, bench.sim.params)
    assert decoded["mode_switch"]["position"] == 5 and decoded["mode_switch"]["mode"] == "LOITER"
    assert decoded["kill_switch"]["state"] == "KILL ACTIVE"


def test_rc_throttle_follows_the_vehicle_unless_it_is_set_by_hand(bench):
    assert bench.client.state.rc_channels[2] == 1000
    bench.sim.place_airborne(0.0, 0.0, 5.0)
    bench.run(1.0)
    assert bench.client.state.rc_channels[2] == 1500
    bench.client.send_position_target(0.0, 0.0, -12.0)
    bench.run(1.5)
    assert bench.client.state.rc_channels[2] > 1700  # climbing
    bench.sim.rc_auto_throttle = False
    bench.sim.rc[2] = 1234
    bench.run(0.5)
    assert bench.client.state.rc_channels[2] == 1234


def test_vibration_stream(bench):
    idle = bench.messages("VIBRATION")[-1]
    assert (idle.vibration_x, idle.vibration_y, idle.vibration_z) == pytest.approx((0.02, 0.02, 0.03))
    assert (idle.clipping_0, idle.clipping_1, idle.clipping_2) == (0, 0, 0)
    assert bench.client.state.vib_rms == pytest.approx(math.sqrt((0.02**2 + 0.02**2 + 0.03**2) / 3.0), abs=1e-6)
    bench.sim.place_airborne(0.0, 0.0, 5.0)
    bench.run(2.0)
    hover = bench.client.state.vib_rms
    assert 0.8 < hover < 3.0
    # Manoeuvring shakes more than hovering.
    bench.client.send_position_target(30.0, 0.0, -5.0)
    peak = 0.0
    for _ in range(40):
        bench.tick()
        peak = max(peak, bench.client.state.vib_rms)
    assert peak > hover * 1.2
    assert bench.sim.vibration() == pytest.approx(
        (bench.client.state.vib_x, bench.client.state.vib_y, bench.client.state.vib_z), abs=1.0
    )


def test_a_silent_vehicle_sends_nothing(bench):
    bench.sim.silent = True
    bench.run(0.2)
    start = len(bench.log)
    bench.client.param_request_list()
    bench.client.param_request("RTL_ALT")
    bench.client.set_mode("AUTO")
    bench.run(3.0)
    assert bench.log[start:] == []


# Parameters ----------------------------------------------------------------


def test_parameter_list_is_streamed_in_batches(bench):
    bench.client.param_request_list()
    names = sorted(BENCH_PARAMS)
    seen: list = []
    batches: list[int] = []
    for _ in range(8):
        bench.sim.step(0.02)
        batch = [msg for msg in bench.client.poll() if msg.get_type() == "PARAM_VALUE"]
        batches.append(len(batch))
        seen.extend(batch)
    assert batches[0] == 25 and sum(batches) == len(names) and batches[-1] == 0
    assert all(count == 25 for count in batches[: len(names) // 25])
    assert [msg.param_id.rstrip("\x00") for msg in seen] == names
    assert [msg.param_index for msg in seen] == list(range(len(names)))
    assert all(msg.param_count == len(names) and msg.param_type == m.MAV_PARAM_TYPE_REAL32 for msg in seen)
    assert bench.client.params == pytest.approx(BENCH_PARAMS)


def test_parameter_read_by_name_and_by_index(bench):
    names = sorted(BENCH_PARAMS)
    bench.client.param_request("RTL_ALT")
    bench.client.param_request_index(0)
    bench.client.param_request_index(len(names) - 1)
    bench.client.param_request("NOT_A_PARAM")
    bench.client.param_request_index(len(names))
    bench.run(0.3)
    values = bench.messages("PARAM_VALUE")
    assert [msg.param_id.rstrip("\x00") for msg in values] == ["RTL_ALT", names[0], names[-1]]
    assert [msg.param_index for msg in values] == [names.index("RTL_ALT"), 0, len(names) - 1]
    assert values[0].param_value == 1500.0


def test_parameter_set_changes_known_parameters_only(bench):
    bench.client.param_set("RTL_ALT", 1200.0)
    bench.client.param_set("NOT_A_PARAM", 5.0)
    bench.run(0.3)
    values = bench.messages("PARAM_VALUE")
    assert len(values) == 1 and values[0].param_id.rstrip("\x00") == "RTL_ALT" and values[0].param_value == 1200.0
    assert bench.sim.params["RTL_ALT"] == 1200.0 and "NOT_A_PARAM" not in bench.sim.params
    # Each vehicle has its own table.
    assert BENCH_PARAMS["RTL_ALT"] == 1500.0 and KinematicVehicleSim().params["RTL_ALT"] == 1500.0


# Mission storage and state -------------------------------------------------


def test_mission_state_follows_the_stored_mission(bench):
    current = bench.messages("MISSION_CURRENT")[-1]
    assert (current.seq, current.total, current.mission_state) == (0, 0, MISSION_NO_MISSION)
    assert bench.client.state.mission_state == "NO_MISSION" and bench.client.state.mission_total == 0
    items = [MissionItem("TAKEOFF", alt_m=5.0), bench.waypoint(10.0, 0.0, 5.0), MissionItem("RTL")]
    bench.upload(items)
    bench.run(1.0)
    assert len(bench.sim.missions.items) == 4 and bench.sim.mission_state == MISSION_NOT_STARTED
    assert (bench.client.state.mission_total, bench.client.state.mission_state) == (3, "NOT_STARTED")
    bench.proto.clear()
    bench.run(1.0)
    assert bench.sim.missions.items == [] and bench.client.state.mission_state == "NO_MISSION"
    assert bench.client.state.mission_total == 0


def test_auto_needs_a_mission_and_mission_start_needs_an_armed_vehicle(bench):
    bench.client.set_mode("AUTO")
    bench.run(0.5)
    assert bench.ack(m.MAV_CMD_DO_SET_MODE) == m.MAV_RESULT_FAILED and bench.sim.mode_name == "STABILIZE"
    assert "Mode change to AUTO failed: no mission" in bench.texts()
    bench.client.arm()
    bench.client.mission_start()
    bench.run(0.5)
    assert bench.ack(m.MAV_CMD_MISSION_START) == m.MAV_RESULT_FAILED and bench.sim.mode_name == "STABILIZE"
    bench.client.arm(False)
    bench.upload([MissionItem("TAKEOFF", alt_m=5.0), MissionItem("LAND")])
    bench.client.mission_start()
    bench.run(0.5)
    # Stored mission, but disarmed.
    assert bench.ack(m.MAV_CMD_MISSION_START) == m.MAV_RESULT_FAILED and bench.sim.mode_name == "STABILIZE"
    bench.client.arm()
    bench.run(0.2)
    bench.client.mission_start()
    bench.run(0.5)
    assert bench.ack(m.MAV_CMD_MISSION_START) == m.MAV_RESULT_ACCEPTED and bench.sim.mode_name == "AUTO"
    assert bench.sim.mission_state == MISSION_ACTIVE and bench.sim.missions.current == 1
    assert "Mission: starting at item 1" in bench.texts()


def test_set_current_item_on_the_bench(bench):
    bench.upload([MissionItem("TAKEOFF", alt_m=5.0), bench.waypoint(10.0, 0.0, 5.0), bench.waypoint(10.0, 10.0, 5.0), MissionItem("RTL")])
    assert bench.proto.set_current(3) == {"seq": 3}
    bench.run(0.6)
    assert bench.sim.missions.current == 3 and bench.client.state.mission_seq == 3
    with pytest.raises(MissionProtocolError) as caught:
        bench.proto.set_current(9)
    assert caught.value.code == "REJECTED" and bench.sim.missions.current == 3
    # The command form.
    bench.client.mission_set_current_command(2)
    bench.run(0.6)
    assert bench.ack(m.MAV_CMD_DO_SET_MISSION_CURRENT) == m.MAV_RESULT_ACCEPTED and bench.client.state.mission_seq == 2
    bench.client.mission_set_current_command(40)
    bench.run(0.6)
    assert bench.ack(m.MAV_CMD_DO_SET_MISSION_CURRENT) == m.MAV_RESULT_FAILED and bench.sim.missions.current == 2


# AUTO flight ---------------------------------------------------------------


def test_auto_flies_the_mission_and_lands_at_home(bench):
    items = [
        MissionItem("TAKEOFF", alt_m=5.0),
        MissionItem("DO_CHANGE_SPEED", speed_ms=2.0),
        bench.waypoint(10.0, 0.0, 5.0),
        bench.waypoint(10.0, 10.0, 7.0, hold_s=2.0),
        MissionItem("RTL"),
    ]
    bench.upload(items)
    bench.run(1.0)
    bench.start_mission()
    assert bench.sim.mode_name == "AUTO" and bench.sim.armed
    assert bench.run(120.0, until=lambda: not bench.sim.armed), "the mission did not finish"
    bench.run(1.5)
    # Every item was reached in order, and the progress reports follow.
    assert [msg.seq for msg in bench.messages("MISSION_ITEM_REACHED")] == [1, 2, 3, 4]
    progress = bench.messages("MISSION_CURRENT")
    assert distinct([msg.seq for msg in progress]) == [0, 1, 2, 3, 4, 5]
    assert distinct([msg.mission_state for msg in progress]) == [
        MISSION_NO_MISSION, MISSION_NOT_STARTED, MISSION_ACTIVE, MISSION_COMPLETE
    ]
    assert all(msg.total == 5 for msg in progress if msg.mission_state != MISSION_NO_MISSION)
    # The track goes through both waypoints at the planned heights.
    assert bench.nearest(10.0, 0.0) < 1.1 and bench.nearest(10.0, 10.0) < 1.1
    assert max(alt for _, _, _, alt, _ in bench.track) == pytest.approx(7.0, abs=0.4)
    at_first = min(bench.track, key=lambda p: math.hypot(p[1] - 10.0, p[2]))
    assert at_first[3] == pytest.approx(5.0, abs=0.4)
    # The speed item limits the cruise speed.
    top_speed = max(speed for _, _, _, _, speed in bench.track)
    assert 1.7 < top_speed <= 2.02 and bench.sim.speed_limit_ms == 2.0
    # The hold at the second waypoint lasts at least the commanded two seconds.
    arrived = next(t for t, n, e, alt, _ in bench.track if math.hypot(n - 10.0, e - 10.0) <= 1.0 and abs(alt - 7.0) < 0.5)
    left = bench.times("MISSION_ITEM_REACHED", seq=4)[0]
    assert 1.9 <= left - arrived <= 3.0
    # RTL: back over home, down, disarmed.
    sim = bench.sim
    assert not sim.armed and sim.altitude_m == 0.0 and math.hypot(sim.north, sim.east) < 0.6
    assert sim.mode_name == "AUTO" and sim.mission_state == MISSION_COMPLETE
    state = bench.client.state
    assert (state.mission_state, state.mission_seq, state.mission_reached_seq, state.armed) == ("COMPLETE", 5, 4, False)
    assert "Mission complete" not in bench.texts() and "Disarming motors" in bench.texts()
    assert len(state.trail) > 20


def test_auto_loiter_roi_and_land_in_place(bench):
    centre = (0.0, 8.0)
    lat, lon = bench.at(*centre)
    roi_lat, roi_lon = bench.at(20.0, 0.0)
    items = [
        MissionItem("TAKEOFF", alt_m=4.0),
        MissionItem("ROI", lat=roi_lat, lon=roi_lon, alt_m=0.0),
        MissionItem("LOITER_TIME", lat=lat, lon=lon, alt_m=4.0, time_s=3.0),
        MissionItem("LOITER_TURNS", lat=lat, lon=lon, alt_m=4.0, turns=1.0, radius_m=4.0),
        MissionItem("LAND"),
    ]
    bench.upload(items)
    bench.start_mission()
    assert bench.run(120.0, until=lambda: not bench.sim.armed), "the mission did not finish"
    assert [msg.seq for msg in bench.messages("MISSION_ITEM_REACHED")] == [1, 2, 3, 4]
    assert bench.sim.roi == pytest.approx((20.0, 0.0), abs=0.05)
    # Timed loiter: three seconds over the point before moving on.
    arrived = next(t for t, n, e, alt, _ in bench.track if math.hypot(n - centre[0], e - centre[1]) <= 1.0 and abs(alt - 4.0) < 0.5)
    left = bench.times("MISSION_ITEM_REACHED", seq=3)[0]
    assert 2.9 <= left - arrived <= 4.0
    # Circle: one turn of about 2 pi r / v seconds, on the commanded radius.
    done = bench.times("MISSION_ITEM_REACHED", seq=4)[0]
    assert done - left == pytest.approx(2.0 * math.pi * 4.0 / 3.0, abs=1.0)
    circle = [math.hypot(n - centre[0], e - centre[1]) for t, n, e, _, _ in bench.track if left + 4.0 <= t <= done]
    assert min(circle) > 2.5 and max(circle) < 5.5
    # LAND without a position lands where the vehicle is, not at home.
    sim = bench.sim
    assert not sim.armed and sim.altitude_m == 0.0 and sim.mission_state == MISSION_COMPLETE
    assert 2.0 < math.hypot(sim.north - centre[0], sim.east - centre[1]) < 6.0
    # The nose points at the region of interest.
    bearing = math.atan2(0.0 - sim.east, 20.0 - sim.north)
    assert abs(wrap_pi(sim.yaw - bearing)) < 0.35


def test_auto_land_at_a_position(bench):
    lat, lon = bench.at(-6.0, 4.0)
    bench.upload([MissionItem("TAKEOFF", alt_m=3.0), MissionItem("LAND", lat=lat, lon=lon)])
    bench.start_mission()
    assert bench.run(60.0, until=lambda: not bench.sim.armed)
    assert math.hypot(bench.sim.north + 6.0, bench.sim.east - 4.0) < 0.6 and bench.sim.altitude_m == 0.0
    assert bench.sim.mission_state == MISSION_COMPLETE
    # A finished mission starts again from the first item.
    bench.start_mission()
    assert bench.sim.mode_name == "AUTO" and bench.sim.missions.current == 1 and bench.sim.mission_state == MISSION_ACTIVE


def test_mode_change_pauses_auto_and_auto_resumes_at_the_current_item(bench):
    bench.upload([MissionItem("TAKEOFF", alt_m=5.0), bench.waypoint(15.0, 0.0, 5.0), bench.waypoint(15.0, 15.0, 5.0), MissionItem("RTL")])
    bench.start_mission()
    assert bench.run(40.0, until=lambda: bench.sim.missions.current == 3)
    bench.client.set_mode("GUIDED")
    bench.run(3.0)
    held = (bench.sim.north, bench.sim.east)
    bench.run(2.0)
    assert bench.sim.mode_name == "GUIDED" and bench.sim.armed
    assert math.hypot(bench.sim.north - held[0], bench.sim.east - held[1]) < 0.3
    bench.client.set_mode("AUTO")
    bench.run(0.5)
    assert bench.sim.mode_name == "AUTO" and bench.sim.missions.current == 3
    assert bench.run(80.0, until=lambda: not bench.sim.armed)
    assert bench.nearest(15.0, 15.0) < 1.1 and math.hypot(bench.sim.north, bench.sim.east) < 0.6


def test_clearing_the_mission_in_auto_holds_position(bench):
    bench.upload([MissionItem("TAKEOFF", alt_m=5.0), bench.waypoint(20.0, 0.0, 5.0), MissionItem("RTL")])
    bench.start_mission()
    assert bench.run(40.0, until=lambda: bench.sim.missions.current == 2 and bench.sim.north > 5.0)
    bench.proto.clear()
    bench.run(4.0)
    held = (bench.sim.north, bench.sim.east, bench.sim.altitude_m)
    bench.run(4.0)
    sim = bench.sim
    assert sim.armed and sim.mode_name == "AUTO" and sim.mission_state == MISSION_NO_MISSION
    assert math.hypot(sim.north - held[0], sim.east - held[1]) < 0.3 and sim.altitude_m == pytest.approx(held[2], abs=0.3)
    assert sim.altitude_m == pytest.approx(5.0, abs=0.5)
    assert bench.client.state.mission_state == "NO_MISSION"


def test_a_new_upload_in_auto_restarts_at_the_first_item(bench):
    bench.upload([MissionItem("TAKEOFF", alt_m=5.0), bench.waypoint(20.0, 0.0, 5.0), MissionItem("RTL")])
    bench.start_mission()
    assert bench.run(40.0, until=lambda: bench.sim.missions.current == 2 and bench.sim.north > 5.0)
    bench.upload([MissionItem("TAKEOFF", alt_m=5.0), bench.waypoint(0.0, -10.0, 5.0), MissionItem("RTL")])
    assert bench.run(90.0, until=lambda: not bench.sim.armed), "the new mission did not finish"
    # Sequence 0 is the home position. It is never flown as a waypoint.
    assert max(alt for _, _, _, alt, _ in bench.track) < 6.0
    assert bench.nearest(0.0, -10.0) < 1.1 and bench.nearest(20.0, 0.0) > 5.0
    assert math.hypot(bench.sim.north, bench.sim.east) < 0.6 and bench.sim.mission_state == MISSION_COMPLETE


def test_rewinding_to_sequence_zero_in_auto_restarts_at_the_first_item(bench):
    bench.upload([MissionItem("TAKEOFF", alt_m=5.0), bench.waypoint(12.0, 0.0, 5.0), bench.waypoint(12.0, 8.0, 5.0), MissionItem("RTL")])
    bench.start_mission()
    assert bench.run(40.0, until=lambda: bench.sim.missions.current == 3)
    bench.client.mission_set_current_command(0)
    bench.run(1.0)
    assert bench.ack(m.MAV_CMD_DO_SET_MISSION_CURRENT) == m.MAV_RESULT_ACCEPTED
    assert bench.sim.missions.current >= 1 and bench.sim.mission_state == MISSION_ACTIVE
    assert bench.run(90.0, until=lambda: not bench.sim.armed), "the mission did not finish"
    assert max(alt for _, _, _, alt, _ in bench.track) < 6.0
    # The takeoff and the first waypoint are passed a second time.
    assert [msg.seq for msg in bench.messages("MISSION_ITEM_REACHED")] == [1, 2, 1, 2, 3]
    assert math.hypot(bench.sim.north, bench.sim.east) < 0.6 and bench.sim.mission_state == MISSION_COMPLETE


# Global fly-to and speed ---------------------------------------------------


def test_global_position_target_moves_the_vehicle_in_guided(bench):
    bench.sim.place_airborne(0.0, 0.0, 6.0)
    bench.run(0.5)
    lat, lon = bench.at(12.0, -5.0)
    bench.client.send_position_target_global(lat, lon, 9.0)
    assert bench.run(30.0, until=lambda: math.hypot(bench.sim.north - 12.0, bench.sim.east + 5.0) < 0.2 and abs(bench.sim.altitude_m - 9.0) < 0.2)
    assert bench.sim.target["kind"] == "position"
    assert bench.sim.target["pos"] == pytest.approx((12.0, -5.0, -9.0), abs=0.02)
    assert max(speed for _, _, _, _, speed in bench.track) <= 3.02
    # A heading goes with the target when one is given.
    bench.client.send_position_target_global(lat, lon, 9.0, yaw=-1.0)
    bench.run(4.0)
    assert bench.sim.yaw == pytest.approx(-1.0, abs=0.05)


def test_global_position_target_in_the_absolute_frame(bench):
    bench.sim.place_airborne(0.0, 0.0, 6.0)
    bench.run(0.5)
    lat, lon = bench.at(-4.0, 3.0)
    bench.sim.link.mav.set_position_target_global_int_send(
        0, 1, 1, m.MAV_FRAME_GLOBAL_INT, MASK_POSITION, int(round(lat * 1e7)), int(round(lon * 1e7)),
        bench.home.alt_m + 8.0, 0, 0, 0, 0, 0, 0, 0, 0,
    )
    bench.run(0.2)
    assert bench.sim.target["pos"] == pytest.approx((-4.0, 3.0, -8.0), abs=0.02)


def test_global_position_target_needs_guided_and_an_armed_vehicle(bench):
    lat, lon = bench.at(10.0, 0.0)
    bench.client.send_position_target_global(lat, lon, 5.0)
    bench.run(2.0)
    assert bench.sim.setpoints_received == 1 and bench.sim.target is None and bench.sim.north == 0.0
    bench.sim.place_airborne(0.0, 0.0, 5.0)
    bench.sim.set_mode_name("LOITER")
    bench.client.send_position_target_global(lat, lon, 5.0)
    bench.run(2.0)
    assert bench.sim.setpoints_received == 2 and bench.sim.target is None
    assert math.hypot(bench.sim.north, bench.sim.east) < 0.05
    # A target without a position (velocity only mask) is ignored.
    bench.sim.set_mode_name("GUIDED")
    bench.sim.link.mav.set_position_target_global_int_send(
        0, 1, 1, m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0b0000_1101_1100_0111, int(lat * 1e7), int(lon * 1e7), 5.0,
        1.0, 0, 0, 0, 0, 0, 0, 0,
    )
    bench.run(1.0)
    assert bench.sim.target is None


def test_change_speed_command_limits_guided_and_is_clamped(bench):
    bench.client.change_speed(1.0)
    bench.run(0.3)
    assert bench.ack(m.MAV_CMD_DO_CHANGE_SPEED) == m.MAV_RESULT_ACCEPTED and bench.sim.speed_limit_ms == 1.0
    bench.sim.place_airborne(0.0, 0.0, 5.0)
    lat, lon = bench.at(15.0, 0.0)
    bench.client.send_position_target_global(lat, lon, 5.0)
    bench.run(6.0)
    assert max(speed for _, _, _, _, speed in bench.track) == pytest.approx(1.0, abs=0.02)
    assert 4.0 < bench.sim.north < 6.5
    for asked, limit in ((50.0, 10.0), (0.05, 0.2), (2.5, 2.5)):
        bench.client.change_speed(asked)
        bench.run(0.3)
        assert bench.sim.speed_limit_ms == limit
    bench.client.change_speed(0.0)
    bench.run(0.3)
    assert bench.ack(m.MAV_CMD_DO_CHANGE_SPEED) == m.MAV_RESULT_FAILED and bench.sim.speed_limit_ms == 2.5
    # The limit applies to GUIDED and AUTO only: RTL keeps its own speed.
    bench.client.change_speed(0.5)
    bench.run(0.3)
    start = len(bench.track)
    bench.sim.set_mode_name("RTL")
    bench.run(3.0)
    assert max(speed for _, _, _, _, speed in bench.track[start:]) > 1.5
