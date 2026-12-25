"""Parameter inspector: write guard, list refresh, guarded write and the diff table.

Two vehicles are used. A scripted parameter server with fault hooks covers the
protocol corners (lost list entries, lost requests, a vehicle that refuses a
value). The kinematic bench vehicle covers the end-to-end behaviour the
console relies on. Time is stepped in both.
"""

import math
import threading
import time

import pytest

from x500_companion.battery_profiles import AULINE_LIION, PROFILE_LIION, PROFILE_LIPO, ZEEE_LIPO
from x500_companion.linkops import LinkBusy, LinkOpError, LinkTimeout
from x500_companion.mavlink_client import MavlinkClient
from x500_companion.param_inspector import (
    BLOCKED_NAMES,
    OVERLAY_FILE,
    PARAM_RANGES,
    VALUE_ABS_LIMIT,
    ParamInspector,
    ParamWriteRejected,
    blocked_reason,
    check_write,
    expected_values,
    float32,
    load_overlay,
    values_differ,
)
from x500_companion.sim.default_params import BENCH_PARAMS
from x500_companion.sim.kinematic_vehicle import KinematicVehicleSim
from x500_companion.sim.loopback import LoopbackConnection, mavlink2 as m


def name_of(msg) -> str:
    raw = msg.param_id
    text = raw if isinstance(raw, str) else bytes(raw).decode("ascii", "ignore")
    return text.rstrip("\x00")


class ScriptedVehicle:
    """A parameter server on a loopback link, with fault hooks.

    lost_in_list   indices that never arrive in the answer to PARAM_REQUEST_LIST
    dead           indices that are not answered when asked for by index either
    drop[TYPE]     ignore the next n incoming messages of that type
    readback[name] value reported after a PARAM_SET instead of the stored one
    """

    def __init__(self, params=None, per_tick: int = 12, **options):
        self.t = 0.0
        self.conn = LoopbackConnection()
        self.client = MavlinkClient(connection=self.conn, clock=lambda: self.t)
        self.mav = m.MAVLink(self.conn.from_vehicle, srcSystem=1, srcComponent=1)
        self._parser = m.MAVLink(None)
        self._parser.robust_parsing = True
        self.params = dict(params if params is not None else {"P%03d" % i: float(i) for i in range(60)})
        self.types: dict[str, int] = {}
        self.rx: list = []
        self.silent = False
        self.lost_in_list: set[int] = set()
        self.dead: set[int] = set()
        self.drop: dict[str, int] = {}
        self.readback: dict[str, float] = {}
        self.per_tick = per_tick
        self._queue: list[int] = []
        options.setdefault("waiter", self.pump)
        self.inspector = ParamInspector(self.client, lambda: self.t, **options)
        self.client.listeners.append(self.inspector.handle)
        self._tick_lock = threading.Lock()

    def names(self) -> list[str]:
        return sorted(self.params)

    def _value(self, index: int, value: float | None = None) -> None:
        if self.silent:
            return
        names = self.names()
        name = names[index]
        ptype = self.types.get(name, m.MAV_PARAM_TYPE_REAL32)
        self.mav.param_value_send(name.encode("ascii"), self.params[name] if value is None else value, ptype, len(names), index)

    def _handle(self, msg) -> None:
        kind = msg.get_type()
        self.rx.append(msg)
        if self.drop.get(kind, 0) > 0:
            self.drop[kind] -= 1
            return
        names = self.names()
        if kind == "PARAM_REQUEST_LIST":
            self._queue = [index for index in range(len(names)) if index not in self.lost_in_list]
        elif kind == "PARAM_REQUEST_READ":
            index = int(msg.param_index)
            if index >= 0:
                if index < len(names) and index not in self.dead:
                    self._value(index)
            elif name_of(msg) in self.params:
                self._value(names.index(name_of(msg)))
        elif kind == "PARAM_SET":
            name = name_of(msg)
            if name in self.params:
                if name not in self.readback:
                    self.params[name] = float(msg.param_value)
                self._value(names.index(name), self.readback.get(name))

    def tick(self, dt: float = 0.05) -> None:
        with self._tick_lock:
            self.t += dt
            for msg in self._parser.parse_buffer(self.conn.to_vehicle.read_all()) or []:
                self._handle(msg)
            batch, self._queue = self._queue[: self.per_tick], self._queue[self.per_tick :]
            for index in batch:
                self._value(index)
            self.client.poll()
            self.inspector.step(self.t)

    def pump(self, event: threading.Event, timeout_s: float) -> bool:
        end = self.t + timeout_s
        while self.t < end and not event.is_set():
            self.tick()
        return event.is_set()

    def sent(self, kind: str) -> list:
        return [msg for msg in self.rx if msg.get_type() == kind]

    def run_loop(self, stop: threading.Event) -> threading.Thread:
        def loop() -> None:
            while not stop.is_set():
                self.tick()
                time.sleep(0.0005)

        thread = threading.Thread(target=loop, daemon=True)
        thread.start()
        return thread


class Bench:
    """The kinematic bench vehicle, the companion client and an inspector on one stepped clock."""

    def __init__(self, **options):
        self.t = 0.0
        self.sim = KinematicVehicleSim()
        self.client = MavlinkClient(connection=self.sim.link, clock=lambda: self.t)
        options.setdefault("waiter", self.pump)
        self.inspector = ParamInspector(self.client, lambda: self.t, **options)
        self.client.listeners.append(self.inspector.handle)

    def tick(self, dt: float = 0.05) -> None:
        self.t += dt
        self.sim.advance_to(self.t)
        self.client.poll()
        self.inspector.step(self.t)

    def pump(self, event: threading.Event, timeout_s: float) -> bool:
        end = self.t + timeout_s
        while self.t < end and not event.is_set():
            self.tick()
        return event.is_set()

    def disarmed(self) -> bool:
        return self.sim.armed


@pytest.fixture()
def vehicle():
    return ScriptedVehicle()


@pytest.fixture()
def bench():
    rig = Bench()
    rig.inspector.refresh()
    return rig


def row(table: dict, name: str) -> dict:
    return next(entry for entry in table["params"] if entry["name"] == name)


# Write guard ---------------------------------------------------------------


@pytest.mark.parametrize("name", ["", "rtl_alt", "1ABC", "_ABC", "RTL ALT", "RTL-ALT", "A" * 17, None, 5, b"RTL_ALT"])
def test_guard_rejects_malformed_names_first(name):
    # The name check comes before every other rule, including the armed lock.
    for armed in (False, True):
        with pytest.raises(ParamWriteRejected) as caught:
            check_write(name, float("nan"), armed=armed, known=False)
        assert (caught.value.code, caught.value.status) == ("INVALID_NAME", 400)


def test_guard_accepts_well_formed_names_and_returns_a_float():
    for name in ("A", "RTL_ALT", "A" * 16, "WP_YAW_BEHAVIOR", "X9_"):
        value = check_write(name, 250, armed=False, known=True)
        assert value == 250.0 and isinstance(value, float)
    assert check_write("GUID_TIMEOUT", 3.5, armed=False, known=True) == 3.5


def test_guard_order_armed_then_blocked_then_value_then_range_then_known():
    def code(name, value, armed, known):
        with pytest.raises(ParamWriteRejected) as caught:
            check_write(name, value, armed=armed, known=known)
        return caught.value.code, caught.value.status

    # Armed wins over everything except a malformed name.
    assert code("FRAME_CLASS", float("nan"), True, False) == ("ARMED", 409)
    assert code("RTL_ALT", 1000.0, True, True) == ("ARMED", 409)
    # Blocked wins over a bad value, a value outside the range and an unknown name.
    assert code("FRAME_CLASS", float("nan"), False, False) == ("BLOCKED", 403)
    assert code("MOT_SPIN_ARM", 5e9, False, False) == ("BLOCKED", 403)
    # A bad value wins over the range and the unknown name.
    assert code("RTL_ALT", float("inf"), False, False) == ("INVALID_VALUE", 400)
    # The range wins over the unknown name.
    assert code("RTL_ALT", 100.0, False, False) == ("OUT_OF_RANGE", 400)
    assert code("SOME_PARAM", 2e9, False, False) == ("OUT_OF_RANGE", 400)
    # Last: the name must have been read from the vehicle.
    assert code("RTL_ALT", 1000.0, False, False) == ("UNKNOWN_PARAM", 404)
    assert code("SOME_PARAM", 1.0, False, False) == ("UNKNOWN_PARAM", 404)


def test_guard_error_details():
    with pytest.raises(ParamWriteRejected) as caught:
        check_write("RTL_ALT", 1000.0, armed=True, known=True)
    error = caught.value
    assert error.detail == {"name": "RTL_ALT"} and "ARMED" in error.message
    assert error.to_dict() == {"ok": False, "code": "ARMED", "message": error.message, "detail": {"name": "RTL_ALT"}}
    assert isinstance(error, LinkOpError)
    with pytest.raises(ParamWriteRejected) as caught:
        check_write("SERVO3_FUNCTION", 0.0, armed=False, known=True)
    assert caught.value.detail == {"name": "SERVO3_FUNCTION", "reason": "output channel mapping"}
    assert "SERVO3_FUNCTION is protected (output channel mapping)" in caught.value.message
    with pytest.raises(ParamWriteRejected) as caught:
        check_write("RTL_ALT", 3000.5, armed=False, known=True)
    assert caught.value.detail == {"name": "RTL_ALT", "min": 200.0, "max": 3000.0}
    assert caught.value.message == "RTL_ALT must be between 200 and 3000"
    with pytest.raises(ParamWriteRejected) as caught:
        check_write("NOT_READ", 1.0, armed=False, known=False)
    assert caught.value.detail == {"name": "NOT_READ"} and "has not been read from the vehicle" in caught.value.message


@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf"), "5", None, True, False, [1.0], 1 + 2j])
def test_guard_rejects_values_that_are_not_finite_numbers(value):
    with pytest.raises(ParamWriteRejected) as caught:
        check_write("RTL_ALT", value, armed=False, known=True)
    assert (caught.value.code, caught.value.status) == ("INVALID_VALUE", 400)


def test_guard_range_windows_are_inclusive():
    for name, (low, high) in PARAM_RANGES.items():
        assert low < high
        assert check_write(name, low, armed=False, known=True) == low
        assert check_write(name, high, armed=False, known=True) == high
        for outside in (low - 0.01, high + 0.01):
            with pytest.raises(ParamWriteRejected) as caught:
                check_write(name, outside, armed=False, known=True)
            assert caught.value.code == "OUT_OF_RANGE" and caught.value.detail == {"name": name, "min": low, "max": high}
    # A name without a window only has to stay inside the absolute limit.
    assert check_write("SOME_PARAM", VALUE_ABS_LIMIT, armed=False, known=True) == VALUE_ABS_LIMIT
    assert check_write("SOME_PARAM", -VALUE_ABS_LIMIT, armed=False, known=True) == -VALUE_ABS_LIMIT
    with pytest.raises(ParamWriteRejected) as caught:
        check_write("SOME_PARAM", -VALUE_ABS_LIMIT * 1.01, armed=False, known=True)
    assert caught.value.code == "OUT_OF_RANGE" and caught.value.detail == {"name": "SOME_PARAM"}


def test_no_range_window_is_defined_for_a_blocked_name():
    # A window on a blocked name could never apply and would only mislead.
    assert [name for name in PARAM_RANGES if blocked_reason(name) is not None] == []


@pytest.mark.parametrize(
    "name,reason",
    [
        ("FRAME_CLASS", "protected parameter"),
        ("ARMING_CHECK", "protected parameter"),
        ("FENCE_ENABLE", "protected parameter"),
        ("FENCE_ACTION", "protected parameter"),
        ("BATT_MONITOR", "protected parameter"),
        ("FS_EKF_ACTION", "protected parameter"),
        ("FLTMODE_CH", "protected parameter"),
        ("AHRS_ORIENTATION", "protected parameter"),
        ("MOT_BAT_VOLT_MIN", "motor output and thrust scaling"),
        ("MOT_SPIN_ARM", "motor output and thrust scaling"),
        ("SERVO1_FUNCTION", "output channel mapping"),
        ("SERVO14_MIN", "output channel mapping"),
        ("SERVO_BLH_AUTO", "output protocol settings"),
        ("RC6_OPTION", "RC channel calibration and switch functions"),
        ("RC10_OPTION", "RC channel calibration and switch functions"),
        ("RC3_MIN", "RC channel calibration and switch functions"),
        ("RC1_REVERSED", "RC channel calibration and switch functions"),
        ("RCMAP_THROTTLE", "stick channel mapping"),
        ("COMPASS_OFS_X", "compass calibration and orientation"),
        ("INS_GYRO_FILTER", "inertial sensor calibration and filters"),
        ("ATC_RAT_RLL_P", "attitude controller tuning"),
        ("PSC_POSXY_P", "position controller tuning"),
        ("SERIAL2_PROTOCOL", "serial port roles"),
        ("EK3_SRC1_POSXY", "EKF source sets"),
        ("EK3_SRC2_VELXY", "EKF source sets"),
        ("CAN_P1_DRIVER", "CAN bus drivers"),
        ("BRD_SER2_RTSCTS", "board configuration"),
        ("SIM_GPS1_ENABLE", "simulator state"),
        ("FLTMODE1", "flight mode switch positions"),
        ("FLTMODE6", "flight mode switch positions"),
    ],
)
def test_blocklist_names_and_patterns(name, reason):
    assert blocked_reason(name) == reason
    with pytest.raises(ParamWriteRejected) as caught:
        check_write(name, 1.0, armed=False, known=True)
    assert (caught.value.code, caught.value.status) == ("BLOCKED", 403)


@pytest.mark.parametrize(
    "name",
    ["RTL_ALT", "WPNAV_SPEED", "GUID_TIMEOUT", "FENCE_MARGIN", "FENCE_RADIUS", "BATT_LOW_VOLT", "BATT_CAPACITY", "LAND_SPEED",
     "ANGLE_MAX", "RNGFND1_MAX", "EK3_FLOW_DELAY", "LOG_BITMASK", "FS_EKF_THRESH", "MOTOR", "RC5"],
)
def test_ordinary_parameters_are_not_blocked(name):
    assert blocked_reason(name) is None


def test_every_protected_name_is_refused():
    for name in sorted(BLOCKED_NAMES):
        assert blocked_reason(name) is not None
        with pytest.raises(ParamWriteRejected) as caught:
            check_write(name, 1.0, armed=False, known=True)
        assert caught.value.code == "BLOCKED"


# Small helpers -------------------------------------------------------------


def test_float32_and_values_differ():
    assert float32(14.4) != 14.4 and abs(float32(14.4) - 14.4) < 1e-6
    assert float32(1500) == 1500.0 and float32(0.5) == 0.5
    assert not values_differ(float32(14.4), 14.4)
    assert not values_differ(float32(0.08), 0.08)
    assert not values_differ(5200.0, 5200.4)  # inside 1e-4 of the expected value
    assert values_differ(5200.0, 5201.0)
    assert values_differ(3.0, 2.0) and values_differ(0.0, 0.001) and not values_differ(0.0, 0.00005)
    assert values_differ(-1.0, 1.0)


def test_overlay_file_and_expected_values(tmp_path):
    overlay, note = load_overlay()
    assert note == "params/%s" % OVERLAY_FILE
    assert overlay["GUID_TIMEOUT"] == 3.0 and overlay["FENCE_MARGIN"] == 2.0 and overlay["EK3_SRC2_VELXY"] == 5.0
    assert overlay["EK3_RNG_USE_HGT"] == -1.0 and overlay["RNGFND1_MIN"] == 0.08
    missing, missing_note = load_overlay(tmp_path)
    assert missing == {} and "not found" in missing_note and OVERLAY_FILE in missing_note
    (tmp_path / OVERLAY_FILE).write_text("# comment\nRTL_ALT,1200\nBATT_LOW_VOLT 9.9\n\n", encoding="ascii")
    custom, _ = load_overlay(str(tmp_path))
    assert custom == {"RTL_ALT": 1200.0, "BATT_LOW_VOLT": 9.9}
    expected = expected_values(AULINE_LIION, custom)
    # The battery profile overrides the overlay.
    assert expected["BATT_LOW_VOLT"] == (13.2, "profile") and expected["RTL_ALT"] == (1200.0, "overlay")
    assert expected["BATT_CAPACITY"] == (8000.0, "profile")
    assert set(expected) == {"RTL_ALT"} | set(AULINE_LIION.params)
    # The overlay in the repository agrees with the LiPo profile on every shared name.
    for name, value in ZEEE_LIPO.params.items():
        if name in overlay:
            assert overlay[name] == value, name


# Refresh -------------------------------------------------------------------


def test_refresh_reads_the_whole_table(vehicle):
    assert vehicle.inspector.summary() == {"count": 0, "expected_count": 0, "complete": False, "busy": False}
    result = vehicle.inspector.refresh()
    assert result == {"count": 60, "expected": 60}
    assert vehicle.inspector.values() == vehicle.params
    assert vehicle.inspector.summary() == {"count": 60, "expected_count": 60, "complete": True, "busy": False}
    assert len(vehicle.sent("PARAM_REQUEST_LIST")) == 1 and vehicle.sent("PARAM_REQUEST_READ") == []
    assert vehicle.inspector.stats == {"lists": 1, "writes": 0, "write_rejects": 0, "retries": 0, "param_set_sent": 0}
    assert vehicle.inspector.get("P007") == 7.0 and vehicle.inspector.get("NOPE") is None
    entry = vehicle.inspector.cache["P007"]
    assert (entry.index, entry.ptype) == (7, m.MAV_PARAM_TYPE_REAL32) and entry.t > 0.0
    assert vehicle.inspector.list_t == pytest.approx(vehicle.t, abs=0.06)


def test_refresh_asks_again_for_entries_lost_from_the_stream(vehicle):
    vehicle.lost_in_list = {3, 17, 41}
    result = vehicle.inspector.refresh()
    assert result == {"count": 60, "expected": 60}
    asked = vehicle.sent("PARAM_REQUEST_READ")
    assert sorted(int(msg.param_index) for msg in asked) == [3, 17, 41]
    assert len(vehicle.sent("PARAM_REQUEST_LIST")) == 1
    assert vehicle.inspector.values() == vehicle.params and vehicle.inspector.list_complete


def test_refresh_fills_large_gaps_forty_at_a_time():
    vehicle = ScriptedVehicle({"P%03d" % i: float(i) for i in range(120)})
    vehicle.lost_in_list = set(range(10, 60))
    assert vehicle.inspector.refresh() == {"count": 120, "expected": 120}
    asked = [int(msg.param_index) for msg in vehicle.sent("PARAM_REQUEST_READ")]
    assert asked[:40] == list(range(10, 50)) and sorted(asked) == list(range(10, 60))


def test_refresh_gives_up_when_gaps_are_never_filled(vehicle):
    vehicle.lost_in_list = {5, 6}
    vehicle.dead = {5, 6}
    with pytest.raises(LinkTimeout) as caught:
        vehicle.inspector.refresh()
    assert caught.value.code == "TIMEOUT" and caught.value.message == "parameter list timed out"
    assert caught.value.detail == {"missing": 2, "count": 60}
    # max_retries + 2 rounds of two requests.
    assert len(vehicle.sent("PARAM_REQUEST_READ")) == 2 * (vehicle.inspector.max_retries + 2)
    summary = vehicle.inspector.summary()
    assert summary["complete"] is False and summary["busy"] is False and summary["count"] == 58
    assert vehicle.inspector.stats["lists"] == 0
    # The link recovers: the next refresh succeeds.
    vehicle.dead = set()
    assert vehicle.inspector.refresh() == {"count": 60, "expected": 60}


def test_refresh_repeats_the_list_request_when_nothing_answers(vehicle):
    vehicle.drop["PARAM_REQUEST_LIST"] = 2
    assert vehicle.inspector.refresh() == {"count": 60, "expected": 60}
    assert len(vehicle.sent("PARAM_REQUEST_LIST")) == 3


def test_refresh_times_out_on_a_silent_vehicle(vehicle):
    vehicle.silent = True
    with pytest.raises(LinkTimeout) as caught:
        vehicle.inspector.refresh()
    assert caught.value.code == "TIMEOUT" and caught.value.message == "parameter list timed out"
    assert len(vehicle.sent("PARAM_REQUEST_LIST")) == 1 + vehicle.inspector.max_retries
    assert vehicle.t == pytest.approx(vehicle.inspector.list_idle_s * (vehicle.inspector.max_retries + 1), abs=0.3)
    assert vehicle.inspector.summary() == {"count": 0, "expected_count": 0, "complete": False, "busy": False}


def test_refresh_respects_the_overall_time_budget(vehicle):
    vehicle.silent = True
    with pytest.raises(LinkTimeout) as caught:
        vehicle.inspector.refresh(timeout_s=2.0)
    assert caught.value.message == "parameter refresh timed out"
    assert vehicle.t == pytest.approx(2.0, abs=0.06) and not vehicle.inspector.busy
    # The abandoned operation is inert: nothing more is sent.
    sent = len(vehicle.rx)
    for _ in range(200):
        vehicle.tick()
    assert len(vehicle.rx) == sent


def test_refresh_picks_up_values_changed_on_the_vehicle(vehicle):
    vehicle.inspector.refresh()
    vehicle.params["P010"] = 99.5
    del vehicle.params["P059"]
    result = vehicle.inspector.refresh()
    assert result == {"count": 59, "expected": 59} and vehicle.inspector.get("P010") == 99.5
    assert vehicle.inspector.stats["lists"] == 2 and len(vehicle.sent("PARAM_REQUEST_LIST")) == 2
    # A parameter that is gone from the vehicle is gone from the table, and cannot be written.
    assert vehicle.inspector.get("P059") is None and vehicle.inspector.values() == vehicle.params
    with pytest.raises(ParamWriteRejected) as caught:
        vehicle.inspector.write("P059", 1.0, armed_check=lambda: False)
    assert caught.value.code == "UNKNOWN_PARAM"


def test_a_failed_refresh_keeps_the_values_already_known(vehicle):
    vehicle.inspector.refresh()
    vehicle.silent = True
    with pytest.raises(LinkTimeout):
        vehicle.inspector.refresh()
    assert len(vehicle.inspector.values()) == 60 and vehicle.inspector.get("P010") == 10.0
    assert vehicle.inspector.summary()["complete"] is False


def test_unsolicited_values_update_the_cache_and_other_messages_are_ignored(vehicle):
    vehicle.mav.param_value_send(b"RTL_ALT", 1500.0, m.MAV_PARAM_TYPE_INT16, 900, 65535)
    vehicle.mav.heartbeat_send(m.MAV_TYPE_QUADROTOR, m.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, m.MAV_STATE_STANDBY)
    vehicle.tick()
    entry = vehicle.inspector.cache["RTL_ALT"]
    assert (entry.value, entry.ptype, entry.index) == (1500.0, m.MAV_PARAM_TYPE_INT16, -1)
    assert vehicle.inspector.expected_count == 900 and list(vehicle.inspector.cache) == ["RTL_ALT"]
    assert vehicle.client.params["RTL_ALT"] == 1500.0


def test_nothing_is_sent_while_idle(vehicle):
    for _ in range(100):
        vehicle.tick()
    assert vehicle.rx == [] and not vehicle.inspector.busy
    vehicle.inspector.refresh()
    sent = len(vehicle.rx)
    for _ in range(100):
        vehicle.tick()
    assert len(vehicle.rx) == sent


# Read ----------------------------------------------------------------------


def test_read_one_value_by_name(vehicle):
    result = vehicle.inspector.read("P042")
    assert result == {"name": "P042", "value": 42.0}
    request = vehicle.sent("PARAM_REQUEST_READ")
    assert len(request) == 1 and name_of(request[0]) == "P042" and int(request[0].param_index) == -1
    assert vehicle.inspector.get("P042") == 42.0 and len(vehicle.inspector.cache) == 1


def test_read_retries_a_lost_request(vehicle):
    vehicle.drop["PARAM_REQUEST_READ"] = 2
    assert vehicle.inspector.read("P001")["value"] == 1.0
    assert len(vehicle.sent("PARAM_REQUEST_READ")) == 3 and vehicle.inspector.stats["retries"] == 2


def test_read_of_a_name_the_vehicle_does_not_have_times_out(vehicle):
    with pytest.raises(LinkTimeout) as caught:
        vehicle.inspector.read("NOPE")
    assert caught.value.message == "parameter read timed out" and caught.value.detail == {"name": "NOPE"}
    assert len(vehicle.sent("PARAM_REQUEST_READ")) == 1 + vehicle.inspector.max_retries
    assert not vehicle.inspector.busy


# Guarded write (scripted vehicle) ------------------------------------------


def test_write_sends_param_set_and_verifies_the_readback(vehicle):
    vehicle.inspector.refresh()
    result = vehicle.inspector.write("P010", 12.5, armed_check=lambda: False)
    assert result == {"name": "P010", "value": 12.5, "previous": 10.0, "verified": True}
    sets = vehicle.sent("PARAM_SET")
    assert len(sets) == 1 and name_of(sets[0]) == "P010" and sets[0].param_value == 12.5
    assert sets[0].param_type == m.MAV_PARAM_TYPE_REAL32
    assert (sets[0].target_system, sets[0].target_component) == (1, 1)
    assert vehicle.params["P010"] == 12.5 and vehicle.inspector.get("P010") == 12.5
    assert vehicle.inspector.stats["writes"] == 1 and vehicle.inspector.stats["param_set_sent"] == 1


def test_write_keeps_the_parameter_type_the_vehicle_reported(vehicle):
    vehicle.types["P010"] = m.MAV_PARAM_TYPE_INT16
    vehicle.inspector.refresh()
    vehicle.inspector.write("P010", 12, armed_check=lambda: False)
    assert vehicle.sent("PARAM_SET")[0].param_type == m.MAV_PARAM_TYPE_INT16


def test_write_accepts_the_float32_rounding_of_the_wire(vehicle):
    vehicle.inspector.refresh()
    result = vehicle.inspector.write("P010", 14.3, armed_check=lambda: False)
    assert result["verified"] is True and result["value"] == float32(14.3) != 14.3
    assert vehicle.inspector.stats["writes"] == 1


def test_write_retries_a_lost_param_set(vehicle):
    vehicle.inspector.refresh()
    vehicle.drop["PARAM_SET"] = 2
    result = vehicle.inspector.write("P010", 11.0, armed_check=lambda: False)
    assert result["verified"] and vehicle.params["P010"] == 11.0
    assert vehicle.inspector.stats["param_set_sent"] == 3 and vehicle.inspector.stats["retries"] == 2


def test_write_times_out_when_the_vehicle_never_answers(vehicle):
    vehicle.inspector.refresh()
    vehicle.silent = True
    vehicle.drop["PARAM_SET"] = 100
    with pytest.raises(LinkTimeout) as caught:
        vehicle.inspector.write("P010", 11.0, armed_check=lambda: False)
    assert caught.value.message == "parameter set timed out" and caught.value.detail == {"name": "P010"}
    assert vehicle.inspector.stats["param_set_sent"] == 1 + vehicle.inspector.max_retries
    assert vehicle.params["P010"] == 10.0 and vehicle.inspector.stats["writes"] == 0
    assert not vehicle.inspector.busy


def test_write_reports_a_readback_mismatch(vehicle):
    vehicle.inspector.refresh()
    vehicle.readback["P010"] = 10.0  # the vehicle keeps its old value
    with pytest.raises(ParamWriteRejected) as caught:
        vehicle.inspector.write("P010", 12.0, armed_check=lambda: False)
    error = caught.value
    assert (error.code, error.status) == ("READBACK_MISMATCH", 502)
    assert error.detail == {"name": "P010", "wanted": 12.0, "readback": 10.0}
    assert error.message == "P010: wrote 12 but the vehicle reports 10"
    assert vehicle.inspector.stats["writes"] == 0 and vehicle.inspector.stats["param_set_sent"] == 1
    # The cache holds what the vehicle reported, not what was asked for.
    assert vehicle.inspector.get("P010") == 10.0


def test_write_is_refused_while_armed_and_nothing_reaches_the_link(vehicle):
    vehicle.inspector.refresh()
    before = len(vehicle.rx)
    with pytest.raises(ParamWriteRejected) as caught:
        vehicle.inspector.write("P010", 12.0, armed_check=lambda: True)
    assert (caught.value.code, caught.value.status) == ("ARMED", 409)
    for _ in range(60):
        vehicle.tick()
    assert len(vehicle.rx) == before and vehicle.sent("PARAM_SET") == []
    assert vehicle.params["P010"] == 10.0 and vehicle.inspector.get("P010") == 10.0
    assert vehicle.inspector.stats["write_rejects"] == 1 and vehicle.inspector.stats["param_set_sent"] == 0
    assert not vehicle.inspector.busy and not vehicle.inspector.gate.busy


def test_write_checks_armed_again_when_the_request_is_about_to_be_sent(vehicle):
    vehicle.inspector.refresh()
    answers = iter([False, True])

    def armed() -> bool:
        return next(answers)

    with pytest.raises(ParamWriteRejected) as caught:
        vehicle.inspector.write("P010", 12.0, armed_check=armed)
    assert (caught.value.code, caught.value.status) == ("ARMED", 409)
    assert caught.value.detail == {"name": "P010"}
    assert vehicle.sent("PARAM_SET") == [] and vehicle.params["P010"] == 10.0
    assert vehicle.inspector.stats["write_rejects"] == 1 and vehicle.inspector.stats["param_set_sent"] == 0
    # Once disarmed again the same write goes through.
    assert vehicle.inspector.write("P010", 12.0, armed_check=lambda: False)["verified"]


@pytest.mark.parametrize(
    "name,value,code,status",
    [
        ("p010", 1.0, "INVALID_NAME", 400),
        ("FRAME_CLASS", 2.0, "BLOCKED", 403),
        ("P010", float("nan"), "INVALID_VALUE", 400),
        ("P010", 3e9, "OUT_OF_RANGE", 400),
        ("NOT_THERE", 1.0, "UNKNOWN_PARAM", 404),
    ],
)
def test_rejected_writes_never_reach_the_link(vehicle, name, value, code, status):
    vehicle.params["FRAME_CLASS"] = 1.0
    vehicle.inspector.refresh()
    before = len(vehicle.rx)
    with pytest.raises(ParamWriteRejected) as caught:
        vehicle.inspector.write(name, value, armed_check=lambda: False)
    assert (caught.value.code, caught.value.status) == (code, status)
    for _ in range(40):
        vehicle.tick()
    assert len(vehicle.rx) == before and vehicle.inspector.stats["write_rejects"] == 1
    assert vehicle.params["FRAME_CLASS"] == 1.0 and vehicle.params["P010"] == 10.0


def test_writes_from_several_threads_are_serialized(vehicle):
    vehicle.inspector.refresh()
    vehicle.inspector.waiter = lambda event, timeout_s: event.wait(timeout_s)
    stop = threading.Event()
    loop = vehicle.run_loop(stop)
    results: dict[str, dict] = {}
    errors: list[BaseException] = []

    def worker(name: str, value: float) -> None:
        try:
            results[name] = vehicle.inspector.write(name, value, armed_check=lambda: False, timeout_s=30.0)
        except BaseException as exc:  # noqa: BLE001
            errors.append(exc)

    threads = [threading.Thread(target=worker, args=("P%03d" % index, 100.0 + index)) for index in range(6)]
    try:
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(20.0)
    finally:
        stop.set()
        loop.join(5.0)
    assert errors == [] and len(results) == 6
    assert vehicle.inspector.gate.max_concurrent == 1 and vehicle.inspector.gate.entered == 7
    assert all(vehicle.params["P%03d" % index] == 100.0 + index for index in range(6))
    assert vehicle.inspector.stats["writes"] == 6 and vehicle.inspector.stats["param_set_sent"] == 6


def test_a_second_caller_gets_busy_when_the_queue_wait_runs_out(vehicle):
    vehicle.inspector.refresh()
    vehicle.inspector.gate.queue_timeout_s = 0.05
    release = threading.Event()
    inside = threading.Event()

    def hold():
        inside.set()
        release.wait(10.0)

    holder = threading.Thread(target=lambda: vehicle.inspector.gate.run(hold))
    holder.start()
    try:
        assert inside.wait(5.0)
        with pytest.raises(LinkBusy) as caught:
            vehicle.inspector.write("P010", 12.0, armed_check=lambda: False)
        assert caught.value.code == "BUSY" and "parameter protocol" in caught.value.message
        with pytest.raises(LinkBusy):
            vehicle.inspector.refresh()
    finally:
        release.set()
        holder.join(5.0)
    assert vehicle.sent("PARAM_SET") == [] and vehicle.params["P010"] == 10.0
    assert vehicle.inspector.write("P010", 12.0, armed_check=lambda: False)["verified"]


# Bench vehicle -------------------------------------------------------------


def test_bench_refresh_reads_every_bench_parameter(bench):
    assert bench.inspector.summary() == {
        "count": len(BENCH_PARAMS), "expected_count": len(BENCH_PARAMS), "complete": True, "busy": False
    }
    values = bench.inspector.values()
    assert set(values) == set(BENCH_PARAMS)
    for name, value in BENCH_PARAMS.items():
        assert values[name] == float32(value)
    assert bench.client.params.keys() == BENCH_PARAMS.keys()


def test_bench_write_changes_the_vehicle_and_reports_the_previous_value(bench):
    result = bench.inspector.write("RTL_ALT", 1200, armed_check=bench.disarmed)
    assert result == {"name": "RTL_ALT", "value": 1200.0, "previous": 1500.0, "verified": True}
    assert bench.sim.params["RTL_ALT"] == 1200.0 and bench.inspector.get("RTL_ALT") == 1200.0
    assert row(bench.inspector.table(), "RTL_ALT")["value"] == 1200.0
    again = bench.inspector.write("RTL_ALT", 1500.0, armed_check=bench.disarmed)
    assert again["previous"] == 1200.0 and bench.sim.params["RTL_ALT"] == 1500.0


def test_bench_write_is_locked_while_armed_and_the_value_is_unchanged(bench):
    bench.sim.armed = True
    with pytest.raises(ParamWriteRejected) as caught:
        bench.inspector.write("RTL_ALT", 1200.0, armed_check=bench.disarmed)
    assert (caught.value.code, caught.value.status) == ("ARMED", 409)
    for _ in range(40):
        bench.tick()
    assert bench.sim.params["RTL_ALT"] == 1500.0 and bench.inspector.get("RTL_ALT") == 1500.0
    assert bench.inspector.stats["param_set_sent"] == 0 and bench.inspector.stats["write_rejects"] == 1
    bench.sim.armed = False
    assert bench.inspector.write("RTL_ALT", 1200.0, armed_check=bench.disarmed)["verified"]


@pytest.mark.parametrize(
    "name,value,code",
    [("FRAME_CLASS", 2.0, "BLOCKED"), ("MOT_BAT_VOLT_MIN", 9.0, "BLOCKED"), ("FLTMODE5", 3.0, "BLOCKED"),
     ("FENCE_RADIUS", 500.0, "OUT_OF_RANGE"), ("BATT_LOW_VOLT", 3.0, "OUT_OF_RANGE"), ("WP_SPD", 2.0, "UNKNOWN_PARAM")],
)
def test_bench_refuses_dangerous_writes(bench, name, value, code):
    before = dict(bench.sim.params)
    with pytest.raises(ParamWriteRejected) as caught:
        bench.inspector.write(name, value, armed_check=bench.disarmed)
    assert caught.value.code == code
    for _ in range(20):
        bench.tick()
    assert bench.sim.params == before and bench.inspector.stats["param_set_sent"] == 0


def test_bench_table_diff_against_the_lipo_profile(bench):
    table = bench.inspector.table()
    assert table["profile"] == PROFILE_LIPO and table["profile_label"] == ZEEE_LIPO.label
    assert table["profiles"] == [PROFILE_LIION, PROFILE_LIPO]
    assert table["overlay"] == "params/x500_autonomy_ek3_src2.param"
    assert table["count"] == len(BENCH_PARAMS) == table["expected_count"] == table["shown"] == len(table["params"])
    assert table["complete"] is True and table["missing_count"] == 0
    assert (table["armed"], table["locked"], table["lock_reason"]) == (False, False, "")
    # The bench table differs from the X500 setup in exactly two places.
    assert table["diff_count"] == 2
    assert [entry["name"] for entry in table["params"] if entry["diff"]] == ["FENCE_MARGIN", "GUID_TIMEOUT"]
    assert [entry["name"] for entry in table["params"]] == sorted(BENCH_PARAMS)
    margin = row(table, "FENCE_MARGIN")
    assert margin == {
        "name": "FENCE_MARGIN", "value": 3.0, "expected": 2.0, "source": "overlay", "diff": True, "missing": False,
        "blocked": False, "blocked_reason": None, "editable": True, "min": 1.0, "max": 10.0,
    }
    timeout = row(table, "GUID_TIMEOUT")
    assert (timeout["value"], timeout["expected"], timeout["source"], timeout["min"], timeout["max"]) == (5.0, 3.0, "overlay", 0.1, 5.0)
    capacity = row(table, "BATT_CAPACITY")
    assert (capacity["value"], capacity["expected"], capacity["source"], capacity["diff"]) == (5200.0, 5200.0, "profile", False)
    low = row(table, "BATT_LOW_VOLT")
    assert low["value"] == 14.4 and low["source"] == "profile" and not low["diff"]
    # A parameter the X500 setup says nothing about.
    rtl = row(table, "RTL_ALT")
    assert (rtl["expected"], rtl["source"], rtl["diff"], rtl["editable"]) == (None, None, False, True)
    overlay, _ = load_overlay()
    assert "RC9_OPTION" not in overlay  # EKF source selection belongs to CH8 in the base profile.
    assert table["expected_total"] == len(set(overlay) | set(ZEEE_LIPO.params)) == 51


def test_bench_table_profile_switch_changes_the_diff(bench):
    for name in (PROFILE_LIION, "liion"):
        table = bench.inspector.table(name)
        assert table["profile"] == PROFILE_LIION and table["profile_label"] == AULINE_LIION.label
        assert table["diff_count"] == 7
        assert [entry["name"] for entry in table["params"] if entry["diff"]] == [
            "BATT_ARM_VOLT", "BATT_CAPACITY", "BATT_CRT_VOLT", "BATT_LOW_VOLT", "FENCE_MARGIN", "GUID_TIMEOUT", "MOT_BAT_VOLT_MIN"
        ]
        capacity = row(table, "BATT_CAPACITY")
        assert (capacity["value"], capacity["expected"], capacity["source"]) == (5200.0, 8000.0, "profile")
        assert row(table, "BATT_LOW_VOLT")["expected"] == 13.2 and row(table, "BATT_CRT_VOLT")["expected"] == 12.4
        # Shared lines stay equal.
        assert not row(table, "BATT_FS_LOW_ACT")["diff"] and not row(table, "MOT_BAT_VOLT_MAX")["diff"]
    assert bench.inspector.table("lipo")["diff_count"] == 2
    assert bench.inspector.table(PROFILE_LIPO)["profile"] == PROFILE_LIPO
    with pytest.raises(KeyError, match="unknown battery profile"):
        bench.inspector.table("battery_nimh")


def test_bench_table_diff_only_and_query(bench):
    only = bench.inspector.table(diff_only=True)
    assert [entry["name"] for entry in only["params"]] == ["FENCE_MARGIN", "GUID_TIMEOUT"]
    assert only["shown"] == 2 and only["diff_count"] == 2 and only["count"] == len(BENCH_PARAMS)
    liion = bench.inspector.table(PROFILE_LIION, diff_only=True)
    assert liion["shown"] == 7 and all(entry["diff"] for entry in liion["params"])
    # The query filters the rows, not the totals. It is case-insensitive and matches inside the name.
    for query in ("batt", " BATT ", "Batt"):
        found = bench.inspector.table(PROFILE_LIION, query=query)
        names = [entry["name"] for entry in found["params"]]
        assert names == sorted(name for name in BENCH_PARAMS if "BATT" in name)
        assert "MOT_BAT_VOLT_MIN" not in names and found["diff_count"] == 7 and found["shown"] == len(names)
    both = bench.inspector.table(PROFILE_LIION, query="volt", diff_only=True)
    assert [entry["name"] for entry in both["params"]] == ["BATT_ARM_VOLT", "BATT_CRT_VOLT", "BATT_LOW_VOLT", "MOT_BAT_VOLT_MIN"]
    assert bench.inspector.table(query="NO_SUCH_NAME")["params"] == []
    assert bench.inspector.table(query="")["shown"] == len(BENCH_PARAMS)


def test_bench_table_blocked_editable_and_locked_flags(bench):
    table = bench.inspector.table()
    frame = row(table, "FRAME_CLASS")
    assert (frame["blocked"], frame["blocked_reason"], frame["editable"]) == (True, "protected parameter", False)
    motor = row(table, "MOT_BAT_VOLT_MIN")
    assert (motor["blocked"], motor["blocked_reason"], motor["editable"]) == (True, "motor output and thrust scaling", False)
    assert (motor["min"], motor["max"]) == (None, None)
    for entry in table["params"]:
        assert entry["blocked"] == (blocked_reason(entry["name"]) is not None)
        assert entry["editable"] == (not entry["blocked"])
        window = PARAM_RANGES.get(entry["name"])
        assert (entry["min"], entry["max"]) == (window if window else (None, None))
    armed = bench.inspector.table(armed=True)
    assert armed["armed"] is True and armed["locked"] is True
    assert armed["lock_reason"] == "vehicle is ARMED: parameter writes are locked"
    assert not any(entry["editable"] for entry in armed["params"])
    assert [entry["blocked"] for entry in armed["params"]] == [entry["blocked"] for entry in table["params"]]


def test_bench_table_follows_a_write(bench):
    bench.inspector.write("GUID_TIMEOUT", 3.0, armed_check=bench.disarmed)
    table = bench.inspector.table()
    assert table["diff_count"] == 1 and not row(table, "GUID_TIMEOUT")["diff"]
    bench.inspector.write("FENCE_MARGIN", 2.0, armed_check=bench.disarmed)
    assert bench.inspector.table()["diff_count"] == 0
    assert bench.inspector.table(diff_only=True)["params"] == []
    assert bench.inspector.stats["writes"] == 2


def test_table_before_any_refresh_lists_expected_values_as_missing():
    rig = Bench()
    table = rig.inspector.table()
    assert table["count"] == 0 and table["complete"] is False and table["expected_count"] == 0
    assert table["missing_count"] == table["expected_total"] == table["shown"] == 51 and table["diff_count"] == 0
    for entry in table["params"]:
        assert entry["missing"] and entry["value"] is None and not entry["editable"] and not entry["diff"]
        assert entry["expected"] is not None and entry["source"] in ("overlay", "profile")
    # Missing rows count as differences in the diff-only view.
    assert rig.inspector.table(diff_only=True)["shown"] == 51


def test_table_marks_expected_parameters_the_vehicle_does_not_have():
    rig = Bench()
    del rig.sim.params["BATT_ARM_VOLT"]
    del rig.sim.params["EK3_FLOW_DELAY"]
    rig.inspector.refresh()
    table = rig.inspector.table()
    assert table["missing_count"] == 2 and table["diff_count"] == 2 and table["count"] == len(BENCH_PARAMS) - 2
    missing = [entry["name"] for entry in table["params"] if entry["missing"]]
    assert missing == ["BATT_ARM_VOLT", "EK3_FLOW_DELAY"]
    assert row(table, "BATT_ARM_VOLT")["expected"] == 14.8 and row(table, "BATT_ARM_VOLT")["editable"] is False
    assert [entry["name"] for entry in rig.inspector.table(diff_only=True)["params"]] == [
        "BATT_ARM_VOLT", "EK3_FLOW_DELAY", "FENCE_MARGIN", "GUID_TIMEOUT"
    ]
    with pytest.raises(ParamWriteRejected) as caught:
        rig.inspector.write("BATT_ARM_VOLT", 14.8, armed_check=rig.disarmed)
    assert caught.value.code == "UNKNOWN_PARAM"


def test_table_without_the_overlay_file_compares_the_battery_profile_only(tmp_path):
    rig = Bench(params_dir=tmp_path)
    rig.inspector.refresh()
    table = rig.inspector.table(PROFILE_LIION)
    assert "not found" in table["overlay"] and table["expected_total"] == len(AULINE_LIION.params) == 8
    assert table["diff_count"] == 5 and table["missing_count"] == 0
    assert all(entry["source"] in (None, "profile") for entry in table["params"])
    assert rig.inspector.table()["diff_count"] == 0


def test_table_rounds_values_and_uses_the_float32_comparison():
    vehicle = ScriptedVehicle({"BATT_LOW_VOLT": 14.4, "RNGFND1_MIN": 0.08, "BATT_CAPACITY": 5200.0, "GUID_TIMEOUT": 3.0004})
    vehicle.inspector.refresh()
    table = vehicle.inspector.table()
    assert row(table, "BATT_LOW_VOLT")["value"] == 14.4 and not row(table, "BATT_LOW_VOLT")["diff"]
    assert row(table, "RNGFND1_MIN")["value"] == 0.08 and not row(table, "RNGFND1_MIN")["diff"]
    assert row(table, "GUID_TIMEOUT")["diff"] is True
    assert math.isclose(row(table, "GUID_TIMEOUT")["value"], 3.0004, abs_tol=1e-6)
    assert table["count"] == 4 and table["missing_count"] == 51 - 4
