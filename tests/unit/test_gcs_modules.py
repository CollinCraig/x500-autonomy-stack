"""Small ground-station modules: link operations, RC decoding, preflight and battery profiles."""

import importlib.util
import threading
import time

import pytest

from helpers import make_state
from x500_companion.battery_profiles import (
    ALIASES,
    AULINE_LIION,
    DEFAULT_PROFILE,
    PROFILE_LIION,
    PROFILE_LIPO,
    PROFILES,
    ZEEE_LIPO,
    default_params_dir,
    format_param_value,
    get_profile,
    param_file_text,
    parse_param_file,
    profile_for_safety,
)
from x500_companion.config import GpsDeniedConfig, SafetyConfig
from x500_companion.linkops import LinkBusy, LinkOp, LinkOpError, LinkTimeout, SerialGate, event_waiter
from x500_companion.preflight import GPS_FIX_NAMES, MAX_HDOP, MIN_SATS, preflight_report
from x500_companion.rc import (
    MODE_SWITCH_EDGES,
    RC_OPTION_MOTOR_ESTOP,
    SWITCH_HIGH_PWM,
    RcConfig,
    channel_roles,
    decode_rc,
    mode_switch_position,
)
from x500_companion.sim.default_params import BENCH_PARAMS
from x500_companion.telemetry import VehicleState

# Link operations -----------------------------------------------------------


def test_link_errors_carry_a_stable_code_and_a_dict_form():
    plain = LinkOpError("REJECTED", "vehicle refused", {"result": "DENIED"})
    assert str(plain) == "vehicle refused" and plain.code == "REJECTED" and isinstance(plain, RuntimeError)
    assert plain.to_dict() == {"ok": False, "code": "REJECTED", "message": "vehicle refused", "detail": {"result": "DENIED"}}
    bare = LinkOpError("X", "no detail")
    assert bare.detail == {} and bare.to_dict() == {"ok": False, "code": "X", "message": "no detail"}
    busy = LinkBusy("mission protocol")
    assert busy.to_dict() == {"ok": False, "code": "BUSY", "message": "mission protocol: another operation is still running"}
    timeout = LinkTimeout("mission upload", {"seq": 4})
    assert timeout.to_dict() == {"ok": False, "code": "TIMEOUT", "message": "mission upload timed out", "detail": {"seq": 4}}
    assert isinstance(busy, LinkOpError) and isinstance(timeout, LinkOpError)


def test_link_op_lifecycle():
    op = LinkOp(kind="upload", args={"count": 3})
    assert op.active and op.phase == "PENDING" and op.duration_s == 0.0 and op.result is None and op.error is None
    op.started_t = 10.0
    assert op.duration_s == 0.0  # not finished yet
    op.finish(12.5, {"count": 3})
    assert not op.active and op.phase == "DONE" and op.result == {"count": 3} and op.duration_s == 2.5
    assert op.done.is_set()
    failed = LinkOp(kind="clear")
    failed.started_t = 1.0
    error = LinkTimeout("mission clear")
    failed.fail(4.0, error)
    assert not failed.active and failed.phase == "FAILED" and failed.error is error and failed.duration_s == 3.0
    # Separate operations do not share mutable state.
    assert op.args is not failed.args and op.scratch is not failed.scratch and op.done is not failed.done


def test_event_waiter_blocks_on_the_event():
    event = threading.Event()
    started = time.monotonic()
    assert event_waiter(event, 0.05) is False
    assert time.monotonic() - started >= 0.04
    event.set()
    assert event_waiter(event, 5.0) is True


def test_serial_gate_runs_the_body_and_releases_after_an_error():
    gate = SerialGate("mission protocol")
    assert not gate.busy and gate.entered == 0 and gate.max_concurrent == 0
    seen = []
    assert gate.run(lambda: seen.append(gate.busy) or "done") == "done"
    assert seen == [True] and not gate.busy and gate.entered == 1 and gate.max_concurrent == 1

    def boom():
        raise ValueError("inside")

    with pytest.raises(ValueError, match="inside"):
        gate.run(boom)
    assert not gate.busy and gate.entered == 2
    assert gate.run(lambda: 7) == 7 and gate.entered == 3 and gate.max_concurrent == 1


def test_serial_gate_admits_one_caller_at_a_time():
    gate = SerialGate("parameter protocol")
    inside = 0
    peak = 0
    order: list[int] = []
    guard = threading.Lock()

    def body(index: int) -> int:
        nonlocal inside, peak
        with guard:
            inside += 1
            peak = max(peak, inside)
        time.sleep(0.004)
        with guard:
            inside -= 1
            order.append(index)
        return index * 2

    results: dict[int, int] = {}
    threads = [threading.Thread(target=lambda i=i: results.__setitem__(i, gate.run(lambda: body(i)))) for i in range(8)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(10.0)
    assert peak == 1 and gate.max_concurrent == 1 and gate.entered == 8
    assert results == {i: i * 2 for i in range(8)} and sorted(order) == list(range(8))
    assert not gate.busy


def test_serial_gate_queue_timeout_raises_busy():
    gate = SerialGate("mission protocol", queue_timeout_s=0.03)
    release = threading.Event()
    inside = threading.Event()

    def hold():
        inside.set()
        release.wait(10.0)
        return "held"

    result = []
    holder = threading.Thread(target=lambda: result.append(gate.run(hold)))
    holder.start()
    try:
        assert inside.wait(5.0) and gate.busy
        started = time.monotonic()
        with pytest.raises(LinkBusy) as caught:
            gate.run(lambda: "never")
        assert time.monotonic() - started >= 0.02
        assert caught.value.code == "BUSY" and caught.value.message.startswith("mission protocol:")
        # A per-call timeout overrides the default.
        with pytest.raises(LinkBusy):
            gate.run(lambda: "never", queue_timeout_s=0.0)
        assert gate.entered == 1  # refused callers never entered
    finally:
        release.set()
        holder.join(5.0)
    assert result == ["held"] and not gate.busy
    assert gate.run(lambda: "after") == "after" and gate.entered == 2


def test_serial_gate_lets_a_queued_caller_in_when_the_first_leaves():
    gate = SerialGate("mission protocol", queue_timeout_s=5.0)
    release = threading.Event()
    inside = threading.Event()
    order: list[str] = []

    def first():
        inside.set()
        release.wait(10.0)
        order.append("first")

    holder = threading.Thread(target=lambda: gate.run(first))
    holder.start()
    assert inside.wait(5.0)
    waiter = threading.Thread(target=lambda: gate.run(lambda: order.append("second")))
    waiter.start()
    time.sleep(0.02)
    assert order == []
    release.set()
    holder.join(5.0)
    waiter.join(5.0)
    assert order == ["first", "second"] and gate.max_concurrent == 1 and gate.entered == 2


# RC decoding ---------------------------------------------------------------


@pytest.mark.parametrize(
    "pwm,position",
    [
        (799, 0), (800, 1), (1000, 1), (1165, 1), (1230, 1), (1231, 2), (1295, 2), (1360, 2), (1361, 3), (1425, 3),
        (1490, 3), (1491, 4), (1555, 4), (1620, 4), (1621, 5), (1685, 5), (1749, 5), (1750, 6), (1815, 6), (2000, 6),
        (2200, 6), (2201, 0), (0, 0), (-5, 0), (65535, 0),
    ],
)
def test_mode_switch_position_edges(pwm, position):
    assert mode_switch_position(pwm) == position


def test_mode_switch_edges_match_the_autopilot():
    # ArduPilot reads the mode switch as: <=1230, <=1360, <=1490, <=1620, <=1749, else 6.
    assert MODE_SWITCH_EDGES == (1230, 1360, 1490, 1620, 1749)
    assert SWITCH_HIGH_PWM == 1800 and RC_OPTION_MOTOR_ESTOP == 31


def test_channel_roles_come_from_the_parameters_when_known():
    assert channel_roles(None) == (6, 7, "default")
    assert channel_roles({}) == (6, 7, "default")
    assert channel_roles(BENCH_PARAMS) == (6, 7, "parameters")
    assert channel_roles({"FLTMODE_CH": 8.0}) == (8, 7, "parameters")
    assert channel_roles({"RC8_OPTION": 31.0}) == (6, 8, "parameters")
    assert channel_roles({"FLTMODE_CH": 6.0, "RC9_OPTION": 31.0, "RC6_OPTION": 0.0}) == (6, 9, "parameters")
    # The lowest channel with the Motor Emergency Stop option wins.
    assert channel_roles({"RC8_OPTION": 31.0, "RC7_OPTION": 31.0})[1] == 7
    # Values that make no sense leave the defaults in place.
    assert channel_roles({"FLTMODE_CH": 0.0}) == (6, 7, "default")
    assert channel_roles({"FLTMODE_CH": 99.0, "RC6_OPTION": 30.0}) == (6, 7, "default")
    assert channel_roles({"FLTMODE_CH": 7.0}, RcConfig(mode_channel=8, kill_channel=7)) == (7, 0, "parameters")
    assert channel_roles(None, RcConfig(mode_channel=8, kill_channel=7)) == (8, 7, "default")


def test_decode_rc_labels_and_percentages():
    rc = decode_rc([1500, 1000, 2000, 1250, 1165, 1000, 900, 2100])
    assert rc["valid"] is True and rc["mapping_source"] == "default"
    assert [c["label"] for c in rc["channels"]] == [
        "Roll", "Pitch", "Throttle", "Yaw", "Aux1", "Flight Mode", "Kill Switch", "Aux2"
    ]
    assert [c["role"] for c in rc["channels"]] == ["stick", "stick", "stick", "stick", "aux", "mode", "kill", "aux"]
    assert [c["ch"] for c in rc["channels"]] == [1, 2, 3, 4, 5, 6, 7, 8]
    assert [c["pwm"] for c in rc["channels"]] == [1500, 1000, 2000, 1250, 1165, 1000, 900, 2100]
    # Percent of the 1000 to 2000 us span, clamped.
    assert [c["pct"] for c in rc["channels"]] == [50.0, 0.0, 100.0, 25.0, 16.5, 0.0, 0.0, 100.0]


def test_decode_rc_labels_follow_the_parameter_mapping():
    rc = decode_rc([1500] * 8, {"FLTMODE_CH": 7.0, "RC8_OPTION": 31.0})
    assert [c["label"] for c in rc["channels"]] == [
        "Roll", "Pitch", "Throttle", "Yaw", "Aux1", "Aux2", "Flight Mode", "Kill Switch"
    ]
    assert rc["mapping_source"] == "parameters"
    assert rc["mode_switch"]["channel"] == 7 and rc["kill_switch"]["channel"] == 8


def test_decode_rc_mode_switch_names_the_mode_from_the_parameters():
    channels = [1500, 1500, 1000, 1500, 1000, 1165, 1000, 1000]
    rc = decode_rc(channels, BENCH_PARAMS)
    assert rc["mode_switch"] == {"channel": 6, "pwm": 1165, "position": 1, "positions": 6, "mode": "STABILIZE"}
    expected = {1165: (1, "STABILIZE"), 1295: (2, "STABILIZE"), 1425: (3, "ALT_HOLD"), 1555: (4, "ALT_HOLD"), 1685: (5, "LOITER"), 1815: (6, "LOITER")}
    for pwm, (position, mode) in expected.items():
        channels[5] = pwm
        switch = decode_rc(channels, BENCH_PARAMS)["mode_switch"]
        assert (switch["position"], switch["mode"], switch["pwm"]) == (position, mode, pwm)
    # Without parameters the position is known, the mode behind it is not.
    assert decode_rc(channels)["mode_switch"]["mode"] is None and decode_rc(channels)["mode_switch"]["position"] == 6
    # A mode number the companion has no name for.
    assert decode_rc(channels, {"FLTMODE6": 99.0})["mode_switch"]["mode"] == "MODE_99"
    assert decode_rc(channels, {"FLTMODE6": 4.0})["mode_switch"]["mode"] == "GUIDED"


@pytest.mark.parametrize(
    "pwm,active,state",
    [(1000, False, "SAFE"), (1500, False, "SAFE"), (1799, False, "SAFE"), (1800, True, "KILL ACTIVE"), (2000, True, "KILL ACTIVE"),
     (2200, True, "KILL ACTIVE"), (2201, False, "NO SIGNAL"), (0, False, "NO SIGNAL"), (799, False, "NO SIGNAL"), (800, False, "SAFE")],
)
def test_decode_rc_kill_switch(pwm, active, state):
    channels = [1500, 1500, 1000, 1500, 1000, 1165, pwm, 1000]
    kill = decode_rc(channels, BENCH_PARAMS)["kill_switch"]
    assert kill == {"channel": 7, "pwm": pwm, "active": active, "state": state}


def test_decode_rc_without_a_signal():
    rc = decode_rc([1500, 1500, 1000, 1500, 1000, 1165, 1900, 1000], BENCH_PARAMS, valid=False)
    assert rc["valid"] is False
    assert rc["mode_switch"]["position"] == 0 and rc["mode_switch"]["mode"] is None
    # A stale high value must not be reported as an active kill switch.
    assert rc["kill_switch"]["active"] is False and rc["kill_switch"]["state"] == "NO SIGNAL"
    empty = decode_rc([])
    assert [c["pwm"] for c in empty["channels"]] == [0] * 8 and empty["mode_switch"]["position"] == 0
    assert empty["kill_switch"]["state"] == "NO SIGNAL"


def test_decode_rc_pads_short_input_and_ignores_extra_channels():
    short = decode_rc([1500, 1500, 1000])
    assert len(short["channels"]) == 8 and [c["pwm"] for c in short["channels"]][3:] == [0] * 5
    long = decode_rc(list(range(1000, 1018)))
    assert [c["pwm"] for c in long["channels"]] == list(range(1000, 1008))
    # A role on a channel outside the reported set reads as no signal.
    far = decode_rc([1500] * 8, {"FLTMODE_CH": 12.0, "RC11_OPTION": 31.0})
    assert far["mode_switch"] == {"channel": 12, "pwm": 0, "position": 0, "positions": 6, "mode": None}
    assert far["kill_switch"]["state"] == "NO SIGNAL"
    assert [c["label"] for c in far["channels"]][4:] == ["Aux1", "Aux2", "Aux3", "Aux4"]


# Preflight -----------------------------------------------------------------

NOW = 100.0
RC_OK = decode_rc([1500, 1500, 1000, 1500, 1000, 1165, 1000, 1000], BENCH_PARAMS)


def ready_state(**overrides) -> VehicleState:
    """A hovering vehicle with every preflight input present and healthy."""
    base = dict(gps_t=NOW, gps_hdop=0.8, flow_t=NOW, ekf_vel_var=0.02, ekf_pos_horiz_var=0.03)
    base.update(overrides)
    return make_state(NOW, **base)


def report(state=None, safety=None, profile=ZEEE_LIPO, **options):
    options.setdefault("rc", RC_OK)
    return preflight_report(state or ready_state(), NOW, safety or SafetyConfig(), profile, **options)


def item(result: dict, key: str) -> dict:
    return next(entry for entry in result["items"] if entry["id"] == key)


def status(result: dict, key: str) -> str:
    return item(result, key)["status"]


def test_preflight_all_green():
    result = report()
    assert [entry["id"] for entry in result["items"]] == ["link", "ekf", "gps", "mtf01p", "battery", "geofence", "rc_yield"]
    assert [entry["label"] for entry in result["items"]] == [
        "MAVLINK LINK", "EKF3 HEALTH", "GPS M10", "MTF-01P FLOW + LIDAR", "BATTERY PROFILE", "GEOFENCE", "MANUAL RC YIELD"
    ]
    assert all(entry["status"] == "ok" for entry in result["items"])
    assert result["ready"] is True and result["status"] == "ok" and result["summary"] == "READY"
    assert result["battery_profile"] == PROFILE_LIPO
    assert item(result, "link")["detail"] == "heartbeat 0.0 s"
    assert item(result, "ekf")["detail"] == "absolute position, variance 0.03"
    assert item(result, "gps")["detail"] == "3D FIX, 12 sats, HDOP 0.8"
    assert item(result, "mtf01p")["detail"] == "range 10.00 m, flow quality 150"
    assert item(result, "battery")["detail"] == "Zeee 4S LiPo 5200 mAh: 16.00 V (4.00 V/cell)"
    assert item(result, "geofence")["detail"] == "50 m radius, 30 m ceiling, 0.0 m from home"
    assert item(result, "rc_yield")["detail"] == "pilot switch position 1, companion not yielded"
    for entry in result["items"]:
        assert set(entry) == {"id", "label", "status", "detail"}


def test_preflight_with_no_data_at_all():
    result = preflight_report(VehicleState(), NOW, SafetyConfig(), ZEEE_LIPO)
    assert {entry["id"]: entry["status"] for entry in result["items"]} == {
        "link": "bad", "ekf": "idle", "gps": "idle", "mtf01p": "idle", "battery": "idle", "geofence": "idle", "rc_yield": "warn",
    }
    assert item(result, "link")["detail"] == "no autopilot heartbeat"
    assert item(result, "rc_yield")["detail"] == "no RC input reported, pilot override not confirmed"
    assert result["ready"] is False and result["status"] == "bad" and result["summary"] == "NOT READY"


def test_preflight_link_item():
    lost = report(ready_state(last_heartbeat_t=NOW - 3.0))
    assert status(lost, "link") == "bad" and item(lost, "link")["detail"] == "heartbeat lost 3.0 s ago"
    edge = report(ready_state(last_heartbeat_t=NOW - 2.0))
    assert status(edge, "link") == "ok" and item(edge, "link")["detail"] == "heartbeat 2.0 s"
    latched = report(link_lost_latched=True)
    assert status(latched, "link") == "warn" and "re-engage required" in item(latched, "link")["detail"]
    assert latched["summary"] == "CHECK WARNINGS" and latched["ready"] is False
    slow = report(ready_state(last_heartbeat_t=NOW - 3.0), SafetyConfig(heartbeat_timeout_s=5.0))
    assert status(slow, "link") == "ok"


def test_preflight_ekf_item():
    assert status(report(ready_state(ekf_t=-1.0)), "ekf") == "idle"
    no_position = report(ready_state(ekf_flags=0x07))
    assert status(no_position, "ekf") == "bad" and item(no_position, "ekf")["detail"] == "no position estimate"
    constant = report(ready_state(ekf_flags=0x37F | 0x80))
    assert status(constant, "ekf") == "bad" and item(constant, "ekf")["detail"] == "no position estimate"
    high = report(ready_state(ekf_pos_horiz_var=1.2))
    assert status(high, "ekf") == "bad" and item(high, "ekf")["detail"] == "variance 1.20"
    for variance, expected in ((0.49, "ok"), (0.5, "warn"), (0.99, "warn"), (1.0, "bad")):
        assert status(report(ready_state(ekf_compass_var=variance)), "ekf") == expected
    relative = report(ready_state(ekf_flags=0x16F))
    assert status(relative, "ekf") == "ok" and item(relative, "ekf")["detail"].startswith("relative position")


def test_preflight_gps_item():
    assert status(report(ready_state(gps_t=-1.0)), "gps") == "idle"
    no_fix = report(ready_state(gps_fix_type=1, gps_sats=0))
    assert status(no_fix, "gps") == "bad" and item(no_fix, "gps")["detail"] == "NO FIX, 0 sats, HDOP 0.8"
    # On the optical flow source set a missing fix is expected, so it is only a warning.
    assert status(report(ready_state(gps_fix_type=1, ekf_source_set=2)), "gps") == "warn"
    assert status(report(ready_state(gps_sats=MIN_SATS - 1)), "gps") == "warn"
    assert status(report(ready_state(gps_sats=MIN_SATS)), "gps") == "ok"
    assert status(report(ready_state(gps_hdop=MAX_HDOP + 0.1)), "gps") == "warn"
    assert status(report(ready_state(gps_hdop=MAX_HDOP)), "gps") == "ok"
    names = {fix: item(report(ready_state(gps_fix_type=fix)), "gps")["detail"].split(",")[0] for fix in range(8)}
    assert names == {0: "NO GPS", 1: "NO FIX", 2: "2D FIX", 3: "3D FIX", 4: "DGPS", 5: "RTK FLOAT", 6: "RTK FIXED", 7: "FIX 7"}
    assert len(GPS_FIX_NAMES) == 7


def test_preflight_flow_and_lidar_item():
    assert status(report(ready_state(range_t=-1.0, flow_t=-1.0)), "mtf01p") == "idle"
    # In the air on GPS a bad flow reading is a warning, on the flow source set it stops the flight.
    weak = ready_state(flow_quality=5)
    assert status(report(weak), "mtf01p") == "warn"
    assert status(report(ready_state(flow_quality=5, ekf_source_set=2)), "mtf01p") == "bad"
    assert status(report(ready_state(range_m=14.0, ekf_source_set=2)), "mtf01p") == "bad"
    assert status(report(ready_state(flow_t=-1.0)), "mtf01p") == "warn"
    # The quality threshold comes from the GPS-denied configuration.
    assert status(report(ready_state(flow_quality=20)), "mtf01p") == "ok"
    assert status(report(ready_state(flow_quality=19)), "mtf01p") == "warn"
    assert status(report(ready_state(flow_quality=19), gps_denied=GpsDeniedConfig(min_flow_quality=10)), "mtf01p") == "ok"
    # On the ground the lidar is below its minimum range: a warning with an explanation, never bad.
    ground = report(ready_state(armed=False, range_m=0.02, flow_quality=0, ekf_source_set=2, down=0.0))
    assert status(ground, "mtf01p") == "warn" and item(ground, "mtf01p")["detail"].endswith("(on the ground)")
    flow_only = report(ready_state(armed=False, range_t=-1.0, flow_quality=0))
    assert status(flow_only, "mtf01p") == "warn" and "(on the ground)" not in item(flow_only, "mtf01p")["detail"]


def test_preflight_is_not_green_on_reports_that_stopped():
    """A sensor that went silent keeps its last good numbers."""
    flow = report(ready_state(flow_t=NOW - 5.0))
    assert status(flow, "mtf01p") == "bad" and item(flow, "mtf01p")["detail"] == "flow reports stopped, no report for 5.0 s"
    both = report(ready_state(flow_t=NOW - 5.0, range_t=NOW - 5.0))
    assert item(both, "mtf01p")["detail"] == "range and flow reports stopped, no report for 5.0 s"
    gps = report(ready_state(gps_t=NOW - 12.0))
    assert status(gps, "gps") == "bad" and "no report for 12.0 s" in item(gps, "gps")["detail"] and not gps["ready"]


def test_preflight_battery_item_follows_the_profile():
    assert status(report(ready_state(batt_t=-1.0)), "battery") == "idle"
    assert status(report(ready_state(batt_voltage=0.4)), "battery") == "idle"
    assert item(report(ready_state(batt_t=-1.0)), "battery")["detail"] == "Zeee 4S LiPo 5200 mAh: no voltage yet"
    low = report(ready_state(batt_voltage=14.3))
    assert status(low, "battery") == "bad" and "below the 14.4 V low threshold" in item(low, "battery")["detail"]
    assert status(report(ready_state(batt_voltage=14.4)), "battery") == "ok"
    # Disarmed below the arming voltage: flyable, but the autopilot will refuse to arm.
    arming = report(ready_state(armed=False, batt_voltage=14.6, down=0.0, range_m=0.05))
    assert status(arming, "battery") == "warn" and "below the 14.8 V arming voltage" in item(arming, "battery")["detail"]
    assert status(report(ready_state(armed=True, batt_voltage=14.6)), "battery") == "ok"
    assert status(report(ready_state(armed=False, batt_voltage=14.8, down=0.0)), "battery") == "ok"
    # The same voltages on the Li-ion pack.
    liion_safety = AULINE_LIION.safety_config()
    liion = report(ready_state(batt_voltage=13.6), liion_safety, AULINE_LIION)
    assert status(liion, "battery") == "ok" and liion["battery_profile"] == PROFILE_LIION
    assert item(liion, "battery")["detail"] == "Auline 4S Li-ion 8000 mAh: 13.60 V (3.40 V/cell)"
    assert status(report(ready_state(batt_voltage=13.1), liion_safety, AULINE_LIION), "battery") == "bad"
    assert status(report(ready_state(armed=False, batt_voltage=13.6, down=0.0), liion_safety, AULINE_LIION), "battery") == "warn"
    assert status(report(ready_state(armed=False, batt_voltage=14.0, down=0.0), liion_safety, AULINE_LIION), "battery") == "ok"


def test_preflight_geofence_item():
    unknown = report(ready_state(home_known=False))
    assert status(unknown, "geofence") == "bad" and item(unknown, "geofence")["detail"] == "home position not set"
    assert status(report(ready_state(home_known=False, connected=False)), "geofence") == "idle"
    assert status(report(ready_state(north=30.0, east=37.0)), "geofence") == "ok"  # 47.6 m
    margin = report(ready_state(north=49.0))
    assert status(margin, "geofence") == "warn" and item(margin, "geofence")["detail"] == "49.0 m from home, inside the margin"
    breach = report(ready_state(north=51.0))
    assert status(breach, "geofence") == "bad" and item(breach, "geofence")["detail"].startswith("BREACH: 51.0 m from home")
    high = report(ready_state(down=-31.0, range_m=11.0))
    assert status(high, "geofence") == "bad" and "at 31.0 m" in item(high, "geofence")["detail"]
    small = SafetyConfig(geofence_radius_m=20.0, geofence_margin_m=5.0, alt_ceiling_m=12.0)
    assert status(report(ready_state(north=14.0), small), "geofence") == "ok"
    assert status(report(ready_state(north=16.0), small), "geofence") == "warn"
    assert status(report(ready_state(north=21.0), small), "geofence") == "bad"
    assert item(report(ready_state(), small), "geofence")["detail"] == "20 m radius, 12 m ceiling, 0.0 m from home"
    # Distance is measured from home, not from the EKF origin.
    moved_home = report(ready_state(north=60.0, home_north=58.0))
    assert status(moved_home, "geofence") == "ok"


@pytest.mark.parametrize("params", [{"FLTMODE_CH": 7}, {"FLTMODE_CH": 6, "RC7_OPTION": 0}])
def test_contradicted_stop_mapping_blocks_preflight(params):
    rc = decode_rc([1500] * 6 + [1900, 1000], params)
    assert rc["kill_switch"] == {"channel": 0, "pwm": 0, "active": False, "state": "NO SIGNAL"}
    assert status(report(rc=rc), "rc_yield") == "bad"


def test_preflight_rc_yield_item():
    killed = decode_rc([1500, 1500, 1000, 1500, 1000, 1165, 1900, 1000], BENCH_PARAMS)
    stop = report(rc=killed, yielded=True)
    assert status(stop, "rc_yield") == "bad" and item(stop, "rc_yield")["detail"] == "MOTOR EMERGENCY STOP is active (CH7)"
    assert stop["ready"] is False and stop["summary"] == "NOT READY"
    yielded = report(yielded=True, yield_mode="LOITER")
    assert status(yielded, "rc_yield") == "warn"
    assert item(yielded, "rc_yield")["detail"] == "YIELDED TO PILOT (LOITER): re-engage to hand back"
    assert "YIELDED TO PILOT (GUIDED)" in item(report(yielded=True), "rc_yield")["detail"]
    for missing in (None, {}, decode_rc([0] * 8, valid=False)):
        result = preflight_report(ready_state(), NOW, SafetyConfig(), ZEEE_LIPO, rc=missing)
        assert status(result, "rc_yield") == "warn" and "no RC input" in item(result, "rc_yield")["detail"]
    high_switch = decode_rc([1500, 1500, 1000, 1500, 1000, 1815, 1000, 1000], BENCH_PARAMS)
    assert item(report(rc=high_switch), "rc_yield")["detail"].startswith("pilot switch position 6")


def test_preflight_overall_status_is_the_worst_item():
    assert report()["status"] == "ok"
    waiting = report(ready_state(gps_t=-1.0))
    assert (waiting["status"], waiting["summary"], waiting["ready"]) == ("idle", "WAITING FOR DATA", False)
    warned = report(ready_state(gps_t=-1.0, gps_sats=3), link_lost_latched=True)
    assert (warned["status"], warned["summary"], warned["ready"]) == ("warn", "CHECK WARNINGS", False)
    bad = report(ready_state(gps_t=-1.0, batt_voltage=13.0), link_lost_latched=True)
    assert (bad["status"], bad["summary"], bad["ready"]) == ("bad", "NOT READY", False)
    # The report only reads the state.
    state = ready_state()
    before = state.to_dict(NOW)
    report(state)
    assert state.to_dict(NOW) == before


# Battery profiles ----------------------------------------------------------


def test_two_profiles_with_their_planning_figures():
    assert set(PROFILES) == {"battery_zeee_lipo", "battery_auline_liion"}
    assert PROFILES[PROFILE_LIPO] is ZEEE_LIPO and PROFILES[PROFILE_LIION] is AULINE_LIION
    assert DEFAULT_PROFILE == PROFILE_LIPO
    assert (ZEEE_LIPO.chemistry, ZEEE_LIPO.cells, ZEEE_LIPO.capacity_mah, ZEEE_LIPO.cruise_speed_ms) == ("lipo", 4, 5200.0, 3.0)
    assert (AULINE_LIION.chemistry, AULINE_LIION.cells, AULINE_LIION.capacity_mah, AULINE_LIION.cruise_speed_ms) == ("liion", 4, 8000.0, 2.5)
    assert ZEEE_LIPO.usable_mah == pytest.approx(4160.0) and AULINE_LIION.usable_mah == pytest.approx(6800.0)
    assert (ZEEE_LIPO.full_v, ZEEE_LIPO.low_v, ZEEE_LIPO.critical_v) == (16.8, 14.4, 14.0)
    assert (AULINE_LIION.full_v, AULINE_LIION.low_v, AULINE_LIION.critical_v) == (16.8, 13.2, 12.4)
    for profile in PROFILES.values():
        assert profile.critical_v < profile.low_v < profile.params["BATT_ARM_VOLT"] < profile.full_v
        assert 0.0 < profile.usable_fraction < 1.0 and profile.hover_current_a < profile.cruise_current_a
        assert profile.label.isascii() and profile.name.startswith("battery_")


def test_endurance_differs_between_the_packs():
    assert ZEEE_LIPO.endurance_s() == pytest.approx(5200.0 * 0.80 / 1000.0 / 18.0 * 3600.0) == pytest.approx(832.0)
    assert AULINE_LIION.endurance_s() == pytest.approx(8000.0 * 0.85 / 1000.0 / 19.0 * 3600.0)
    assert AULINE_LIION.endurance_s() == pytest.approx(1288.4, abs=0.1)
    assert AULINE_LIION.endurance_s() > 1.5 * ZEEE_LIPO.endurance_s()
    assert ZEEE_LIPO.endurance_s(16.0) == pytest.approx(936.0) and ZEEE_LIPO.endurance_s(0.0) == 0.0
    assert ZEEE_LIPO.endurance_s(-3.0) == 0.0


def test_profile_parameters_match_the_companion_envelope():
    assert ZEEE_LIPO.params == {
        "BATT_CAPACITY": 5200.0, "BATT_LOW_VOLT": 14.4, "BATT_CRT_VOLT": 14.0, "BATT_ARM_VOLT": 14.8,
        "BATT_FS_LOW_ACT": 2.0, "BATT_FS_CRT_ACT": 1.0, "MOT_BAT_VOLT_MAX": 16.8, "MOT_BAT_VOLT_MIN": 13.2,
    }
    assert AULINE_LIION.params == {
        "BATT_CAPACITY": 8000.0, "BATT_LOW_VOLT": 13.2, "BATT_CRT_VOLT": 12.4, "BATT_ARM_VOLT": 14.0,
        "BATT_FS_LOW_ACT": 2.0, "BATT_FS_CRT_ACT": 1.0, "MOT_BAT_VOLT_MAX": 16.8, "MOT_BAT_VOLT_MIN": 12.0,
    }
    for profile in PROFILES.values():
        safety = profile.safety_config()
        assert safety.batt_low_v == profile.low_v == profile.params["BATT_LOW_VOLT"]
        assert safety.batt_critical_v == profile.critical_v == profile.params["BATT_CRT_VOLT"]
        assert profile.params["BATT_CAPACITY"] == profile.capacity_mah
        assert profile_for_safety(safety) is profile
    assert ZEEE_LIPO.safety_config() == SafetyConfig() and AULINE_LIION.safety_config() == SafetyConfig.liion_4s()
    # Thresholds that match neither pack fall back to the default profile.
    assert profile_for_safety(SafetyConfig(batt_low_v=15.0, batt_critical_v=14.5)) is ZEEE_LIPO
    assert profile_for_safety(SafetyConfig(batt_low_v=13.2, batt_critical_v=14.0)) is ZEEE_LIPO


def test_profile_lookup_by_name_and_alias():
    assert get_profile(None) is ZEEE_LIPO and get_profile("") is ZEEE_LIPO
    assert get_profile("lipo") is ZEEE_LIPO and get_profile("liion") is AULINE_LIION
    assert get_profile(PROFILE_LIPO) is ZEEE_LIPO and get_profile(PROFILE_LIION) is AULINE_LIION
    assert ALIASES == {"lipo": PROFILE_LIPO, "liion": PROFILE_LIION}
    for bad in ("nimh", "LIPO", "battery_zeee"):
        with pytest.raises(KeyError) as caught:
            get_profile(bad)
        assert "unknown battery profile: %s" % bad in str(caught.value)
        assert PROFILE_LIPO in str(caught.value) and PROFILE_LIION in str(caught.value)


def test_profile_dict_form():
    data = AULINE_LIION.to_dict()
    assert set(data) == {
        "name", "label", "chemistry", "cells", "capacity_mah", "usable_fraction", "cruise_speed_ms", "hover_current_a",
        "cruise_current_a", "full_v", "low_v", "critical_v", "endurance_s", "params",
    }
    assert data["endurance_s"] == 1288.4 and data["name"] == PROFILE_LIION
    assert data["params"] == AULINE_LIION.params and data["params"] is not AULINE_LIION.params
    assert ZEEE_LIPO.to_dict()["endurance_s"] == 832.0


@pytest.mark.parametrize(
    "value,text",
    [(5200.0, "5200"), (14.4, "14.4"), (14.0, "14"), (0.08, "0.08"), (-1.0, "-1"), (13.2, "13.2"), (0.0, "0"),
     (2, "2"), (0.12345678, "0.1235"), (16.8, "16.8"), (-0.5, "-0.5"), (1e-5, "0")],
)
def test_format_param_value(value, text):
    assert format_param_value(value) == text


def test_parse_param_file_accepts_both_separators_and_skips_noise():
    text = "# header\n\nRTL_ALT,1500\nWPNAV_SPEED 300\n  FENCE_MARGIN , 2.5  \nBROKEN\nBAD,value\n#X,1\nGUID_TIMEOUT,3,extra\nRTL_ALT,1200\r\n"
    assert parse_param_file(text) == {"RTL_ALT": 1200.0, "WPNAV_SPEED": 300.0, "FENCE_MARGIN": 2.5, "GUID_TIMEOUT": 3.0}
    assert parse_param_file("") == {} and parse_param_file("# only a comment\n") == {}


@pytest.mark.parametrize("profile", [ZEEE_LIPO, AULINE_LIION], ids=lambda profile: profile.name)
def test_param_file_text_layout(profile):
    text = param_file_text(profile)
    lines = text.split("\n")
    assert text.isascii() and text.endswith("\n") and "\r" not in text and not text.endswith("\n\n")
    assert lines[0] == "# %s.param" % profile.name and profile.label in lines[1]
    comments = [line for line in lines if line.startswith("#")]
    values = [line for line in lines if line and not line.startswith("#")]
    assert len(comments) == 8 and len(values) == len(profile.params) == 8
    # Mission Planner drops lines that carry anything after the value.
    for line in values:
        name, _, value = line.partition(",")
        assert name in profile.params and float(value) == profile.params[name] and " " not in line and "#" not in line
    assert [line.partition(",")[0] for line in values] == list(profile.params)
    assert parse_param_file(text) == profile.params


@pytest.mark.parametrize("profile", [ZEEE_LIPO, AULINE_LIION], ids=lambda profile: profile.name)
def test_param_files_in_the_repository_equal_the_profiles_byte_for_byte(repo_root, profile):
    path = repo_root / "params" / ("%s.param" % profile.name)
    assert path.read_bytes() == param_file_text(profile).encode("ascii")
    assert default_params_dir() == repo_root / "params"


def test_the_two_param_files_differ_only_in_the_pack_values(repo_root):
    lipo = parse_param_file((repo_root / "params" / "battery_zeee_lipo.param").read_text(encoding="ascii"))
    liion = parse_param_file((repo_root / "params" / "battery_auline_liion.param").read_text(encoding="ascii"))
    assert set(lipo) == set(liion)
    assert sorted(name for name in lipo if lipo[name] != liion[name]) == [
        "BATT_ARM_VOLT", "BATT_CAPACITY", "BATT_CRT_VOLT", "BATT_LOW_VOLT", "MOT_BAT_VOLT_MIN"
    ]


def load_generator(repo_root):
    spec = importlib.util.spec_from_file_location("make_battery_params", repo_root / "scripts" / "make_battery_params.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_generator_script_check_and_write(repo_root, tmp_path, capsys):
    script = load_generator(repo_root)
    # The files in the repository are up to date.
    assert script.main(["--check"]) == 0
    assert capsys.readouterr().out.splitlines() == ["up to date: battery_auline_liion.param", "up to date: battery_zeee_lipo.param"]
    # An empty folder is out of date and --check does not write.
    assert script.main(["--check", "--out", str(tmp_path)]) == 1
    assert list(tmp_path.iterdir()) == [] and capsys.readouterr().out.count("out of date") == 2
    assert script.main(["--out", str(tmp_path)]) == 0
    assert capsys.readouterr().out.count("wrote: ") == 2
    for profile in PROFILES.values():
        assert (tmp_path / ("%s.param" % profile.name)).read_bytes() == param_file_text(profile).encode("ascii")
    assert script.main(["--check", "--out", str(tmp_path)]) == 0
    # A hand edit is detected and repaired.
    edited = tmp_path / "battery_zeee_lipo.param"
    edited.write_text(edited.read_text(encoding="ascii").replace("BATT_LOW_VOLT,14.4", "BATT_LOW_VOLT,13.0"), encoding="ascii")
    assert script.main(["--check", "--out", str(tmp_path)]) == 1
    assert "out of date: battery_zeee_lipo.param" in capsys.readouterr().out
    assert script.main(["--out", str(tmp_path)]) == 0
    assert script.main(["--check", "--out", str(tmp_path)]) == 0
