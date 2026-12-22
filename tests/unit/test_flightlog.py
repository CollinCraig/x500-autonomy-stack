"""Flight logs: session reader, DataFlash readers, health report, demo session, library."""

import json
import math
import os
import struct
import sys
from dataclasses import replace
from pathlib import Path

import pytest

from helpers import make_state
from x500_companion import flightlog
from x500_companion.battery_profiles import AULINE_LIION, ZEEE_LIPO
from x500_companion.flightlog import (
    HEALTH_THRESHOLDS,
    MAX_EVENTS,
    SERIES_POINTS,
    FlightLogError,
    FlightLogLibrary,
    TrackAccumulator,
    detect_cells,
    find_binlog,
    health_report,
    read_dataflash,
    read_session,
    write_demo_session,
)
from x500_companion.geometry import latlon_from_ne
from x500_companion.recorder import telemetry_sample

HOME = (-35.363261, 149.165230)
SERIES_KEYS = ["t", "lat", "lon", "alt_m", "batt_v", "ekf_var", "vib_rms"]
METRIC_KEYS = {
    "duration_s",
    "flight_time_s",
    "max_alt_m",
    "distance_m",
    "max_dist_home_m",
    "vib_rms_max",
    "vib_rms_mean",
    "vib_peak_axis",
    "batt_min_v",
    "batt_max_v",
    "batt_sag_v",
    "ekf_peak",
    "landing_error_m",
}
CHECK_IDS = ["duration", "max_alt", "distance", "vibration", "battery", "ekf", "landing"]
# The real tool, when the environment names one. Read before the fixture below hides it.
REAL_BINLOG = os.environ.get(flightlog.BINLOG_ENV)


@pytest.fixture(autouse=True)
def no_ambient_binlog(monkeypatch):
    """Tests decide themselves whether a binlog-rs tool exists."""
    monkeypatch.delenv(flightlog.BINLOG_ENV, raising=False)
    monkeypatch.setattr(flightlog.shutil, "which", lambda name: None)


# DataFlash test files -----------------------------------------------------

DF_HEAD = b"\xa3\x95"
DF_FMT = 128
# name: (type id, DataFlash format, labels)
DF_TYPES = {
    "POS": (10, "QLLfff", "TimeUS,Lat,Lng,Alt,RelHomeAlt,RelOriginAlt"),
    "BAT": (11, "QBff", "TimeUS,Inst,Volt,Curr"),
    "VIBE": (12, "QBfffI", "TimeUS,IMU,VibeX,VibeY,VibeZ,Clip"),
    "XKF4": (13, "QBcccc", "TimeUS,C,SV,SP,SH,SM"),
    "MODE": (14, "QMBB", "TimeUS,Mode,ModeNum,Rsn"),
    "EV": (15, "QB", "TimeUS,Id"),
    "MSG": (16, "QZ", "TimeUS,Message"),
    "ORGN": (17, "QBLLe", "TimeUS,Type,Lat,Lng,Alt"),
    "ARM": (18, "QBIBB", "TimeUS,ArmState,ArmChecks,Forced,Method"),
    "GPS": (19, "QBLLf", "TimeUS,Status,Lat,Lng,Alt"),
    "ERR": (20, "QBB", "TimeUS,Subsys,ECode"),
}
_DF_STRUCT = {"Q": "Q", "L": "i", "f": "f", "B": "B", "I": "I", "c": "h", "M": "B", "Z": "64s", "e": "i"}
_DF_SCALE = {"L": 1e7, "c": 100.0, "e": 100.0}


def _df_struct(fmt):
    return "<" + "".join(_DF_STRUCT[char] for char in fmt)


def _df_fmt(type_id, length, name, fmt, labels):
    body = struct.pack("<BB4s16s64s", type_id, length, name.encode(), fmt.encode(), labels.encode())
    return DF_HEAD + bytes([DF_FMT]) + body


def df_record(name, fields):
    type_id, fmt, labels = DF_TYPES[name]
    values = []
    for char, label in zip(fmt, labels.split(",")):
        value = fields[label]
        if char in _DF_SCALE:
            value = int(round(value * _DF_SCALE[char]))
        elif char == "Z":
            value = value.encode("ascii")
        values.append(value)
    return DF_HEAD + bytes([type_id]) + struct.pack(_df_struct(fmt), *values)


def write_dataflash(path, records, types=None):
    """Write a DataFlash .bin file: the FMT table, then the records."""
    data = _df_fmt(DF_FMT, 89, "FMT", "BBnNZ", "Type,Length,Name,Format,Columns")
    for name in types or DF_TYPES:
        type_id, fmt, labels = DF_TYPES[name]
        data += _df_fmt(type_id, 3 + struct.calcsize(_df_struct(fmt)), name, fmt, labels)
    data += b"".join(df_record(name, fields) for name, fields in records)
    Path(path).write_bytes(data)
    return Path(path)


def flight_records(vib_spike=41.0, ekf_spike=0.62, landing_north=0.4, home_record=True):
    """A 40 s flight: climb to 8 m, 20 m north and back, land 0.4 m from the pad."""
    t0 = 10_000_000
    records = [
        ("MSG", {"TimeUS": t0, "Message": "ArduCopter V4.8.0-dev (test)"}),
        ("MODE", {"TimeUS": t0, "Mode": 4, "ModeNum": 4, "Rsn": 2}),
    ]
    if home_record:
        records.append(("ORGN", {"TimeUS": t0, "Type": 0, "Lat": HOME[0] + 0.001, "Lng": HOME[1], "Alt": 584.0}))
        records.append(("ORGN", {"TimeUS": t0, "Type": 1, "Lat": HOME[0], "Lng": HOME[1], "Alt": 584.0}))
    for i in range(400):
        t = t0 + i * 100_000
        sec = i * 0.1
        if sec < 5.0:
            alt = 0.0
        elif sec < 30.0:
            alt = min(8.0, (sec - 5.0) * 2.0)
        else:
            alt = max(0.0, 8.0 - (sec - 30.0) * 2.0)
        if sec < 9.0:
            north = 0.0
        elif sec < 19.0:
            north = min(20.0, (sec - 9.0) * 2.0)
        else:
            north = max(landing_north, 20.0 - (sec - 19.0) * 2.0)
        lat, lon = latlon_from_ne(north, 0.0, HOME[0], HOME[1])
        flying = alt > 0.3
        records.append(("POS", {"TimeUS": t, "Lat": lat, "Lng": lon, "Alt": 584.0 + alt, "RelHomeAlt": alt, "RelOriginAlt": alt}))
        volts = 16.6 - (0.8 if flying else 0.0) - sec * 0.005
        records.append(("BAT", {"TimeUS": t, "Inst": 0, "Volt": volts, "Curr": 18.0 if flying else 0.5}))
        z = vib_spike if i == 200 else 12.0
        records.append(("VIBE", {"TimeUS": t, "IMU": 0, "VibeX": 3.0, "VibeY": 4.0, "VibeZ": z, "Clip": 0}))
        records.append(("VIBE", {"TimeUS": t, "IMU": 1, "VibeX": 3.0, "VibeY": 4.0, "VibeZ": 13.0, "Clip": 0}))
        sm = ekf_spike if i == 250 else 0.2
        records.append(("XKF4", {"TimeUS": t, "C": 0, "SV": 0.1, "SP": 0.05, "SH": 0.02, "SM": sm}))
        records.append(("XKF4", {"TimeUS": t, "C": 1, "SV": 0.1, "SP": 0.05, "SH": 0.02, "SM": 0.21}))
        if i == 50:
            records.append(("EV", {"TimeUS": t, "Id": 10}))
        if i == 340:
            records.append(("EV", {"TimeUS": t, "Id": 18}))
            records.append(("ARM", {"TimeUS": t, "ArmState": 0, "ArmChecks": 0, "Forced": 0, "Method": 0}))
    return records


def export_lines(records):
    """The same records as binlog-rs exports them: one JSON object per line."""
    return "".join(json.dumps({"type": name, **fields}) + "\n" for name, fields in records)


@pytest.fixture(scope="module")
def flight_bin(tmp_path_factory):
    return write_dataflash(tmp_path_factory.mktemp("dataflash") / "00000007.BIN", flight_records())


# Fake binlog-rs tool --------------------------------------------------------

FAKE_TOOL = '''#!%s
import shutil
import sys
import time
from pathlib import Path

here = Path(__file__).resolve().parent
mode = (here / "mode").read_text().strip()
with open(here / "calls.log", "a") as log:
    log.write(" ".join(sys.argv[1:]) + "\\n")
command = sys.argv[1]
if mode == "sleep":
    time.sleep(5)
if mode == "fail":
    sys.stderr.write("binlog: cannot read the file\\n")
    sys.exit(1)
if command == "health":
    if mode == "garbage":
        print("this is not json")
    else:
        print((here / "health.json").read_text())
elif command == "export":
    if mode == "export_fail":
        sys.exit(1)
    shutil.copyfile(here / "export.jsonl", sys.argv[sys.argv.index("--output") + 1])
'''

TOOL_HEALTH = {
    "schema_version": 1,
    "tool": {"name": "binlog", "version": "9.9.9"},
    "command": "health",
    "parse": {"records_parsed": 2416, "clean": True},
    "flight": {"first_time_us": 10_000_000, "duration_s": 41.25, "firmware": "ArduCopter V4.8.0-dev (test)"},
    "overall": "warn",
    "verdicts": {"vibration": "pass", "ekf": "pass", "battery": "warn"},
    "vibration": {"reasons": [], "max_vibe_ms2": 44.5},
    "ekf": {"reasons": [], "max_ratio": 0.31},
    "battery": {
        "reasons": ["pack resistance 45.7 mOhm"],
        "cells": 4,
        "voltage": {"min_v": 15.5, "max_v": 16.61},
        "sag": {"max_sag_v": 1.01},
    },
}

needs_posix = pytest.mark.skipif(os.name == "nt", reason="the fake tool is a script with a shebang line")


@pytest.fixture()
def fake_tool(tmp_path):
    """A stand-in for the binlog-rs executable. Returns (path, folder)."""
    folder = tmp_path / "tool"
    folder.mkdir()
    tool = folder / "binlog"
    tool.write_text(FAKE_TOOL % sys.executable, encoding="ascii")
    tool.chmod(0o755)
    (folder / "mode").write_text("ok")
    (folder / "health.json").write_text(json.dumps(TOOL_HEALTH))
    (folder / "export.jsonl").write_text(export_lines(flight_records()))
    return str(tool), folder


def tool_calls(folder):
    log = folder / "calls.log"
    return log.read_text().splitlines() if log.exists() else []


# Accumulator ----------------------------------------------------------------


def test_accumulator_flight_statistics():
    acc = TrackAccumulator()
    acc.set_home(*HOME)
    for i in range(0, 61):
        t = float(i)
        flying = 5 <= i < 50
        north = max(0.0, min(30.0, (i - 10) * 2.0)) if i < 30 else max(0.5, 30.0 - (i - 30) * 2.0)
        lat, lon = latlon_from_ne(north, 0.0, *HOME)
        acc.position(t, lat, lon, 10.0 if flying else 0.0, flying)
        acc.battery(t, 15.0 if flying else 16.5)
        acc.vibration(t, 20.0 if i == 20 else (5.0 if flying else 0.1))
        acc.ekf(t, 0.6 if i == 40 else 0.1)
    m = acc.metrics()
    assert set(m) == METRIC_KEYS
    assert m["duration_s"] == 60.0
    assert m["flight_time_s"] == 44.0
    assert m["max_alt_m"] == 10.0
    assert m["distance_m"] == pytest.approx(59.5, abs=0.3)
    assert m["max_dist_home_m"] == pytest.approx(30.0, abs=0.05)
    assert m["landing_error_m"] == pytest.approx(0.5, abs=0.02)
    assert (m["batt_min_v"], m["batt_max_v"], m["batt_sag_v"]) == (15.0, 16.5, 1.5)
    assert m["vib_rms_max"] == 20.0 and m["vib_rms_mean"] == pytest.approx((44 * 5.0 + 20.0) / 45.0, abs=0.01)
    assert m["ekf_peak"] == 0.6 and m["vib_peak_axis"] is None


def test_accumulator_without_data():
    acc = TrackAccumulator()
    m = acc.metrics()
    assert m["duration_s"] == 0.0 and m["flight_time_s"] == 0.0 and m["distance_m"] == 0.0
    for key in ("vib_rms_max", "vib_rms_mean", "batt_min_v", "batt_max_v", "batt_sag_v", "ekf_peak", "landing_error_m"):
        assert m[key] is None
    series = acc.series()
    assert list(series) == SERIES_KEYS and all(values == [] for values in series.values())


def test_accumulator_ignores_invalid_samples():
    acc = TrackAccumulator()
    acc.position(1.0, 0.0, 0.0, 5.0, True)
    acc.position(1.0, 95.0, 10.0, 5.0, True)
    acc.position(1.0, float("nan"), 10.0, 5.0, True)
    acc.battery(1.0, 0.0)
    acc.battery(1.0, float("inf"))
    acc.vibration(1.0, -1.0)
    acc.ekf(1.0, float("nan"))
    assert acc.samples == 0 and acc.metrics()["batt_min_v"] is None and acc.metrics()["ekf_peak"] is None


def test_no_landing_error_while_still_flying():
    acc = TrackAccumulator()
    acc.set_home(*HOME)
    for i in range(20):
        lat, lon = latlon_from_ne(float(i), 0.0, *HOME)
        acc.position(float(i), lat, lon, 5.0, i >= 2)
    assert acc.metrics()["landing_error_m"] is None
    assert acc.metrics()["flight_time_s"] == 17.0


def test_long_gaps_do_not_count_as_flight_time():
    acc = TrackAccumulator()
    acc.position(0.0, HOME[0], HOME[1], 5.0, True)
    acc.position(1.0, HOME[0], HOME[1], 5.0, True)
    acc.position(61.0, HOME[0], HOME[1], 5.0, True)
    assert acc.metrics()["flight_time_s"] == 1.0


def test_series_is_capped_and_keeps_peaks():
    acc = TrackAccumulator()
    count = 30000
    for i in range(count):
        t = i * 0.1
        lat, lon = latlon_from_ne(i * 0.01, 0.0, *HOME)
        acc.position(t, lat, lon, 10.0, True)
        acc.battery(t, 13.9 if i == 12345 else 16.0)
        acc.vibration(t, 55.0 if i == 23456 else 5.0)
        acc.ekf(t, 0.9 if i == 777 else 0.1)
    series = acc.series()
    assert list(series) == SERIES_KEYS
    assert {len(values) for values in series.values()} == {SERIES_POINTS}
    assert series["t"][0] == 0.0 and series["t"] == sorted(series["t"])
    assert series["t"][-1] > (count - 200) * 0.1
    assert min(series["batt_v"]) == 13.9 and max(series["vib_rms"]) == 55.0 and max(series["ekf_var"]) == 0.9
    # The single-sample extremes sit near their time in the log.
    assert series["t"][series["batt_v"].index(13.9)] == pytest.approx(1234.5, abs=15.0)
    assert series["t"][series["vib_rms"].index(55.0)] == pytest.approx(2345.6, abs=15.0)
    assert acc.metrics()["vib_rms_max"] == 55.0 and acc.metrics()["batt_min_v"] == 13.9


def test_series_aligns_streams_of_different_rates():
    acc = TrackAccumulator()
    for i in range(10):
        acc.position(float(i), HOME[0], HOME[1], float(i), True)
    acc.battery(2.5, 15.0)
    acc.battery(2.7, 14.0)
    acc.battery(6.1, 16.0)
    series = acc.series(t0=0.0)
    assert series["t"] == [float(i) for i in range(10)]
    # Carried forward between samples, the lowest value inside a step.
    assert series["batt_v"] == [15.0, 15.0, 15.0, 14.0, 14.0, 14.0, 14.0, 16.0, 16.0, 16.0]
    assert series["vib_rms"] == [None] * 10 and series["ekf_var"] == [None] * 10


def test_series_without_positions_uses_another_time_line():
    acc = TrackAccumulator()
    for i in range(5):
        acc.battery(10.0 + i, 16.0 - i * 0.1)
    acc.ekf(12.0, 0.3)
    series = acc.series()
    assert series["t"] == [0.0, 1.0, 2.0, 3.0, 4.0]
    assert series["lat"] == [None] * 5 and series["alt_m"] == [None] * 5
    assert series["batt_v"] == [16.0, 15.9, 15.8, 15.7, 15.6]
    assert series["ekf_var"] == [0.3] * 5
    assert flightlog._track(series) == []


# Health report --------------------------------------------------------------


def good_metrics(**overrides):
    metrics = {
        "duration_s": 120.0,
        "flight_time_s": 100.0,
        "max_alt_m": 12.0,
        "distance_m": 300.0,
        "max_dist_home_m": 30.0,
        "vib_rms_max": 12.0,
        "vib_rms_mean": 8.0,
        "vib_peak_axis": None,
        "batt_min_v": 15.4,
        "batt_max_v": 16.7,
        "batt_sag_v": 0.6,
        "ekf_peak": 0.2,
        "landing_error_m": 0.4,
    }
    metrics.update(overrides)
    return metrics


def statuses(report):
    return {check["id"]: check["status"] for check in report["checks"]}


def test_health_report_all_pass():
    report = health_report(good_metrics(), ZEEE_LIPO)
    assert report["overall"] == "PASS" and report["note"] == ""
    assert [check["id"] for check in report["checks"]] == CHECK_IDS
    assert set(statuses(report).values()) == {"PASS"}
    for check in report["checks"]:
        assert set(check) == {"id", "label", "value", "unit", "status", "detail"}
        assert check["label"] == check["label"].upper() and check["detail"]
    labels = {check["id"]: check["label"] for check in report["checks"]}
    assert labels["max_alt"] == "MAX AGL" and labels["vibration"] == "VIB RMS" and labels["landing"] == "LANDING ERROR"


@pytest.mark.parametrize(
    "overrides, check, status",
    [
        ({"vib_rms_max": 30.1}, "vibration", "WARN"),
        ({"vib_rms_max": 60.1}, "vibration", "FAIL"),
        ({"vib_rms_max": 10.0, "vib_peak_axis": 45.0}, "vibration", "WARN"),
        ({"ekf_peak": 0.51}, "ekf", "WARN"),
        ({"ekf_peak": 0.81}, "ekf", "FAIL"),
        ({"landing_error_m": 1.2}, "landing", "WARN"),
        ({"landing_error_m": 3.5}, "landing", "FAIL"),
        ({"batt_min_v": 14.3}, "battery", "WARN"),
        ({"batt_min_v": 13.9}, "battery", "FAIL"),
        ({"batt_sag_v": 1.3}, "battery", "WARN"),
        ({"batt_sag_v": 2.1}, "battery", "FAIL"),
        ({"max_alt_m": 30.5}, "max_alt", "WARN"),
        ({"max_alt_m": 45.0}, "max_alt", "FAIL"),
        ({"max_dist_home_m": 49.0}, "distance", "WARN"),
        ({"max_dist_home_m": 51.0}, "distance", "FAIL"),
    ],
)
def test_health_thresholds(overrides, check, status):
    report = health_report(good_metrics(**overrides), ZEEE_LIPO)
    assert statuses(report)[check] == status
    assert report["overall"] == status
    others = {key: value for key, value in statuses(report).items() if key != check}
    assert set(others.values()) == {"PASS"}


def test_health_thresholds_table():
    assert HEALTH_THRESHOLDS["vibration_ms2"] == (30.0, 60.0)
    assert HEALTH_THRESHOLDS["ekf_variance"] == (0.5, 0.8)
    assert HEALTH_THRESHOLDS["landing_error_m"] == (1.0, 3.0)
    assert HEALTH_THRESHOLDS["max_alt_m"][0] == 30.0 and HEALTH_THRESHOLDS["dist_home_m"] == (48.0, 50.0)
    for warn, fail in HEALTH_THRESHOLDS.values():
        assert warn < fail


def test_battery_check_uses_the_profile_voltages():
    # 13.5 V is below the LiPo critical voltage but fine for the Li-ion pack.
    assert statuses(health_report(good_metrics(batt_min_v=13.5), ZEEE_LIPO))["battery"] == "FAIL"
    assert statuses(health_report(good_metrics(batt_min_v=13.5), AULINE_LIION))["battery"] == "PASS"
    assert statuses(health_report(good_metrics(batt_min_v=13.1), AULINE_LIION))["battery"] == "WARN"
    assert statuses(health_report(good_metrics(batt_min_v=12.3), AULINE_LIION))["battery"] == "FAIL"
    # Per cell: a healthy 3S pack is not graded against 4S voltages.
    three_s = good_metrics(batt_min_v=11.4, batt_max_v=12.6, batt_sag_v=0.5)
    assert statuses(health_report(three_s, ZEEE_LIPO, cells=3))["battery"] == "PASS"
    assert statuses(health_report(three_s, ZEEE_LIPO))["battery"] == "FAIL"


def test_health_report_without_a_flight():
    idle = good_metrics(flight_time_s=0.0, landing_error_m=None, distance_m=0.0, max_alt_m=0.0)
    report = health_report(idle, ZEEE_LIPO)
    assert report["overall"] == "WARN" and "no flight" in report["note"]
    got = statuses(report)
    assert got["duration"] == got["max_alt"] == got["distance"] == got["landing"] == "N/A"


def test_health_report_with_missing_data():
    empty = good_metrics(vib_rms_max=None, vib_rms_mean=None, batt_min_v=None, batt_sag_v=None, ekf_peak=None, landing_error_m=None)
    report = health_report(empty, ZEEE_LIPO)
    got = statuses(report)
    assert got["vibration"] == got["battery"] == got["ekf"] == got["landing"] == "N/A"
    assert report["overall"] == "PASS"
    assert all(check["value"] is None for check in report["checks"] if check["status"] == "N/A")


def test_envelope_checks_only_warn_for_dataflash_logs():
    far = good_metrics(max_alt_m=80.0, max_dist_home_m=400.0)
    assert statuses(health_report(far, ZEEE_LIPO))["max_alt"] == "FAIL"
    report = health_report(far, ZEEE_LIPO, envelope_applies=False)
    assert statuses(report)["max_alt"] == "WARN" and statuses(report)["distance"] == "WARN"
    assert report["overall"] == "WARN"
    assert "takeoff point" in [c for c in report["checks"] if c["id"] == "landing"][0]["detail"]


def test_tool_verdicts_can_only_raise_a_status():
    tool = {"verdicts": {"vibration": "fail", "ekf": "pass", "battery": "warn"}, "reasons": {"battery": ["pack resistance high"]}}
    report = health_report(good_metrics(ekf_peak=0.6), ZEEE_LIPO, tool=tool)
    got = statuses(report)
    assert got["vibration"] == "FAIL" and got["battery"] == "WARN" and got["ekf"] == "WARN"
    assert "pack resistance high" in [c for c in report["checks"] if c["id"] == "battery"][0]["detail"]
    assert statuses(health_report(good_metrics(), ZEEE_LIPO, tool={"verdicts": {"ekf": "no_data"}}))["ekf"] == "PASS"


def test_detect_cells():
    assert detect_cells(None) is None and detect_cells(1.0) is None
    assert detect_cells(12.6) == 3 and detect_cells(16.8) == 4 and detect_cells(16.0) == 4
    assert detect_cells(25.2) == 6 and detect_cells(4.2) == 1


# Sessions -------------------------------------------------------------------


@pytest.fixture(scope="module")
def bench_session(tmp_path_factory):
    """A real session recorded by the stepped bench vehicle: takeoff, a GoTo leg, landing."""
    from x500_companion.sim.session import SimStack

    folder = tmp_path_factory.mktemp("bench") / "sessions" / "20260102-030405"
    stack = SimStack(session_dir=folder)
    stack.run(3.0)
    orch = stack.orch
    assert orch.command("takeoff")["ok"]
    stack.run(14.0)
    state = orch.state
    target = latlon_from_ne(12.0, 5.0, state.home_lat, state.home_lon)
    assert orch.command("goto", lat=target[0], lon=target[1], alt_m=6.0)["ok"]
    stack.run(40.0, until=lambda: orch.autonomy_state != "TRANSIT")
    assert orch.command("land_now")["ok"]
    stack.run(40.0, until=lambda: not orch.state.armed)
    stack.run(5.0)
    assert not orch.state.armed
    orch.stop()
    return folder, (state.home_lat, state.home_lon)


def assert_report_shape(report, kind):
    assert report["kind"] == kind
    assert set(report["metrics"]) == METRIC_KEYS
    assert list(report["series"]) == SERIES_KEYS
    lengths = {len(values) for values in report["series"].values()}
    assert len(lengths) == 1 and lengths.pop() <= SERIES_POINTS
    assert len(report["track"]) <= SERIES_POINTS
    for point in report["track"]:
        assert len(point) == 4 and all(isinstance(value, (int, float)) for value in point)
    assert report["health"]["overall"] in ("PASS", "WARN", "FAIL")
    assert [check["id"] for check in report["health"]["checks"]] == CHECK_IDS
    assert all(check["status"] in ("PASS", "WARN", "FAIL", "N/A") for check in report["health"]["checks"])
    assert len(report["events"]) <= MAX_EVENTS
    for event in report["events"]:
        assert set(event) == {"t", "kind", "message"}
    json.dumps(report).encode("ascii")


def test_recorded_bench_session(bench_session):
    folder, home = bench_session
    report = read_session(folder)
    assert_report_shape(report, "session")
    assert report["source"] == "session" and report["name"] == "20260102-030405"
    assert report["started_utc"].endswith("Z") and report["notes"] == []
    m = report["metrics"]
    assert m["flight_time_s"] > 20.0 and m["duration_s"] >= m["flight_time_s"]
    assert m["max_alt_m"] == pytest.approx(6.0, abs=0.5)
    assert m["distance_m"] == pytest.approx(13.0, abs=2.5)
    assert m["max_dist_home_m"] == pytest.approx(13.0, abs=1.5)
    assert m["landing_error_m"] == pytest.approx(13.0, abs=1.5)
    assert 14.0 < m["batt_min_v"] <= m["batt_max_v"] < 17.0 and m["batt_sag_v"] >= 0.0
    assert m["ekf_peak"] is not None and m["vib_rms_max"] > 0.0 and m["vib_peak_axis"] is None
    assert report["samples"] == len(report["series"]["t"]) == len(report["track"]) > 40
    # Home comes from a sample taken on the pad, to the precision of the telemetry.
    assert report["home"]["lat"] == pytest.approx(home[0], abs=5e-6)
    assert report["home"]["lon"] == pytest.approx(home[1], abs=5e-6)
    kinds = [event["kind"] for event in report["events"]]
    assert "ARMED" in kinds and "DISARMED" in kinds and "GOTO_ARRIVED" in kinds
    # The vehicle landed away from home on purpose, so the landing check must not pass.
    assert {c["id"]: c["status"] for c in report["health"]["checks"]}["landing"] == "FAIL"
    assert report["health"]["overall"] == "FAIL"
    track = report["track"]
    assert track[0][0] <= 2.5 and track[-1][0] == pytest.approx(m["duration_s"], abs=3.0)
    assert max(point[3] for point in track) == pytest.approx(6.0, abs=0.5)


def test_session_report_uses_the_given_battery_profile(bench_session):
    folder, _ = bench_session
    assert read_session(folder, AULINE_LIION)["profile"] == "battery_auline_liion"
    assert read_session(folder)["profile"] == "battery_zeee_lipo"


def write_v1_session(folder):
    """A session as v1 recorded it: events and a summary card, no telemetry samples."""
    folder.mkdir(parents=True)
    events = [
        {"t": 0.0, "wall": "10:00:00", "kind": "ARMED", "message": "vehicle armed", "data": {}},
        {"t": 4.0, "wall": "10:00:04", "kind": "ORBIT_FRAME", "message": "frame", "data": {}},
        {"t": 61.5, "wall": "10:01:01", "kind": "DISARMED", "message": "vehicle disarmed", "data": {}},
    ]
    (folder / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events))
    summary = {
        "session": {"started_utc": "2026-03-04T10:00:00Z", "duration_s": 70.0, "flight_time_s": 61.5},
        "battery": {"min_voltage_v": 15.1, "max_sag_v": 0.9, "consumed_mah": 300},
        "ekf": {"peak_variance": 0.33},
        "gps_denied": {"return_error_ekf_m": 0.7},
    }
    (folder / "summary.json").write_text(json.dumps(summary))
    return folder


def test_v1_session_without_telemetry(tmp_path):
    report = read_session(write_v1_session(tmp_path / "20260304-100000"))
    assert_report_shape(report, "session")
    assert report["samples"] == 0 and report["track"] == [] and report["series"]["t"] == []
    assert report["started_utc"] == "2026-03-04T10:00:00Z"
    m = report["metrics"]
    assert (m["duration_s"], m["flight_time_s"]) == (70.0, 61.5)
    assert (m["batt_min_v"], m["batt_sag_v"], m["ekf_peak"], m["landing_error_m"]) == (15.1, 0.9, 0.33, 0.7)
    assert [event["kind"] for event in report["events"]] == ["ARMED", "DISARMED"]
    assert report["home"] is None and "summary card" in report["notes"][0]
    assert report["health"]["overall"] == "PASS"


def test_session_reader_tolerates_damaged_files(tmp_path):
    folder = tmp_path / "broken"
    folder.mkdir()
    (folder / "events.jsonl").write_bytes(b'{"t": 1.0, "kind": "A", "message": "ok"}\n[1, 2]\nnot json\n\xff\xfe\n{"t": 2.0, "kind": "B"')
    (folder / "telemetry.jsonl").write_bytes(
        b'{"t": 1.0, "lat": -35.36, "lon": 149.16, "alt_m": 0.0, "armed": false, "batt_v": 16.5}\n'
        b'{"t": "x", "lat": 1}\n'
        b'{"t": 2.0, "lat": null, "lon": null, "alt_m": null, "armed": true, "batt_v": "high", "vib_rms": 3.0}\n'
        b'{"t": 3.0, "lat": -35.36, "lon": 149.16, "alt_m": 2.0, "armed": tr'
    )
    (folder / "summary.json").write_text("{broken")
    report = read_session(folder)
    assert_report_shape(report, "session")
    assert report["samples"] == 2 and len(report["track"]) == 1
    assert [event["kind"] for event in report["events"]] == ["A"]
    assert report["metrics"]["batt_min_v"] == 16.5 and report["metrics"]["vib_rms_max"] == 3.0


# An integer beyond the float range, one beyond the digit limit of int(), and
# floats that are finite alone but not in a sum or a difference.
@pytest.mark.parametrize(
    "number", ["1" + "0" * 400, "-1" + "0" * 400, "1" + "0" * 6000, "1e308", "-1e308", "1e999", "NaN"],
    ids=["10**400", "-10**400", "10**6000", "1e308", "-1e308", "inf", "nan"],
)
def test_session_reader_drops_numbers_that_overflow(tmp_path, number):
    folder = tmp_path / "20260505-050505"
    folder.mkdir()
    good = '{"t": %s, "armed": true, "lat": -35.3632, "lon": 149.1652, "alt_m": %s, "batt_v": 16.0}\n'
    lines = [good % (index, 5) for index in range(4)]
    lines.insert(2, good % (number, 5))
    for name in ("lat", "lon", "alt_m", "dist_home_m", "batt_v", "vib_rms", "ekf_var", "armed", "other"):
        lines.insert(2, '{"t": 1.5, "armed": true, "%s": %s}\n' % (name, number))
    (folder / "telemetry.jsonl").write_text("".join(lines), encoding="ascii")
    event = '{"t": %s, "kind": "%s", "message": "x", "data": {"lat": %s, "lon": 1.0}}\n'
    events = [event % (number, "STATE", "1.0"), event % ("2.0", "HOME", number), event % ("3.0", "STATE", "1.0")]
    (folder / "events.jsonl").write_text("".join(events), encoding="ascii")
    (folder / "summary.json").write_text('{"session": {"duration_s": %s}}' % number, encoding="ascii")
    report = read_session(folder)
    # What the console sends: standard JSON has no NaN or infinity.
    json.dumps(report, allow_nan=False)
    metrics = report["metrics"]
    assert metrics["duration_s"] == 3.0 and metrics["flight_time_s"] == 3.0 and metrics["max_alt_m"] == 5.0
    assert metrics["batt_min_v"] == metrics["batt_max_v"] == 16.0
    assert metrics["vib_rms_max"] is None and metrics["ekf_peak"] is None
    assert report["events"][-1]["t"] == 3.0 and report["home"] is None
    # One damaged session does not take the list down.
    assert [row["duration_s"] for row in FlightLogLibrary(sessions_root=tmp_path).listing()["logs"]] == [3.0]


def test_session_reader_skips_a_deeply_nested_line(tmp_path):
    lines = ["[" * 200000, '{"t": 1.0, "kind": "STATE", "message": "x"}', ""]
    (tmp_path / "events.jsonl").write_text("\n".join(lines), encoding="ascii")
    (tmp_path / "summary.json").write_text("[" * 200000, encoding="ascii")
    assert [event["t"] for event in read_session(tmp_path)["events"]] == [1.0]


def test_empty_and_missing_session_folders(tmp_path):
    (tmp_path / "empty").mkdir()
    for folder in (tmp_path / "empty", tmp_path / "missing"):
        report = read_session(folder)
        assert_report_shape(report, "session")
        assert report["samples"] == 0 and report["events"] == [] and report["health"]["overall"] == "WARN"


def test_session_event_list_is_capped(tmp_path):
    folder = tmp_path / "many"
    folder.mkdir()
    lines = [json.dumps({"t": float(i), "kind": "STATE", "message": "n%d" % i}) for i in range(MAX_EVENTS + 50)]
    (folder / "events.jsonl").write_text("\n".join(lines) + "\n")
    events = read_session(folder)["events"]
    assert len(events) == MAX_EVENTS and events[-1]["message"] == "n%d" % (MAX_EVENTS + 49)


# Demo session ---------------------------------------------------------------


def test_demo_session_reads_like_a_recorded_one(tmp_path):
    folder = write_demo_session(tmp_path / "sessions")
    assert folder == tmp_path / "sessions" / "demo-flight-seed1"
    assert sorted(path.name for path in folder.iterdir()) == ["events.jsonl", "summary.json", "telemetry.jsonl"]
    report = read_session(folder)
    assert_report_shape(report, "session")
    m = report["metrics"]
    assert m["duration_s"] == pytest.approx(180.0, abs=2.0) and 120.0 < m["flight_time_s"] < 180.0
    assert m["max_alt_m"] == pytest.approx(12.0, abs=0.1)
    assert m["distance_m"] > 150.0 and m["max_dist_home_m"] < HEALTH_THRESHOLDS["dist_home_m"][0]
    assert 0.2 <= m["landing_error_m"] <= 0.7
    assert 15.0 < m["batt_min_v"] < m["batt_max_v"] <= 16.8 and m["batt_sag_v"] > 0.2
    assert 5.0 < m["vib_rms_max"] < 30.0 and 0.1 < m["ekf_peak"] < 0.5
    assert report["health"]["overall"] == "PASS"
    assert report["home"] == {"lat": HOME[0], "lon": HOME[1]}
    kinds = {event["kind"] for event in report["events"]}
    assert {"HOME", "ARMED", "MISSION_START", "MISSION_ITEM", "MISSION_COMPLETE", "DISARMED"} <= kinds
    assert report["samples"] > 200 and report["notes"] == []


def test_demo_rows_have_the_recorder_format(tmp_path):
    folder = write_demo_session(tmp_path)
    rows = [json.loads(line) for line in (folder / "telemetry.jsonl").read_text(encoding="ascii").splitlines()]
    recorded = telemetry_sample(1.0, make_state(), "IDLE")
    for row in (rows[0], rows[len(rows) // 2], rows[-1]):
        assert list(row) == list(recorded)
        for key, value in recorded.items():
            assert isinstance(row[key], type(value)) or {type(row[key]), type(value)} <= {int, float}, key
    events = [json.loads(line) for line in (folder / "events.jsonl").read_text(encoding="ascii").splitlines()]
    assert all(list(event) == ["t", "wall", "kind", "message", "data"] for event in events)
    assert [event["t"] for event in events] == sorted(event["t"] for event in events)
    summary = json.loads((folder / "summary.json").read_text(encoding="ascii"))
    assert {"session", "state_transitions", "slz_landing", "gps_denied", "orbit", "battery", "ekf", "safety"} <= set(summary)
    assert summary["synthetic"] is True


def test_demo_session_is_deterministic(tmp_path):
    stamp = "2026-05-06T07:08:09Z"
    a = write_demo_session(tmp_path / "a", seed=7, started_utc=stamp)
    b = write_demo_session(tmp_path / "b", seed=7, started_utc=stamp)
    c = write_demo_session(tmp_path / "c", seed=8, started_utc=stamp)
    for name in ("events.jsonl", "telemetry.jsonl", "summary.json"):
        assert (a / name).read_bytes() == (b / name).read_bytes()
        (a / name).read_bytes().decode("ascii")
    assert (a / "telemetry.jsonl").read_bytes() != (c / "telemetry.jsonl").read_bytes()
    assert a.name == "demo-flight-seed7" and c.name == "demo-flight-seed8"
    assert read_session(a)["started_utc"] == stamp
    first = json.loads((a / "events.jsonl").read_text().splitlines()[0])
    assert first["wall"] == "07:08:09"


def test_demo_session_overwrites_itself_and_keeps_other_files(tmp_path):
    folder = write_demo_session(tmp_path, duration_s=60.0)
    (folder / "notes.txt").write_text("keep")
    short = (folder / "telemetry.jsonl").stat().st_size
    again = write_demo_session(tmp_path, duration_s=300.0)
    assert again == folder and (folder / "telemetry.jsonl").stat().st_size > short
    assert (folder / "notes.txt").read_text() == "keep"
    assert [path.name for path in tmp_path.iterdir()] == ["demo-flight-seed1"]


@pytest.mark.parametrize("duration", [5.0, 20.0, 45.0, 600.0, 1800.0, 99999.0])
def test_demo_session_durations(tmp_path, duration):
    report = read_session(write_demo_session(tmp_path, duration_s=duration))
    wanted = max(20.0, min(1800.0, duration))
    m = report["metrics"]
    assert m["duration_s"] >= wanted - 2.0 and m["duration_s"] <= max(wanted, 60.0) + 2.0
    assert m["landing_error_m"] is not None and m["max_dist_home_m"] < 48.0
    assert len(report["series"]["t"]) <= SERIES_POINTS
    assert report["health"]["overall"] in ("PASS", "WARN")


def test_demo_session_name_is_checked(tmp_path):
    assert write_demo_session(tmp_path, name="bench_demo-1").name == "bench_demo-1"
    for bad in ("../escape", "a/b", ".hidden", "bad name", "x" * 200):
        with pytest.raises(ValueError):
            write_demo_session(tmp_path, name=bad)
    with pytest.raises(ValueError):
        write_demo_session(tmp_path, started_utc="yesterday")
    assert sorted(path.name for path in tmp_path.iterdir()) == ["bench_demo-1"]


# DataFlash: built-in reader -------------------------------------------------


def test_builtin_reader(flight_bin):
    report = read_dataflash(flight_bin)
    assert_report_shape(report, "dataflash")
    assert report["source"] == "builtin" and report["name"] == "00000007.BIN"
    assert report["tool"] is None and report["notes"] == [] and report["cells"] == 4
    m = report["metrics"]
    assert m["duration_s"] == pytest.approx(39.9, abs=0.1)
    assert m["flight_time_s"] == pytest.approx(28.6, abs=0.3)
    assert m["max_alt_m"] == pytest.approx(8.0, abs=0.01)
    assert m["distance_m"] == pytest.approx(39.6, abs=0.5)
    assert m["max_dist_home_m"] == pytest.approx(20.0, abs=0.1)
    assert m["landing_error_m"] == pytest.approx(0.4, abs=0.05)
    # IMU 0 drives the series, the spike of 41 on one axis is the peak axis level.
    assert m["vib_peak_axis"] == pytest.approx(41.0)
    assert m["vib_rms_max"] == pytest.approx(math.sqrt((9.0 + 16.0 + 41.0**2) / 3.0), abs=0.01)
    assert m["ekf_peak"] == pytest.approx(0.62)
    assert m["batt_max_v"] == pytest.approx(16.6, abs=0.01) and m["batt_min_v"] == pytest.approx(15.63, abs=0.02)
    assert m["batt_sag_v"] == pytest.approx(0.96, abs=0.03)
    got = {c["id"]: c["status"] for c in report["health"]["checks"]}
    assert got == {
        "duration": "PASS",
        "max_alt": "PASS",
        "distance": "PASS",
        "vibration": "WARN",
        "battery": "PASS",
        "ekf": "WARN",
        "landing": "PASS",
    }
    assert report["health"]["overall"] == "WARN"
    # ORGN type 1 is home. Type 0 (the EKF origin) is not.
    assert report["home"] == {"lat": HOME[0], "lon": HOME[1]}
    assert [(e["kind"], e["message"]) for e in report["events"]] == [
        ("MODE", "GUIDED"),
        ("MSG", "ArduCopter V4.8.0-dev (test)"),
        ("EVENT", "ARMED"),
        ("EVENT", "LAND_COMPLETE"),
        ("ARM", "DISARMED"),
    ]
    assert len(report["series"]["t"]) == 400 and report["series"]["t"][0] == 0.0
    assert max(report["series"]["vib_rms"]) == m["vib_rms_max"] and max(report["series"]["ekf_var"]) == 0.62


def test_builtin_reader_without_home_record_uses_the_takeoff_point(tmp_path):
    path = write_dataflash(tmp_path / "nohome.bin", flight_records(home_record=False))
    report = read_dataflash(path)
    assert report["home"]["lat"] == pytest.approx(HOME[0], abs=1e-6)
    assert report["metrics"]["landing_error_m"] == pytest.approx(0.4, abs=0.05)


def test_builtin_reader_falls_back_to_gps_records(tmp_path):
    records = [("MODE", {"TimeUS": 1_000_000, "Mode": 5, "ModeNum": 5, "Rsn": 1})]
    for i in range(100):
        t = 1_000_000 + i * 200_000
        alt = 600.0 + (10.0 if 20 <= i < 80 else 0.0)
        lat, lon = latlon_from_ne(i * 0.5 if i < 80 else 40.0, 0.0, *HOME)
        records.append(("GPS", {"TimeUS": t, "Status": 3, "Lat": lat, "Lng": lon, "Alt": alt}))
        records.append(("GPS", {"TimeUS": t, "Status": 1, "Lat": 0.0, "Lng": 0.0, "Alt": 0.0}))
        records.append(("BAT", {"TimeUS": t, "Inst": 0, "Volt": 12.4, "Curr": 5.0}))
    records.append(("ERR", {"TimeUS": 5_000_000, "Subsys": 11, "ECode": 2}))
    report = read_dataflash(write_dataflash(tmp_path / "gps.bin", records))
    assert_report_shape(report, "dataflash")
    m = report["metrics"]
    assert m["max_alt_m"] == pytest.approx(10.0, abs=0.01) and m["flight_time_s"] == pytest.approx(11.8, abs=0.3)
    assert m["vib_rms_max"] is None and m["ekf_peak"] is None and report["cells"] == 3
    assert {"kind": "MODE", "message": "LOITER", "t": 0.0} in report["events"]
    assert [e["message"] for e in report["events"] if e["kind"] == "ERROR"] == ["subsystem 11 code 2"]


def test_builtin_reader_rejects_unreadable_files(tmp_path):
    garbage = tmp_path / "garbage.bin"
    garbage.write_bytes(bytes(range(256)) * 20)
    empty = tmp_path / "empty.bin"
    empty.write_bytes(b"")
    header_only = write_dataflash(tmp_path / "header.bin", [])
    for path in (garbage, empty, header_only, tmp_path / "missing.bin"):
        with pytest.raises(FlightLogError) as caught:
            read_dataflash(path)
        assert caught.value.code == "UNREADABLE" and caught.value.status == 422
        assert caught.value.to_dict() == {"ok": False, "code": "UNREADABLE", "message": caught.value.message}


def test_builtin_reader_reads_a_truncated_log(tmp_path, flight_bin):
    data = flight_bin.read_bytes()
    cut = tmp_path / "cut.bin"
    cut.write_bytes(data[: len(data) // 2 + 7])
    report = read_dataflash(cut)
    assert_report_shape(report, "dataflash")
    assert 15.0 < report["metrics"]["duration_s"] < 25.0
    assert report["metrics"]["landing_error_m"] is None


def test_builtin_reader_size_limit(tmp_path, flight_bin, monkeypatch):
    monkeypatch.setattr(flightlog, "BUILTIN_MAX_BYTES", 1000)
    with pytest.raises(FlightLogError) as caught:
        read_dataflash(flight_bin)
    assert caught.value.code == "TOO_LARGE" and caught.value.status == 413 and "binlog-rs" in caught.value.message


def test_builtin_reader_time_budget(flight_bin, monkeypatch):
    monkeypatch.setattr(flightlog, "BUILTIN_TIME_BUDGET_S", -1.0)
    report = read_dataflash(flight_bin)
    assert "stopped reading" in report["notes"][0]
    assert report["metrics"]["duration_s"] < 39.0


def test_dataflash_event_list_keeps_events_before_text(tmp_path):
    records = [("POS", {"TimeUS": 1_000_000, "Lat": HOME[0], "Lng": HOME[1], "Alt": 584.0, "RelHomeAlt": 0.0, "RelOriginAlt": 0.0})]
    for i in range(MAX_EVENTS + 100):
        records.append(("MSG", {"TimeUS": 1_000_000 + i * 1000, "Message": "text %d" % i}))
    for i in range(20):
        records.append(("EV", {"TimeUS": 2_000_000 + i * 1000, "Id": 200 + i}))
    events = read_dataflash(write_dataflash(tmp_path / "many.bin", records))["events"]
    assert len(events) == MAX_EVENTS
    assert sum(1 for e in events if e["kind"] == "EVENT") == 20
    assert events[-1]["message"] == "EVENT_219" and [e["t"] for e in events] == sorted(e["t"] for e in events)


# DataFlash: binlog-rs adapter -----------------------------------------------


@needs_posix
def test_binlog_adapter(flight_bin, fake_tool):
    tool, folder = fake_tool
    report = read_dataflash(flight_bin, binlog=tool)
    assert_report_shape(report, "dataflash")
    assert report["source"] == "binlog-rs" and report["notes"] == []
    m = report["metrics"]
    # Figures the tool measured replace the ones from the exported records.
    assert m["duration_s"] == 41.2 or m["duration_s"] == 41.3
    assert (m["vib_peak_axis"], m["ekf_peak"], m["batt_min_v"], m["batt_max_v"], m["batt_sag_v"]) == (44.5, 0.31, 15.5, 16.61, 1.01)
    # The track and the remaining figures come from the export.
    builtin = read_dataflash(flight_bin)
    for key in ("flight_time_s", "max_alt_m", "distance_m", "max_dist_home_m", "landing_error_m", "vib_rms_max"):
        assert m[key] == pytest.approx(builtin["metrics"][key], abs=0.01), key
    assert report["track"] == builtin["track"] and report["events"] == builtin["events"]
    assert report["tool"] == {
        "name": "binlog-rs",
        "version": "9.9.9",
        "overall": "warn",
        "verdicts": {"vibration": "pass", "ekf": "pass", "battery": "warn"},
        "reasons": {"vibration": [], "ekf": [], "battery": ["pack resistance 45.7 mOhm"]},
        "firmware": "ArduCopter V4.8.0-dev (test)",
        "parse_clean": True,
    }
    got = {c["id"]: c for c in report["health"]["checks"]}
    assert got["vibration"]["status"] == "WARN" and got["ekf"]["status"] == "PASS"
    assert got["battery"]["status"] == "WARN" and "pack resistance" in got["battery"]["detail"]
    calls = tool_calls(folder)
    assert calls[0] == "health %s --battery lipo --json" % flight_bin
    assert calls[1].startswith("export %s --type POS,GPS,ORGN,BAT,VIBE,XKF4,NKF4,MODE,EV,ERR,MSG,ARM --format jsonl --output " % flight_bin)
    assert len(calls) == 2
    # The export went to a scratch folder that is gone again.
    assert not Path(calls[1].split("--output ")[1]).parent.exists()


@needs_posix
def test_binlog_adapter_passes_the_battery_chemistry(flight_bin, fake_tool):
    tool, folder = fake_tool
    read_dataflash(flight_bin, AULINE_LIION, tool)
    assert tool_calls(folder)[0] == "health %s --battery liion --json" % flight_bin


@needs_posix
@pytest.mark.parametrize("mode", ["fail", "garbage", "export_fail", "sleep", "wrong_tool", "wrong_schema", "no_records"])
def test_binlog_adapter_falls_back_to_the_builtin_reader(flight_bin, fake_tool, monkeypatch, mode):
    tool, folder = fake_tool
    health = json.loads(json.dumps(TOOL_HEALTH))
    if mode == "wrong_tool":
        health["tool"]["name"] = "something-else"
    elif mode == "wrong_schema":
        health["schema_version"] = 2
    elif mode == "no_records":
        health["parse"]["records_parsed"] = 0
    else:
        (folder / "mode").write_text(mode)
    (folder / "health.json").write_text(json.dumps(health))
    if mode == "sleep":
        monkeypatch.setattr(flightlog, "BINLOG_HEALTH_TIMEOUT_S", 0.4)
    report = read_dataflash(flight_bin, binlog=tool)
    assert report["source"] == "builtin" and report["tool"] is None
    assert "built-in reader" in report["notes"][0]
    assert report["metrics"] == read_dataflash(flight_bin)["metrics"]


def test_missing_tool_path_uses_the_builtin_reader(flight_bin, tmp_path):
    report = read_dataflash(flight_bin, binlog=str(tmp_path / "no-such-tool"))
    assert report["source"] == "builtin" and "built-in reader" in report["notes"][0]


@needs_posix
def test_find_binlog(tmp_path, monkeypatch, fake_tool):
    tool, folder = fake_tool
    assert find_binlog() is None
    assert find_binlog(tool) == tool
    assert find_binlog(str(tmp_path / "missing")) is None
    assert find_binlog(str(folder / "mode")) is None  # a file that is not executable
    monkeypatch.setenv(flightlog.BINLOG_ENV, tool)
    assert find_binlog() == tool
    monkeypatch.setenv(flightlog.BINLOG_ENV, str(tmp_path / "missing"))
    assert find_binlog() is None
    monkeypatch.delenv(flightlog.BINLOG_ENV)
    monkeypatch.setattr(flightlog.shutil, "which", lambda name: tool if name == "binlog" else None)
    assert find_binlog() == tool


@pytest.mark.skipif(not REAL_BINLOG or not os.path.isfile(REAL_BINLOG or ""), reason="X500_BINLOG_RS does not name the binlog-rs tool")
def test_real_binlog_tool_agrees_with_the_builtin_reader(flight_bin):
    with_tool = read_dataflash(flight_bin, binlog=REAL_BINLOG)
    builtin = read_dataflash(flight_bin)
    assert with_tool["source"] == "binlog-rs" and with_tool["tool"]["name"] == "binlog-rs"
    for key in METRIC_KEYS - {"batt_sag_v"}:
        assert with_tool["metrics"][key] == pytest.approx(builtin["metrics"][key], abs=0.05), key
    assert with_tool["metrics"]["batt_sag_v"] == pytest.approx(builtin["metrics"]["batt_sag_v"], abs=0.1)
    assert with_tool["track"] == builtin["track"]
    assert with_tool["tool"]["verdicts"]["vibration"] == "warn"


# Library --------------------------------------------------------------------


@pytest.fixture()
def library(tmp_path, flight_bin):
    sessions = tmp_path / "sessions"
    write_demo_session(sessions, duration_s=60.0, started_utc="2026-02-01T10:00:00Z")
    write_v1_session(sessions / "20260304-100000")
    active = sessions / "20260401-090000"
    active.mkdir()
    (active / "events.jsonl").write_text(json.dumps({"t": 0.0, "kind": "STATE", "message": "x"}) + "\n")
    (sessions / "sitl-failures").mkdir()
    (sessions / "sitl-failures" / "report.txt").write_text("not a session")
    (sessions / "bad name!").mkdir()
    (sessions / "bad name!" / "events.jsonl").write_text("{}\n")
    logs = sessions / "logs"
    logs.mkdir()
    (logs / "00000007.BIN").write_bytes(flight_bin.read_bytes())
    (logs / "garbage.bin").write_bytes(b"\x00" * 300)
    (logs / "notes.txt").write_text("x")
    (logs / "odd name.bin").write_bytes(b"\x00")
    return FlightLogLibrary(sessions_root=sessions, logs_dirs=(logs, tmp_path / "absent"), active_session=active)


def test_library_listing(library, monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("DataFlash logs must not be parsed for the list")

    monkeypatch.setattr(flightlog, "read_dataflash", forbidden)
    listing = library.listing()
    assert listing["binlog"] == {"available": False, "path_configured": False}
    rows = {row["id"]: row for row in listing["logs"]}
    assert set(rows) == {"s-demo-flight-seed1", "s-20260304-100000", "s-20260401-090000", "b0-00000007.BIN", "b0-garbage.bin"}
    assert listing["count"] == 5
    for row in listing["logs"]:
        assert list(row) == ["id", "kind", "name", "started_utc", "size_bytes", "duration_s", "flight_time_s", "samples", "overall", "active"]
    stamps = [row["started_utc"] for row in listing["logs"]]
    assert stamps == sorted(stamps, reverse=True)
    assert [row["id"] for row in listing["logs"] if row["active"]] == ["s-20260401-090000"]
    demo = rows["s-demo-flight-seed1"]
    assert demo["kind"] == "session" and demo["overall"] == "PASS" and demo["samples"] > 50
    assert demo["started_utc"] == "2026-02-01T10:00:00Z" and demo["duration_s"] == pytest.approx(60.0, abs=2.0)
    assert rows["s-20260401-090000"]["started_utc"] == "2026-04-01T09:00:00Z"
    assert rows["s-20260304-100000"]["flight_time_s"] == 61.5
    raw = rows["b0-00000007.BIN"]
    assert raw["kind"] == "dataflash" and raw["size_bytes"] > 50000
    assert raw["overall"] is None and raw["duration_s"] is None and raw["samples"] is None


def test_library_report_and_cache(library):
    report = library.report("b0-00000007.BIN")
    assert report["id"] == "b0-00000007.BIN" and report["source"] == "builtin"
    assert library.report("b0-00000007.BIN") is report
    row = [r for r in library.listing()["logs"] if r["id"] == "b0-00000007.BIN"][0]
    assert row["overall"] == "WARN" and row["duration_s"] == report["metrics"]["duration_s"] and row["samples"] == 400
    session = library.report("s-demo-flight-seed1")
    assert session["id"] == "s-demo-flight-seed1" and session["kind"] == "session"
    assert library.report("s-demo-flight-seed1") is session


def test_library_cache_follows_the_file_and_the_profile(library):
    first = library.report("s-20260401-090000")
    path = library.sessions_root / "20260401-090000" / "events.jsonl"
    with open(path, "a") as handle:
        handle.write(json.dumps({"t": 5.0, "kind": "STATE", "message": "y"}) + "\n")
    second = library.report("s-20260401-090000")
    assert len(first["events"]) == 1 and len(second["events"]) == 2
    library.profile = lambda: AULINE_LIION
    assert library.report("s-20260401-090000")["profile"] == "battery_auline_liion"


def test_dataflash_verdict_does_not_outlive_the_battery_profile(library):
    def row():
        return [r for r in library.listing()["logs"] if r["id"] == "b0-00000007.BIN"][0]

    lipo = replace(ZEEE_LIPO, low_v=16.4, critical_v=16.2)
    library.profile = lambda: lipo
    assert library.report("b0-00000007.BIN")["health"]["overall"] == "FAIL" and row()["overall"] == "FAIL"
    # Another profile: the list may not show the verdict of the old one.
    library.profile = lambda: AULINE_LIION
    assert row()["overall"] is None
    assert library.report("b0-00000007.BIN")["health"]["overall"] == "WARN" and row()["overall"] == "WARN"
    # The same name with another chemistry or other voltages is another profile too.
    library.profile = lambda: replace(lipo, chemistry="liion", low_v=13.2, critical_v=12.4)
    assert row()["overall"] is None
    assert library.report("b0-00000007.BIN")["health"]["overall"] == "WARN"
    # Back to the first one: its report is still cached.
    library.profile = lambda: replace(lipo)
    assert row()["overall"] == "FAIL"


def test_battery_profile_cache_key_covers_every_field():
    assert hash(ZEEE_LIPO.cache_key()) == hash(replace(ZEEE_LIPO, params=dict(ZEEE_LIPO.params)).cache_key())
    changed = [{"name": "x"}, {"chemistry": "liion"}, {"cells": 6}, {"low_v": 1.0}, {"params": {"BATT_CAPACITY": 1.0}}]
    keys = {ZEEE_LIPO.cache_key(), *(replace(ZEEE_LIPO, **change).cache_key() for change in changed)}
    assert len(keys) == len(changed) + 1


def test_library_cache_is_bounded(library):
    library.cache_size = 2
    for log_id in ("s-demo-flight-seed1", "s-20260304-100000", "s-20260401-090000", "b0-00000007.BIN"):
        library.report(log_id)
    assert len(library._cache) == 2


@pytest.mark.parametrize(
    "log_id",
    ["nope", "", "s-", "s-missing", "../etc", "s-../logs", "s-..", "b0-../../x.bin", "b9-00000007.BIN", "s-bad name!", "b0-notes.txt", "/etc/passwd", "s-" + "a" * 200],
)
def test_library_unknown_ids(library, log_id):
    with pytest.raises(FlightLogError) as caught:
        library.report(log_id)
    assert caught.value.code == "NOT_FOUND" and caught.value.status == 404


def test_library_reports_unreadable_dataflash(library):
    with pytest.raises(FlightLogError) as caught:
        library.report("b0-garbage.bin")
    assert caught.value.code == "UNREADABLE"
    assert [r["overall"] for r in library.listing()["logs"] if r["id"] == "b0-garbage.bin"] == [None]


def test_library_demo_and_missing_folders(tmp_path):
    library = FlightLogLibrary(sessions_root=tmp_path / "nothing-yet")
    assert library.listing() == {"logs": [], "count": 0, "binlog": {"available": False, "path_configured": False}}
    assert library.write_demo(duration_s=30.0, seed=3) == "s-demo-flight-seed3"
    assert [row["id"] for row in library.listing()["logs"]] == ["s-demo-flight-seed3"]
    assert library.report("s-demo-flight-seed3")["metrics"]["landing_error_m"] is not None


def test_library_lists_an_active_session_outside_the_root(tmp_path):
    elsewhere = tmp_path / "elsewhere" / "run1"
    elsewhere.mkdir(parents=True)
    (elsewhere / "events.jsonl").write_text("{}\n")
    library = FlightLogLibrary(sessions_root=tmp_path / "sessions", active_session=elsewhere)
    assert [(row["id"], row["active"]) for row in library.listing()["logs"]] == [("s-run1", True)]


def test_library_caps_the_session_list(tmp_path, monkeypatch):
    monkeypatch.setattr(flightlog, "MAX_SESSIONS_LISTED", 3)
    for index in range(6):
        folder = tmp_path / ("2026010%d-000000" % (index + 1))
        folder.mkdir()
        (folder / "events.jsonl").write_text("{}\n")
    library = FlightLogLibrary(sessions_root=tmp_path, active_session=tmp_path / "20260101-000000")
    ids = [row["id"] for row in library.listing()["logs"]]
    # The three newest, plus the running session even though it is the oldest.
    assert ids == ["s-20260106-000000", "s-20260105-000000", "s-20260104-000000", "s-20260101-000000"]


@needs_posix
def test_library_uses_the_configured_tool(library, fake_tool):
    tool, _ = fake_tool
    library.binlog_path = tool
    assert library.listing()["binlog"] == {"available": True, "path_configured": True}
    assert library.report("b0-00000007.BIN")["source"] == "binlog-rs"
    library.binlog_path = None
    assert library.report("b0-00000007.BIN")["source"] == "builtin"
