"""Preflight does not show old values as ready (X5-5)."""

from __future__ import annotations

import pytest

from helpers import make_state
from x500_companion.battery_profiles import get_profile
from x500_companion.config import SafetyConfig
from x500_companion.preflight import preflight_report

RC = {"valid": True, "kill_switch": {}, "mode_switch": {"position": 1}}


def report(**ages):
    times = {"gps_t": 100.0, "flow_t": 100.0, "gps_hdop": 0.8}
    times.update(ages)
    return preflight_report(make_state(now=100.0, **times), 100.0, SafetyConfig(), get_profile(None), rc=RC)


def test_fresh_data_is_ready():
    assert report()["status"] == "ok"
    assert report(ekf_t=98.6, flow_t=98.6, range_t=98.6)["ready"] is True


@pytest.mark.parametrize("fields, item", [(("ekf_t",), "ekf"), (("flow_t",), "mtf01p"), (("ekf_t", "flow_t"), "ekf")])
@pytest.mark.parametrize("age_s, timeout_s", [(1.6, 1.5), (2.0, 1.5), (0.6, 0.5)])
def test_ekf_and_flow_use_the_configured_sensor_timeout(fields, item, age_s, timeout_s):
    safety = SafetyConfig(sensor_timeout_s=timeout_s)
    state = make_state(now=100.0, **{"gps_t": 100.0, "flow_t": 100.0, "gps_hdop": 0.8, **{f: 100.0 - age_s for f in fields}})
    state.age_sensors(100.0, timeout_s)
    assert state.ekf_stale or state.flow_stale
    result = preflight_report(state, 100.0, safety, get_profile(None), rc=RC)
    assert result["ready"] is False
    assert [i["status"] for i in result["items"] if i["id"] == item] == ["bad"]


@pytest.mark.parametrize(
    "field, item", [("ekf_t", "ekf"), ("gps_t", "gps"), ("range_t", "mtf01p"), ("flow_t", "mtf01p"), ("batt_t", "battery")]
)
def test_a_stream_that_stopped_is_not_ready(field, item):
    result = report(**{field: 40.0})
    assert result["ready"] is False
    entry = [i for i in result["items"] if i["id"] == item][0]
    assert entry["status"] == "bad" and "no report for 60.0 s" in entry["detail"]
