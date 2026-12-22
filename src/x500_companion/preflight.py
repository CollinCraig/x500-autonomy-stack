"""Preflight readiness checklist for the console.

One entry per subsystem the operator has to see green before a flight:
MAVLink link, EKF3, GPS, MTF-01P optical flow and lidar, battery profile,
geofence and the manual RC yield latch. Each entry has a status:

    ok    ready
    warn  usable, but look at it
    bad   do not fly
    idle  no data yet

The checklist only reads state. It never blocks a command: the safety envelope
and the autopilot's own arming checks do that.
"""

from __future__ import annotations

from typing import Any

from .battery_profiles import BatteryProfile
from .config import GpsDeniedConfig, SafetyConfig
from .telemetry import REPORT_TIMEOUT_S, SENSOR_TIMEOUT_S, VehicleState

GPS_FIX_NAMES = ("NO GPS", "NO FIX", "2D FIX", "3D FIX", "DGPS", "RTK FLOAT", "RTK FIXED")
MIN_SATS = 6
MAX_HDOP = 2.0
# A GPS or battery report older than this is not shown as ready. EKF, flow and
# range reports use SafetyConfig.sensor_timeout_s, the limit the flight code has.
MAX_REPORT_AGE_S = 5.0
_ORDER = {"ok": 0, "idle": 1, "warn": 2, "bad": 3}


def _item(key: str, label: str, status: str, detail: str) -> dict[str, str]:
    return {"id": key, "label": label, "status": status, "detail": detail}


def preflight_report(
    state: VehicleState,
    now: float,
    safety: SafetyConfig,
    profile: BatteryProfile,
    *,
    yielded: bool = False,
    yield_mode: str | None = None,
    link_lost_latched: bool = False,
    rc: dict[str, Any] | None = None,
    gps_denied: GpsDeniedConfig | None = None,
) -> dict[str, Any]:
    flow_cfg = gps_denied or GpsDeniedConfig()
    items: list[dict[str, str]] = []

    # MAVLink link.
    age = state.heartbeat_age(now)
    if state.last_heartbeat_t < 0.0:
        items.append(_item("link", "MAVLINK LINK", "bad", "no autopilot heartbeat"))
    elif age > safety.heartbeat_timeout_s:
        items.append(_item("link", "MAVLINK LINK", "bad", "heartbeat lost %.1f s ago" % age))
    elif link_lost_latched:
        items.append(_item("link", "MAVLINK LINK", "warn", "link dropped earlier: re-engage required"))
    else:
        items.append(_item("link", "MAVLINK LINK", "ok", "heartbeat %.1f s" % age))

    # EKF3.
    if state.ekf_t < 0.0:
        items.append(_item("ekf", "EKF3 HEALTH", "idle", "no EKF status yet"))
    elif now - state.ekf_t > REPORT_TIMEOUT_S:
        items.append(_item("ekf", "EKF3 HEALTH", "bad", "no EKF report for %.0f s" % (now - state.ekf_t)))
    elif not state.ekf_healthy:
        why = "no position estimate" if not state.ekf_has_position else "variance %.2f" % state.ekf_max_variance
        items.append(_item("ekf", "EKF3 HEALTH", "bad", why))
    elif state.ekf_max_variance >= 0.5:
        items.append(_item("ekf", "EKF3 HEALTH", "warn", "variance %.2f" % state.ekf_max_variance))
    else:
        source = "absolute" if state.ekf_pos_abs else "relative"
        items.append(_item("ekf", "EKF3 HEALTH", "ok", "%s position, variance %.2f" % (source, state.ekf_max_variance)))

    # GPS.
    fix = GPS_FIX_NAMES[state.gps_fix_type] if 0 <= state.gps_fix_type < len(GPS_FIX_NAMES) else "FIX %d" % state.gps_fix_type
    gps_text = "%s, %d sats, HDOP %.1f" % (fix, state.gps_sats, state.gps_hdop)
    if state.gps_t < 0.0:
        items.append(_item("gps", "GPS M10", "idle", "no GPS data yet"))
    elif not state.gps_fresh(now):
        items.append(_item("gps", "GPS M10", "bad", "no GPS report for %.0f s" % (now - state.gps_t)))
    elif not state.gps_ok:
        status = "warn" if state.ekf_source_set == 2 else "bad"
        items.append(_item("gps", "GPS M10", status, gps_text))
    elif state.gps_sats < MIN_SATS or state.gps_hdop > MAX_HDOP:
        items.append(_item("gps", "GPS M10", "warn", gps_text))
    else:
        items.append(_item("gps", "GPS M10", "ok", gps_text))

    # MTF-01P optical flow and lidar.
    if state.range_t < 0.0 and state.flow_t < 0.0:
        items.append(_item("mtf01p", "MTF-01P FLOW + LIDAR", "idle", "no flow or range data yet"))
    else:
        flow_ok = state.flow_fresh(now) and state.flow_quality >= flow_cfg.min_flow_quality
        detail = "range %.2f m, flow quality %d" % (state.range_m, state.flow_quality)
        silent = [
            name
            for name, stamp in (("range", state.range_t), ("flow", state.flow_t))
            if stamp >= 0.0 and now - stamp > SENSOR_TIMEOUT_S
        ]
        if silent:
            items.append(_item("mtf01p", "MTF-01P FLOW + LIDAR", "bad", "%s reports stopped" % " and ".join(silent)))
        elif state.range_valid and flow_ok:
            items.append(_item("mtf01p", "MTF-01P FLOW + LIDAR", "ok", detail))
        elif not state.armed and state.range_t >= 0.0:
            # On the ground the lidar sits below its minimum range and flow has no texture to track.
            items.append(_item("mtf01p", "MTF-01P FLOW + LIDAR", "warn", detail + " (on the ground)"))
        else:
            items.append(_item("mtf01p", "MTF-01P FLOW + LIDAR", "bad" if state.ekf_source_set == 2 else "warn", detail))

    # Battery profile.
    cell = state.batt_voltage / max(profile.cells, 1)
    batt_text = "%s: %.2f V (%.2f V/cell)" % (profile.label, state.batt_voltage, cell)
    arm_v = profile.params.get("BATT_ARM_VOLT", safety.batt_low_v)
    if state.batt_t < 0.0 or state.batt_voltage < 1.0:
        items.append(_item("battery", "BATTERY PROFILE", "idle", "%s: no voltage yet" % profile.label))
    elif not state.battery_fresh(now):
        items.append(_item("battery", "BATTERY PROFILE", "bad", "no battery report for %.0f s" % (now - state.batt_t)))
    elif state.batt_voltage < safety.batt_low_v:
        items.append(_item("battery", "BATTERY PROFILE", "bad", batt_text + ", below the %.1f V low threshold" % safety.batt_low_v))
    elif not state.armed and state.batt_voltage < arm_v:
        items.append(_item("battery", "BATTERY PROFILE", "warn", batt_text + ", below the %.1f V arming voltage" % arm_v))
    else:
        items.append(_item("battery", "BATTERY PROFILE", "ok", batt_text))

    # Geofence.
    limit = max(0.0, safety.geofence_radius_m - safety.geofence_margin_m)
    fence_text = "%.0f m radius, %.0f m ceiling" % (safety.geofence_radius_m, safety.alt_ceiling_m)
    if not state.home_known:
        items.append(_item("geofence", "GEOFENCE", "bad" if state.connected else "idle", "home position not set"))
    elif not state.origin_known:
        items.append(_item("geofence", "GEOFENCE", "bad", "EKF origin not received, the fence is not centred on home"))
    elif state.dist_home_m > safety.geofence_radius_m or state.alt_rel_home_m > safety.alt_ceiling_m:
        items.append(_item("geofence", "GEOFENCE", "bad", "BREACH: %.1f m from home at %.1f m" % (state.dist_home_m, state.alt_rel_home_m)))
    elif state.dist_home_m > limit:
        items.append(_item("geofence", "GEOFENCE", "warn", "%.1f m from home, inside the margin" % state.dist_home_m))
    else:
        items.append(_item("geofence", "GEOFENCE", "ok", "%s, %.1f m from home" % (fence_text, state.dist_home_m)))

    # Manual RC yield.
    kill = (rc or {}).get("kill_switch", {})
    rc_valid = bool((rc or {}).get("valid"))
    if kill.get("active"):
        items.append(_item("rc_yield", "MANUAL RC YIELD", "bad", "MOTOR EMERGENCY STOP is active (CH%s)" % kill.get("channel")))
    elif yielded:
        items.append(_item("rc_yield", "MANUAL RC YIELD", "warn", "YIELDED TO PILOT (%s): re-engage to hand back" % (yield_mode or state.mode)))
    elif not rc_valid:
        items.append(_item("rc_yield", "MANUAL RC YIELD", "warn", "no RC input reported, pilot override not confirmed"))
    else:
        mode = (rc or {}).get("mode_switch", {})
        items.append(_item("rc_yield", "MANUAL RC YIELD", "ok", "pilot switch position %s, companion not yielded" % mode.get("position", "?")))

    # A stream that stopped leaves its last good values behind.
    reports = {
        "ekf": (state.ekf_t, safety.sensor_timeout_s),
        "gps": (state.gps_t, MAX_REPORT_AGE_S),
        "mtf01p": (min(state.range_t, state.flow_t), safety.sensor_timeout_s),
        "battery": (state.batt_t, MAX_REPORT_AGE_S),
    }
    for item in items:
        last, max_age_s = reports.get(item["id"], (-1.0, MAX_REPORT_AGE_S))
        if item["status"] in ("ok", "warn") and last >= 0.0 and now - last > max_age_s:
            item["status"] = "bad"
            item["detail"] = "no report for %.1f s, last: %s" % (now - last, item["detail"])

    worst = max((item["status"] for item in items), key=lambda status: _ORDER[status])
    return {
        "ready": worst in ("ok",),
        "status": worst,
        "items": items,
        "battery_profile": profile.name,
        "summary": {"ok": "READY", "idle": "WAITING FOR DATA", "warn": "CHECK WARNINGS", "bad": "NOT READY"}[worst],
    }
