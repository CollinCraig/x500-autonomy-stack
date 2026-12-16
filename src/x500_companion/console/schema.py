"""API description of the field console: OpenAPI 3.1 plus the WebSocket messages.

docs/ipad-api-schema.json is generated from this module:

    python scripts/export_api_schema.py

The REST part is the OpenAPI document of the running application. The
WebSocket part is under the "x-websocket" key, and the state snapshot it
pushes is in components.schemas.StateSnapshot (GET /api/state returns the same
object).

The snapshot schema is derived from a real snapshot of the bench vehicle, so
it lists every field the console receives. The field types come from that
snapshot, the descriptions and the types of fields that are empty on the
bench come from the tables below. A unit test regenerates the document and
compares it with the committed file.
"""

from __future__ import annotations

from typing import Any

SCHEMA_FILE = "docs/ipad-api-schema.json"

_NUMBER = {"type": "number"}
_STRING = {"type": "string"}
_NUMBER_LIST = {"type": "array", "items": _NUMBER}
_OPTIONAL_PIXEL = {
    "type": ["object", "null"],
    "properties": {"u": _NUMBER, "v": _NUMBER, "r": _NUMBER},
    "description": "Normalised image position (u, v) and radius r, null when there is none",
}
_OPTIONAL_POINT = {"type": ["array", "null"], "items": _NUMBER, "description": "[north_m, east_m] from home, or null"}

# Schemas that cannot be read from a bench snapshot: values that are null or
# lists that are empty there. Keys are dotted paths below the snapshot.
HINTS: dict[str, dict[str, Any]] = {
    "autonomy.controller": {"type": ["string", "null"], "description": "Active controller, null when idle"},
    "autonomy.detail": {"type": "object", "description": "Controller-specific progress fields"},
    "autonomy.yield_mode": {"type": ["string", "null"], "description": "Flight mode the pilot selected"},
    "events": {
        "type": "array",
        "description": "Last 40 recorder events",
        "items": {
            "type": "object",
            "properties": {
                "t": _NUMBER,
                "wall": _STRING,
                "kind": _STRING,
                "message": _STRING,
                "data": {"type": "object"},
            },
        },
    },
    "goto": {
        "type": ["object", "null"],
        "description": "Active GoTo target, null when no GoTo is running",
        "properties": {"lat": _NUMBER, "lon": _NUMBER, "alt_m": _NUMBER},
    },
    "mission.mission_items": {
        "type": "array",
        "description": "Compact mission items: [seq, command, lat, lon, alt_m]",
        "items": {"type": "array", "prefixItems": [_NUMBER, _STRING, _NUMBER, _NUMBER, _NUMBER]},
    },
    "overlay.candidates": {
        "type": "array",
        "description": "Landing zone candidates: [u, v, w, h, score], normalised",
        "items": _NUMBER_LIST,
    },
    "overlay.hazards": {"type": "array", "description": "Hazard boxes: [x, y, w, h], normalised", "items": _NUMBER_LIST},
    "overlay.home_lock": {
        "type": ["object", "null"],
        "description": "Home pad lock in the image, null when not locked",
        "properties": {"u": _NUMBER, "v": _NUMBER, "r": _NUMBER, "score": _NUMBER},
    },
    "overlay.orbit_target": _OPTIONAL_PIXEL,
    "overlay.target": _OPTIONAL_PIXEL,
    "perception.latency_ms": {"type": ["number", "null"]},
    "radar.aborted_pad": _OPTIONAL_POINT,
    "radar.hazards": {"type": "array", "description": "[north_m, east_m, radius_m] from home", "items": _NUMBER_LIST},
    "radar.orbit": {
        "type": ["object", "null"],
        "properties": {"target": _NUMBER_LIST, "radius_m": _NUMBER, "progress_deg": _NUMBER},
    },
    "radar.pad": _OPTIONAL_POINT,
    "rc.mode_switch.mode": {
        "type": ["string", "null"],
        "description": "Flight mode of the switch position, null until FLTMODEn has been read",
    },
    "safety.reasons": {"type": "array", "items": _STRING, "description": "Active safety envelope reasons"},
    "statustext": {
        "type": "array",
        "description": "Autopilot STATUSTEXT and companion events, oldest first (last 80)",
        "items": {
            "type": "object",
            "properties": {
                "seq": {"type": "number", "description": "Line number, increases by one per line"},
                "t": {"type": "number", "description": "Session time, s"},
                "severity": {"type": "number", "description": "MAV_SEVERITY: 0 emergency to 7 debug"},
                "text": _STRING,
                "source": {"type": "string", "enum": ["autopilot", "companion"]},
            },
        },
    },
    "trail": {
        "type": "array",
        "description": "Breadcrumb trail, oldest first: [lat, lon, alt_m, t]. At most 300 points",
        "items": _NUMBER_LIST,
    },
    "vehicle.rangefinder.quality": {"type": ["number", "null"], "description": "Signal quality, null when not reported"},
    "vehicle.rc_channels": {"type": "array", "items": _NUMBER, "description": "RC input PWM, channels 1 to 8"},
}

DESCRIPTIONS: dict[str, str] = {
    "t": "Companion clock, s",
    "tick": "Control loop tick counter",
    "frame_seq": "Sequence number of the latest camera frame",
    "autonomy": "Autonomy state machine",
    "autonomy.state": "IDLE, HOLD, RTL, MISSION, FAULT, YIELDED_TO_PILOT or a controller state",
    "autonomy.yielded": "True while the pilot override latch is set",
    "vehicle": "Vehicle telemetry",
    "vehicle.roll_deg": "Roll, degrees",
    "vehicle.pitch_deg": "Pitch, degrees",
    "vehicle.yaw_deg": "Yaw, degrees",
    "vehicle.heading_deg": "Compass heading, 0 to 360 degrees",
    "vehicle.groundspeed_ms": "Ground speed, m/s",
    "vehicle.airspeed_ms": "Airspeed from VFR_HUD, m/s",
    "vehicle.climb_rate_ms": "Climb rate, m/s, positive up",
    "vehicle.alt_rel_m": "Height above home, m",
    "vehicle.alt_msl_m": "Altitude above mean sea level, m",
    "vehicle.lat": "Latitude, degrees",
    "vehicle.lon": "Longitude, degrees",
    "vehicle.gps_sats": "Satellites in view",
    "vehicle.gps_hdop": "Horizontal dilution of precision",
    "vehicle.gps_fix_type": "GPS_FIX_TYPE: 0 none, 2 2D, 3 3D, 4 DGPS, 5 RTK float, 6 RTK fixed",
    "vehicle.home_lat": "Home latitude, degrees",
    "vehicle.home_lon": "Home longitude, degrees",
    "vehicle.home_alt_m": "Home altitude above mean sea level, m",
    "vehicle.mission_current_seq": "MISSION_CURRENT sequence number, -1 until reported",
    "vehicle.mission_count": "MISSION_CURRENT total as the autopilot reports it, -1 until reported",
    "vehicle.mission_state": "UNKNOWN, NO_MISSION, NOT_STARTED, ACTIVE, PAUSED or COMPLETE",
    "vehicle.vibration": "VIBRATION levels, m/s^2, and accelerometer clipping counts",
    "rc": "RC input decoded for the RadioMaster Pocket",
    "rc.channels": "Eight channels with label, PWM, percent and role",
    "rc.mode_switch": "Flight mode switch: channel, PWM, position 1 to 6 and the mode it selects",
    "rc.kill_switch": "Motor Emergency Stop switch: channel, PWM, active and SAFE, KILL ACTIVE or NO SIGNAL",
    "preflight": "Preflight checklist",
    "preflight.items": "One entry per subsystem: id, label, status (ok, warn, bad, idle) and detail",
    "mission": "Mission progress",
    "mission.mission_current_seq": "Mission item the vehicle is flying",
    "mission.mission_count": "Number of mission items (without the home slot)",
    "mission.mission_state": "UNKNOWN, NO_MISSION, NOT_STARTED, ACTIVE, PAUSED or COMPLETE",
    "mission.active": "True while the companion supervises an AUTO mission it started",
    "mission.revision": "Increases when the mission known on the vehicle changes: fetch GET /api/mission",
    "battery_profile": "Active battery profile",
    "params": "Parameter cache status",
    "limits": "Envelope limits the console uses for input checks",
    "safety": "Safety envelope status",
    "safety.mode_request": "Safety mode (RTL or LAND) being resent until the vehicle reports it, empty when none",
    "safety.mode_request_attempts": "How many times the pending safety mode has been sent",
    "safety.mode_alarm": "Hard alarm text when a safety RTL or LAND was refused or never confirmed, empty when none",
    "perception": "Hazard detector and landing zone status",
    "overlay": "Camera overlay in normalised image coordinates",
    "radar": "Top-down situation display in metres from home",
    "sim": "Simulation switches",
}


def _infer(value: Any, path: str) -> dict[str, Any]:
    """JSON Schema of a snapshot value. Hints win over what the value shows."""
    if path in HINTS:
        schema = dict(HINTS[path])
    elif isinstance(value, dict):
        schema = {
            "type": "object",
            "properties": {key: _infer(value[key], "%s.%s" % (path, key) if path else key) for key in sorted(value)},
        }
    elif isinstance(value, bool):
        schema = {"type": "boolean"}
    elif isinstance(value, (int, float)):
        schema = {"type": "number"}
    elif isinstance(value, str):
        schema = {"type": "string"}
    elif isinstance(value, (list, tuple)):
        schema = {"type": "array"}
        if value:
            schema["items"] = _infer(value[0], path + "[]")
    else:
        schema = {"type": "null"}
    if path in DESCRIPTIONS and "description" not in schema:
        schema["description"] = DESCRIPTIONS[path]
    return schema


def snapshot_schema(snapshot: dict[str, Any]) -> dict[str, Any]:
    schema = _infer(snapshot, "")
    schema["title"] = "StateSnapshot"
    schema["description"] = "Telemetry snapshot pushed on the WebSocket and returned by GET /api/state."
    return schema


def unresolved_paths(schema: dict[str, Any], path: str = "") -> list[str]:
    """Fields whose type could not be read from the bench snapshot and have no hint."""
    found: list[str] = []
    kind = schema.get("type")
    if kind == "null" or (kind == "array" and "items" not in schema):
        found.append(path)
    for key, child in schema.get("properties", {}).items():
        found.extend(unresolved_paths(child, "%s.%s" % (path, key) if path else key))
    return found


def websocket_schema() -> dict[str, Any]:
    ref = {"$ref": "#/components/schemas/StateSnapshot"}
    result = {
        "type": "object",
        "description": "Command result. Refusals carry ok false and a message, some also a code",
        "required": ["ok", "message"],
        "properties": {"ok": {"type": "boolean"}, "message": _STRING, "code": _STRING},
        "additionalProperties": True,
    }
    return {
        "path": "/ws",
        "description": (
            "One socket per console. The server pushes a state message at up to 10 Hz, only when the "
            "control loop has produced a new snapshot. The client sends commands and pings and gets "
            "one ack or pong per message, matched by id."
        ),
        "server_to_client": {
            "state": {
                "type": "object",
                "required": ["type", "data"],
                "properties": {"type": {"const": "state"}, "data": ref},
            },
            "ack": {
                "type": "object",
                "required": ["type", "id", "result"],
                "properties": {
                    "type": {"const": "ack"},
                    "id": {"description": "The id of the command message, null when it had none"},
                    "cmd": _STRING,
                    "result": result,
                },
            },
            "pong": {
                "type": "object",
                "required": ["type", "id"],
                "properties": {"type": {"const": "pong"}, "id": {}},
            },
        },
        "client_to_server": {
            "command": {
                "type": "object",
                "required": ["cmd"],
                "properties": {
                    "id": {"description": "Any JSON value, echoed in the ack"},
                    "cmd": {"type": "string", "description": "A command name from GET /api/commands"},
                    "params": {"type": "object", "description": "Command parameters"},
                },
            },
            "ping": {
                "type": "object",
                "required": ["type"],
                "properties": {"type": {"const": "ping"}, "id": {}},
            },
        },
    }


def exemplar_snapshot() -> dict[str, Any]:
    """A snapshot of the bench vehicle in a state that fills most fields."""
    from ..mission import MissionItem
    from ..sim.session import SimStack

    stack = SimStack()
    stack.run(2.0)
    orch = stack.orch
    orch.params_refresh()
    home = orch.state
    orch.mission_upload(
        [
            MissionItem("TAKEOFF", alt_m=8.0),
            MissionItem("WAYPOINT", lat=home.home_lat + 0.0001, lon=home.home_lon, alt_m=8.0),
            MissionItem("RTL"),
        ]
    )
    stack.airborne(alt_m=8.0)
    orch.command("goto", lat=home.home_lat + 0.0002, lon=home.home_lon + 0.0001, alt_m=8.0)
    stack.run(2.0)
    snapshot = orch.snapshot()
    orch.stop()
    return snapshot


def build_schema(app: Any, snapshot: dict[str, Any] | None = None) -> dict[str, Any]:
    """The full API document for an application made by create_app()."""
    document = dict(app.openapi())
    components = dict(document.get("components", {}))
    schemas = dict(components.get("schemas", {}))
    schemas["StateSnapshot"] = snapshot_schema(snapshot if snapshot is not None else exemplar_snapshot())
    components["schemas"] = dict(sorted(schemas.items()))
    document["components"] = components
    document["x-websocket"] = websocket_schema()
    paths = document.get("paths", {})
    state = paths.get("/api/state", {}).get("get")
    if state is not None:
        state["responses"] = {
            "200": {
                "description": "Latest snapshot",
                "content": {"application/json": {"schema": {"$ref": "#/components/schemas/StateSnapshot"}}},
            }
        }
    return document


def build_document() -> dict[str, Any]:
    """The document that is written to docs/ipad-api-schema.json."""
    from ..sim.session import SimStack
    from .server import create_app

    stack = SimStack()
    try:
        return build_schema(create_app(stack.orch))
    finally:
        stack.orch.stop()
