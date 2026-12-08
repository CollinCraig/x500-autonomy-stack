"""Small helpers shared by the unit tests."""

from __future__ import annotations

import math
from typing import Callable

from x500_companion.sim.loopback import mavlink2
from x500_companion.telemetry import VehicleState


def make_state(now: float = 100.0, **overrides) -> VehicleState:
    """A healthy vehicle hovering in GUIDED at 10 m over home."""
    state = VehicleState(
        connected=True,
        last_heartbeat_t=now,
        mode="GUIDED",
        custom_mode=4,
        armed=True,
        ekf_flags=0x37F,
        ekf_t=now,
        gps_fix_type=3,
        gps_sats=12,
        range_m=10.0,
        range_t=now,
        flow_quality=150,
        down=-10.0,
        local_t=now,
        attitude_t=now,
        batt_voltage=16.0,
        batt_t=now,
        home_known=True,
        origin_known=True,
    )
    for key, value in overrides.items():
        setattr(state, key, value)
    return state


def decode(raw: bytes) -> list:
    """Decode a MAVLink 2 byte stream into messages."""
    parser = mavlink2.MAVLink(None)
    parser.robust_parsing = True
    return list(parser.parse_buffer(raw) or [])


def run_until(stack, condition: Callable[[], bool], timeout_s: float, dt: float = 0.1) -> bool:
    return stack.run(timeout_s, dt=dt, until=condition)


def truth_distance(stack, north: float, east: float) -> float:
    return math.hypot(stack.sim.north - north, stack.sim.east - east)


def state_sequence(stack) -> list[str]:
    """Autonomy states entered so far, in order."""
    return [entry["to"] for entry in stack.orch.recorder.transitions]


def events_of(stack, kind: str) -> list[dict]:
    return [e for e in stack.orch.recorder.events if e["kind"] == kind]


def is_subsequence(needle: list[str], haystack: list[str]) -> bool:
    it = iter(haystack)
    return all(item in it for item in needle)


def new_stack(tmp_path, config=None, world=None):
    from x500_companion.sim.session import SimStack

    return SimStack(config=config, session_dir=tmp_path / "session", world=world)
