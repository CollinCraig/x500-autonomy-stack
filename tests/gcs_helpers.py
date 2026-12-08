"""Helpers shared by the ground station tests (orchestrator, API and schema level)."""

from __future__ import annotations

import math
from dataclasses import replace

from helpers import decode
from x500_companion.config import CameraConfig, StackConfig
from x500_companion.geometry import latlon_from_ne
from x500_companion.mission import MissionItem
from x500_companion.sim.loopback import mavlink2

# Commands the loop sends on its own schedule, whatever the operator does.
HOUSEKEEPING_COMMANDS = frozenset({mavlink2.MAV_CMD_SET_MESSAGE_INTERVAL, mavlink2.MAV_CMD_REQUEST_MESSAGE})


def fast_config(**overrides) -> StackConfig:
    """Stack configuration with a slow camera.

    The ground station tests do not look at the image, and perception is most
    of the cost of a simulated second.
    """
    return StackConfig(camera=replace(CameraConfig(), fps=1.0), **overrides)


def fast_stack(session_dir, **overrides):
    from x500_companion.sim.session import SimStack

    return SimStack(config=fast_config(**overrides), session_dir=session_dir)


class WireTap:
    """Records every byte the companion writes to the bench vehicle link."""

    def __init__(self, stack) -> None:
        self.raw: list[bytes] = []
        queue = stack.sim.link.to_vehicle
        original = queue.write

        def write(data: bytes) -> int:
            self.raw.append(bytes(data))
            return original(data)

        queue.write = write

    def mark(self) -> int:
        return len(self.raw)

    def messages(self, mark: int = 0) -> list:
        return decode(b"".join(self.raw[mark:]))

    def of(self, kind: str, mark: int = 0) -> list:
        return [m for m in self.messages(mark) if m.get_type() == kind]

    def commands(self, mark: int = 0) -> list[str]:
        """Everything sent since the mark except heartbeats and stream housekeeping."""
        found: list[str] = []
        for msg in self.messages(mark):
            kind = msg.get_type()
            if kind == "HEARTBEAT":
                continue
            if kind == "COMMAND_LONG":
                if int(msg.command) in HOUSEKEEPING_COMMANDS:
                    continue
                found.append("COMMAND_LONG:%d" % int(msg.command))
            else:
                found.append(kind)
        return found

    def command_longs(self, command: int, mark: int = 0) -> list:
        return [m for m in self.of("COMMAND_LONG", mark) if int(m.command) == command]


def latlon(stack, north: float, east: float) -> tuple[float, float]:
    """Latitude and longitude of a point north and east of the bench vehicle home."""
    return latlon_from_ne(north, east, stack.sim.home_lat, stack.sim.home_lon)


def home_distance(stack, lat: float, lon: float) -> float:
    from x500_companion.geometry import ne_from_latlon

    north, east = ne_from_latlon(lat, lon, stack.sim.home_lat, stack.sim.home_lon)
    return math.hypot(north, east)


def box_mission(stack, alt_m: float = 8.0, size_m: float = 12.0, rtl: bool = True) -> list[MissionItem]:
    """Takeoff, three waypoints near home and RTL."""
    points = [(size_m, 0.0), (size_m, size_m), (0.0, size_m)]
    items = [MissionItem("TAKEOFF", alt_m=alt_m)]
    for north, east in points:
        lat, lon = latlon(stack, north, east)
        items.append(MissionItem("WAYPOINT", lat=lat, lon=lon, alt_m=alt_m))
    if rtl:
        items.append(MissionItem("RTL"))
    return items


def stale_heartbeat(stack) -> None:
    """Make the next heartbeat a full period away, so the reported mode lags a mode change."""
    stack.sim._last_sent[mavlink2.MAVLINK_MSG_ID_HEARTBEAT] = stack.sim.t


def ground_ready(stack, settle_s: float = 2.0) -> None:
    """Bench vehicle on the ground in GUIDED with telemetry and home known."""
    stack.run(settle_s)
    stack.sim.set_mode_name("GUIDED")
    stack.run(0.5)
    assert stack.orch.state.home_known and stack.orch.state.mode == "GUIDED"


def armed_on_ground(stack) -> None:
    ground_ready(stack)
    assert stack.orch.command("arm")["ok"]
    stack.run(0.5)
    assert stack.orch.state.armed


def start_mission(stack, items: list[MissionItem] | None = None) -> list[MissionItem]:
    """Upload a mission, arm on the ground and start it. Returns the items."""
    orch = stack.orch
    ground_ready(stack)
    mission = items if items is not None else box_mission(stack)
    assert orch.mission_upload(mission)["ok"]
    assert orch.command("arm")["ok"]
    stack.run(0.5)
    result = orch.command("mission_start")
    assert result["ok"], result
    assert stack.run(5.0, until=lambda: stack.sim.mode_name == "AUTO")
    stack.run(0.5)
    return mission
