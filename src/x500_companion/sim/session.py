"""Wires the full stack to the kinematic bench vehicle.

Used by the --demo-sim console preview (real-time clock) and by the unit tests
(stepped clock, so a minute of flight runs in well under a second of CPU).
"""

from __future__ import annotations

import time
from dataclasses import replace
from pathlib import Path
from typing import Callable

from ..config import StackConfig
from ..mavlink_client import MavlinkClient
from ..orchestrator import Orchestrator
from ..perception.camera import SyntheticOV9281Camera, telemetry_pose_provider
from .kinematic_vehicle import KinematicVehicleSim
from .world import GroundWorld


class SimStack:
    def __init__(
        self,
        config: StackConfig | None = None,
        session_dir: Path | str | None = None,
        world: GroundWorld | None = None,
        realtime: bool = False,
    ) -> None:
        base = config or StackConfig()
        # The bench vehicle reports obstacles in its own range data, so the
        # companion-side range overlay stays off here.
        self.config = replace(base, sim_commands=True, range_profile_overlay=False)
        self.world = world or GroundWorld()
        self.sim = KinematicVehicleSim(self.world)
        self.realtime = realtime
        self.t = 0.0
        self._t0 = time.monotonic()
        self.client = MavlinkClient(connection=self.sim.link, clock=self.clock)
        self.camera = SyntheticOV9281Camera(
            self.world,
            telemetry_pose_provider(lambda: self.client.state),
            self.config.camera,
            clock=self.clock,
        )
        self.orch = Orchestrator(
            self.client,
            self.camera,
            config=self.config,
            world=self.world,
            session_dir=session_dir,
            clock=self.clock,
        )
        if realtime:
            self.orch.pre_tick_hooks.append(self.sim.advance_to)
        else:
            # Blocking link operations (mission and parameter transfers) step the
            # bench vehicle and the loop themselves while they wait.
            self.orch.idle_pump = lambda: self.run(0.05)

    def clock(self) -> float:
        if self.realtime:
            return time.monotonic() - self._t0
        return self.t

    def run(self, seconds: float, dt: float = 0.05, until: Callable[[], bool] | None = None) -> bool:
        """Step the vehicle and the stack. Returns True if `until` fired."""
        steps = int(round(seconds / dt))
        for _ in range(steps):
            self.t += dt
            self.sim.advance_to(self.t)
            self.orch.tick(self.t)
            if until is not None and until():
                return True
        return False

    def airborne(self, north: float = 0.0, east: float = 0.0, alt_m: float = 6.0, settle_s: float = 2.0) -> None:
        """Place the vehicle in a GUIDED hover and let telemetry settle."""
        self.sim.place_airborne(north, east, alt_m)
        self.run(settle_s)
