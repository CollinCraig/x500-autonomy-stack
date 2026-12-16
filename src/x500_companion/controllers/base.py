"""Shared controller plumbing: context, outputs and the strict state machine."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, ClassVar

from ..config import SafetyConfig
from ..geometry import CameraIntrinsics, clamp
from ..perception.camera import CameraFrame
from ..perception.home_pad import HomePadLock
from ..perception.slz_fusion import SLZFusionEngine, SLZSolution
from ..safety import GUIDED_ONLY, Setpoint
from ..telemetry import VehicleState

# States every controller can be forced into by the supervisor.
SUPERVISOR_STATES = frozenset({"IDLE", "HOLD", "RTL", "YIELDED_TO_PILOT", "FAULT"})


class InvalidTransition(RuntimeError):
    """Raised when a controller attempts a transition its table does not allow."""


@dataclass(frozen=True)
class Action:
    """A non-setpoint request: set_mode, set_ekf_source or sim_gps."""

    kind: str
    value: Any


@dataclass(frozen=True)
class Event:
    kind: str
    message: str
    data: dict[str, Any] = field(default_factory=dict)


@dataclass
class ControlOutput:
    setpoint: Setpoint | None = None
    actions: list[Action] = field(default_factory=list)
    events: list[Event] = field(default_factory=list)

    def emit(self, kind: str, message: str, **data: Any) -> None:
        self.events.append(Event(kind, message, data))


@dataclass
class ControlContext:
    now: float
    dt: float
    state: VehicleState
    intrinsics: CameraIntrinsics
    safety: SafetyConfig
    fusion: SLZFusionEngine
    height_m: float
    frame: CameraFrame | None = None
    last_frame: CameraFrame | None = None
    slz: SLZSolution | None = None
    slz_fresh: bool = False
    home_lock: HomePadLock | None = None
    sim_mode: bool = False

    @property
    def ground_down(self) -> float:
        """Local NED down coordinate of the ground under the vehicle."""
        return self.state.down + self.height_m

    def down_for_agl(self, agl_m: float) -> float:
        return self.ground_down - agl_m


def fly_to(
    ctx: ControlContext,
    north: float,
    east: float,
    down: float,
    speed_ms: float,
    yaw: float | None,
    switch_m: float = 1.0,
    gain: float = 0.8,
) -> Setpoint:
    """Velocity-limited transit that ends in a position hold.

    Far from the target the vehicle follows a velocity setpoint. The autopilot
    stops by itself if velocity setpoints cease (GUID_TIMEOUT), which is the
    wanted behaviour if the companion dies in transit. Near the target a
    position setpoint takes over.
    """
    s = ctx.state
    dn, de = north - s.north, east - s.east
    dist = math.hypot(dn, de)
    if dist <= switch_m:
        return Setpoint.position(north, east, down, yaw)
    speed = min(speed_ms, gain * dist)
    vd = clamp(1.0 * (down - s.down), -ctx.safety.max_climb_ms, ctx.safety.max_descent_ms)
    return Setpoint.velocity(speed * dn / dist, speed * de / dist, vd, yaw)


class Controller:
    """Base class for the strict controller state machines."""

    name: ClassVar[str] = "controller"
    TRANSITIONS: ClassVar[dict[str, frozenset[str]]] = {}
    # False for controllers that only supervise and never send setpoints.
    commands_vehicle: bool = True

    def __init__(self) -> None:
        self.state = "IDLE"
        self.reason = ""
        self.transitions: list[tuple[float, str, str, str]] = []
        self.result: dict[str, Any] = {}
        self.completed = False
        self._state_t = 0.0

    @property
    def active(self) -> bool:
        return self.state not in SUPERVISOR_STATES

    def time_in_state(self, now: float) -> float:
        return now - self._state_t

    def expected_modes(self) -> frozenset[str]:
        return GUIDED_ONLY

    def vision_dependent(self) -> bool:
        """True while the manoeuvre in its current state needs the camera.

        The supervisor stops a vision-dependent manoeuvre with HOLD when
        perception keeps failing (Orchestrator.PERCEPTION_FAULT_ABORT faults
        in a row), instead of letting it fly on without its eyes.
        """
        return False

    def _go(self, new: str, now: float, reason: str = "") -> None:
        allowed = self.TRANSITIONS.get(self.state, frozenset())
        if new not in allowed:
            raise InvalidTransition("%s: %s -> %s is not allowed" % (self.name, self.state, new))
        self._record(new, now, reason)

    def force(self, new: str, now: float, reason: str = "") -> None:
        """Supervisor override. Only supervisor states may be forced."""
        if new not in SUPERVISOR_STATES:
            raise InvalidTransition("%s: cannot force state %s" % (self.name, new))
        if new != self.state:
            self._record(new, now, reason)

    def _record(self, new: str, now: float, reason: str) -> None:
        self.transitions.append((now, self.state, new, reason))
        self.state = new
        self.reason = reason
        self._state_t = now

    def _finish(self, now: float, reason: str = "complete") -> None:
        self.completed = True
        self._go("IDLE", now, reason)

    def detail(self) -> dict[str, Any]:
        """Extra data for the console (targets, progress)."""
        return {}

    def step(self, ctx: ControlContext) -> ControlOutput:  # pragma: no cover - interface
        raise NotImplementedError
