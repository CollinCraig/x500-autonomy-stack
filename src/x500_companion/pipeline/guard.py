"""The guard boundary: where a setpoint leaves the companion.

OfflineGuardModel  In-process stand-in used by offline runs. It applies the
                   speed limits of the shipped mavguard-rs configuration and
                   the "only while ACTIVE" rule, and answers allow, clamp,
                   deny or timeout. It is a small model for exercising the
                   pipeline. It is not the Rust policy and proves nothing
                   about mavguard-rs.

MavguardLink       A MAVLink 2 client for a running mavguard-rs (TCP or UDP).
                   Per frame it sends the velocity setpoint and then a
                   read-only probe, MAV_CMD_REQUEST_MESSAGE, and waits for the
                   COMMAND_ACK. mavguard-rs forwards that command to the
                   autopilot in every supervisor state, so the time from send
                   to ACK is a full round trip: companion, guard, serial
                   link, autopilot and back.

What the wire can and cannot show. mavguard-rs does not acknowledge
setpoints. Its verdict on a setpoint (forwarded, clamped or dropped) goes to
its audit ring, not back to the sender. The link therefore reports the probe
result and the supervisor state from the guard's own heartbeat
(component 194, state in custom_mode), and says whether that state lets
setpoints through. It does not claim a per-setpoint verdict.

Safety. The link refuses to run against an armed vehicle and stops the moment
the autopilot heartbeat shows the armed flag. The bench run is for a vehicle
on the bench with the propellers off.
"""

from __future__ import annotations

import math
import os
import select
import socket
import time
from dataclasses import dataclass, field
from typing import Any, Callable

os.environ.setdefault("MAVLINK20", "1")

from pymavlink.dialects.v20 import ardupilotmega as mavlink2  # noqa: E402

from .clock import Clock, WallClock  # noqa: E402
from .policy import PolicyOutput  # noqa: E402

VERDICT_ALLOW = "allow"
VERDICT_CLAMP = "clamp"
VERDICT_DENY = "deny"
VERDICT_TIMEOUT = "timeout"
VERDICT_ACK_ACCEPTED = "ack_accepted"
VERDICT_ACK_DENIED = "ack_denied"
VERDICT_ACK_OTHER = "ack_other"

GUARD_STATES = {0: "AWAITING_VEHICLE", 1: "ACTIVE", 2: "YIELDED_TO_PILOT", 3: "WATCHDOG_TRIPPED"}
STATE_UNKNOWN = "UNKNOWN"

# Velocity only, body frame: ignore position, acceleration, yaw and yaw rate.
MASK_BODY_VELOCITY = 0b1101_1100_0111
PROBE_MESSAGE_ID = mavlink2.MAVLINK_MSG_ID_AUTOPILOT_VERSION
# Longest wait the link accepts, s. A NaN deadline never passes, so every
# timeout is checked before it is used.
MAX_LINK_TIMEOUT_S = 600.0


class GuardLinkError(RuntimeError):
    """The guard, or the autopilot behind it, could not be reached."""


class VehicleArmed(RuntimeError):
    """The autopilot reports armed. The bench harness does not run then."""


@dataclass(frozen=True)
class GuardDecision:
    verdict: str
    reason: str = ""
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    guard_state: str = STATE_UNKNOWN
    setpoint_sent: bool = False

    @property
    def timed_out(self) -> bool:
        return self.verdict == VERDICT_TIMEOUT


@dataclass(frozen=True)
class GuardLimits:
    """Speed limits as shipped in mavguard-rs config/x500_v2.toml."""

    max_horiz_speed_ms: float = 5.0
    max_climb_ms: float = 2.0
    max_descent_ms: float = 1.5


class OfflineGuardModel:
    kind = "model"

    def __init__(
        self,
        clock: Clock,
        limits: GuardLimits | None = None,
        state: str = "ACTIVE",
        timeout_every: int = 0,
        timeout_ns: int = 250_000_000,
    ) -> None:
        self.clock = clock
        self.limits = limits or GuardLimits()
        self.state = state
        self.timeout_every = int(timeout_every)
        self.timeout_ns = int(timeout_ns)
        self.submitted = 0

    def connect(self) -> None:
        return None

    def close(self) -> None:
        return None

    def describe(self) -> dict[str, object]:
        return {
            "kind": self.kind,
            "real_hardware": False,
            "note": "in-process guard model, not mavguard-rs",
            "state": self.state,
            "timeout_every": self.timeout_every,
        }

    def submit(self, out: PolicyOutput) -> GuardDecision:
        self.submitted += 1
        if self.timeout_every > 0 and self.submitted % self.timeout_every == 0:
            self.clock.sleep_until_ns(self.clock.now_ns() + self.timeout_ns)
            return GuardDecision(VERDICT_TIMEOUT, "no_reply", guard_state=self.state, setpoint_sent=True)
        self.clock.charge("mavguard_rtt")
        if self.state != "ACTIVE":
            return GuardDecision(VERDICT_DENY, "guard_state", guard_state=self.state, setpoint_sent=True)
        if not all(math.isfinite(v) for v in (out.vx, out.vy, out.vz)):
            return GuardDecision(VERDICT_DENY, "non_finite", guard_state=self.state, setpoint_sent=True)
        lim = self.limits
        vx, vy, vz = out.vx, out.vy, out.vz
        speed = math.sqrt(vx * vx + vy * vy)
        if speed > lim.max_horiz_speed_ms:
            scale = lim.max_horiz_speed_ms / speed
            vx, vy = vx * scale, vy * scale
        vz = min(lim.max_descent_ms, max(-lim.max_climb_ms, vz))
        clamped = (vx, vy, vz) != (out.vx, out.vy, out.vz)
        return GuardDecision(
            VERDICT_CLAMP if clamped else VERDICT_ALLOW,
            "speed_limit" if clamped else "",
            vx,
            vy,
            vz,
            guard_state=self.state,
            setpoint_sent=True,
        )


def check_timeout(name: str, value: float) -> float:
    """A finite timeout in (0, MAX_LINK_TIMEOUT_S] seconds. Raises ValueError."""
    # Written so that NaN fails too.
    if not 0.0 < value <= MAX_LINK_TIMEOUT_S:
        raise ValueError("%s must be positive and at most %.0f s" % (name, MAX_LINK_TIMEOUT_S))
    return float(value)


def parse_guard_uri(uri: str) -> tuple[str, str, int]:
    """Split tcp:<host>:<port> or udpout:<host>:<port>."""
    scheme, sep, rest = uri.strip().partition(":")
    host, sep2, port = rest.rpartition(":")
    if scheme not in ("tcp", "udpout") or not sep or not sep2 or not host or not port.isdigit():
        raise ValueError("guard link must look like tcp:<host>:<port> or udpout:<host>:<port>")
    return scheme, host, int(port)


@dataclass
class LinkCounters:
    heartbeats_sent: int = 0
    setpoints_sent: int = 0
    probes_sent: int = 0
    acks: int = 0
    timeouts: int = 0
    stray_acks: int = 0
    bad_frames: int = 0
    guard_states: dict[str, int] = field(default_factory=dict)

    def to_dict(self) -> dict[str, object]:
        return {
            "heartbeats_sent": self.heartbeats_sent,
            "setpoints_sent": self.setpoints_sent,
            "probes_sent": self.probes_sent,
            "acks": self.acks,
            "timeouts": self.timeouts,
            "stray_acks": self.stray_acks,
            "bad_frames": self.bad_frames,
        }


class _ByteSink:
    def __init__(self) -> None:
        self.data = bytearray()

    def write(self, data: bytes) -> int:
        self.data += data
        return len(data)

    def take(self) -> bytes:
        data = bytes(self.data)
        self.data.clear()
        return data


class MavguardLink:
    kind = "mavguard"

    def __init__(
        self,
        uri: str = "tcp:127.0.0.1:5770",
        *,
        source_system: int = 1,
        source_component: int = 191,
        vehicle_sysid: int = 1,
        vehicle_compid: int = 1,
        guard_compid: int = 194,
        ack_timeout_s: float = 0.25,
        heartbeat_interval_s: float = 0.2,
        send_setpoints: bool = True,
        require_guard: bool = True,
        clock: Clock | None = None,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        self.uri = uri
        self.scheme, self.host, self.port = parse_guard_uri(uri)
        self.source_system = source_system
        self.source_component = source_component
        self.vehicle_sysid = vehicle_sysid
        self.vehicle_compid = vehicle_compid
        self.guard_compid = guard_compid
        self.ack_timeout_s = check_timeout("ack_timeout_s", ack_timeout_s)
        self.heartbeat_interval_s = float(heartbeat_interval_s)
        self.send_setpoints = bool(send_setpoints)
        self.require_guard = bool(require_guard)
        self.clock = clock or WallClock()
        self._monotonic = monotonic
        self._sock: socket.socket | None = None
        self._sink = _ByteSink()
        self._mav = mavlink2.MAVLink(self._sink, srcSystem=source_system, srcComponent=source_component)
        self._parser = mavlink2.MAVLink(None)
        self._parser.robust_parsing = True
        self._last_heartbeat = -1e9
        self._start = monotonic()
        self._settle_until = 0.0
        self.counters = LinkCounters()
        self.vehicle_seen = False
        self.guard_seen = False
        # Set by the first armed heartbeat and never cleared: a vehicle that was
        # armed for a moment ends the run, whatever it reports afterwards.
        self.armed = False
        self.vehicle_mode: int | None = None
        self.guard_state = STATE_UNKNOWN

    # Socket ------------------------------------------------------------

    def _open(self, timeout_s: float) -> None:
        try:
            if self.scheme == "tcp":
                sock = socket.create_connection((self.host, self.port), timeout=timeout_s)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            else:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.connect((self.host, self.port))
            sock.setblocking(False)
        except OSError as exc:
            raise GuardLinkError("could not open %s: %s" % (self.uri, exc)) from exc
        self._sock = sock

    def _flush(self) -> None:
        data = self._sink.take()
        if not data or self._sock is None:
            return
        try:
            self._sock.setblocking(True)
            self._sock.sendall(data)
        except OSError as exc:
            raise GuardLinkError("send to %s failed: %s" % (self.uri, exc)) from exc
        finally:
            self._sock.setblocking(False)

    def _receive(self, timeout_s: float) -> list[Any]:
        """Wait up to timeout_s for bytes and return the decoded messages."""
        if self._sock is None:
            raise GuardLinkError("guard link is not open")
        try:
            ready, _, _ = select.select([self._sock], [], [], max(0.0, timeout_s))
            if not ready:
                return []
            data = self._sock.recv(65536)
        except (BlockingIOError, InterruptedError):
            return []
        except OSError as exc:
            # A UDP socket reports a closed remote port as a refused connection.
            if self.scheme == "udpout":
                return []
            raise GuardLinkError("receive from %s failed: %s" % (self.uri, exc)) from exc
        if not data:
            if self.scheme == "tcp":
                raise GuardLinkError("%s closed the connection" % self.uri)
            return []
        messages = []
        for message in self._parser.parse_buffer(data) or []:
            if message.get_type() == "BAD_DATA":
                self.counters.bad_frames += 1
                continue
            self._note(message)
            messages.append(message)
        return messages

    # State from the wire --------------------------------------------------

    def _note(self, message: Any) -> None:
        if message.get_type() != "HEARTBEAT" or message.get_srcSystem() != self.vehicle_sysid:
            return
        component = message.get_srcComponent()
        if component == self.vehicle_compid:
            self.vehicle_seen = True
            if message.base_mode & mavlink2.MAV_MODE_FLAG_SAFETY_ARMED:
                self.armed = True
            self.vehicle_mode = int(message.custom_mode)
        elif component == self.guard_compid:
            self.guard_seen = True
            self.guard_state = GUARD_STATES.get(int(message.custom_mode), "STATE_%d" % message.custom_mode)

    def _is_probe_ack(self, message: Any) -> bool:
        if message.get_type() != "COMMAND_ACK" or message.command != mavlink2.MAV_CMD_REQUEST_MESSAGE:
            return False
        target_system = getattr(message, "target_system", 0)
        target_component = getattr(message, "target_component", 0)
        return target_system in (0, self.source_system) and target_component in (0, self.source_component)

    def _heartbeat_if_due(self) -> None:
        now = self._monotonic()
        if now - self._last_heartbeat < self.heartbeat_interval_s:
            return
        self._last_heartbeat = now
        self._mav.heartbeat_send(
            mavlink2.MAV_TYPE_ONBOARD_CONTROLLER,
            mavlink2.MAV_AUTOPILOT_INVALID,
            0,
            0,
            mavlink2.MAV_STATE_ACTIVE,
        )
        self.counters.heartbeats_sent += 1

    # Public --------------------------------------------------------------

    def connect(self, timeout_s: float = 10.0, guard_wait_s: float = 3.0) -> None:
        """Open the link and wait for the autopilot and guard heartbeats.

        Raises ValueError for a timeout that is not finite, positive and bounded.
        """
        timeout_s = check_timeout("timeout_s", timeout_s)
        guard_wait_s = check_timeout("guard_wait_s", guard_wait_s)
        self._open(timeout_s)
        deadline = self._monotonic() + timeout_s
        while not self.vehicle_seen:
            self._heartbeat_if_due()
            self._flush()
            if self._monotonic() >= deadline:
                raise GuardLinkError(
                    "no autopilot heartbeat from system %d on %s within %.1f s"
                    % (self.vehicle_sysid, self.uri, timeout_s)
                )
            self._receive(0.05)
        # The guard heartbeat is 1 Hz, so give it a few periods.
        deadline = self._monotonic() + guard_wait_s
        while not self.guard_seen and self._monotonic() < deadline:
            self._heartbeat_if_due()
            self._flush()
            self._receive(0.05)
        if self.require_guard and not self.guard_seen:
            raise GuardLinkError(
                "an autopilot answers on %s but no mavguard heartbeat (component %d) was seen: "
                "the link does not go through mavguard-rs" % (self.uri, self.guard_compid)
            )
        if self.armed:
            raise VehicleArmed("the autopilot reported armed, the bench harness only runs disarmed")

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None

    def describe(self) -> dict[str, object]:
        return {
            "kind": self.kind,
            "real_hardware": bool(self.guard_seen),
            "uri": self.uri,
            "guard_heartbeat_seen": self.guard_seen,
            "autopilot_heartbeat_seen": self.vehicle_seen,
            "setpoints_sent": self.send_setpoints,
            "probe": "MAV_CMD_REQUEST_MESSAGE(%d) to COMMAND_ACK" % PROBE_MESSAGE_ID,
            "note": "the ACK is for the probe. Setpoint verdicts are in the mavguard audit ring",
            "counters": self.counters.to_dict(),
        }

    def _settle(self) -> None:
        """After a lost ACK, wait for a late one so it is not taken for the next."""
        deadline = self._monotonic() + min(self.ack_timeout_s, 0.2)
        while True:
            remaining = deadline - self._monotonic()
            if remaining <= 0.0:
                return
            for message in self._receive(remaining):
                if self._is_probe_ack(message):
                    self.counters.stray_acks += 1
                    return

    def submit(self, out: PolicyOutput) -> GuardDecision:
        if self._sock is None:
            raise GuardLinkError("guard link is not open")
        # Messages that arrived during capture and inference, with any armed
        # report and the newest guard state.
        for message in self._receive(0.0):
            if self._is_probe_ack(message):
                self.counters.stray_acks += 1
        if self.armed:
            raise VehicleArmed("the autopilot reported armed, stopping")
        self._heartbeat_if_due()
        sent = False
        if self.send_setpoints:
            self._mav.set_position_target_local_ned_send(
                int((self._monotonic() - self._start) * 1000.0) & 0xFFFFFFFF,
                self.vehicle_sysid,
                self.vehicle_compid,
                mavlink2.MAV_FRAME_BODY_NED,
                MASK_BODY_VELOCITY,
                0.0,
                0.0,
                0.0,
                out.vx,
                out.vy,
                out.vz,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )
            self.counters.setpoints_sent += 1
            sent = True
        self._mav.command_long_send(
            self.vehicle_sysid,
            self.vehicle_compid,
            mavlink2.MAV_CMD_REQUEST_MESSAGE,
            0,
            float(PROBE_MESSAGE_ID),
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        )
        self.counters.probes_sent += 1
        self._flush()
        deadline = self._monotonic() + self.ack_timeout_s
        ack = None
        while ack is None:
            remaining = deadline - self._monotonic()
            if remaining <= 0.0:
                break
            for message in self._receive(remaining):
                if ack is None and self._is_probe_ack(message):
                    ack = message
        state = self.guard_state
        self.counters.guard_states[state] = self.counters.guard_states.get(state, 0) + 1
        if self.armed:
            raise VehicleArmed("the autopilot reported armed, stopping")
        if ack is None:
            self.counters.timeouts += 1
            self._settle()
            # The armed heartbeat may have arrived while settling, and after the
            # last frame no further submit() would notice it.
            if self.armed:
                raise VehicleArmed("the autopilot reported armed, stopping")
            return GuardDecision(VERDICT_TIMEOUT, "no_ack", out.vx, out.vy, out.vz, state, sent)
        self.counters.acks += 1
        if ack.result == mavlink2.MAV_RESULT_ACCEPTED:
            verdict, reason = VERDICT_ACK_ACCEPTED, ""
        elif ack.result == mavlink2.MAV_RESULT_DENIED:
            verdict, reason = VERDICT_ACK_DENIED, "probe_denied"
        else:
            verdict, reason = VERDICT_ACK_OTHER, "mav_result_%d" % ack.result
        return GuardDecision(verdict, reason, out.vx, out.vy, out.vz, state, sent)
