"""Serialized request and response operations on the MAVLink link.

The mission and parameter protocols are conversations: a request goes out, the
autopilot answers, the next request depends on the answer. Two of them must
never interleave on one vehicle. This module provides the pieces both
protocols share:

* LinkOp      one operation, its progress and its outcome,
* SerialGate  a lock that admits one operation at a time and makes every other
              caller wait its turn (or fail with LinkBusy),
* LinkOpError a structured failure with a stable code.

The protocol state machines are stepped from the control loop thread, which is
the only thread that touches the link. API threads start an operation, then
wait on its event.
"""

from __future__ import annotations

import threading
from dataclasses import dataclass, field
from typing import Any, Callable

Waiter = Callable[[threading.Event, float], bool]


class LinkOpError(RuntimeError):
    """A link operation failed. code is stable and safe to show in the console."""

    def __init__(self, code: str, message: str, detail: dict[str, Any] | None = None) -> None:
        super().__init__(message)
        self.code = code
        self.message = message
        self.detail = detail or {}

    def to_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {"ok": False, "code": self.code, "message": self.message}
        if self.detail:
            out["detail"] = self.detail
        return out


class GuardBlocked(LinkOpError):
    """The mavguard-rs policy the console runs behind refuses this operation.

    Nothing was sent: the guard would drop it without an answer, so it could
    only time out. status 403 tells the client it is a policy refusal.
    """

    status = 403

    def __init__(self, refusal: dict[str, Any]) -> None:
        super().__init__(str(refusal["code"]), str(refusal["message"]))
        self.blocked_by = str(refusal.get("blocked_by", "mavguard-rs"))

    def to_dict(self) -> dict[str, Any]:
        out = super().to_dict()
        out["blocked_by"] = self.blocked_by
        return out


class LinkBusy(LinkOpError):
    def __init__(self, what: str) -> None:
        super().__init__("BUSY", "%s: another operation is still running" % what)


class LinkTimeout(LinkOpError):
    def __init__(self, what: str, detail: dict[str, Any] | None = None) -> None:
        super().__init__("TIMEOUT", "%s timed out" % what, detail)


@dataclass
class LinkOp:
    """One protocol operation, advanced by the control loop."""

    kind: str
    args: dict[str, Any] = field(default_factory=dict)
    phase: str = "PENDING"
    seq: int = 0
    retries: int = 0
    total_retries: int = 0
    deadline: float = 0.0
    started_t: float = -1.0
    finished_t: float = -1.0
    result: Any = None
    error: LinkOpError | None = None
    done: threading.Event = field(default_factory=threading.Event)
    scratch: dict[str, Any] = field(default_factory=dict)

    @property
    def active(self) -> bool:
        return not self.done.is_set()

    @property
    def duration_s(self) -> float:
        if self.started_t < 0.0 or self.finished_t < 0.0:
            return 0.0
        return self.finished_t - self.started_t

    def finish(self, now: float, result: Any = None) -> None:
        self.result = result
        self.phase = "DONE"
        self.finished_t = now
        self.done.set()

    def fail(self, now: float, error: LinkOpError) -> None:
        self.error = error
        self.phase = "FAILED"
        self.finished_t = now
        self.done.set()


def event_waiter(event: threading.Event, timeout_s: float) -> bool:
    """Default waiter: block on the event. Used when a loop thread drives the link."""
    return event.wait(timeout_s)


class SerialGate:
    """Admits one operation at a time. Later callers queue behind the lock."""

    def __init__(self, name: str, queue_timeout_s: float = 30.0) -> None:
        self.name = name
        self.queue_timeout_s = queue_timeout_s
        self._lock = threading.Lock()
        self.entered = 0
        self.max_concurrent = 0
        self._inside = 0
        self._count_lock = threading.Lock()

    def run(self, body: Callable[[], Any], queue_timeout_s: float | None = None) -> Any:
        timeout = self.queue_timeout_s if queue_timeout_s is None else queue_timeout_s
        if not self._lock.acquire(timeout=timeout):
            raise LinkBusy(self.name)
        try:
            with self._count_lock:
                self.entered += 1
                self._inside += 1
                self.max_concurrent = max(self.max_concurrent, self._inside)
            return body()
        finally:
            with self._count_lock:
                self._inside -= 1
            self._lock.release()

    @property
    def busy(self) -> bool:
        return self._lock.locked()
