"""In-memory MAVLink link between the companion client and a simulated vehicle.

Both ends encode and decode real MAVLink 2 frames with pymavlink. Only the
transport is replaced: bytes go through two in-process queues instead of a
socket or a UART. That keeps unit tests and the bench demo deterministic and
free of network setup.
"""

from __future__ import annotations

import os
from collections import deque
from typing import Any, Deque

os.environ.setdefault("MAVLINK20", "1")

from pymavlink.dialects.v20 import ardupilotmega as mavlink2  # noqa: E402


class ByteQueue:
    """File-like sink that pymavlink writes encoded frames into."""

    def __init__(self) -> None:
        self._chunks: Deque[bytes] = deque()

    def write(self, data: bytes) -> int:
        self._chunks.append(bytes(data))
        return len(data)

    def read_all(self) -> bytes:
        if not self._chunks:
            return b""
        data = b"".join(self._chunks)
        self._chunks.clear()
        return data


class LoopbackConnection:
    """Companion-side end of the link, shaped like a pymavlink connection."""

    def __init__(self, source_system: int = 1, source_component: int = 191) -> None:
        self.to_vehicle = ByteQueue()
        self.from_vehicle = ByteQueue()
        self.mav = mavlink2.MAVLink(self.to_vehicle, srcSystem=source_system, srcComponent=source_component)
        self._parser = mavlink2.MAVLink(None)
        self._parser.robust_parsing = True
        self._rx: Deque[Any] = deque()
        self.target_system = 1
        self.target_component = 1

    def recv_match(self, type: Any = None, blocking: bool = False, timeout: float | None = None) -> Any:
        data = self.from_vehicle.read_all()
        if data:
            for msg in self._parser.parse_buffer(data) or []:
                self._rx.append(msg)
        wanted = None
        if type is not None:
            wanted = {type} if isinstance(type, str) else set(type)
        while self._rx:
            msg = self._rx.popleft()
            if wanted is None or msg.get_type() in wanted:
                return msg
        return None

    def close(self) -> None:
        return None
