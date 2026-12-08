"""In-memory MAVLink link between the companion client and a simulated vehicle.

Both ends encode and decode real MAVLink 2 frames with pymavlink. Only the
transport is replaced: bytes go through two in-process queues instead of a
socket or a UART. That keeps unit tests and the bench demo deterministic and
free of network setup.
"""

from __future__ import annotations

import os
from collections import deque
from typing import Any, Callable, Deque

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


class VehicleMissionServer:
    """Vehicle side of the MAVLink mission protocol, with mission storage.

    This is what an autopilot does when a ground station uploads, downloads or
    clears a mission. A simulated vehicle owns one and feeds it the mission
    messages it receives. Stored items are plain dicts with the
    MISSION_ITEM_INT fields. Sequence 0 is the home position, as in ArduPilot.

    The fault hooks exist for the protocol tests:

    * drop[TYPE] = n          ignore the next n incoming messages of that type
    * reject_upload = code    answer the next upload with that MAV_MISSION_RESULT
    * use_request_int = False request items with the legacy MISSION_REQUEST
    * answer_request_int = False  stay silent on MISSION_REQUEST_INT (legacy only)
    """

    REQUEST_RETRY_S = 1.0
    RECEIVE_TIMEOUT_S = 8.0
    MAX_ITEMS = 700

    def __init__(self, mav: Any, clock: Callable[[], float]) -> None:
        self.mav = mav
        self.clock = clock
        self.items: list[dict[str, Any]] = []
        self.current = 0
        self.use_request_int = True
        self.answer_request_int = True
        self.reject_upload: int | None = None
        self.drop: dict[str, int] = {}
        self.silent = False
        self.uploads_completed = 0
        self.downloads_served = 0
        self.changed = 0
        self._rx_count = 0
        self._rx_items: list[dict[str, Any]] = []
        self._rx_started_t = -1.0
        self._rx_request_t = -1.0
        self._receiving = False
        self._partner = (0, 0)

    @property
    def receiving(self) -> bool:
        return self._receiving

    def handle(self, msg: Any) -> bool:
        """Process one message. Returns True when it was a mission protocol message."""
        kind = msg.get_type()
        handler = getattr(self, "_rx_" + kind.lower(), None)
        if handler is None or not kind.startswith("MISSION_"):
            return False
        if int(getattr(msg, "mission_type", 0) or 0) != 0:
            return True
        remaining = self.drop.get(kind, 0)
        if remaining > 0:
            self.drop[kind] = remaining - 1
            return True
        self._partner = (msg.get_srcSystem(), msg.get_srcComponent())
        handler(msg)
        return True

    def step(self) -> None:
        """Re-request a missing item, or give up on a stalled upload."""
        if not self._receiving:
            return
        now = self.clock()
        if now - self._rx_started_t > self.RECEIVE_TIMEOUT_S:
            self._receiving = False
            self._ack(mavlink2.MAV_MISSION_OPERATION_CANCELLED)
            return
        if now - self._rx_request_t >= self.REQUEST_RETRY_S:
            self._request(len(self._rx_items))

    # Sending ------------------------------------------------------------

    def _ack(self, result: int) -> None:
        if not self.silent:
            self.mav.mission_ack_send(self._partner[0], self._partner[1], result, 0)

    def _request(self, seq: int) -> None:
        self._rx_request_t = self.clock()
        if self.silent:
            return
        if self.use_request_int:
            self.mav.mission_request_int_send(self._partner[0], self._partner[1], seq, 0)
        else:
            self.mav.mission_request_send(self._partner[0], self._partner[1], seq, 0)

    def send_current(self, total: int | None = None, state: int = 0) -> None:
        if not self.silent:
            # Like ArduPilot, the reported total leaves out the home slot.
            count = max(len(self.items) - 1, 0) if total is None else total
            self.mav.mission_current_send(self.current, total=count, mission_state=state, mission_mode=0)

    # Upload (vehicle receives) ------------------------------------------

    def _rx_mission_count(self, msg: Any) -> None:
        count = int(msg.count)
        if self.reject_upload is not None:
            result, self.reject_upload = self.reject_upload, None
            self._ack(result)
            return
        if count > self.MAX_ITEMS:
            self._ack(mavlink2.MAV_MISSION_NO_SPACE)
            return
        if count == 0:
            self.items = []
            self.current = 0
            self.changed += 1
            self._ack(mavlink2.MAV_MISSION_ACCEPTED)
            return
        self._receiving = True
        self._rx_count = count
        self._rx_items = []
        self._rx_started_t = self.clock()
        self._request(0)

    def _store(self, msg: Any, x: int, y: int) -> None:
        if not self._receiving:
            return
        seq = int(msg.seq)
        if seq != len(self._rx_items):
            # Out of order: ask again for the one that is missing.
            self._request(len(self._rx_items))
            return
        self._rx_items.append(
            {
                "seq": seq,
                "frame": int(msg.frame),
                "command": int(msg.command),
                "current": 0,
                "autocontinue": int(msg.autocontinue),
                "param1": float(msg.param1),
                "param2": float(msg.param2),
                "param3": float(msg.param3),
                "param4": float(msg.param4),
                "x": x,
                "y": y,
                "z": float(msg.z),
            }
        )
        self._rx_started_t = self.clock()
        if len(self._rx_items) >= self._rx_count:
            self._receiving = False
            self.items = self._rx_items
            self.current = 0
            self.uploads_completed += 1
            self.changed += 1
            self._ack(mavlink2.MAV_MISSION_ACCEPTED)
        else:
            self._request(len(self._rx_items))

    def _rx_mission_item_int(self, msg: Any) -> None:
        self._store(msg, int(msg.x), int(msg.y))

    def _rx_mission_item(self, msg: Any) -> None:
        self._store(msg, int(round(float(msg.x) * 1e7)), int(round(float(msg.y) * 1e7)))

    # Download (vehicle sends) -------------------------------------------

    def _rx_mission_request_list(self, msg: Any) -> None:
        if not self.silent:
            self.mav.mission_count_send(self._partner[0], self._partner[1], len(self.items), 0)

    def _send_item(self, seq: int, as_int: bool) -> None:
        if seq < 0 or seq >= len(self.items):
            self._ack(mavlink2.MAV_MISSION_INVALID_SEQUENCE)
            return
        if self.silent:
            return
        it = self.items[seq]
        current = 1 if seq == self.current else 0
        if as_int:
            self.mav.mission_item_int_send(
                self._partner[0], self._partner[1], seq, it["frame"], it["command"], current, it["autocontinue"],
                it["param1"], it["param2"], it["param3"], it["param4"], it["x"], it["y"], it["z"], 0,
            )
        else:
            self.mav.mission_item_send(
                self._partner[0], self._partner[1], seq, it["frame"], it["command"], current, it["autocontinue"],
                it["param1"], it["param2"], it["param3"], it["param4"], it["x"] * 1e-7, it["y"] * 1e-7, it["z"], 0,
            )

    def _rx_mission_request_int(self, msg: Any) -> None:
        if self.answer_request_int:
            self._send_item(int(msg.seq), as_int=True)

    def _rx_mission_request(self, msg: Any) -> None:
        self._send_item(int(msg.seq), as_int=False)

    def _rx_mission_ack(self, msg: Any) -> None:
        if int(msg.type) == mavlink2.MAV_MISSION_ACCEPTED:
            self.downloads_served += 1
        self._receiving = False

    # Clear and set current ----------------------------------------------

    def _rx_mission_clear_all(self, msg: Any) -> None:
        self.items = []
        self.current = 0
        self._receiving = False
        self.changed += 1
        self._ack(mavlink2.MAV_MISSION_ACCEPTED)

    def set_current(self, seq: int) -> bool:
        if seq < 0 or seq >= len(self.items):
            return False
        self.current = seq
        self.changed += 1
        return True

    def _rx_mission_set_current(self, msg: Any) -> None:
        if self.set_current(int(msg.seq)):
            self.send_current()
        else:
            self._ack(mavlink2.MAV_MISSION_INVALID_SEQUENCE)
