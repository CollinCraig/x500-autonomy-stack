"""Test doubles for the latency pipeline.

FakeGuardServer   A TCP server that plays mavguard-rs with an autopilot behind
                  it, as far as the wire goes: real MAVLink 2 frames, an
                  autopilot heartbeat (system 1, component 1), a guard
                  heartbeat (component 194, supervisor state in custom_mode)
                  and a COMMAND_ACK for every MAV_CMD_REQUEST_MESSAGE. It is a
                  protocol double written for these tests. It does not run any
                  mavguard-rs code.
install_fake_pi   Stub `picamera2` and `hailo_platform` modules so the bench
                  code path can be driven off the Pi. The stubs prove the call
                  sequence and nothing about the devices.
"""

from __future__ import annotations

import socket
import sys
import threading
import time
import types

import numpy as np

from x500_companion.sim.loopback import mavlink2


class _Sink:
    def __init__(self) -> None:
        self.data = bytearray()

    def write(self, data: bytes) -> int:
        self.data += data
        return len(data)

    def take(self) -> bytes:
        data = bytes(self.data)
        self.data.clear()
        return data


class FakeGuardServer:
    def __init__(
        self,
        *,
        armed: bool = False,
        arm_after_probes: int = 0,
        guard_heartbeat: bool = True,
        vehicle_heartbeat: bool = True,
        guard_state: int = 2,
        ack_result: int = 0,
        drop_every: int = 0,
        ack_delay_s: float = 0.0,
        heartbeat_period_s: float = 0.03,
    ) -> None:
        self.armed = armed
        self.arm_after_probes = arm_after_probes
        self.guard_heartbeat = guard_heartbeat
        self.vehicle_heartbeat = vehicle_heartbeat
        self.guard_state = guard_state
        self.ack_result = ack_result
        self.drop_every = drop_every
        self.ack_delay_s = ack_delay_s
        self.heartbeat_period_s = heartbeat_period_s
        self.probes = 0
        self.setpoints: list[tuple[int, int, float, float, float]] = []
        self.companion_heartbeats = 0
        self.sources: set[tuple[int, int]] = set()
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listener.bind(("127.0.0.1", 0))
        self._listener.listen(1)
        self._listener.settimeout(0.05)
        self.port = self._listener.getsockname()[1]
        self.uri = "tcp:127.0.0.1:%d" % self.port
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._serve, daemon=True)

    def __enter__(self) -> "FakeGuardServer":
        self._thread.start()
        return self

    def __exit__(self, *exc: object) -> None:
        self._stop.set()
        self._thread.join(timeout=5.0)
        self._listener.close()

    def _serve(self) -> None:
        while not self._stop.is_set():
            try:
                client, _ = self._listener.accept()
            except (socket.timeout, OSError):
                continue
            try:
                self._session(client)
            except OSError:
                pass
            finally:
                client.close()

    def _session(self, client: socket.socket) -> None:
        client.settimeout(0.005)
        vehicle_sink, guard_sink = _Sink(), _Sink()
        vehicle = mavlink2.MAVLink(vehicle_sink, srcSystem=1, srcComponent=1)
        guard = mavlink2.MAVLink(guard_sink, srcSystem=1, srcComponent=194)
        parser = mavlink2.MAVLink(None)
        parser.robust_parsing = True
        next_heartbeat = 0.0
        pending: list[tuple[float, bytes]] = []
        while not self._stop.is_set():
            now = time.monotonic()
            if now >= next_heartbeat:
                next_heartbeat = now + self.heartbeat_period_s
                if self.vehicle_heartbeat:
                    base_mode = mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                    if self.armed:
                        base_mode |= mavlink2.MAV_MODE_FLAG_SAFETY_ARMED
                    vehicle.heartbeat_send(
                        mavlink2.MAV_TYPE_QUADROTOR, mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA, base_mode, 0, 3
                    )
                    client.sendall(vehicle_sink.take())
                if self.guard_heartbeat:
                    guard.heartbeat_send(
                        mavlink2.MAV_TYPE_ONBOARD_CONTROLLER, mavlink2.MAV_AUTOPILOT_INVALID, 0, self.guard_state, 4
                    )
                    client.sendall(guard_sink.take())
            for due, frame in list(pending):
                if now >= due:
                    client.sendall(frame)
                    pending.remove((due, frame))
            try:
                data = client.recv(65536)
            except socket.timeout:
                continue
            if not data:
                return
            for message in parser.parse_buffer(data) or []:
                kind = message.get_type()
                self.sources.add((message.get_srcSystem(), message.get_srcComponent()))
                if kind == "HEARTBEAT":
                    self.companion_heartbeats += 1
                elif kind == "SET_POSITION_TARGET_LOCAL_NED":
                    self.setpoints.append(
                        (message.coordinate_frame, message.type_mask, message.vx, message.vy, message.vz)
                    )
                elif kind == "COMMAND_LONG" and message.command == mavlink2.MAV_CMD_REQUEST_MESSAGE:
                    self.probes += 1
                    if self.arm_after_probes and self.probes >= self.arm_after_probes:
                        self.armed = True
                        next_heartbeat = 0.0
                    if self.drop_every and self.probes % self.drop_every == 0:
                        continue
                    vehicle.command_ack_send(
                        message.command,
                        self.ack_result,
                        0,
                        0,
                        message.get_srcSystem(),
                        message.get_srcComponent(),
                    )
                    pending.append((time.monotonic() + self.ack_delay_s, vehicle_sink.take()))


def install_fake_pi(monkeypatch, frame_value: int = 110) -> types.SimpleNamespace:
    """Install stub picamera2 and hailo_platform modules. Returns a call log."""
    log = types.SimpleNamespace(captures=0, infers=0, camera_closed=False, device_released=False)

    class Picamera2:
        def __init__(self, camera_num: int = 0) -> None:
            self.size = (1280, 800)

        def create_video_configuration(self, main, controls, buffer_count):
            self.size = main["size"]
            return {"main": main}

        def configure(self, config) -> None:
            return None

        def start(self) -> None:
            return None

        def capture_array(self, name: str) -> np.ndarray:
            log.captures += 1
            width, height = self.size
            return np.full((height * 3 // 2, width), frame_value, dtype=np.uint8)

        def stop(self) -> None:
            return None

        def close(self) -> None:
            log.camera_closed = True

    camera_module = types.ModuleType("picamera2")
    camera_module.Picamera2 = Picamera2
    monkeypatch.setitem(sys.modules, "picamera2", camera_module)

    class _Context:
        def __enter__(self):
            return self

        def __exit__(self, *exc):
            return False

    class _Info:
        def __init__(self, name, shape):
            self.name, self.shape = name, shape

    class HEF:
        def __init__(self, path):
            self.path = path

        def get_input_vstream_infos(self):
            return [_Info("model/input", (640, 640, 3))]

        def get_output_vstream_infos(self):
            return [_Info("model/nms", (1, 5, 100))]

    class _Group:
        def create_params(self):
            return object()

        def activate(self, params):
            return _Context()

    class VDevice:
        def configure(self, hef, params):
            return [_Group()]

        def release(self):
            log.device_released = True

    class _Params:
        @staticmethod
        def make(group, format_type=None):
            return object()

    class ConfigureParams:
        @staticmethod
        def create_from_hef(hef, interface):
            return object()

    class InferVStreams(_Context):
        def __init__(self, group, in_params, out_params):
            pass

        def infer(self, feed):
            log.infers += 1
            return {"model/nms": [[np.zeros((0, 5), dtype=np.float32)]]}

    hailo = types.ModuleType("hailo_platform")
    hailo.HEF = HEF
    hailo.VDevice = VDevice
    hailo.ConfigureParams = ConfigureParams
    hailo.InputVStreamParams = _Params
    hailo.OutputVStreamParams = _Params
    hailo.InferVStreams = InferVStreams
    hailo.HailoStreamInterface = types.SimpleNamespace(PCIe="pcie")
    hailo.FormatType = types.SimpleNamespace(UINT8="u8", FLOAT32="f32")
    monkeypatch.setitem(sys.modules, "hailo_platform", hailo)
    return log
