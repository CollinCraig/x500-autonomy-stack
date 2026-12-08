"""Camera sources for the downward OV9281.

PiCameraOV9281Source   hardware adapter for the Raspberry Pi 5 (picamera2).
SyntheticOV9281Camera  OpenCV renderer driven by the live vehicle pose, used
                       in SITL and on the bench so the real vision pipeline
                       and the console video stream run without hardware.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any, Callable, Protocol

import cv2
import numpy as np

from ..config import CameraConfig
from ..geometry import CameraIntrinsics, CameraPose
from ..telemetry import VehicleState


class CameraUnavailable(RuntimeError):
    """Raised when a camera backend cannot be opened on this machine."""


@dataclass
class CameraFrame:
    image: np.ndarray
    timestamp: float
    seq: int
    pose: CameraPose | None = None


class CameraSource(Protocol):
    intrinsics: CameraIntrinsics

    def read(self) -> CameraFrame | None: ...

    def close(self) -> None: ...


class SceneRenderer(Protocol):
    def render(self, intr: CameraIntrinsics, pose: CameraPose) -> np.ndarray: ...


PoseProvider = Callable[[], CameraPose | None]


def telemetry_pose_provider(state_getter: Callable[[], VehicleState]) -> PoseProvider:
    """Camera pose from telemetry.

    Uses simulator ground truth (SIM_STATE) when the autopilot publishes it, so
    the rendered view shows where the vehicle really is even when the EKF has
    drifted. Falls back to the EKF local position relative to home.
    """

    def provider() -> CameraPose | None:
        s = state_getter()
        if s.truth_known:
            return CameraPose(
                s.truth_north, s.truth_east, max(0.0, s.truth_alt_m), s.truth_roll, s.truth_pitch, s.truth_yaw
            )
        if s.local_t < 0.0:
            return None
        return CameraPose(
            s.north - s.home_north,
            s.east - s.home_east,
            max(0.0, s.alt_rel_home_m),
            s.roll,
            s.pitch,
            s.yaw,
        )

    return provider


class SyntheticOV9281Camera:
    """Renders what a downward OV9281 would see over a GroundWorld.

    The sensor model adds lens vignetting and read noise. Output is 8-bit mono
    at the processing resolution of the pipeline.
    """

    def __init__(
        self,
        world: SceneRenderer,
        pose_provider: PoseProvider,
        config: CameraConfig | None = None,
        noise_sigma: float = 1.5,
        vignette: float = 0.16,
        seed: int = 11,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.config = config or CameraConfig()
        self.intrinsics = self.config.intrinsics()
        self.world = world
        self.pose_provider = pose_provider
        self.noise_sigma = noise_sigma
        self.clock = clock
        self._rng = np.random.default_rng(seed)
        self._seq = 0
        intr = self.intrinsics
        xs = (np.arange(intr.width, dtype=np.float32) - intr.cx) / (intr.width / 2.0)
        ys = (np.arange(intr.height, dtype=np.float32) - intr.cy) / (intr.width / 2.0)
        r2 = xs[None, :] ** 2 + ys[:, None] ** 2
        self._gain = (1.0 - vignette * r2).astype(np.float32)

    def read(self) -> CameraFrame | None:
        pose = self.pose_provider()
        if pose is None:
            return None
        ideal = self.world.render(self.intrinsics, pose)
        image = ideal.astype(np.float32) * self._gain
        if self.noise_sigma > 0.0:
            image += self._rng.normal(0.0, self.noise_sigma, image.shape).astype(np.float32)
        self._seq += 1
        return CameraFrame(np.clip(image, 0, 255).astype(np.uint8), self.clock(), self._seq, pose)

    def close(self) -> None:
        return None


class NullCamera:
    """Camera source that never returns a frame.

    Lets the stack run telemetry, safety and the console when no camera is
    attached. Vision-based decisions simply never fire.
    """

    def __init__(self, config: CameraConfig | None = None) -> None:
        self.config = config or CameraConfig()
        self.intrinsics = self.config.intrinsics()

    def read(self) -> CameraFrame | None:
        return None

    def close(self) -> None:
        return None


class PiCameraOV9281Source:
    """OV9281 on the Pi 5 CSI port through picamera2.

    Needs `dtoverlay=ov9281` (and `camera_auto_detect=0`) in
    /boot/firmware/config.txt. The sensor is monochrome, so the Y plane of a
    YUV420 stream is the image. Frames are resized to the processing
    resolution. This adapter has not been run on hardware yet.
    """

    def __init__(self, config: CameraConfig | None = None, camera_num: int = 0) -> None:
        self.config = config or CameraConfig()
        self.intrinsics = self.config.intrinsics()
        self._seq = 0
        self._picam: Any = None
        try:
            from picamera2 import Picamera2  # type: ignore[import-not-found]
        except Exception as exc:  # ImportError off-Pi, or libcamera load errors
            raise CameraUnavailable("picamera2 is not available on this machine: %s" % exc) from exc
        try:
            cfg = self.config
            self._picam = Picamera2(camera_num)
            video = self._picam.create_video_configuration(
                main={"size": (cfg.sensor_width, cfg.sensor_height), "format": "YUV420"},
                controls={"FrameRate": cfg.fps},
                buffer_count=4,
            )
            self._picam.configure(video)
            self._picam.start()
        except Exception as exc:
            self._picam = None
            raise CameraUnavailable("could not start the OV9281: %s" % exc) from exc

    def read(self) -> CameraFrame | None:
        if self._picam is None:
            return None
        cfg = self.config
        yuv = self._picam.capture_array("main")
        luma = yuv[: cfg.sensor_height, : cfg.sensor_width]
        image = cv2.resize(luma, (cfg.proc_width, cfg.proc_height), interpolation=cv2.INTER_AREA)
        self._seq += 1
        return CameraFrame(np.ascontiguousarray(image), time.monotonic(), self._seq, None)

    def close(self) -> None:
        if self._picam is not None:
            try:
                self._picam.stop()
                self._picam.close()
            finally:
                self._picam = None
