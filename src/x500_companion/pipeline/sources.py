"""Offline frame sources: deterministic synthetic frames and recorded replays.

Both are paced by the pipeline clock like a free-running sensor. A frame
exists for every period of 1 / fps. read() returns the frame of the next
period that has not started yet, so when the pipeline takes longer than one
period the frames in between are skipped and show up as a gap in the sequence
numbers. That is how dropped frames are counted offline, and it mirrors what a
live camera does when its consumer is slow. A replay counts its periods from
the first read, so it starts at the first recorded frame on any clock.

On the Pi 5 the pipeline uses PiCameraOV9281Source from perception.camera
instead. None of the classes here touch hardware.
"""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

from ..config import CameraConfig
from ..perception.camera import CameraFrame
from .clock import Clock

TARGET_LEVEL = 235
HAZARD_LEVEL = 12


class ReplayError(ValueError):
    """Raised when a recording cannot be read or has the wrong shape."""


def triangle(index: int, period: int, low: int, high: int) -> int:
    """Integer triangle wave between low and high with the given period."""
    half = period // 2
    phase = index % period
    step = phase if phase <= half else period - phase
    return low + (high - low) * step // half


class _PacedSource:
    """Frame slots on a fixed period, tracked through the pipeline clock."""

    gap_mode = "sequence"

    def __init__(self, clock: Clock, config: CameraConfig | None, fps: float | None) -> None:
        self.config = config or CameraConfig()
        self.intrinsics = self.config.intrinsics()
        self.clock = clock
        self.fps = float(fps if fps is not None else self.config.fps)
        if self.fps <= 0.0:
            raise ValueError("fps must be positive")
        self.period_ns = int(round(1e9 / self.fps))
        # Clock time of slot 0. None: the time of the first read.
        self._origin_ns: int | None = 0
        self._last_slot = -1
        self.exhausted = False

    def _next_slot(self) -> int:
        """The next slot that has not started yet. Reads the clock once."""
        now = self.clock.now_ns()
        if self._origin_ns is None:
            self._origin_ns = now
        return max(self._last_slot + 1, -(-(now - self._origin_ns) // self.period_ns))

    def _wait_for_slot(self, slot: int) -> None:
        self.clock.sleep_until_ns((self._origin_ns or 0) + slot * self.period_ns)
        self._last_slot = slot

    def close(self) -> None:
        return None


class SyntheticFrameSource(_PacedSource):
    """Seeded 8-bit mono frames with one bright landing target.

    The ground is a fixed integer texture. A bright square moves on a triangle
    wave path. Every hazard_every-th frame a dark block is painted over part of
    the target for hazard_frames frames, and every blank_every-th frame the
    target is left out, so a run exercises tracking, holding for a hazard and
    holding for a lost target. Everything is integer arithmetic on the frame
    index: frame N has the same pixels on every machine.
    """

    kind = "synthetic"

    def __init__(
        self,
        clock: Clock,
        config: CameraConfig | None = None,
        fps: float | None = None,
        seed: int = 1,
        target_px: int = 44,
        hazard_every: int = 40,
        hazard_frames: int = 4,
        blank_every: int = 55,
    ) -> None:
        super().__init__(clock, config, fps)
        self.seed = int(seed)
        self.target_px = int(target_px)
        self.hazard_every = int(hazard_every)
        self.hazard_frames = int(hazard_frames)
        self.blank_every = int(blank_every)
        height, width = self.config.proc_height, self.config.proc_width
        ys, xs = np.mgrid[0:height, 0:width].astype(np.int64)
        self._ground = (96 + (xs * 7 + ys * 13 + self.seed * 31) % 23).astype(np.uint8)

    def target_centre(self, index: int) -> tuple[int, int]:
        """Target centre in pixels for a frame index."""
        height, width = self.config.proc_height, self.config.proc_width
        margin = self.target_px
        cx = triangle(index + self.seed * 17, 240, margin, width - margin)
        cy = triangle(index + self.seed * 5, 170, margin, height - margin)
        return cx, cy

    def has_target(self, index: int) -> bool:
        return not (self.blank_every > 0 and index % self.blank_every == self.blank_every - 1)

    def has_hazard(self, index: int) -> bool:
        return self.hazard_every > 0 and index % self.hazard_every < self.hazard_frames and index >= self.hazard_every

    def render(self, index: int) -> np.ndarray:
        image = self._ground.copy()
        if self.has_target(index):
            cx, cy = self.target_centre(index)
            half = self.target_px // 2
            image[cy - half : cy + half, cx - half : cx + half] = TARGET_LEVEL
            if self.has_hazard(index):
                image[cy - half // 2 : cy + half // 2, cx : cx + half] = HAZARD_LEVEL
        return image

    def read(self) -> CameraFrame | None:
        slot = self._next_slot()
        self._wait_for_slot(slot)
        return CameraFrame(self.render(slot), slot * self.period_ns / 1e9, slot + 1, None)


def load_recording(path: str | Path) -> np.ndarray:
    """Load recorded frames as a (N, H, W) uint8 array.

    path is an .npz file with a `frames` array, or a folder of greyscale image
    files (.png, .pgm, .bmp, .jpg) taken in name order.
    """
    target = Path(path)
    if target.is_dir():
        names = sorted(p for p in target.iterdir() if p.suffix.lower() in (".png", ".pgm", ".bmp", ".jpg", ".jpeg"))
        if not names:
            raise ReplayError("no image files in %s" % target)
        images = []
        for name in names:
            image = cv2.imread(str(name), cv2.IMREAD_GRAYSCALE)
            if image is None:
                raise ReplayError("could not decode %s" % name.name)
            images.append(image)
        if len({image.shape for image in images}) != 1:
            raise ReplayError("recorded frames in %s differ in size" % target)
        return np.stack(images).astype(np.uint8)
    if not target.is_file():
        raise ReplayError("recording not found: %s" % target)
    try:
        with np.load(target, allow_pickle=False) as data:
            if "frames" not in data.files:
                raise ReplayError("%s has no `frames` array" % target.name)
            frames = np.asarray(data["frames"])
    except (OSError, ValueError) as exc:
        if isinstance(exc, ReplayError):
            raise
        raise ReplayError("could not read %s: %s" % (target.name, exc)) from exc
    if frames.ndim != 3 or frames.dtype != np.uint8 or frames.shape[0] == 0:
        raise ReplayError("`frames` must be a non-empty (N, H, W) uint8 array")
    return frames


def write_recording(path: str | Path, frames: np.ndarray) -> Path:
    """Save a (N, H, W) uint8 array as a replay file."""
    frames = np.asarray(frames)
    if frames.ndim != 3 or frames.dtype != np.uint8 or frames.shape[0] == 0:
        raise ReplayError("`frames` must be a non-empty (N, H, W) uint8 array")
    target = Path(path)
    np.savez_compressed(target, frames=frames)
    return target if target.suffix == ".npz" else target.with_name(target.name + ".npz")


class ReplayFrameSource(_PacedSource):
    """Plays a recording at its frame rate, once.

    Recorded frame K belongs to slot K. A slow pipeline skips recorded frames
    the same way it would skip live ones. Frames are resized to the processing
    resolution when they differ from it.
    """

    kind = "replay"

    def __init__(
        self,
        clock: Clock,
        path: str | Path,
        config: CameraConfig | None = None,
        fps: float | None = None,
    ) -> None:
        super().__init__(clock, config, fps)
        self.path = Path(path)
        self.frames = load_recording(self.path)
        self._origin_ns = None

    def __len__(self) -> int:
        return int(self.frames.shape[0])

    def read(self) -> CameraFrame | None:
        if self.exhausted:
            return None
        slot = self._next_slot()
        if slot >= len(self):
            self.exhausted = True
            return None
        self._wait_for_slot(slot)
        image = self.frames[slot]
        size = (self.config.proc_width, self.config.proc_height)
        if (image.shape[1], image.shape[0]) != size:
            image = cv2.resize(image, size, interpolation=cv2.INTER_AREA)
        return CameraFrame(np.ascontiguousarray(image), slot * self.period_ns / 1e9, slot + 1, None)
