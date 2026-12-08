"""Visual home pad lock on downward OV9281 frames.

The home pad is a known landmark: a dark disc with a bright ring and a bright
"H". The tracker renders that pattern at the scale and heading predicted from
the rangefinder height and the compass yaw, then searches the frame with
normalised cross-correlation. A match gives the pad position relative to the
vehicle, which the GPS-denied return controller uses to remove dead-reckoning
drift before touchdown.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
import cv2
import numpy as np

from ..geometry import CameraIntrinsics, CameraPose, pixel_to_ground_offset, project_points

GROUND_GRAY = 118


@dataclass(frozen=True)
class HomePadSpec:
    """Printed pad geometry in metres and 8-bit grey levels."""

    diameter_m: float = 1.5
    ring_outer_m: float = 0.68
    ring_inner_m: float = 0.56
    bar_half_length_m: float = 0.32
    bar_half_width_m: float = 0.06
    bar_offset_m: float = 0.22
    dark: int = 30
    bright: int = 235

    @property
    def radius_m(self) -> float:
        return self.diameter_m / 2.0


def _disc(radius: float, north: float, east: float, segments: int = 56) -> np.ndarray:
    angles = np.linspace(0.0, 2.0 * math.pi, segments, endpoint=False)
    return np.column_stack([north + radius * np.cos(angles), east + radius * np.sin(angles)])


def _rect(north: float, east: float, half_n: float, half_e: float) -> np.ndarray:
    return np.array(
        [
            [north - half_n, east - half_e],
            [north - half_n, east + half_e],
            [north + half_n, east + half_e],
            [north + half_n, east - half_e],
        ]
    )


def home_pad_polygons(spec: HomePadSpec, north: float = 0.0, east: float = 0.0) -> list[tuple[np.ndarray, int]]:
    """Ordered (polygon in north-east metres, grey level) list for the pad."""
    s = spec
    return [
        (_disc(s.radius_m, north, east), s.dark),
        (_disc(s.ring_outer_m, north, east), s.bright),
        (_disc(s.ring_inner_m, north, east), s.dark),
        (_rect(north, east - s.bar_offset_m, s.bar_half_length_m, s.bar_half_width_m), s.bright),
        (_rect(north, east + s.bar_offset_m, s.bar_half_length_m, s.bar_half_width_m), s.bright),
        (_rect(north, east, s.bar_half_width_m, s.bar_offset_m), s.bright),
    ]


def fill_projected(
    image: np.ndarray,
    intr: CameraIntrinsics,
    pose: CameraPose,
    polygon_ne: np.ndarray,
    gray: int,
    height_m: float = 0.0,
) -> bool:
    """Project a ground-frame polygon and fill it. Returns False if culled."""
    pix, ok = project_points(intr, pose, polygon_ne, height_m)
    if not bool(np.all(ok)):
        return False
    margin = 4.0 * max(intr.width, intr.height)
    if np.any(np.abs(pix) > margin):
        return False
    if pix[:, 0].max() < 0 or pix[:, 0].min() > intr.width or pix[:, 1].max() < 0 or pix[:, 1].min() > intr.height:
        return False
    pts = np.round(pix * 16.0).astype(np.int32).reshape(-1, 1, 2)
    cv2.fillPoly(image, [pts], int(gray), lineType=cv2.LINE_AA, shift=4)
    return True


def draw_home_pad(
    image: np.ndarray,
    intr: CameraIntrinsics,
    pose: CameraPose,
    spec: HomePadSpec,
    north: float = 0.0,
    east: float = 0.0,
) -> None:
    for polygon, gray in home_pad_polygons(spec, north, east):
        fill_projected(image, intr, pose, polygon, gray)


@dataclass(frozen=True)
class HomePadLock:
    """A pad detection. Offsets are from the vehicle to the pad, in metres."""

    north_offset_m: float
    east_offset_m: float
    score: float
    u: float
    v: float
    size_px: float
    timestamp: float


class HomePadTracker:
    def __init__(
        self,
        intrinsics: CameraIntrinsics,
        spec: HomePadSpec | None = None,
        min_score: float = 0.55,
        max_template_px: int = 72,
    ) -> None:
        self.intrinsics = intrinsics
        self.spec = spec or HomePadSpec()
        self.min_score = min_score
        self.max_template_px = max_template_px
        self.scales = (0.88, 1.0, 1.14)
        self.last_score = 0.0

    def _template(self, size_px: int, yaw: float, background: int) -> np.ndarray:
        """Render the pad as seen from directly above at the given heading."""
        side = int(size_px * 1.25) | 1
        # A focal length of px_per_m seen from 1 m gives the requested scale.
        px_per_m = size_px / self.spec.diameter_m
        centre = (side - 1) / 2.0
        intr = CameraIntrinsics(side, side, px_per_m, px_per_m, centre, centre)
        pose = CameraPose(0.0, 0.0, 1.0, 0.0, 0.0, yaw)
        canvas = np.full((side, side), background, dtype=np.uint8)
        draw_home_pad(canvas, intr, pose, self.spec)
        return canvas

    def locate(
        self,
        image: np.ndarray,
        height_m: float,
        roll: float,
        pitch: float,
        yaw: float,
        timestamp: float = 0.0,
    ) -> HomePadLock | None:
        """Search one frame for the pad. Returns None when there is no match."""
        intr = self.intrinsics
        self.last_score = 0.0
        if height_m <= 0.15:
            return None
        expected_px = self.spec.diameter_m * intr.fx / height_m
        if expected_px < 7.0:
            return None
        # Work at a pyramid level that keeps the template small and fast.
        shrink = min(1.0, self.max_template_px / expected_px)
        if shrink < 1.0:
            work = cv2.resize(image, None, fx=shrink, fy=shrink, interpolation=cv2.INTER_AREA)
        else:
            work = image
        background = int(np.median(work))
        best: tuple[float, float, float, float] | None = None
        for scale in self.scales:
            size = int(round(expected_px * shrink * scale))
            if size < 7:
                continue
            template = self._template(size, yaw, background)
            limit = min(work.shape[0], work.shape[1]) - 2
            if template.shape[0] > limit:
                # Close to the ground the pad overfills the frame. Match on the
                # centre of the pattern (the H and the inside of the ring).
                keep = (limit - 1) | 1
                if keep < 9:
                    continue
                start = (template.shape[0] - keep) // 2
                template = template[start : start + keep, start : start + keep]
            response = cv2.matchTemplate(work, template, cv2.TM_CCOEFF_NORMED)
            _, score, _, loc = cv2.minMaxLoc(response)
            if best is None or score > best[0]:
                half = (template.shape[0] - 1) / 2.0
                best = (float(score), loc[0] + half, loc[1] + half, size / shrink)
        if best is None:
            return None
        score, u_work, v_work, size_px = best
        self.last_score = score
        if score < self.min_score:
            return None
        u = (u_work + 0.5) / shrink - 0.5
        v = (v_work + 0.5) / shrink - 0.5
        offset = pixel_to_ground_offset(intr, height_m, roll, pitch, yaw, u, v)
        if offset is None:
            return None
        return HomePadLock(offset[0], offset[1], score, u, v, size_px, timestamp)

