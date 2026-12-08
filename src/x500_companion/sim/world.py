"""Synthetic ground scene for the downward camera and the range profile.

The world is a flat, textured field in a home-relative north-east frame:

* the home landing pad at the origin,
* an inspection target structure,
* fixed crates and rocks,
* obstacles injected at run time for hazard-abort tests.

Obstacles are boxes with a height. The camera renderer draws their footprint,
top face and shadow with correct perspective, and height_at() reports the same
boxes to the rangefinder model, so vision and range see one consistent scene.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from threading import Lock

import cv2
import numpy as np

from ..geometry import CameraIntrinsics, CameraPose, ground_homography
from ..perception.home_pad import GROUND_GRAY, HomePadSpec, draw_home_pad, fill_projected

_TEXTURE_CACHE: dict[tuple[int, float, float], np.ndarray] = {}
_CACHE_LOCK = Lock()


@dataclass(frozen=True)
class Obstacle:
    oid: int
    north: float
    east: float
    size_n: float
    size_e: float
    height_m: float
    yaw: float = 0.0
    top_gray: int = 215
    mark_gray: int = 40
    label: str = "obstacle"
    dynamic: bool = False

    @property
    def radius_m(self) -> float:
        return 0.5 * math.hypot(self.size_n, self.size_e)

    def corners(self, scale: float = 1.0) -> np.ndarray:
        hn, he = 0.5 * self.size_n * scale, 0.5 * self.size_e * scale
        local = np.array([[-hn, -he], [-hn, he], [hn, he], [hn, -he]])
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        rot = np.array([[c, -s], [s, c]])
        return local @ rot.T + np.array([self.north, self.east])

    def contains(self, north: float, east: float) -> bool:
        dn, de = north - self.north, east - self.east
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        local_n = c * dn + s * de
        local_e = -s * dn + c * de
        return abs(local_n) <= 0.5 * self.size_n and abs(local_e) <= 0.5 * self.size_e

    def to_dict(self) -> dict[str, float | int | str | bool]:
        return {
            "id": self.oid,
            "north": round(self.north, 3),
            "east": round(self.east, 3),
            "size_n": self.size_n,
            "size_e": self.size_e,
            "height_m": self.height_m,
            "label": self.label,
            "dynamic": self.dynamic,
        }


# Fixed scene content: (north, east, size_n, size_e, height, yaw_deg, top_gray).
_STATIC_OBSTACLES: tuple[tuple[float, float, float, float, float, float, int], ...] = (
    (17.5, -9.5, 1.0, 1.0, 0.6, 20.0, 220),
    (10.5, -11.5, 0.8, 0.9, 0.4, 0.0, 45),
    (15.5, -3.5, 1.2, 0.8, 0.5, 35.0, 210),
    (20.0, -5.0, 0.7, 0.7, 0.3, 10.0, 50),
    (8.0, -5.5, 0.9, 0.9, 0.5, 45.0, 225),
    (-9.0, 7.0, 1.1, 0.9, 0.6, 15.0, 215),
    (-14.0, -6.0, 1.0, 1.4, 0.7, 60.0, 40),
    (5.0, 14.0, 0.8, 0.8, 0.4, 0.0, 220),
    (24.0, 12.0, 1.3, 1.0, 0.8, 30.0, 205),
    (-6.0, -15.0, 0.9, 0.9, 0.5, 5.0, 48),
    (27.0, -14.0, 1.0, 1.0, 0.6, 25.0, 222),
    (-20.0, 14.0, 1.2, 1.2, 0.9, 40.0, 212),
    (2.0, -22.0, 0.8, 1.0, 0.4, 70.0, 44),
    (33.0, 3.0, 1.1, 0.9, 0.5, 12.0, 218),
)


def _make_texture(seed: int, extent_m: float, resolution_m: float) -> np.ndarray:
    key = (seed, extent_m, resolution_m)
    with _CACHE_LOCK:
        cached = _TEXTURE_CACHE.get(key)
        if cached is not None:
            return cached
    size = int(round(extent_m / resolution_m))
    rng = np.random.default_rng(seed)
    tex = np.full((size, size), float(GROUND_GRAY), dtype=np.float32)
    # Band-limited noise: soft tonal variation plus fine grain, like short grass.
    for cells, amplitude in ((12, 9.0), (48, 7.0), (192, 5.0), (768, 3.5)):
        coarse = rng.standard_normal((cells, cells)).astype(np.float32)
        tex += amplitude * cv2.resize(coarse, (size, size), interpolation=cv2.INTER_CUBIC)
    tex += 3.0 * rng.standard_normal((size, size)).astype(np.float32)
    out = np.clip(tex, 55, 185).astype(np.uint8)
    with _CACHE_LOCK:
        _TEXTURE_CACHE[key] = out
    return out


class GroundWorld:
    def __init__(
        self,
        seed: int = 7,
        extent_m: float = 128.0,
        resolution_m: float = 1.0 / 32.0,
        static_obstacles: bool = True,
        inspection_target_ne: tuple[float, float] = (12.0, 8.0),
        sun_offset: tuple[float, float] = (0.45, 0.6),
    ) -> None:
        self.seed = seed
        self.extent_m = extent_m
        self.resolution_m = resolution_m
        self.texture = _make_texture(seed, extent_m, resolution_m)
        self.home_pad = HomePadSpec()
        self.inspection_target_ne = inspection_target_ne
        self.sun_offset = sun_offset
        self._lock = Lock()
        self._next_id = 1
        self._static: list[Obstacle] = []
        self._dynamic: dict[int, Obstacle] = {}
        if static_obstacles:
            for north, east, size_n, size_e, height, yaw_deg, gray in _STATIC_OBSTACLES:
                self._static.append(
                    Obstacle(self._take_id(), north, east, size_n, size_e, height, math.radians(yaw_deg), gray)
                )
        tn, te = inspection_target_ne
        self.inspection_target = Obstacle(
            self._take_id(), tn, te, 1.2, 1.2, 1.0, 0.0, 228, 35, label="inspection_target"
        )
        self._static.append(self.inspection_target)
        size = self.texture.shape[0]
        half = 0.5 * size * resolution_m
        # Texture pixel (x right = east, y down = south) to [north, east, 1].
        self._tex_to_ne = np.array(
            [
                [0.0, -resolution_m, half],
                [resolution_m, 0.0, -half],
                [0.0, 0.0, 1.0],
            ]
        )

    def _take_id(self) -> int:
        oid = self._next_id
        self._next_id += 1
        return oid

    # Obstacles ----------------------------------------------------------

    def inject_obstacle(
        self,
        north: float,
        east: float,
        size_m: float = 0.9,
        height_m: float = 0.5,
        yaw: float = 0.3,
    ) -> Obstacle:
        """Place a crate on the ground. It appears in the camera and range profile."""
        with self._lock:
            obstacle = Obstacle(
                self._take_id(), north, east, size_m, size_m, height_m, yaw, 238, 25, "injected_hazard", True
            )
            self._dynamic[obstacle.oid] = obstacle
            return obstacle

    def remove_obstacle(self, oid: int) -> bool:
        with self._lock:
            return self._dynamic.pop(oid, None) is not None

    def clear_dynamic(self) -> int:
        with self._lock:
            count = len(self._dynamic)
            self._dynamic.clear()
            return count

    def obstacles(self) -> list[Obstacle]:
        with self._lock:
            return list(self._static) + list(self._dynamic.values())

    def dynamic_obstacles(self) -> list[Obstacle]:
        with self._lock:
            return list(self._dynamic.values())

    def height_at(self, north: float, east: float) -> float:
        """Terrain height under a point: the tallest obstacle covering it."""
        height = 0.0
        for obstacle in self.obstacles():
            if obstacle.height_m > height and obstacle.contains(north, east):
                height = obstacle.height_m
        return height

    def nearest_obstacle_distance(self, north: float, east: float) -> float:
        """Distance from a point to the nearest obstacle edge (approximate)."""
        best = math.inf
        for obstacle in self.obstacles():
            gap = math.hypot(north - obstacle.north, east - obstacle.east) - obstacle.radius_m
            best = min(best, gap)
        return best

    # Rendering ----------------------------------------------------------

    def render(self, intr: CameraIntrinsics, pose: CameraPose) -> np.ndarray:
        """Ideal (noise-free) 8-bit mono view from the given camera pose."""
        if pose.height_m <= 0.02:
            return np.full((intr.height, intr.width), GROUND_GRAY, dtype=np.uint8)
        hom = ground_homography(intr, pose) @ self._tex_to_ne
        image = cv2.warpPerspective(
            self.texture,
            hom,
            (intr.width, intr.height),
            flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=GROUND_GRAY,
        )
        draw_home_pad(image, intr, pose, self.home_pad)
        reach = pose.height_m * 3.0 + 6.0
        visible = [
            o
            for o in self.obstacles()
            if abs(o.north - pose.north) < reach and abs(o.east - pose.east) < reach
        ]
        # Shadows first, then boxes from far to near.
        sn, se = self.sun_offset
        for obstacle in visible:
            shadow = obstacle.corners() + np.array([sn, se]) * obstacle.height_m
            fill_projected(image, intr, pose, shadow, 62)
        visible.sort(key=lambda o: -math.hypot(o.north - pose.north, o.east - pose.east))
        for obstacle in visible:
            self._draw_obstacle(image, intr, pose, obstacle)
        return image

    @staticmethod
    def _draw_obstacle(image: np.ndarray, intr: CameraIntrinsics, pose: CameraPose, obstacle: Obstacle) -> None:
        if pose.height_m <= obstacle.height_m + 0.05:
            return
        side = 80 if obstacle.top_gray > 128 else 150
        fill_projected(image, intr, pose, obstacle.corners(), side)
        top = obstacle.height_m
        fill_projected(image, intr, pose, obstacle.corners(), obstacle.top_gray, top)
        if obstacle.label == "inspection_target":
            fill_projected(image, intr, pose, obstacle.corners(0.72), obstacle.mark_gray, top)
            fill_projected(image, intr, pose, obstacle.corners(0.44), obstacle.top_gray, top)
            fill_projected(image, intr, pose, obstacle.corners(0.18), obstacle.mark_gray, top)
        else:
            fill_projected(image, intr, pose, obstacle.corners(0.5), obstacle.mark_gray, top)
