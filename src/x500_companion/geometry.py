"""Frame conventions and camera geometry shared by perception and control.

Frames
------
NED     north, east, down. Local positions come from the autopilot EKF.
body    x forward, y right, z down (FRD).
camera  x image right, y image down, z along the optical axis.

The OV9281 looks straight down. Image "up" is the vehicle nose and image
"right" is the vehicle right side, so camera x maps to body y and camera y maps
to body -x.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

EARTH_RADIUS_M = 6378137.0

CAM_TO_BODY = np.array(
    [
        [0.0, -1.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
    ]
)


def wrap_pi(angle: float) -> float:
    """Wrap an angle to the interval [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value: float, low: float, high: float) -> float:
    return low if value < low else high if value > high else value


def rotation_body_to_ned(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Direction cosine matrix for the aerospace ZYX Euler sequence."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def rotation_cam_to_ned(roll: float, pitch: float, yaw: float) -> np.ndarray:
    return rotation_body_to_ned(roll, pitch, yaw) @ CAM_TO_BODY


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole intrinsics in pixels."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_hfov(cls, width: int, height: int, hfov_deg: float) -> "CameraIntrinsics":
        fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
        return cls(width, height, fx, fx, (width - 1) / 2.0, (height - 1) / 2.0)

    def scaled(self, width: int, height: int) -> "CameraIntrinsics":
        sx = width / self.width
        sy = height / self.height
        return CameraIntrinsics(
            width,
            height,
            self.fx * sx,
            self.fy * sy,
            (self.cx + 0.5) * sx - 0.5,
            (self.cy + 0.5) * sy - 0.5,
        )

    @property
    def matrix(self) -> np.ndarray:
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])

    @property
    def hfov_deg(self) -> float:
        return math.degrees(2.0 * math.atan((self.width / 2.0) / self.fx))

    @property
    def vfov_deg(self) -> float:
        return math.degrees(2.0 * math.atan((self.height / 2.0) / self.fy))


@dataclass(frozen=True)
class CameraPose:
    """Camera optical centre over a flat ground plane.

    north and east are in whatever horizontal frame the caller works in.
    height_m is the height above the ground plane, positive up.
    """

    north: float
    east: float
    height_m: float
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


def pixel_to_ground_offset(
    intr: CameraIntrinsics,
    height_m: float,
    roll: float,
    pitch: float,
    yaw: float,
    u: float,
    v: float,
) -> tuple[float, float] | None:
    """Intersect a pixel ray with the ground plane.

    Returns the (north, east) offset of the ground point from the camera, or
    None when the ray does not hit the ground in front of the camera.
    """
    if height_m <= 0.0:
        return None
    ray_cam = np.array([(u - intr.cx) / intr.fx, (v - intr.cy) / intr.fy, 1.0])
    ray_ned = rotation_cam_to_ned(roll, pitch, yaw) @ ray_cam
    if ray_ned[2] <= 1e-6:
        return None
    scale = height_m / ray_ned[2]
    return float(ray_ned[0] * scale), float(ray_ned[1] * scale)


def pixel_to_ground(intr: CameraIntrinsics, pose: CameraPose, u: float, v: float) -> tuple[float, float] | None:
    offset = pixel_to_ground_offset(intr, pose.height_m, pose.roll, pose.pitch, pose.yaw, u, v)
    if offset is None:
        return None
    return pose.north + offset[0], pose.east + offset[1]


def project_points(
    intr: CameraIntrinsics,
    pose: CameraPose,
    points_ne: np.ndarray,
    heights_m: np.ndarray | float = 0.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Project ground-frame points into the image.

    points_ne is an (N, 2) array of north, east. heights_m is the height of
    each point above the ground plane. Returns (pixels (N, 2), in_front (N,)).
    """
    pts = np.asarray(points_ne, dtype=float).reshape(-1, 2)
    heights = np.broadcast_to(np.asarray(heights_m, dtype=float), (pts.shape[0],))
    rel = np.column_stack(
        [pts[:, 0] - pose.north, pts[:, 1] - pose.east, pose.height_m - heights]
    )
    cam = rel @ rotation_cam_to_ned(pose.roll, pose.pitch, pose.yaw)
    z = cam[:, 2]
    in_front = z > 1e-3
    safe_z = np.where(in_front, z, 1.0)
    u = intr.cx + intr.fx * cam[:, 0] / safe_z
    v = intr.cy + intr.fy * cam[:, 1] / safe_z
    return np.column_stack([u, v]), in_front


def ground_to_pixel(
    intr: CameraIntrinsics,
    pose: CameraPose,
    north: float,
    east: float,
    height_m: float = 0.0,
) -> tuple[float, float] | None:
    pix, ok = project_points(intr, pose, np.array([[north, east]]), height_m)
    if not ok[0]:
        return None
    return float(pix[0, 0]), float(pix[0, 1])


def ground_homography(intr: CameraIntrinsics, pose: CameraPose) -> np.ndarray:
    """Homography that maps ground plane [north, east, 1] to image pixels."""
    rot_ned_to_cam = rotation_cam_to_ned(pose.roll, pose.pitch, pose.yaw).T
    plane = np.array(
        [
            [1.0, 0.0, -pose.north],
            [0.0, 1.0, -pose.east],
            [0.0, 0.0, pose.height_m],
        ]
    )
    return intr.matrix @ rot_ned_to_cam @ plane


def ne_from_latlon(lat_deg: float, lon_deg: float, lat0_deg: float, lon0_deg: float) -> tuple[float, float]:
    """Flat-earth north and east in metres from a reference point."""
    north = math.radians(lat_deg - lat0_deg) * EARTH_RADIUS_M
    east = math.radians(lon_deg - lon0_deg) * EARTH_RADIUS_M * math.cos(math.radians(lat0_deg))
    return north, east


def latlon_from_ne(north: float, east: float, lat0_deg: float, lon0_deg: float) -> tuple[float, float]:
    lat = lat0_deg + math.degrees(north / EARTH_RADIUS_M)
    lon = lon0_deg + math.degrees(east / (EARTH_RADIUS_M * math.cos(math.radians(lat0_deg))))
    return lat, lon
