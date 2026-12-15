"""Target selection and setpoint generation.

Takes one DetectionResult and returns a body-frame velocity setpoint that
moves the vehicle over the best clear patch, or a zero-velocity hold.

Geometry: the OV9281 looks straight down, image up is the nose and image right
is the right side (see geometry.py). A patch at pixel (u, v) seen from height
h lies about

    right   = (u - cx) / fx * h
    forward = -(v - cy) / fy * h

metres from the point under the camera. This is the level-flight pinhole
approximation: it ignores roll, pitch and lens distortion, which is enough for
a latency harness and not enough to land on. The flight controllers in
controllers/ use the full projection in geometry.py.

Only +, -, * and / and a square root are used, so the output is identical on
every IEEE 754 machine.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..geometry import CameraIntrinsics
from ..perception.detector import ClearPatch, DetectionResult, HazardBox

ACTION_TRACK = "track"
ACTION_DESCEND = "descend"
ACTION_HOLD = "hold"


@dataclass(frozen=True)
class PolicyConfig:
    height_m: float = 4.0
    gain_per_s: float = 0.8
    max_speed_ms: float = 1.5
    centre_tolerance_m: float = 0.25
    descent_rate_ms: float = 0.4
    min_patch_score: float = 0.2


@dataclass(frozen=True)
class PolicyOutput:
    """Velocity setpoint in the body frame: x forward, y right, z down."""

    action: str
    reason: str
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    target_px: tuple[float, float] | None = None
    offset_m: tuple[float, float] | None = None

    @property
    def is_motion(self) -> bool:
        return self.vx != 0.0 or self.vy != 0.0 or self.vz != 0.0


def _overlaps(patch: ClearPatch, box: HazardBox) -> bool:
    half = patch.size_px / 2.0
    return (
        box.x < patch.cx + half
        and box.x + box.w > patch.cx - half
        and box.y < patch.cy + half
        and box.y + box.h > patch.cy - half
    )


class TargetPolicy:
    def __init__(self, intrinsics: CameraIntrinsics, config: PolicyConfig | None = None) -> None:
        self.intrinsics = intrinsics
        self.config = config or PolicyConfig()
        if self.config.height_m <= 0.0:
            raise ValueError("height_m must be positive")

    def decide(self, detection: DetectionResult) -> PolicyOutput:
        cfg = self.config
        if not detection.patches:
            return PolicyOutput(ACTION_HOLD, "no_target")
        patch = max(detection.patches, key=lambda p: p.score)
        target = (patch.cx, patch.cy)
        if patch.score < cfg.min_patch_score:
            return PolicyOutput(ACTION_HOLD, "low_score", target_px=target)
        if any(_overlaps(patch, box) for box in detection.hazards):
            return PolicyOutput(ACTION_HOLD, "hazard_on_target", target_px=target)
        intr = self.intrinsics
        right = (patch.cx - intr.cx) / intr.fx * cfg.height_m
        forward = -(patch.cy - intr.cy) / intr.fy * cfg.height_m
        offset = (forward, right)
        distance = math.sqrt(forward * forward + right * right)
        if distance <= cfg.centre_tolerance_m:
            return PolicyOutput(
                ACTION_DESCEND, "centred", 0.0, 0.0, cfg.descent_rate_ms, target_px=target, offset_m=offset
            )
        vx, vy = cfg.gain_per_s * forward, cfg.gain_per_s * right
        speed = cfg.gain_per_s * distance
        if speed > cfg.max_speed_ms:
            scale = cfg.max_speed_ms / speed
            vx, vy = vx * scale, vy * scale
        return PolicyOutput(ACTION_TRACK, "offset", vx, vy, 0.0, target_px=target, offset_m=offset)
