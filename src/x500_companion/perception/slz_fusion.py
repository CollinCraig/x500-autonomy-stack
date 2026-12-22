"""Safe landing zone fusion: camera detections plus MTF-01P range.

SLZFusionEngine turns image-space detector output into ground-frame data the
landing controller can act on:

* hazard boxes and clear patches are projected onto the ground plane with the
  OV9281 pinhole intrinsics, the vehicle attitude and the height above ground,
* hazards are tracked in the local NED frame so they are remembered after they
  leave the field of view,
* a sliding window over the rangefinder terrain estimate gives a flatness
  variance (range_variance_m2) that spikes when the beam crosses an obstacle.
  Ground counts as flat only with enough recent, distinct range reports,
* clear patches are filtered against the geofence and ranked.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Deque

import numpy as np

from ..config import SLZConfig, SafetyConfig
from ..geometry import CameraIntrinsics, pixel_to_ground_offset
from ..telemetry import VehicleState
from .detector import DetectionResult, HazardBox


@dataclass
class GroundHazard:
    """A hazard tracked in the local NED frame."""

    north: float
    east: float
    radius_m: float
    score: float
    hits: int
    first_seen: float
    last_seen: float

    def to_dict(self) -> dict[str, float | int]:
        return {
            "north": round(self.north, 2),
            "east": round(self.east, 2),
            "radius_m": round(self.radius_m, 2),
            "hits": self.hits,
        }


@dataclass(frozen=True)
class SLZCandidate:
    """A clear landing patch in the local NED frame."""

    north: float
    east: float
    size_m: float
    clearance_m: float
    score: float
    dist_home_m: float
    u: float
    v: float
    size_px: float

    def to_dict(self) -> dict[str, float]:
        return {
            "north": round(self.north, 2),
            "east": round(self.east, 2),
            "size_m": round(self.size_m, 2),
            "clearance_m": round(self.clearance_m, 2),
            "score": round(self.score, 3),
            "dist_home_m": round(self.dist_home_m, 2),
        }


@dataclass
class SLZSolution:
    timestamp: float = 0.0
    valid: bool = False
    height_m: float = 0.0
    candidates: list[SLZCandidate] = field(default_factory=list)
    hazards: list[GroundHazard] = field(default_factory=list)
    frame_hazards: list[HazardBox] = field(default_factory=list)
    range_variance_m2: float = 0.0
    flat_ok: bool = False
    patch_px: int = 0
    backend: str = ""


class RangeFlatnessMonitor:
    """Sliding-window variance of the terrain height seen by the rangefinder.

    Each sample is (EKF height above home) minus (tilt-corrected range), which
    is the height of whatever the beam hits. A linear trend is removed so a
    slow mismatch between the barometer and the rangefinder during a descent
    does not read as roughness. A step, such as a crate entering the beam,
    survives the detrend and raises the variance.
    """

    def __init__(self, window_s: float = 1.5, min_samples: int = 6) -> None:
        self.window_s = window_s
        self.min_samples = min_samples
        self._samples: Deque[tuple[float, float]] = deque()
        self.variance_m2 = 0.0

    def reset(self) -> None:
        self._samples.clear()
        self.variance_m2 = 0.0

    def ready(self, now: float) -> bool:
        """True when the window holds enough recent samples for a verdict."""
        recent = sum(1 for t, _ in self._samples if now - t <= self.window_s)
        return recent >= self.min_samples

    def push(self, t: float, terrain_m: float) -> float:
        if self._samples and t <= self._samples[-1][0]:
            return self.variance_m2
        self._samples.append((t, terrain_m))
        while self._samples and t - self._samples[0][0] > self.window_s:
            self._samples.popleft()
        if len(self._samples) < self.min_samples:
            self.variance_m2 = 0.0
            return 0.0
        data = np.array(self._samples)
        times = data[:, 0] - data[0, 0]
        values = data[:, 1]
        if times[-1] > 1e-6:
            slope, intercept = np.polyfit(times, values, 1)
            residual = values - (slope * times + intercept)
        else:
            residual = values - values.mean()
        self.variance_m2 = float(np.mean(residual**2))
        return self.variance_m2

    def measured(self, now: float) -> bool:
        """True when the window holds enough recent samples to judge the ground.

        The variance alone cannot tell: it is also zero without any samples.
        """
        return sum(1 for t, _ in self._samples if now - t <= self.window_s) >= self.min_samples


class SLZFusionEngine:
    def __init__(
        self,
        intrinsics: CameraIntrinsics,
        slz: SLZConfig | None = None,
        safety: SafetyConfig | None = None,
        in_view_ttl_s: float = 1.0,
        memory_s: float = 90.0,
    ) -> None:
        self.intrinsics = intrinsics
        self.slz = slz or SLZConfig()
        self.safety = safety or SafetyConfig()
        self.in_view_ttl_s = in_view_ttl_s
        self.memory_s = memory_s
        self.flatness = RangeFlatnessMonitor()
        self.tracks: list[GroundHazard] = []
        self._terrain: Deque[tuple[float, float]] = deque()
        self.terrain_baseline_m = 0.0
        self.last = SLZSolution()

    def reset(self) -> None:
        self.flatness.reset()
        self.tracks.clear()
        self._terrain.clear()
        self.terrain_baseline_m = 0.0
        self.last = SLZSolution()

    # Height -------------------------------------------------------------

    def update_range(self, state: VehicleState, now: float, agl_m: float | None = None) -> float:
        """Feed the current rangefinder report. Returns the projection height in metres.

        Called on every control tick, which is faster than the sensor reports.
        A report is one sample, stamped with the time it arrived: the reading
        cached from the last report never counts again.

        agl_m overrides the tilt-corrected range (used in SITL, where the
        companion-side world adds injected obstacles to the range profile).

        A range that is out of its window or stale is left out, and the height
        follows the EKF over the last known terrain. A frozen range would keep
        the height constant while the vehicle descends. The same goes for a
        stale attitude, which corrects the range for the tilt.

        The loop runs faster than the rangefinder: each report counts once.
        """
        new = not self._terrain or state.range_t > self._terrain[-1][0]
        if new and state.range_fresh(now) and state.attitude_fresh(now):
            agl = state.agl_m if agl_m is None else agl_m
            terrain = state.alt_rel_home_m - agl
            self.flatness.push(state.range_t, terrain)
            self._terrain.append((state.range_t, terrain))
            while self._terrain and now - self._terrain[0][0] > 4.0:
                self._terrain.popleft()
            self.terrain_baseline_m = float(np.median([v for _, v in self._terrain]))
        return max(0.05, state.alt_rel_home_m - self.terrain_baseline_m)

    def range_watching(self, state: VehicleState, now: float) -> bool:
        """True while the range is valid now and enough recent reports arrived to judge the ground."""
        return state.range_valid and self.flatness.ready(now)

    def flat_now(self, state: VehicleState, now: float) -> bool:
        """True when the rangefinder is valid now and its recent reports are flat."""
        return (
            state.range_valid
            and self.range_watching(state, now)
            and self.flatness.variance_m2 <= self.slz.range_variance_limit_m2
        )

    def patch_px(self, height_m: float) -> int:
        """Landing pad diameter in pixels at the given height."""
        px = self.slz.pad_diameter_m * self.intrinsics.fx / max(height_m, 0.3)
        limit = min(self.intrinsics.width, self.intrinsics.height) - 4
        return int(max(12, min(px, limit)))

    # Fusion -------------------------------------------------------------

    def _project(self, state: VehicleState, height_m: float, u: float, v: float) -> tuple[float, float] | None:
        offset = pixel_to_ground_offset(self.intrinsics, height_m, state.roll, state.pitch, state.yaw, u, v)
        if offset is None:
            return None
        return state.north + offset[0], state.east + offset[1]

    def _in_view(self, state: VehicleState, height_m: float, north: float, east: float) -> bool:
        dn, de = north - state.north, east - state.east
        cy, sy = math.cos(state.yaw), math.sin(state.yaw)
        forward = cy * dn + sy * de
        right = -sy * dn + cy * de
        half_w = 0.85 * height_m * (self.intrinsics.width / 2.0) / self.intrinsics.fx
        half_h = 0.85 * height_m * (self.intrinsics.height / 2.0) / self.intrinsics.fy
        return abs(right) < half_w and abs(forward) < half_h

    def update(
        self,
        detection: DetectionResult,
        state: VehicleState,
        now: float,
        height_m: float,
    ) -> SLZSolution:
        """Fuse one detector result. height_m comes from update_range().

        With a stale attitude nothing can be projected onto the ground: the
        solution is not valid then, and the tracked hazards stay as they are.
        """
        variance = self.flatness.variance_m2
        flat_ok = self.flatness.measured(now) and variance <= self.slz.range_variance_limit_m2
        if not state.attitude_fresh(now):
            self.last = SLZSolution(
                timestamp=now,
                valid=False,
                height_m=height_m,
                hazards=list(self.tracks),
                frame_hazards=list(detection.hazards),
                range_variance_m2=variance,
                flat_ok=flat_ok,
                patch_px=detection.patch_px,
                backend=detection.backend,
            )
            return self.last
        observed: list[tuple[float, float, float, float]] = []
        for box in detection.hazards:
            centre = self._project(state, height_m, *box.centre)
            if centre is None:
                continue
            radius = 0.0
            for cu, cv_ in ((box.x, box.y), (box.x + box.w, box.y), (box.x, box.y + box.h), (box.x + box.w, box.y + box.h)):
                corner = self._project(state, height_m, cu, cv_)
                if corner is not None:
                    radius = max(radius, math.hypot(corner[0] - centre[0], corner[1] - centre[1]))
            observed.append((centre[0], centre[1], radius, box.score))
        self._track(observed, state, height_m, now)

        fence = self.safety.geofence_radius_m - self.safety.geofence_margin_m
        pad_radius = self.slz.pad_diameter_m / 2.0
        scale = height_m / self.intrinsics.fx
        candidates: list[SLZCandidate] = []
        for patch in detection.patches:
            ground = self._project(state, height_m, patch.cx, patch.cy)
            if ground is None:
                continue
            size_m = patch.size_px * scale
            if size_m < 0.9 * self.slz.pad_diameter_m:
                continue
            dist_home = math.hypot(ground[0] - state.home_north, ground[1] - state.home_east)
            if dist_home + pad_radius > fence:
                continue
            if self._remembered_conflict(ground[0], ground[1], pad_radius, state, height_m):
                continue
            candidates.append(
                SLZCandidate(
                    ground[0],
                    ground[1],
                    size_m,
                    patch.clearance_px * scale,
                    patch.score,
                    dist_home,
                    patch.cx,
                    patch.cy,
                    patch.size_px,
                )
            )
        self.last = SLZSolution(
            timestamp=now,
            valid=True,
            height_m=height_m,
            candidates=candidates,
            hazards=list(self.tracks),
            frame_hazards=list(detection.hazards),
            range_variance_m2=variance,
            flat_ok=flat_ok,
            patch_px=detection.patch_px,
            backend=detection.backend,
        )
        return self.last

    def _track(
        self,
        observed: list[tuple[float, float, float, float]],
        state: VehicleState,
        height_m: float,
        now: float,
    ) -> None:
        matched: set[int] = set()
        for north, east, radius, score in observed:
            best_index = -1
            best_dist = math.inf
            for index, track in enumerate(self.tracks):
                dist = math.hypot(north - track.north, east - track.east)
                if dist < max(0.6, track.radius_m + radius) and dist < best_dist:
                    best_index, best_dist = index, dist
            if best_index >= 0:
                track = self.tracks[best_index]
                track.north += 0.4 * (north - track.north)
                track.east += 0.4 * (east - track.east)
                track.radius_m += 0.4 * (radius - track.radius_m)
                track.score = max(track.score, score)
                if best_index not in matched:
                    track.hits += 1
                track.last_seen = now
                matched.add(best_index)
            else:
                self.tracks.append(GroundHazard(north, east, radius, score, 1, now, now))
                matched.add(len(self.tracks) - 1)
        kept: list[GroundHazard] = []
        for track in self.tracks:
            age = now - track.last_seen
            if self._in_view(state, height_m, track.north, track.east):
                if age <= self.in_view_ttl_s:
                    kept.append(track)
            elif age <= self.memory_s:
                kept.append(track)
        self.tracks = kept

    def _remembered_conflict(
        self, north: float, east: float, pad_radius: float, state: VehicleState, height_m: float
    ) -> bool:
        """True when a hazard that is out of view would overlap the pad."""
        for track in self.tracks:
            if self._in_view(state, height_m, track.north, track.east):
                continue
            gap = math.hypot(north - track.north, east - track.east)
            if gap < pad_radius + track.radius_m + self.slz.hazard_margin_m:
                return True
        return False

    # Queries ------------------------------------------------------------

    def pad_blocked(
        self,
        north: float,
        east: float,
        now: float,
        min_hits: int | None = None,
        fresh_s: float = 0.6,
    ) -> GroundHazard | None:
        """Return a confirmed, currently visible hazard that overlaps the pad."""
        hits = self.slz.hazard_confirm_frames if min_hits is None else min_hits
        pad_radius = self.slz.pad_diameter_m / 2.0
        for track in self.tracks:
            if track.hits < hits or now - track.last_seen > fresh_s:
                continue
            if math.hypot(north - track.north, east - track.east) < pad_radius + track.radius_m:
                return track
        return None

    def hazard_gap(self, north: float, east: float) -> float:
        """Distance from a point to the nearest tracked hazard edge."""
        gap = math.inf
        for track in self.tracks:
            gap = min(gap, math.hypot(north - track.north, east - track.east) - track.radius_m)
        return gap

    def nearest_candidate(
        self,
        solution: SLZSolution,
        ref_north: float,
        ref_east: float,
        min_offset_m: float = 0.0,
        max_offset_m: float = math.inf,
    ) -> SLZCandidate | None:
        """Nearest clear patch to a reference point, clear of every tracked hazard."""
        pad_radius = self.slz.pad_diameter_m / 2.0
        best: SLZCandidate | None = None
        best_cost = math.inf
        for cand in solution.candidates:
            offset = math.hypot(cand.north - ref_north, cand.east - ref_east)
            if offset < min_offset_m or offset > max_offset_m:
                continue
            if self.hazard_gap(cand.north, cand.east) < pad_radius + self.slz.hazard_margin_m:
                continue
            cost = offset - 0.5 * cand.score
            if cost < best_cost:
                best, best_cost = cand, cost
        return best
