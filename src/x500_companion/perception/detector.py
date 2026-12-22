"""Hazard segmentation and clear-patch scoring on OV9281 greyscale frames.

OpenCVHazardDetector is a deterministic classical detector. It needs no
fiducial and no trained model:

1. Local edge energy (Sobel magnitude, box averaged) finds clutter.
2. Local contrast against a wide background blur finds uniform blobs.
3. Robust per-frame thresholds (median plus scaled MAD, with absolute floors)
   separate both from natural ground texture.
4. Morphological cleanup, then connected components give hazard boxes.
5. A sliding window over integral images scores hazard-free patches of the
   requested landing-pad size, using clearance to the nearest hazard and low
   texture energy.

The HazardDetector protocol lets a learned detector (see hailo_adapter.py)
replace it without touching the fusion or control code.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Protocol

import cv2
import numpy as np


@dataclass(frozen=True)
class HazardBox:
    """Axis-aligned hazard box in image pixels."""

    x: float
    y: float
    w: float
    h: float
    score: float
    source: str = "opencv"

    @property
    def centre(self) -> tuple[float, float]:
        return self.x + self.w / 2.0, self.y + self.h / 2.0


@dataclass(frozen=True)
class ClearPatch:
    """Square hazard-free window in image pixels."""

    cx: float
    cy: float
    size_px: float
    score: float
    clearance_px: float


@dataclass
class DetectionResult:
    hazards: list[HazardBox] = field(default_factory=list)
    patches: list[ClearPatch] = field(default_factory=list)
    mask: np.ndarray | None = None
    patch_px: int = 0
    backend: str = "opencv"
    latency_ms: float = 0.0
    frame_seq: int = 0
    timestamp: float = 0.0


class HazardDetector(Protocol):
    name: str

    def detect(self, image: np.ndarray, patch_px: int) -> DetectionResult: ...


def score_clear_patches(
    mask: np.ndarray,
    energy: np.ndarray | None,
    patch_px: int,
    energy_scale: float,
    max_patches: int = 16,
) -> list[ClearPatch]:
    """Rank hazard-free square windows of side patch_px.

    mask is 0 for clear ground and 255 for hazard. energy is an optional
    texture-energy map used as a tie breaker between clear windows.
    """
    height, width = mask.shape
    size = int(max(8, min(patch_px, height - 2, width - 2)))
    stride = max(2, size // 6)
    binary = (mask > 0).astype(np.uint8)
    integral = cv2.integral(binary)
    ys = np.arange(0, height - size + 1, stride)
    xs = np.arange(0, width - size + 1, stride)
    if ys.size == 0 or xs.size == 0:
        return []
    y0, x0 = np.meshgrid(ys, xs, indexing="ij")
    y1, x1 = y0 + size, x0 + size
    hazard_px = integral[y1, x1] - integral[y0, x1] - integral[y1, x0] + integral[y0, x0]
    clear = hazard_px == 0
    if not clear.any():
        return []
    # Distance from each clear pixel to the nearest hazard pixel.
    if binary.any():
        clearance = cv2.distanceTransform(1 - binary, cv2.DIST_L2, 3)
    else:
        clearance = np.full(mask.shape, float(max(height, width)), dtype=np.float32)
    cy = y0 + size // 2
    cx = x0 + size // 2
    centre_clearance = clearance[cy, cx]
    clearance_score = np.clip(centre_clearance / (1.5 * size), 0.0, 1.0)
    if energy is not None:
        e_int = cv2.integral(energy.astype(np.float64))
        mean_e = (e_int[y1, x1] - e_int[y0, x1] - e_int[y1, x0] + e_int[y0, x0]) / float(size * size)
        smooth_score = np.clip(1.0 - mean_e / max(energy_scale, 1e-6), 0.0, 1.0)
    else:
        smooth_score = np.ones_like(clearance_score)
    # Mild preference for the image centre, where projection error is lowest.
    centre_dist = np.hypot((cx - width / 2.0) / width, (cy - height / 2.0) / height)
    score = 0.6 * clearance_score + 0.3 * smooth_score + 0.1 * (1.0 - np.clip(centre_dist * 2.0, 0, 1))
    score = np.where(clear, score, -1.0)
    # Threaded image filters differ in the last bits from run to run. Rounding
    # and a stable sort keep the ranking of equal windows the same.
    score = np.round(score, 9)
    order = np.argsort(-score, axis=None, kind="stable")
    kept: list[ClearPatch] = []
    min_sep = 0.75 * size
    for flat in order:
        iy, ix = np.unravel_index(flat, score.shape)
        value = float(score[iy, ix])
        if value < 0.0:
            break
        px, py = float(cx[iy, ix]), float(cy[iy, ix])
        if any(abs(px - k.cx) < min_sep and abs(py - k.cy) < min_sep for k in kept):
            continue
        kept.append(ClearPatch(px, py, float(size), value, float(centre_clearance[iy, ix])))
        if len(kept) >= max_patches:
            break
    return kept


class OpenCVHazardDetector:
    name = "opencv"

    def __init__(
        self,
        edge_k: float = 7.0,
        edge_floor: float = 9.0,
        contrast_k: float = 6.0,
        contrast_floor: float = 30.0,
        min_area_px: int = 24,
        dilate_px: int = 5,
        max_patches: int = 16,
    ) -> None:
        self.edge_k = edge_k
        self.edge_floor = edge_floor
        self.contrast_k = contrast_k
        self.contrast_floor = contrast_floor
        self.min_area_px = min_area_px
        self.max_patches = max_patches
        self._open_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        self._close_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
        self._dilate_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (dilate_px, dilate_px))

    @staticmethod
    def _robust_threshold(values: np.ndarray, k: float, floor: float) -> float:
        sample = values[::4, ::4]
        median = float(np.median(sample))
        mad = float(np.median(np.abs(sample - median)))
        return max(floor, median + k * 1.4826 * mad)

    def segment(self, image: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
        """Return (hazard mask, edge energy map, edge threshold)."""
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        smooth = cv2.GaussianBlur(gray, (5, 5), 0).astype(np.float32)
        gx = cv2.Sobel(smooth, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(smooth, cv2.CV_32F, 0, 1, ksize=3)
        energy = cv2.blur(cv2.magnitude(gx, gy) * 0.25, (9, 9))
        background = cv2.blur(smooth, (61, 61))
        contrast = cv2.blur(np.abs(smooth - background), (5, 5))
        edge_thr = self._robust_threshold(energy, self.edge_k, self.edge_floor)
        contrast_thr = self._robust_threshold(contrast, self.contrast_k, self.contrast_floor)
        raw = ((energy > edge_thr) | (contrast > contrast_thr)).astype(np.uint8) * 255
        mask = cv2.morphologyEx(raw, cv2.MORPH_OPEN, self._open_kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._close_kernel)
        mask = cv2.dilate(mask, self._dilate_kernel)
        return mask, energy, edge_thr

    def detect(self, image: np.ndarray, patch_px: int) -> DetectionResult:
        start = time.perf_counter()
        mask, energy, edge_thr = self.segment(image)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        hazards: list[HazardBox] = []
        for index in range(1, count):
            x, y, w, h, area = (int(v) for v in stats[index])
            if area < self.min_area_px:
                mask[labels == index] = 0
                continue
            region = energy[y : y + h, x : x + w]
            strength = float(region.max()) / max(edge_thr, 1e-6)
            hazards.append(HazardBox(float(x), float(y), float(w), float(h), min(1.0, strength / 4.0)))
        hazards.sort(key=lambda b: -b.w * b.h)
        patches = score_clear_patches(mask, energy, patch_px, edge_thr, self.max_patches)
        return DetectionResult(
            hazards=hazards,
            patches=patches,
            mask=mask,
            patch_px=int(patch_px),
            backend=self.name,
            latency_ms=(time.perf_counter() - start) * 1000.0,
        )
