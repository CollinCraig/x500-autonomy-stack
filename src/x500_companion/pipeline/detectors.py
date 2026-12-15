"""Deterministic detectors for offline runs.

MockTargetDetector  finds the bright target and the dark hazard block that
                    SyntheticFrameSource paints, by integer thresholding.
ReplayDetector      returns detections recorded earlier, keyed by frame
                    sequence number.

Both produce the DetectionResult of perception.detector, so the policy code
downstream is the same code that consumes the OpenCV and Hailo detectors.
Neither is a model and neither says anything about inference accuracy or
speed on the Hailo-8.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Iterable

import numpy as np

from ..perception.detector import ClearPatch, DetectionResult, HazardBox


def _bounding_box(mask: np.ndarray) -> tuple[int, int, int, int] | None:
    rows = np.flatnonzero(mask.any(axis=1))
    cols = np.flatnonzero(mask.any(axis=0))
    if rows.size == 0 or cols.size == 0:
        return None
    return int(cols[0]), int(rows[0]), int(cols[-1] - cols[0] + 1), int(rows[-1] - rows[0] + 1)


class MockTargetDetector:
    name = "mock"

    def __init__(self, target_level: int = 200, hazard_level: int = 40, min_px: int = 64) -> None:
        self.target_level = int(target_level)
        self.hazard_level = int(hazard_level)
        self.min_px = int(min_px)

    def detect(self, image: np.ndarray, patch_px: int) -> DetectionResult:
        if image.ndim != 2:
            raise ValueError("expected a single-channel frame")
        dark = image <= self.hazard_level
        hazards: list[HazardBox] = []
        if int(dark.sum()) >= self.min_px:
            box = _bounding_box(dark)
            if box is not None:
                hazards.append(HazardBox(float(box[0]), float(box[1]), float(box[2]), float(box[3]), 1.0, "mock"))
        # The hazard block is painted over the target, so the target extent is
        # taken from bright and dark pixels together.
        bright = image >= self.target_level
        patches: list[ClearPatch] = []
        if int(bright.sum()) >= self.min_px:
            box = _bounding_box(bright | dark)
            if box is not None:
                x, y, w, h = box
                size = float(max(w, h))
                patches.append(ClearPatch(x + w / 2.0, y + h / 2.0, size, 1.0, size / 2.0))
        return DetectionResult(
            hazards=hazards,
            patches=patches,
            mask=dark.astype(np.uint8) * 255,
            patch_px=int(patch_px),
            backend=self.name,
        )


def detection_to_record(seq: int, result: DetectionResult) -> dict[str, Any]:
    """One JSON-serialisable record of a detection, for ReplayDetector."""
    return {
        "seq": int(seq),
        "patches": [[p.cx, p.cy, p.size_px, p.score, p.clearance_px] for p in result.patches],
        "hazards": [[h.x, h.y, h.w, h.h, h.score] for h in result.hazards],
    }


def write_detections(path: str | Path, records: Iterable[dict[str, Any]]) -> Path:
    target = Path(path)
    target.write_text(json.dumps({"detections": list(records)}, indent=1) + "\n", encoding="ascii")
    return target


class ReplayDetector:
    """Detections recorded from an earlier run, looked up by sequence number.

    A frame with no record yields an empty result, which the policy turns into
    a hold.
    """

    name = "replay"

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        try:
            document = json.loads(self.path.read_text(encoding="utf-8"))
            records = document["detections"]
            self._by_seq = {int(record["seq"]): record for record in records}
        except (OSError, ValueError, KeyError, TypeError) as exc:
            raise ValueError("could not read detections from %s: %s" % (self.path.name, exc)) from exc
        self._seq = 0
        self.misses = 0

    def begin_frame(self, seq: int) -> None:
        self._seq = int(seq)

    def detect(self, image: np.ndarray, patch_px: int) -> DetectionResult:
        record = self._by_seq.get(self._seq)
        if record is None:
            self.misses += 1
            return DetectionResult(patch_px=int(patch_px), backend=self.name, frame_seq=self._seq)
        patches = [ClearPatch(*(float(v) for v in row)) for row in record.get("patches", [])]
        hazards = [HazardBox(*(float(v) for v in row), "replay") for row in record.get("hazards", [])]
        return DetectionResult(
            hazards=hazards, patches=patches, patch_px=int(patch_px), backend=self.name, frame_seq=self._seq
        )
