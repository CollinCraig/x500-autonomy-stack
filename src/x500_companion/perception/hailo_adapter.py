"""HailoRT inference adapter for the Raspberry Pi AI HAT+ (Hailo-8 / Hailo-8L).

HailoDetectorAdapter runs a compiled HEF through the `hailo_platform` Python
API and turns its output into the same DetectionResult the OpenCV detector
produces. Two output layouts are decoded:

* "nms"   HailoRT NMS post-processed detections (for example a YOLOv8 HEF):
          per class, rows of [y_min, x_min, y_max, x_max, score] normalised to
          the model input.
* "mask"  A dense segmentation head (H, W, C): the hazard classes are taken
          from the argmax (or a threshold when C is 1).

Clear-patch scoring is shared with the OpenCV detector and runs on the hazard
mask built from the model output.

A NaN or an infinity in the model output is an error, never clear ground: the
decoders raise ValueError, which the supervisor counts as a perception fault.

Status: the pre-processing and both decoders are unit tested with synthetic
tensors. The device path follows the HailoRT 4.x API and has not been run on a
Hailo-8 yet. When the SDK, the device or the HEF is missing the adapter raises
HailoUnavailable, and build_detector() falls back to the OpenCV detector.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any, Sequence

import cv2
import numpy as np

from .detector import DetectionResult, HazardBox, HazardDetector, OpenCVHazardDetector, score_clear_patches


class HailoUnavailable(RuntimeError):
    """Raised when HailoRT, the Hailo device or the HEF file is missing."""


@dataclass(frozen=True)
class LetterboxInfo:
    scale: float
    pad_x: int
    pad_y: int
    model_w: int
    model_h: int
    image_w: int
    image_h: int


def preprocess_mono(image: np.ndarray, model_w: int, model_h: int, channels: int = 3) -> tuple[np.ndarray, LetterboxInfo]:
    """Letterbox a mono OV9281 frame into a uint8 NHWC model input tensor."""
    if image.ndim != 2:
        raise ValueError("expected a single-channel OV9281 frame")
    image_h, image_w = image.shape
    scale = min(model_w / image_w, model_h / image_h)
    new_w, new_h = int(round(image_w * scale)), int(round(image_h * scale))
    resized = cv2.resize(image, (new_w, new_h), interpolation=cv2.INTER_AREA if scale < 1.0 else cv2.INTER_LINEAR)
    canvas = np.full((model_h, model_w), 114, dtype=np.uint8)
    pad_x, pad_y = (model_w - new_w) // 2, (model_h - new_h) // 2
    canvas[pad_y : pad_y + new_h, pad_x : pad_x + new_w] = resized
    tensor = np.repeat(canvas[:, :, None], channels, axis=2) if channels > 1 else canvas[:, :, None]
    info = LetterboxInfo(scale, pad_x, pad_y, model_w, model_h, image_w, image_h)
    return np.ascontiguousarray(tensor[None, ...]), info


def _finite_tensor(output: Any, dtype: Any = None) -> np.ndarray:
    """The output as an array. Every comparison with NaN is false, so NaN would read as "no hazard"."""
    tensor = np.asarray(output, dtype=dtype)
    if not np.isfinite(tensor).all():
        raise ValueError("the Hailo model output holds nonfinite values")
    return tensor


def decode_nms_by_class(
    output: Sequence[np.ndarray],
    info: LetterboxInfo,
    score_threshold: float = 0.35,
    hazard_classes: Sequence[int] | None = None,
) -> list[HazardBox]:
    """Decode HailoRT NMS output for one image into boxes in frame pixels."""
    boxes: list[HazardBox] = []
    per_class = [_finite_tensor(rows, np.float32).reshape(-1, 5) for rows in output]
    for class_id, rows in enumerate(per_class):
        if hazard_classes is not None and class_id not in hazard_classes:
            continue
        for y_min, x_min, y_max, x_max, score in rows:
            if score < score_threshold:
                continue
            x0 = (x_min * info.model_w - info.pad_x) / info.scale
            y0 = (y_min * info.model_h - info.pad_y) / info.scale
            x1 = (x_max * info.model_w - info.pad_x) / info.scale
            y1 = (y_max * info.model_h - info.pad_y) / info.scale
            x0, x1 = np.clip([x0, x1], 0, info.image_w - 1)
            y0, y1 = np.clip([y0, y1], 0, info.image_h - 1)
            if x1 - x0 < 1.0 or y1 - y0 < 1.0:
                continue
            boxes.append(HazardBox(float(x0), float(y0), float(x1 - x0), float(y1 - y0), float(score), "hailo"))
    boxes.sort(key=lambda b: -b.score)
    return boxes


def decode_mask(
    output: np.ndarray,
    info: LetterboxInfo,
    hazard_classes: Sequence[int] = (1,),
    threshold: float = 0.5,
) -> np.ndarray:
    """Decode a dense (H, W, C) segmentation output into a frame-sized hazard mask."""
    tensor = _finite_tensor(output)
    if tensor.ndim == 4:
        tensor = tensor[0]
    if tensor.ndim == 2:
        tensor = tensor[:, :, None]
    if tensor.shape[2] == 1:
        hazard = tensor[:, :, 0] > threshold
    else:
        hazard = np.isin(np.argmax(tensor, axis=2), list(hazard_classes))
    model_mask = cv2.resize(
        hazard.astype(np.uint8) * 255, (info.model_w, info.model_h), interpolation=cv2.INTER_NEAREST
    )
    new_w = int(round(info.image_w * info.scale))
    new_h = int(round(info.image_h * info.scale))
    crop = model_mask[info.pad_y : info.pad_y + new_h, info.pad_x : info.pad_x + new_w]
    return cv2.resize(crop, (info.image_w, info.image_h), interpolation=cv2.INTER_NEAREST)


def boxes_from_mask(mask: np.ndarray, min_area_px: int = 24) -> list[HazardBox]:
    count, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    boxes = []
    for index in range(1, count):
        x, y, w, h, area = (int(v) for v in stats[index])
        if area >= min_area_px:
            boxes.append(HazardBox(float(x), float(y), float(w), float(h), 1.0, "hailo"))
    return boxes


def mask_from_boxes(boxes: Sequence[HazardBox], shape: tuple[int, int]) -> np.ndarray:
    mask = np.zeros(shape, dtype=np.uint8)
    for box in boxes:
        x0, y0 = int(box.x), int(box.y)
        x1, y1 = int(np.ceil(box.x + box.w)), int(np.ceil(box.y + box.h))
        mask[max(0, y0) : y1 + 1, max(0, x0) : x1 + 1] = 255
    return mask


class HailoDetectorAdapter:
    name = "hailo"

    def __init__(
        self,
        hef_path: str,
        output_format: str = "nms",
        score_threshold: float = 0.35,
        hazard_classes: Sequence[int] | None = None,
        max_patches: int = 16,
    ) -> None:
        if output_format not in ("nms", "mask"):
            raise ValueError("output_format must be 'nms' or 'mask'")
        self.hef_path = hef_path
        self.output_format = output_format
        self.score_threshold = score_threshold
        self.hazard_classes = hazard_classes
        self.max_patches = max_patches
        self._pipeline: Any = None
        self._activation: Any = None
        self._device: Any = None
        try:
            import hailo_platform as hp  # type: ignore[import-not-found]
        except Exception as exc:
            raise HailoUnavailable("hailo_platform (HailoRT) is not installed: %s" % exc) from exc
        try:
            self._hp = hp
            hef = hp.HEF(hef_path)
            self._device = hp.VDevice()
            params = hp.ConfigureParams.create_from_hef(hef=hef, interface=hp.HailoStreamInterface.PCIe)
            self._network_group = self._device.configure(hef, params)[0]
            self._group_params = self._network_group.create_params()
            in_params = hp.InputVStreamParams.make(self._network_group, format_type=hp.FormatType.UINT8)
            out_params = hp.OutputVStreamParams.make(self._network_group, format_type=hp.FormatType.FLOAT32)
            in_info = hef.get_input_vstream_infos()[0]
            self._input_name = in_info.name
            shape = tuple(in_info.shape)
            self._model_h, self._model_w, self._model_c = int(shape[0]), int(shape[1]), int(shape[2])
            self._output_names = [info.name for info in hef.get_output_vstream_infos()]
            self._pipeline = hp.InferVStreams(self._network_group, in_params, out_params)
            self._pipeline.__enter__()
            self._activation = self._network_group.activate(self._group_params)
            self._activation.__enter__()
        except Exception as exc:
            self.close()
            raise HailoUnavailable("could not start HailoRT inference: %s" % exc) from exc

    def detect(self, image: np.ndarray, patch_px: int) -> DetectionResult:
        start = time.perf_counter()
        tensor, info = preprocess_mono(image, self._model_w, self._model_h, self._model_c)
        raw = self._pipeline.infer({self._input_name: tensor})
        first = raw[self._output_names[0]]
        if self.output_format == "nms":
            per_image = first[0] if isinstance(first, (list, tuple)) else np.asarray(first)[0]
            hazards = decode_nms_by_class(per_image, info, self.score_threshold, self.hazard_classes)
            mask = mask_from_boxes(hazards, image.shape[:2])
        else:
            mask = decode_mask(np.asarray(first), info, self.hazard_classes or (1,))
            hazards = boxes_from_mask(mask)
        patches = score_clear_patches(mask, None, patch_px, 1.0, self.max_patches)
        return DetectionResult(
            hazards=hazards,
            patches=patches,
            mask=mask,
            patch_px=int(patch_px),
            backend=self.name,
            latency_ms=(time.perf_counter() - start) * 1000.0,
        )

    def close(self) -> None:
        for resource in (self._activation, self._pipeline):
            if resource is not None:
                try:
                    resource.__exit__(None, None, None)
                except Exception:
                    pass
        self._activation = None
        self._pipeline = None
        if self._device is not None:
            release = getattr(self._device, "release", None)
            if callable(release):
                try:
                    release()
                except Exception:
                    pass
            self._device = None


def build_detector(
    backend: str = "auto",
    hef_path: str | None = None,
    output_format: str = "nms",
) -> tuple[HazardDetector, str]:
    """Create a hazard detector. Returns (detector, note).

    backend is "opencv", "hailo" or "auto". "hailo" and "auto" fall back to the
    OpenCV detector when HailoRT, the device or the HEF is not available. The
    note says which backend is active and why.
    """
    if backend not in ("auto", "opencv", "hailo"):
        raise ValueError("unknown detector backend: %r" % backend)
    if backend == "opencv":
        return OpenCVHazardDetector(), "opencv detector selected"
    if not hef_path:
        if backend == "hailo":
            return OpenCVHazardDetector(), "hailo requested without a HEF path, using opencv fallback"
        return OpenCVHazardDetector(), "no HEF configured, using opencv detector"
    try:
        return HailoDetectorAdapter(hef_path, output_format), "hailo detector active (%s)" % hef_path
    except HailoUnavailable as exc:
        return OpenCVHazardDetector(), "hailo unavailable (%s), using opencv fallback" % exc
