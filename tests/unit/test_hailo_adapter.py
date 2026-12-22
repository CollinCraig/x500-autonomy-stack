import math
import sys
import types

import numpy as np
import pytest

from helpers import events_of
from x500_companion.perception import hailo_adapter
from x500_companion.perception.detector import OpenCVHazardDetector
from x500_companion.perception.hailo_adapter import (
    HailoDetectorAdapter,
    HailoUnavailable,
    boxes_from_mask,
    build_detector,
    decode_mask,
    decode_nms_by_class,
    mask_from_boxes,
    preprocess_mono,
)


def test_adapter_raises_cleanly_without_hailort():
    assert "hailo_platform" not in sys.modules
    with pytest.raises(HailoUnavailable) as err:
        HailoDetectorAdapter("model.hef")
    assert "hailo_platform" in str(err.value)


def test_build_detector_falls_back_to_opencv_when_hailo_is_absent():
    detector, note = build_detector("hailo", "missing.hef")
    assert isinstance(detector, OpenCVHazardDetector)
    assert "fallback" in note and "hailo unavailable" in note


def test_build_detector_selection_notes():
    detector, note = build_detector("opencv")
    assert isinstance(detector, OpenCVHazardDetector) and note == "opencv detector selected"
    detector, note = build_detector("auto")
    assert isinstance(detector, OpenCVHazardDetector) and "no HEF" in note
    detector, note = build_detector("hailo")
    assert isinstance(detector, OpenCVHazardDetector) and "without a HEF" in note
    with pytest.raises(ValueError):
        build_detector("tensorrt")


def test_fallback_detector_still_detects():
    detector, _ = build_detector("hailo", "missing.hef")
    image = np.full((400, 640), 118, dtype=np.uint8)
    image[150:230, 280:360] = 235
    result = detector.detect(image, 80)
    assert len(result.hazards) == 1 and result.backend == "opencv"


def test_mono_frame_is_letterboxed_into_a_model_tensor():
    image = np.full((400, 640), 200, dtype=np.uint8)
    tensor, info = preprocess_mono(image, 640, 640, 3)
    assert tensor.shape == (1, 640, 640, 3) and tensor.dtype == np.uint8
    assert info.scale == pytest.approx(1.0) and (info.pad_x, info.pad_y) == (0, 120)
    assert tensor[0, 0, 0, 0] == 114 and tensor[0, 320, 320, 0] == 200
    assert np.array_equal(tensor[0, :, :, 0], tensor[0, :, :, 2])
    tensor, info = preprocess_mono(image, 320, 320, 1)
    assert tensor.shape == (1, 320, 320, 1) and info.scale == pytest.approx(0.5)
    with pytest.raises(ValueError):
        preprocess_mono(np.zeros((4, 4, 3), dtype=np.uint8), 320, 320)


def test_nms_output_is_decoded_back_to_frame_pixels():
    image = np.zeros((400, 640), dtype=np.uint8)
    _, info = preprocess_mono(image, 640, 640, 3)
    # One box per class row: [y_min, x_min, y_max, x_max, score], normalised.
    class0 = np.array([[(120 + 100) / 640, 200 / 640, (120 + 180) / 640, 300 / 640, 0.9]], dtype=np.float32)
    class1 = np.array([[0.5, 0.5, 0.6, 0.6, 0.2]], dtype=np.float32)  # below threshold
    boxes = decode_nms_by_class([class0, class1], info, score_threshold=0.35)
    assert len(boxes) == 1
    box = boxes[0]
    assert (box.x, box.y, box.w, box.h) == pytest.approx((200, 100, 100, 80), abs=0.5)
    assert box.score == pytest.approx(0.9) and box.source == "hailo"


def test_nms_class_filter_and_empty_output():
    image = np.zeros((400, 640), dtype=np.uint8)
    _, info = preprocess_mono(image, 640, 640, 3)
    row = np.array([[0.4, 0.4, 0.5, 0.5, 0.8]], dtype=np.float32)
    assert len(decode_nms_by_class([row, row], info, hazard_classes=[1])) == 1
    assert decode_nms_by_class([np.zeros((0, 5), dtype=np.float32)], info) == []


def test_segmentation_output_is_decoded_to_a_frame_mask():
    image = np.zeros((400, 640), dtype=np.uint8)
    _, info = preprocess_mono(image, 320, 320, 3)
    logits = np.zeros((1, 80, 80, 2), dtype=np.float32)
    logits[..., 0] = 1.0
    # Model rows 160..200 minus the 60 px letterbox pad, at scale 0.5, are
    # frame rows 200..280. Model columns 160..200 are frame columns 320..400.
    logits[0, 40:50, 40:50, 1] = 5.0
    mask = decode_mask(logits, info, hazard_classes=(1,))
    assert mask.shape == (400, 640) and mask.dtype == np.uint8
    ys, xs = np.nonzero(mask)
    assert (xs.min(), xs.max()) == pytest.approx((320, 399), abs=4)
    assert (ys.min(), ys.max()) == pytest.approx((200, 279), abs=4)
    boxes = boxes_from_mask(mask)
    assert len(boxes) == 1 and boxes[0].w == pytest.approx(80, abs=5)


def test_single_channel_segmentation_uses_a_threshold():
    image = np.zeros((400, 640), dtype=np.uint8)
    _, info = preprocess_mono(image, 320, 320, 3)
    prob = np.zeros((80, 80, 1), dtype=np.float32)
    prob[30:40, 30:40, 0] = 0.9
    assert decode_mask(prob, info).any()
    assert not decode_mask(prob * 0.4, info).any()


def test_mask_from_boxes_round_trip():
    boxes = boxes_from_mask(mask_from_boxes(decode_like_boxes(), (400, 640)))
    assert len(boxes) == 2


def decode_like_boxes():
    from x500_companion.perception.detector import HazardBox

    return [HazardBox(10, 10, 40, 30, 0.9, "hailo"), HazardBox(300, 200, 50, 50, 0.8, "hailo")]


class _StubContext:
    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False


def _install_stub_hailo(monkeypatch, model_hw=(640, 640), raise_on_device=False):
    """Stand-in for hailo_platform that mimics the HailoRT 4.x call sequence.

    This exercises the adapter's wiring only. It says nothing about the real
    SDK or a real device.
    """
    stub = types.ModuleType("hailo_platform")

    class Info:
        def __init__(self, name, shape):
            self.name, self.shape = name, shape

    class HEF:
        def __init__(self, path):
            self.path = path

        def get_input_vstream_infos(self):
            return [Info("model/input_layer1", (model_hw[0], model_hw[1], 3))]

        def get_output_vstream_infos(self):
            return [Info("model/yolov8_nms_postprocess", (1, 5, 100))]

    class NetworkGroup:
        def create_params(self):
            return object()

        def activate(self, params):
            return _StubContext()

    class VDevice:
        def __init__(self):
            if raise_on_device:
                raise RuntimeError("no Hailo device on PCIe")

        def configure(self, hef, params):
            return [NetworkGroup()]

        def release(self):
            stub.released = True

    class ConfigureParams:
        @staticmethod
        def create_from_hef(hef, interface):
            return object()

    class _Params:
        @staticmethod
        def make(group, format_type=None):
            return object()

    class InferVStreams(_StubContext):
        def __init__(self, group, in_params, out_params):
            pass

        def infer(self, feed):
            (name, tensor), = feed.items()
            stub.last_input = (name, tensor.shape, tensor.dtype)
            det = np.array([[0.4, 0.3, 0.6, 0.5, 0.88]], dtype=np.float32)
            return {"model/yolov8_nms_postprocess": [[det]]}

    stub.HEF = HEF
    stub.VDevice = VDevice
    stub.ConfigureParams = ConfigureParams
    stub.InputVStreamParams = _Params
    stub.OutputVStreamParams = _Params
    stub.InferVStreams = InferVStreams
    stub.HailoStreamInterface = types.SimpleNamespace(PCIe="pcie")
    stub.FormatType = types.SimpleNamespace(UINT8="u8", FLOAT32="f32")
    stub.released = False
    monkeypatch.setitem(sys.modules, "hailo_platform", stub)
    return stub


def test_adapter_inference_path_against_a_stubbed_sdk(monkeypatch):
    stub = _install_stub_hailo(monkeypatch)
    adapter = HailoDetectorAdapter("yolov8s_h8.hef")
    image = np.full((400, 640), 118, dtype=np.uint8)
    result = adapter.detect(image, 80)
    assert stub.last_input == ("model/input_layer1", (1, 640, 640, 3), np.uint8)
    assert result.backend == "hailo" and len(result.hazards) == 1
    box = result.hazards[0]
    assert box.x == pytest.approx(0.3 * 640, abs=1) and box.y == pytest.approx(0.4 * 640 - 120, abs=1)
    assert result.mask[int(box.y + box.h / 2), int(box.x + box.w / 2)] == 255
    assert result.patches and all(result.mask[int(p.cy), int(p.cx)] == 0 for p in result.patches)
    adapter.close()
    assert stub.released


def test_missing_device_falls_back_even_when_the_sdk_is_installed(monkeypatch):
    _install_stub_hailo(monkeypatch, raise_on_device=True)
    with pytest.raises(HailoUnavailable):
        HailoDetectorAdapter("yolov8s_h8.hef")
    detector, note = build_detector("auto", "yolov8s_h8.hef")
    assert isinstance(detector, OpenCVHazardDetector) and "no Hailo device" in note


def test_build_detector_uses_hailo_when_available(monkeypatch):
    _install_stub_hailo(monkeypatch)
    detector, note = build_detector("auto", "yolov8s_h8.hef")
    assert isinstance(detector, HailoDetectorAdapter) and "hailo detector active" in note
    assert detector.name == "hailo"


def test_invalid_output_format_is_rejected():
    with pytest.raises(ValueError):
        HailoDetectorAdapter("model.hef", output_format="keypoints")
    assert hailo_adapter.HailoDetectorAdapter.name == "hailo"


# Nonfinite model output -----------------------------------------------------


@pytest.mark.parametrize("channels", [1, 2])
@pytest.mark.parametrize("value", [math.nan, math.inf])
def test_a_nonfinite_mask_is_an_error_not_clear_ground(channels, value):
    _, info = preprocess_mono(np.zeros((400, 640), dtype=np.uint8), 320, 320, 3)
    tensor = np.zeros((1, 80, 80, channels), dtype=np.float32)
    decode_mask(tensor, info)
    tensor[0, 40, 40, 0] = value
    with pytest.raises(ValueError, match="nonfinite"):
        decode_mask(tensor, info)


@pytest.mark.parametrize("column", range(5))
def test_a_nonfinite_detection_is_an_error(column):
    _, info = preprocess_mono(np.zeros((400, 640), dtype=np.uint8), 640, 640, 3)
    row = np.array([[0.4, 0.4, 0.5, 0.5, 0.8]], dtype=np.float32)
    row[0, column] = math.nan
    with pytest.raises(ValueError, match="nonfinite"):
        decode_nms_by_class([row], info)


def test_a_model_that_returns_nan_stops_a_landing(stack, monkeypatch):
    _install_stub_hailo(monkeypatch)
    adapter = HailoDetectorAdapter("segmentation.hef", output_format="mask")
    blank = np.full((1, 80, 80, 1), math.nan, dtype=np.float32)
    monkeypatch.setattr(adapter._pipeline, "infer", lambda feed: {adapter._output_names[0]: blank}, raising=False)
    stack.airborne(-14.0, 4.0, 6.0)
    orch = stack.orch
    orch.detector = adapter
    assert orch.command("safe_land")["ok"]
    assert stack.run(3.0, dt=0.1, until=lambda: orch.supervisor == "HOLD")
    assert orch.perception_faults >= 3 and not events_of(stack, "SLZ_SELECTED")
