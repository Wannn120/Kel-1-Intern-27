import numpy as np

from usv.core.types import Detection
from usv.object_detection.hybrid import OpenVinoHSVDetector


class FakeDetector:
    def __init__(self, detections, last_frame_rejected=False):
        self.detections = detections
        self.last_frame_rejected = last_frame_rejected

    def detect(self, _frame):
        return self.detections


def test_hybrid_refines_matching_openvino_boxes_and_keeps_model_confidence():
    model_box = Detection("br", 0.81, 10, 10, 40, 40)
    color_box = Detection("br", 0.72, 12, 12, 36, 36)
    detector = OpenVinoHSVDetector(
        FakeDetector([model_box]),
        FakeDetector([color_box], last_frame_rejected=True),
        minimum_iou=0.5,
    )

    detections = detector.detect(np.zeros((80, 80, 3), dtype=np.uint8))

    assert detections == [Detection("br", 0.81, 11, 11, 38, 38)]
    assert detector.last_frame_rejected is False


def test_hybrid_keeps_unmatched_openvino_detections_and_ignores_hsv_only_boxes():
    model_box = Detection("bg", 0.9, 10, 10, 20, 20)
    other_color = Detection("br", 0.8, 10, 10, 20, 20)
    detector = OpenVinoHSVDetector(
        FakeDetector([model_box]),
        FakeDetector([other_color]),
        minimum_iou=0.2,
    )

    assert detector.detect(np.zeros((80, 80, 3), dtype=np.uint8)) == [model_box]


def test_hybrid_rejects_invalid_refinement_threshold():
    try:
        OpenVinoHSVDetector(FakeDetector([]), FakeDetector([]), minimum_iou=1.1)
    except ValueError as error:
        assert "between 0 and 1" in str(error)
    else:
        raise AssertionError("Expected invalid IoU threshold to fail")
