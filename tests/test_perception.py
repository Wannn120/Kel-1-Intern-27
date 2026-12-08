import numpy as np

from usv.perception import OpenVinoDetector


class FakeCompiledModel:
    def __init__(self, output):
        self.output = output
        self.input_tensor = None

    def __call__(self, inputs):
        self.input_tensor = inputs[0]
        return {1: self.output}


def _detector_for_box(confidence=0.9):
    source_width, source_height = 1228, 720
    input_size = 512
    scale = input_size / source_width
    resized_height = round(source_height * scale)
    pad_top = (input_size - resized_height) // 2
    source_box = (300, 200, 100, 80)
    x, y, width, height = source_box

    output = np.zeros((1, 9, 5376), dtype=np.float32)
    output[0, :4, 0] = (
        (x + width / 2) * scale,
        (y + height / 2) * scale + pad_top,
        width * scale,
        height * scale,
    )
    output[0, 5, 0] = confidence

    detector = object.__new__(OpenVinoDetector)
    detector.input_size = input_size
    detector.confidence = 0.75
    detector.nms_iou = 0.40
    detector.input_port = 0
    detector.output_port = 1
    detector.compiled = FakeCompiledModel(output)
    return detector, source_box


def test_openvino_preprocessing_preserves_colors_and_letterbox_coordinates():
    detector, expected_box = _detector_for_box()
    frame = np.full((720, 1228, 3), (10, 20, 30), dtype=np.uint8)
    original = frame.copy()

    detections = detector.detect(frame)

    tensor = detector.compiled.input_tensor
    assert tensor.shape == (1, 3, 512, 512)
    np.testing.assert_allclose(tensor[0, :, 256, 256], np.array([30, 20, 10]) / 255)
    np.testing.assert_allclose(tensor[0, :, 0, 0], np.full(3, 114 / 255))
    np.testing.assert_array_equal(frame, original)
    assert len(detections) == 1
    detection = detections[0]
    assert detection.label == "bg"
    np.testing.assert_allclose(
        (detection.x, detection.y, detection.width, detection.height),
        expected_box,
        atol=2,
    )


def test_openvino_confidence_threshold_filters_lower_scores():
    detector, _ = _detector_for_box(confidence=0.74)

    detections = detector.detect(np.zeros((720, 1228, 3), dtype=np.uint8))

    assert detections == []
