from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from usv.object_detection import perception
from usv.object_detection.perception import OpenVinoDetector


class FakeTensor:
    def __init__(self, value):
        self.value = np.asarray(value)

    def cpu(self):
        return self

    def numpy(self):
        return self.value


class FakeBoxes:
    def __init__(self, coordinates, scores, class_ids):
        self.xyxy = FakeTensor(coordinates)
        self.conf = FakeTensor(scores)
        self.cls = FakeTensor(class_ids)

    def __len__(self):
        return len(self.xyxy.value)


class FakeYolo:
    def __init__(self, result):
        self.result = result
        self.model_path = None
        self.predict_arguments = None

    def predict(self, **kwargs):
        self.predict_arguments = kwargs
        return [self.result]


@pytest.fixture
def model_files(tmp_path):
    xml = tmp_path / "best.xml"
    xml.touch()
    xml.with_suffix(".bin").touch()
    return xml


def test_detector_uses_ultralytics_openvino_wrapper_and_maps_expected_classes(
        model_files, monkeypatch):
    fake_model = FakeYolo(SimpleNamespace(boxes=FakeBoxes(
        coordinates=[[-4, 20, 45, 70], [50, 60, 90, 100]],
        scores=[0.81, 0.62],
        class_ids=[1, 3],
    )))

    def load_model(path, task):
        fake_model.model_path = path
        assert task == "detect"
        return fake_model

    monkeypatch.setattr(perception, "YOLO", load_model)
    detector = OpenVinoDetector(model_files, input_size=512,
                                confidence=0.10, nms_iou=0.70)
    frame = np.zeros((120, 160, 3), dtype=np.uint8)
    original = frame.copy()

    detections = detector.detect(frame)

    assert fake_model.model_path == str(Path(model_files).parent)
    assert fake_model.predict_arguments == {
        "source": frame,
        "imgsz": 512,
        "conf": 0.10,
        "iou": 0.70,
        "device": "cpu",
        "verbose": False,
    }
    assert [(item.label, item.confidence, item.x, item.y, item.width, item.height)
            for item in detections] == [
                ("bg", 0.81, 0.0, 20.0, 45.0, 50.0),
                ("br", 0.62, 50.0, 60.0, 40.0, 40.0),
            ]
    np.testing.assert_array_equal(frame, original)


def test_detector_returns_no_objects_when_ultralytics_has_no_boxes(
        model_files, monkeypatch):
    fake_model = FakeYolo(SimpleNamespace(boxes=None))
    monkeypatch.setattr(perception, "YOLO", lambda _path, task: fake_model)
    detector = OpenVinoDetector(model_files)

    assert detector.detect(np.zeros((120, 160, 3), dtype=np.uint8)) == []


def test_detector_requires_matching_openvino_weights(tmp_path, monkeypatch):
    model_xml = tmp_path / "best.xml"
    model_xml.touch()
    monkeypatch.setattr(perception, "YOLO", lambda *_args, **_kwargs: pytest.fail(
        "model should not be loaded without its matching BIN weights"
    ))

    with pytest.raises(FileNotFoundError, match="OpenVINO IR weights"):
        OpenVinoDetector(model_xml)


def test_detector_rejects_unknown_model_class_id(model_files, monkeypatch):
    fake_model = FakeYolo(SimpleNamespace(boxes=FakeBoxes(
        coordinates=[[0, 0, 20, 20]], scores=[0.9], class_ids=[5],
    )))
    monkeypatch.setattr(perception, "YOLO", lambda _path, task: fake_model)
    detector = OpenVinoDetector(model_files)

    with pytest.raises(ValueError, match="Unexpected model class id: 5"):
        detector.detect(np.zeros((120, 160, 3), dtype=np.uint8))
