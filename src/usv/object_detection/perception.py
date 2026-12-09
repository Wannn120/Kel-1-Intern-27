from pathlib import Path

import numpy as np
from ultralytics import YOLO

from usv.core.types import Detection


CLASS_NAMES = ("be", "bg", "bk", "br", "sy")


class OpenVinoDetector:
    def __init__(self, model_path: str | Path, input_size: int = 512,
                 confidence: float = 0.35, nms_iou: float = 0.45):
        model_path = Path(model_path)
        if not model_path.is_file():
            raise FileNotFoundError(f"OpenVINO IR XML not found: {model_path}")
        model_bin = model_path.with_suffix(".bin")
        if not model_bin.is_file():
            raise FileNotFoundError(f"OpenVINO IR weights not found: {model_bin}")
        self.input_size = input_size
        self.confidence = confidence
        self.nms_iou = nms_iou
        self.model = YOLO(str(model_path.parent), task="detect")

    def detect(self, frame: np.ndarray) -> list[Detection]:
        result = self.model.predict(
            source=frame,
            imgsz=self.input_size,
            conf=self.confidence,
            iou=self.nms_iou,
            device="cpu",
            verbose=False,
        )[0]
        boxes = result.boxes
        if boxes is None or len(boxes) == 0:
            return []

        coordinates = boxes.xyxy.cpu().numpy()
        scores = boxes.conf.cpu().numpy()
        class_ids = boxes.cls.cpu().numpy().astype(int)
        detections = []
        for (left, top, right, bottom), score, class_id in zip(
                coordinates, scores, class_ids, strict=True):
            if not 0 <= class_id < len(CLASS_NAMES):
                raise ValueError(f"Unexpected model class id: {class_id}")
            x1, y1 = max(0.0, float(left)), max(0.0, float(top))
            x2 = min(float(frame.shape[1]), float(right))
            y2 = min(float(frame.shape[0]), float(bottom))
            if x2 <= x1 or y2 <= y1:
                continue
            detections.append(Detection(
                CLASS_NAMES[class_id],
                float(score),
                x1,
                y1,
                x2 - x1,
                y2 - y1,
            ))
        return detections
