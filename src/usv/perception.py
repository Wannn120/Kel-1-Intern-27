from pathlib import Path

import cv2
import numpy as np
from openvino import Core

from usv.types import Detection


CLASS_NAMES = ("be", "bg", "bk", "br", "sy")


class OpenVinoDetector:
    def __init__(self, model_path: str | Path, input_size: int = 512,
                 confidence: float = 0.35, nms_iou: float = 0.45):
        model_path = Path(model_path)
        if not model_path.is_file():
            raise FileNotFoundError(f"OpenVINO IR XML not found: {model_path}")
        self.input_size = input_size
        self.confidence = confidence
        self.nms_iou = nms_iou
        core = Core()
        model = core.read_model(model_path)
        self.compiled = core.compile_model(model, "CPU")
        self.input_port = self.compiled.input(0)
        self.output_port = self.compiled.output(0)

    def detect(self, frame: np.ndarray) -> list[Detection]:
        source_height, source_width = frame.shape[:2]
        scale = min(self.input_size / source_width, self.input_size / source_height)
        resized_width = max(1, round(source_width * scale))
        resized_height = max(1, round(source_height * scale))
        resized = cv2.resize(frame, (resized_width, resized_height))
        pad_left = (self.input_size - resized_width) // 2
        pad_top = (self.input_size - resized_height) // 2
        letterboxed = np.full(
            (self.input_size, self.input_size, 3), 114, dtype=np.uint8
        )
        letterboxed[
            pad_top:pad_top + resized_height,
            pad_left:pad_left + resized_width,
        ] = resized
        rgb = cv2.cvtColor(letterboxed, cv2.COLOR_BGR2RGB)
        tensor = np.transpose(rgb, (2, 0, 1))[None].astype(np.float32) / 255.0
        raw = np.asarray(self.compiled({self.input_port: tensor})[self.output_port])
        predictions = raw.squeeze()
        if predictions.ndim != 2:
            raise ValueError(f"Unexpected model output shape: {raw.shape}")
        if predictions.shape[0] < predictions.shape[1]:
            predictions = predictions.T
        if predictions.shape[1] != 4 + len(CLASS_NAMES):
            raise ValueError(f"Expected 9 values per candidate, got {predictions.shape}")
        boxes, scores, classes = [], [], []
        for row in predictions:
            class_scores = row[4:]
            if np.nanmax(class_scores) > 1.0 or np.nanmin(class_scores) < 0.0:
                class_scores = 1.0 / (1.0 + np.exp(-np.clip(class_scores, -40, 40)))
            class_id = int(np.argmax(class_scores))
            score = float(class_scores[class_id])
            if score < self.confidence:
                continue
            center_x, center_y, box_width, box_height = map(float, row[:4])
            left = max(0.0, min(source_width,
                                (center_x - box_width / 2 - pad_left) / scale))
            top = max(0.0, min(source_height,
                               (center_y - box_height / 2 - pad_top) / scale))
            right = max(0.0, min(source_width,
                                 (center_x + box_width / 2 - pad_left) / scale))
            bottom = max(0.0, min(source_height,
                                  (center_y + box_height / 2 - pad_top) / scale))
            x1, y1 = int(np.floor(left)), int(np.floor(top))
            x2, y2 = int(np.ceil(right)), int(np.ceil(bottom))
            if x2 <= x1 or y2 <= y1:
                continue
            boxes.append([x1, y1, x2 - x1, y2 - y1])
            scores.append(score)
            classes.append(class_id)

        detections = []
        for class_id in set(classes):
            indices = [i for i, value in enumerate(classes) if value == class_id]
            kept = cv2.dnn.NMSBoxes([boxes[i] for i in indices], [scores[i] for i in indices],
                                    self.confidence, self.nms_iou)
            for local_index in np.asarray(kept).reshape(-1) if len(kept) else []:
                index = indices[int(local_index)]
                x, y, width, height = boxes[index]
                detections.append(Detection(CLASS_NAMES[class_id], scores[index], x, y, width, height))
        return detections
