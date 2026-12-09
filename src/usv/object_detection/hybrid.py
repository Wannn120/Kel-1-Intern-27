"""Gabungan proposal OpenVINO dan box warna HSV untuk penyempurnaan geometri."""

import numpy as np

from usv.core.types import Detection
from usv.object_detection.color_perception import HSVColorDetector
from usv.object_detection.perception import OpenVinoDetector


class OpenVinoHSVDetector:
    """Perbaiki ukuran box proposal memakai box HSV yang sama label dan tumpang tindih."""

    def __init__(self, openvino: OpenVinoDetector, hsv: HSVColorDetector,
                 minimum_iou: float = 0.2):
        """Terima dua detector dan ambang IoU minimum untuk penyempurnaan box."""
        if not 0 <= minimum_iou <= 1:
            raise ValueError("perception.hsv_refinement_iou must be between 0 and 1")
        self.openvino = openvino
        self.hsv = hsv
        self.minimum_iou = minimum_iou
        self.last_frame_rejected = False

    @staticmethod
    def _iou(first: Detection, second: Detection) -> float:
        """Hitung rasio area irisan terhadap gabungan dua bounding box."""
        left = max(first.x, second.x)
        top = max(first.y, second.y)
        right = min(first.x + first.width, second.x + second.width)
        bottom = min(first.y + first.height, second.y + second.height)
        intersection = max(0.0, right - left) * max(0.0, bottom - top)
        # IoU adalah rasio irisan terhadap gabungan; 0 berarti tidak bertumpang tindih.
        union = first.area + second.area - intersection
        return intersection / union if union > 0 else 0.0

    def detect(self, frame: np.ndarray) -> list[Detection]:
        """Gabungkan proposal dan box warna secara satu-ke-satu; proposal tetap jadi fallback."""
        proposals = self.openvino.detect(frame)
        color_boxes = self.hsv.detect(frame)
        self.last_frame_rejected = False
        # Izinkan satu box HSV dipakai hanya sekali dalam frame ini.
        unused = set(range(len(color_boxes)))
        refined = []

        for proposal in proposals:
            candidates = [
                (self._iou(proposal, color_boxes[index]), index)
                for index in unused
                if proposal.label == color_boxes[index].label
            ]
            if not candidates:
                refined.append(proposal)
                continue
            overlap, index = max(candidates)
            if overlap < self.minimum_iou:
                refined.append(proposal)
                continue

            color_box = color_boxes[index]
            unused.remove(index)
            # Geometri akhir mengambil rata-rata proposal OpenVINO dan box HSV.
            refined.append(Detection(
                proposal.label,
                proposal.confidence,
                (proposal.x + color_box.x) / 2,
                (proposal.y + color_box.y) / 2,
                (proposal.width + color_box.width) / 2,
                (proposal.height + color_box.height) / 2,
            ))

        return refined
