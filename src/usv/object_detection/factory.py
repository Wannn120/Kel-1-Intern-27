"""Pabrik pemilihan backend deteksi berdasarkan konfigurasi aplikasi."""

from pathlib import Path
from typing import Any

from usv.core.config import PROJECT_ROOT
from usv.object_detection.color_perception import HSVColorDetector
from usv.object_detection.hybrid import OpenVinoHSVDetector
from usv.object_detection.perception import OpenVinoDetector


def create_detector(
    config: dict[str, Any],
) -> OpenVinoDetector | HSVColorDetector | OpenVinoHSVDetector:
    """Bangun detector HSV, OpenVINO, atau gabungan sesuai nilai backend."""
    # Backend menentukan apakah deteksi memakai warna, model, atau keduanya.
    backend = config["perception"]["backend"]
    if backend == "hsv":
        return HSVColorDetector(config)

    # Jalur model relatif diselesaikan dari akar proyek; jalur absolut tetap dipakai.
    model_path = Path(config["model"]["xml"])
    if not model_path.is_absolute():
        model_path = PROJECT_ROOT / model_path
    # Parameter model di sini mengontrol resolusi, confidence, dan ambang NMS.
    openvino = OpenVinoDetector(
        model_path,
        config["model"]["input_size"],
        config["model"]["confidence"],
        config["model"]["nms_iou"],
    )
    if backend == "openvino":
        return openvino
    # Gabungan memerlukan kedua detektor dan ambang IoU untuk sinkronisasi box.
    if backend == "openvino_hsv":
        hsv = HSVColorDetector(config)
        return OpenVinoHSVDetector(
            openvino,
            hsv,
            config["perception"].get("hsv_refinement_iou", 0.2),
        )
    raise ValueError(f"Unsupported perception backend: {backend}")
