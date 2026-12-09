"""Deteksi objek kapal menggunakan model deteksi OpenVINO melalui Ultralytics.

Ambang input dan deteksi diberikan saat membuat detector; aplikasi utama
mengambil nilainya dari konfigurasi agar penyesuaian tidak tersebar di source.
"""

from pathlib import Path

import numpy as np
from ultralytics import YOLO

from usv.core.types import Detection


# Urutan label harus sama dengan urutan class id pada model yang dilatih.
CLASS_NAMES = ("be", "bg", "bk", "br", "sy")


class OpenVinoDetector:
    """Muat model OpenVINO dan ubah hasilnya menjadi objek ``Detection``."""

    def __init__(self, model_path: str | Path, input_size: int = 512,
                 confidence: float = 0.35, nms_iou: float = 0.45):
        """Siapkan model dan parameter inferensi.

        ``model_path`` menunjuk file XML OpenVINO; file bobot BIN harus
        memiliki nama dasar yang sama. ``input_size``, ``confidence``, dan
        ``nms_iou`` mengatur ukuran input, ambang keyakinan, dan penekanan
        bounding box yang tumpang tindih.
        """
        model_path = Path(model_path)
        if not model_path.is_file():
            raise FileNotFoundError(f"OpenVINO IR XML not found: {model_path}")
        # OpenVINO IR memerlukan file XML dan bobot BIN yang berpasangan.
        # BIN harus tetap satu nama dasar dengan XML agar OpenVINO memuat bobot dengan benar.
        model_bin = model_path.with_suffix(".bin")
        if not model_bin.is_file():
            raise FileNotFoundError(f"OpenVINO IR weights not found: {model_bin}")
        self.input_size = input_size
        self.confidence = confidence
        self.nms_iou = nms_iou
        # Berikan folder model ke Ultralytics agar pasangan XML/BIN dimuat bersama.
        self.model = YOLO(str(model_path.parent), task="detect")

    def detect(self, frame: np.ndarray) -> list[Detection]:
        """Deteksi objek pada satu frame dan kembalikan box dalam koordinat frame.

        Box di luar batas gambar dipotong; hasil yang ukurannya nol atau negatif
        dibuang agar downstream hanya menerima deteksi yang valid.
        """
        # Model berjalan di CPU; verbose dimatikan agar output terminal tidak berulang.
        result = self.model.predict(
            source=frame,
            imgsz=self.input_size,
            # Confidence dan NMS dapat disesuaikan untuk keseimbangan jumlah/akurasi deteksi.
            conf=self.confidence,
            iou=self.nms_iou,
            device="cpu",
            verbose=False,
        )[0]
        boxes = result.boxes
        # Tidak ada box berarti frame valid tanpa objek yang terdeteksi.
        if boxes is None or len(boxes) == 0:
            return []

        # Pindahkan tensor hasil inferensi ke NumPy agar mudah diproses Python.
        coordinates = boxes.xyxy.cpu().numpy()
        scores = boxes.conf.cpu().numpy()
        class_ids = boxes.cls.cpu().numpy().astype(int)
        detections = []
        # strict=True memastikan setiap box memiliki skor dan class id pasangannya.
        for (left, top, right, bottom), score, class_id in zip(
                coordinates, scores, class_ids, strict=True):
            # Class id di luar daftar label menandakan model dan konfigurasi tidak cocok.
            # Pemetaan class_id ke CLASS_NAMES harus sesuai dengan urutan pelatihan model.
            if not 0 <= class_id < len(CLASS_NAMES):
                raise ValueError(f"Unexpected model class id: {class_id}")
            # Batasi koordinat ke dalam gambar sebelum menghitung posisi dan ukuran box.
            x1, y1 = max(0.0, float(left)), max(0.0, float(top))
            x2 = min(float(frame.shape[1]), float(right))
            y2 = min(float(frame.shape[0]), float(bottom))
            if x2 <= x1 or y2 <= y1:
                continue
            # Simpan box sebagai posisi kiri-atas dan lebar-tinggi, sesuai tipe Detection.
            detections.append(Detection(
                CLASS_NAMES[class_id],
                float(score),
                x1,
                y1,
                x2 - x1,
                y2 - y1,
            ))
        return detections
