"""Deteksi warna HSV klasik untuk membentuk bounding box objek."""

import cv2
import numpy as np

from usv.core.types import Detection


class HSVColorDetector:
    """Detektor CV berbasis HSV; rentang warna memerlukan kalibrasi lokasi."""

    def __init__(self, config: dict):
        """Muati parameter HSV, kernel morfologi, blur, dan CLAHE dari konfigurasi."""
        self.settings = config["hsv"]
        self.minimum_area = self.settings["minimum_area"]
        # Kernel morfologi dan blur adalah parameter penyesuaian sensor/lokasi.
        kernel_size = self.settings["morphology_kernel"]
        if kernel_size < 1 or kernel_size % 2 == 0:
            raise ValueError("hsv.morphology_kernel must be a positive odd number")
        blur_size = self.settings["blur_kernel"]
        if blur_size < 1 or (blur_size > 1 and blur_size % 2 == 0):
            raise ValueError("hsv.blur_kernel must be 1 or a positive odd number")
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
        clahe = self.settings["clahe"]
        self.clahe = cv2.createCLAHE(clipLimit=clahe["clip_limit"],
                                    tileGridSize=tuple(clahe["tile_grid_size"])) if clahe["enabled"] else None
        self.last_frame_rejected = False

    def _prepare(self, frame: np.ndarray) -> tuple[np.ndarray, int, bool]:
        """Potong ROI, blur, konversi ke HSV, dan deteksi kondisi overexposure."""
        height, width = frame.shape[:2]
        # ROI mengabaikan bagian atas citra sebelum konversi dan mask HSV.
        top = round(height * self.settings["roi_top_ratio"])
        region = frame[top:, :]
        blur = self.settings["blur_kernel"]
        if blur > 1:
            region = cv2.GaussianBlur(region, (blur, blur), 0)
        hsv = cv2.cvtColor(region, cv2.COLOR_BGR2HSV)
        value = hsv[:, :, 2]
        max_mean_v = self.settings.get("max_mean_v", 0)
        max_fraction = self.settings.get("max_bright_fraction", 0)
        # Ambang kecerahan dan rasio piksel menentukan penolakan frame overexposure.
        bright_v = self.settings.get("bright_v", 245)
        overexposed = (
            (max_mean_v > 0 and float(value.mean()) > max_mean_v)
            or (max_fraction > 0 and float((value >= bright_v).mean()) > max_fraction)
        )
        if self.clahe is not None:
            hsv[:, :, 2] = self.clahe.apply(hsv[:, :, 2])
        return hsv, top, overexposed

    def detect(self, frame: np.ndarray) -> list[Detection]:
        """Buat mask per rentang warna, bersihkan morfologi, lalu validasi kontur tiap label."""
        hsv, y_offset, overexposed = self._prepare(frame)
        self.last_frame_rejected = overexposed
        if overexposed:
            return []
        detections: list[Detection] = []
        for label, ranges in self.settings["ranges"].items():
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for value_range in ranges:
                lower = np.asarray(value_range["lower"], dtype=np.uint8)
                upper = np.asarray(value_range["upper"], dtype=np.uint8)
                mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower, upper))
            # OPEN menghapus noise kecil; CLOSE mengisi lubang kecil pada objek.
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                area = cv2.contourArea(contour)
                if (area < self.minimum_area
                        or area / (hsv.shape[0] * hsv.shape[1]) > self.settings["maximum_area_ratio"]):
                    continue
                perimeter = cv2.arcLength(contour, True)
                if perimeter <= 0:
                    continue
                x, y, width, height = cv2.boundingRect(contour)
                if label == "sy":
                    quality = self._square_quality(contour, area, width, height)
                else:
                    quality = self._buoy_quality(area, perimeter, width, height)
                if quality is None:
                    continue
                # Confidence HSV bergerak dari 0.35 hingga 0.99 menurut kualitas bentuk.
                confidence = min(0.99, 0.35 + 0.64 * quality)
                detections.append(Detection(label, confidence, float(x), float(y + y_offset),
                                            float(width), float(height)))
        return detections

    def _buoy_quality(self, area: float, perimeter: float, width: int, height: int) -> float | None:
        """Nilai bentuk buoy dari circularity dan rasio aspek."""
        # Circularity mendekati 1 untuk kontur bulat; rasio aspek memeriksa elongasi.
        circularity = 4 * np.pi * area / (perimeter * perimeter)
        aspect = width / max(height, 1)
        limits = self.settings["buoy"]
        if (circularity < limits["minimum_circularity"]
                or not limits["aspect_min"] <= aspect <= limits["aspect_max"]):
            return None
        return min(1.0, circularity)

    def _square_quality(self, contour, area: float, width: int, height: int) -> float | None:
        """Validasi kandang sy sebagai segi empat padat dengan rasio aspek mendekati satu."""
        perimeter = cv2.arcLength(contour, True)
        polygon = cv2.approxPolyDP(contour, self.settings["square"]["epsilon"] * perimeter, True)
        if len(polygon) != 4:
            return None
        aspect_error = abs(width / max(height, 1) - 1.0)
        hull_area = cv2.contourArea(cv2.convexHull(contour))
        # Solidity dan rasio aspek membedakan segi empat padat dari kontur tidak teratur.
        solidity = area / max(hull_area, 1.0)
        limits = self.settings["square"]
        if aspect_error > limits["maximum_aspect_error"] or solidity < limits["minimum_solidity"]:
            return None
        return max(0.0, min(1.0, solidity * (1.0 - aspect_error)))