"""Pelacakan objek per label dengan Kalman filter konstanta-kecepatan."""

import math

import cv2
import numpy as np

from usv.core.types import Detection


class _Track:
    """Satu track Kalman untuk sebuah objek yang terlihat pada satu label."""

    def __init__(self, detection: Detection):
        """Inisialisasi filter dan jumlah frame yang hilang dari deteksi awal."""
        self.kalman = ObjectTracker._create_filter(detection)
        self.missing = 0
        self.confidence = detection.confidence


class ObjectTracker:
    """Kelola track independen untuk setiap label dan objek yang terdeteksi."""



    def __init__(self, max_missing_frames: int = 5, max_tracks_per_label: int = 6):
        """Atur toleransi kehilangan objek dan batas jumlah track per label."""
        self.max_missing_frames = max(1, int(max_missing_frames))
        self.max_tracks_per_label = max(1, int(max_tracks_per_label))
        self.tracks: dict[str, list[_Track]] = {}
        self.labels = ("be", "bg", "bk", "br", "sy")

    @staticmethod
    def _create_filter(detection: Detection) -> cv2.KalmanFilter:
        """Buat filter 8-state (x, y, lebar, tinggi, kecepatan) dan 4 pengukuran."""
        kalman = cv2.KalmanFilter(8, 4)
        # Matriks transisi memprediksi posisi/ukuran lama ditambah kecepatan.
        kalman.transitionMatrix = np.array([
            [1, 0, 0, 0, 1, 0, 0, 0], [0, 1, 0, 0, 0, 1, 0, 0],
            [0, 0, 1, 0, 0, 0, 1, 0], [0, 0, 0, 1, 0, 0, 0, 1],
            [0, 0, 0, 0, 1, 0, 0, 0], [0, 0, 0, 0, 0, 1, 0, 0],
            [0, 0, 0, 0, 0, 0, 1, 0], [0, 0, 0, 0, 0, 0, 0, 1],
        ], dtype=np.float32)
        kalman.measurementMatrix = np.zeros((4, 8), dtype=np.float32)
        kalman.measurementMatrix[:4, :4] = np.eye(4, dtype=np.float32)
        # Proses noise 0.03 dan noise pengukuran 2.0 mengontrol respons filter.
        kalman.processNoiseCov = np.eye(8, dtype=np.float32) * 0.03
        kalman.measurementNoiseCov = np.eye(4, dtype=np.float32) * 2.0
        kalman.errorCovPost = np.eye(8, dtype=np.float32)
        kalman.statePost = np.array([
            [detection.x + detection.width / 2], [detection.y + detection.height / 2],
            [detection.width], [detection.height], [0], [0], [0], [0],
        ], dtype=np.float32)
        return kalman

    @staticmethod
    def _detection_from_state(label: str, confidence: float, state: np.ndarray,
                              tracked: bool) -> Detection:
        # Konversi state pusat + ukuran ke format kiri-atas milik Detection.
        width, height = max(1.0, float(state[2])), max(1.0, float(state[3]))
        return Detection(label, confidence, float(state[0] - width / 2),
                         float(state[1] - height / 2), width, height, tracked=tracked)

    @staticmethod
    def _match_gate(predicted: np.ndarray, observation: Detection) -> float | None:
        """Hitung biaya pencocokan jika pengamatan dekat prediksi track."""
        center_x, center_y = float(predicted[0]), float(predicted[1])
        distance = math.hypot(observation.center_x - center_x,
                              observation.y + observation.height / 2 - center_y)
        # Gerbang 50 px atau 1.2× ukuran objek membatasi pasangan yang mungkin.
        limit = max(50.0, 1.2 * max(float(predicted[2]), float(predicted[3]),
                                    observation.width, observation.height))
        return distance if distance <= limit else None

    def update(self, detections: list[Detection]) -> list[Detection]:
        """Prediksi, cocokkan, perbarui, lalu buat track baru untuk deteksi frame ini."""
        output: list[Detection] = []
        for label in self.labels:
            observations = [item for item in detections if item.label == label]
            tracks = self.tracks.setdefault(label, [])
            predicted = [track.kalman.predict().reshape(-1) for track in tracks]

            # Pasangan kandidat diurutkan berdasarkan jarak agar pencocokan paling dekat diproses dahulu.
            pairs: list[tuple[float, int, int]] = []
            for track_index, state in enumerate(predicted):
                for observation_index, observation in enumerate(observations):
                    cost = self._match_gate(state, observation)
                    if cost is not None:
                        pairs.append((cost, track_index, observation_index))
            pairs.sort(key=lambda item: item[0])

            matched_tracks: set[int] = set()
            matched_observations: set[int] = set()
            for _cost, track_index, observation_index in pairs:
                if track_index in matched_tracks or observation_index in matched_observations:
                    continue
                matched_tracks.add(track_index)
                matched_observations.add(observation_index)
                track = tracks[track_index]
                observation = observations[observation_index]
                measurement = np.array([
                    [observation.x + observation.width / 2],
                    [observation.y + observation.height / 2],
                    [observation.width], [observation.height],
                ], dtype=np.float32)
                state = track.kalman.correct(measurement).reshape(-1)
                track.missing = 0
                track.confidence = observation.confidence
                output.append(self._detection_from_state(label, observation.confidence,
                                                         state, tracked=False))

            # Track tanpa kecocokan dipertahankan sebagai prediksi sampai batas kehilangan.
            for track_index, track in enumerate(tracks):
                if track_index in matched_tracks:
                    continue
                track.missing += 1
                if track.missing > self.max_missing_frames:
                    continue
                # Keyakinan turun bertahap selama frame tanpa pengamatan yang cocok.
                score = track.confidence * (1 - track.missing / (self.max_missing_frames + 1))
                output.append(self._detection_from_state(label, score, predicted[track_index],
                                                         tracked=True))
            self.tracks[label] = [
                track for index, track in enumerate(tracks)
                if index in matched_tracks or track.missing <= self.max_missing_frames
            ]

            # Pengamatan yang belum dipakai memulai track baru sampai kapasitas label.
            for observation_index, observation in enumerate(observations):
                if observation_index in matched_observations:
                    continue
                if len(self.tracks[label]) >= self.max_tracks_per_label:
                    continue
                self.tracks[label].append(_Track(observation))
                output.append(observation)
        return output
