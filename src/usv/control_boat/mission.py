"""FSM misi kapal: gate, buoy hitam, pencarian finish, pendekatan, dan stop."""

from pathlib import Path
import time

import cv2
import numpy as np

from usv.object_detection.distance import detection_distance_m
from usv.core.types import Detection, MissionDecision, MissionState, MissionTransition


class MissionController:
    """Simpan state misi dan hasilkan satu keputusan kontrol per frame."""

    def __init__(self, config: dict):
        """Inisialisasi FSM beserta state konfirmasi dan riwayat transisi."""
        self.config = config["mission"]
        self.reference_width = config.get("control", {}).get("frame_width", 511)
        self.camera = config.get("camera", {})
        self.safety = config["safety"]
        self.state = MissionState.PREFLIGHT
        self.started_at = self.state_started_at = time.monotonic()
        self.preflight_ok = False
        self.preflight_reason = ""
        self.gates_passed = 0
        self.active_gate_pair: tuple[Detection, Detection] | None = None
        self.last_gate_target_x: float | None = None
        self.gate_was_near = False
        self.gate_near_confirmations = 0
        self.gate_missing_frames = 0
        self.last_gate_at = 0.0
        self.suspicious_gate_count = 0
        self.blue_confirmations = 0
        self.blue_was_large = False
        self.blue_missing_frames = 0
        self.last_blue_target_x: float | None = None
        self.last_blue_distance_m: float | None = None
        self.photo_taken = False
        self.photo_burst: list[tuple[float, np.ndarray, Detection, list[Detection]]] = []
        self.black_heading: float | None = None
        self.last_black_pass_target_x: float | None = None
        self.black_near_confirmations = 0
        self.black_exit_confirmations = 0
        self.black_pass_confirmed = False
        self.arc_start_heading: float | None = None
        self.arc_target_heading: float | None = None
        self.arc_turn_completed = False
        self.transitions: list[MissionTransition] = []

    def start(self, now: float | None = None) -> None:
        """Reset misi ke PREFLIGHT agar instance dapat memulai run baru."""
        self.started_at = self.state_started_at = time.monotonic() if now is None else now
        self.state = MissionState.PREFLIGHT
        self.preflight_ok = False
        self.preflight_reason = ""
        self.transitions.clear()
        self.gates_passed = 0
        self.active_gate_pair = None
        self.last_gate_target_x = None
        self.gate_was_near = False
        self.gate_near_confirmations = 0
        self.gate_missing_frames = 0
        self.last_gate_at = 0.0
        self.suspicious_gate_count = 0
        self.blue_confirmations = 0
        self.blue_was_large = False
        self.blue_missing_frames = 0
        self.last_blue_target_x = None
        self.last_blue_distance_m = None
        self.photo_taken = False
        self.photo_burst.clear()
        self.black_heading = None
        self.last_black_pass_target_x = None
        self.black_near_confirmations = 0
        self.black_exit_confirmations = 0
        self.black_pass_confirmed = False
        self.arc_start_heading = None
        self.arc_target_heading = None
        self.arc_turn_completed = False

    def _transition(self, state: MissionState, now: float, reason: str = "") -> None:
        """Catat perubahan state beserta alasan untuk log/transisi misi."""
        if state != self.state:
            self.transitions.append(MissionTransition(now, self.state, state, reason))
        self.state = state
        self.state_started_at = now

    @staticmethod
    def _largest(detections: list[Detection], label: str) -> Detection | None:
        return max((item for item in detections if item.label == label),
                   key=lambda item: item.area, default=None)

    @staticmethod
    def _gate_pairs(detections: list[Detection]) -> list[tuple[Detection, Detection]]:
        """Rank ordered green/red pairs by apparent nearness and coherence.

        Combined box area and the lowest bottom edge favor nearer gates. A
        size/height-consistency factor rejects many cross-gate combinations.
        """
        greens = [item for item in detections if item.label == "bg"]
        reds = [item for item in detections if item.label == "br"]
        candidates: list[tuple[tuple[float, float], tuple[Detection, Detection]]] = []
        for green in greens:
            for red in reds:
                # Gate valid harus menempatkan buoy hijau di kiri buoy merah.
                if green.center_x >= red.center_x:
                    continue
                # Skor memihak pasangan besar/dekat dengan ukuran serupa dan
                # dasar box sejajar; ini mengurangi pasangan silang antar-gate.
                max_height = max(green.height, red.height, 1.0)
                size_similarity = min(green.height, red.height) / max_height
                bottom_delta = abs((green.y + green.height) - (red.y + red.height))
                vertical_score = max(0.0, 1.0 - bottom_delta / max_height)
                score = (green.area + red.area) * size_similarity * vertical_score
                key = (score, max(green.y + green.height, red.y + red.height))
                candidates.append((key, (green, red)))
        candidates.sort(key=lambda candidate: candidate[0], reverse=True)
        return [pair for _, pair in candidates]

    @staticmethod
    def _gate_pair(detections: list[Detection]) -> tuple[Detection, Detection] | None:
        pairs = MissionController._gate_pairs(detections)
        return pairs[0] if pairs else None

    def _gate_target_x(self, green: Detection | None, red: Detection | None,
                       width: int, gate_index: int = 0) -> float | None:
        """Pilih titik lintasan gate dengan offset kecil kanan-kiri bergantian."""
        center = width / 2
        # Sisakan margin 4% lebar gambar di tiap sisi agar target tidak menempel buoy.
        clearance = width * 0.04
        route_offset = width * float(self.config.get("gate_route_offset_fraction", 0.08))
        if gate_index % 2:
            route_offset = -route_offset
        if green is not None and red is not None:
            opening_left = green.x + green.width
            opening_right = red.x
            if opening_left + clearance <= center <= opening_right - clearance:
                target = center
            else:
                target = (green.center_x + red.center_x) / 2
            safe_left, safe_right = opening_left + clearance, opening_right - clearance
            if safe_left <= safe_right:
                return float(np.clip(target + route_offset, safe_left, safe_right))
            return target
        marker = green or red
        if marker is None:
            return None
        target_key = "gate_single_green_x" if green is not None else "gate_single_red_x"
        desired_marker_x = float(self.config.get(
            target_key, 236.0 if green is not None else 276.0,
        )) * width / self.reference_width
        # Ubah target posisi marker dari dokumen misi menjadi target jalur:
        # saat marker sudah di posisi yang diinginkan, target kemudi tepat di tengah.
        target = center + marker.center_x - desired_marker_x + route_offset
        return float(np.clip(target, 0, width - 1))

    @staticmethod
    def _same_gate_pair(first: tuple[Detection, Detection],
                        second: tuple[Detection, Detection], frame_width: int) -> bool:
        """Associate successive observations with the same physical gate."""
        for previous, current in zip(first, second, strict=True):
            # Batas gerak mengikuti ukuran box: objek dekat boleh berpindah lebih
            # jauh antar-frame dibanding objek kecil/jauh.
            max_height = max(previous.height, current.height, 1.0)
            max_distance = max(frame_width * 0.025, max_height * 1.25)
            center_distance = float(np.hypot(
                previous.center_x - current.center_x,
                previous.y + previous.height / 2 - current.y - current.height / 2,
            ))
            size_similarity = min(previous.height, current.height) / max_height
            if center_distance > max_distance or size_similarity < 0.35:
                return False
        return True

    def _square_sharpness(self, frame: np.ndarray, square: Detection) -> float | None:
        """Ukur ketajaman crop square dan tolak box yang tidak valid/terpotong."""
        height, width = frame.shape[:2]
        margin = self.config["square_margin_px"]
        inside = (square.x >= margin and square.y >= margin
                  and square.x + square.width <= width - margin
                  and square.y + square.height <= height - margin)
        aspect_error = abs(square.width / max(square.height, 1) - 1.0)
        # Luas relatif dan rasio sisi menyaring crop yang terlalu kecil atau bukan persegi.
        area_ratio = square.area / (width * height)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        crop = gray[int(square.y):int(square.y + square.height),
                int(square.x):int(square.x + square.width)]
        # Varians Laplacian yang lebih tinggi menandakan detail/tepi crop lebih tajam.
        sharpness = cv2.Laplacian(crop, cv2.CV_64F).var() if crop.size else 0.0
        valid = (inside and aspect_error <= self.config["square_max_aspect_error"]
                 and area_ratio >= self.config["square_min_area_ratio"])
        return float(sharpness) if valid else None

    def _draw_photo_overlay(self, frame: np.ndarray, square: Detection,
                            detections: list[Detection] | None) -> None:
        for item in detections or [square]:
            left, top = int(item.x), int(item.y)
            right = left + int(item.width)
            bottom = top + int(item.height)
            cv2.rectangle(frame, (left, top), (right, bottom), (50, 220, 70), 2)
            cv2.putText(frame, f"{item.label} {item.confidence:.2f}", (left, max(18, top - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (50, 220, 70), 2)
        cv2.putText(frame, time.strftime("%Y-%m-%d %H:%M:%S"), (10, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 220, 255), 2)

    def _capture_square_burst(self, frame: np.ndarray, square: Detection,
                              detections: list[Detection] | None = None) -> bool:
        """Ambil beberapa frame square dan simpan yang paling tajam jika lolos ambang."""
        sharpness = self._square_sharpness(frame, square)
        if sharpness is None:
            self.photo_burst.clear()
            return False
        self.photo_burst.append((sharpness, frame.copy(), square, list(detections or [])))
        required = self.config["photo_burst_frames"]
        if len(self.photo_burst) < required:
            return False
        best = max(self.photo_burst, key=lambda item: item[0])
        if best[0] < self.config["square_min_sharpness"]:
            self.photo_burst.clear()
            return False
        best_frame = best[1]
        directory = Path(self.config["photo_directory"])
        directory.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("photo_sy_%Y%m%d_%H%M%S")
        saved = bool(cv2.imwrite(str(directory / f"{stamp}.jpg"), best_frame))
        if saved and self.config.get("photo_overlay", True):
            overlay = best_frame.copy()
            self._draw_photo_overlay(overlay, best[2], best[3] or [best[2]])
            cv2.imwrite(str(directory / f"{stamp}_overlay.jpg"), overlay)
        self.photo_taken = saved
        self.photo_burst.clear()
        return saved

    def _maybe_capture_square(self, frame: np.ndarray, square: Detection | None,
                              detections: list[Detection]) -> bool:
        if self.photo_taken:
            return False
        if square is not None and not square.tracked:
            return self._capture_square_burst(frame, square, detections)
        self.photo_burst.clear()
        return False

    def _confirm_blue(self, blue: Detection | None) -> None:
        self.blue_confirmations = self.blue_confirmations + 1 if blue and not blue.tracked else 0

    def mark_preflight(self, ok: bool, reason: str = "") -> None:
        """Tandai hasil pemeriksaan pra-terbang (dipanggil oleh main.py)."""
        self.preflight_ok = ok
        self.preflight_reason = reason
        if not ok:
            self._transition(MissionState.ABORT, time.monotonic(),
                             f"preflight gagal: {reason}")

    def _distance_to(self, detection: Detection | None, frame: np.ndarray) -> float | None:
        return detection_distance_m(detection, frame.shape[1], self.camera, self.config)

    def _metric_near(self, distance: float | None, key: str) -> bool:
        """True when an optional metric threshold is enabled and reached."""
        if not self.config.get("use_metric_distance", False) or distance is None:
            return False
        threshold = self.config.get(key, 0.0)
        return threshold > 0 and distance <= threshold

    def _left_waypoint(self, frame_width: int) -> float:
        center = frame_width / 2
        bias = self.config.get("black_arc_steer_bias", -0.60)
        # Bias negatif menggeser target ke kiri; clip memastikan titik tetap di frame.
        return float(np.clip(center + bias * center, 0, frame_width - 1))

    def _black_pass_target(self, black: Detection | None, frame_width: int) -> float | None:
        if black is None:
            return self.last_black_pass_target_x
        image_center = frame_width / 2
        # Skala target kalibrasi dari frame 511 px ke lebar frame aktual.
        desired_black_x = self.config["black_buoy_target_x"] * frame_width / self.reference_width
        # Geser titik kapal sebesar selisih posisi buoy dari target yang diinginkan.
        target = float(np.clip(
            image_center + black.center_x - desired_black_x, 0, frame_width - 1,
        ))
        self.last_black_pass_target_x = target
        return target

    def _set_arc_heading(self, heading_deg: float | None) -> None:
        self.arc_start_heading = heading_deg
        self.arc_turn_completed = heading_deg is None
        if heading_deg is None:
            self.arc_target_heading = None
            return
        turn_degrees = self.config.get("arc_search_heading_deg", 90.0)
        # Heading turun berarti belok kiri dalam konvensi kompas derajat ini;
        # modulo 360 menjaga target tetap valid saat melewati 0 derajat.
        self.arc_target_heading = (heading_deg - turn_degrees) % 360.0

    def _heading_hold_bias(self, heading_deg: float | None) -> float:
        if self.arc_target_heading is None or heading_deg is None:
            return 0.0
        # Normalisasi selisih ke -180..180 agar pengendali memilih belokan terpendek.
        delta = (self.arc_target_heading - heading_deg + 180.0) % 360.0 - 180.0
        gain = self.config.get("arc_heading_hold_gain", 0.35)
        # Ubah error heading 90 derajat menjadi bias terbatas, lalu skala dengan gain.
        return max(-1.0, min(1.0, delta / 90.0)) * gain

    def step(self, detections: list[Detection], frame: np.ndarray,
             now: float | None = None, heading_deg: float | None = None,
             content_rect: tuple[int, int, int, int] | None = None) -> MissionDecision:
        """Majukan FSM satu frame dan kembalikan target serta batas perilaku kontrol.

        ``detections`` berisi hasil detektor/tracker; ``heading_deg`` opsional
        untuk heading hold. ``content_rect`` membatasi perhitungan ke gambar
        aktual jika frame diberi letterbox.
        """
        now = time.monotonic() if now is None else now
        # State terminal selalu meminta stop dan tidak memproses target baru.
        if self.state in (MissionState.DONE, MissionState.SAFE_STOP, MissionState.ABORT):
            return MissionDecision(self.state, None, None, 0, stop=True, reason=self.state.value)
        # Batas waktu global mencegah FSM tetap aktif tanpa akhir.
        if now - self.started_at > self.safety["max_mission_s"]:
            return self.safe_stop("mission timeout", now)
        # Misi belum bergerak ke fase lintasan sampai preflight ditandai lulus.
        if self.state == MissionState.PREFLIGHT:
            if not self.preflight_ok:
                return MissionDecision(
                    self.state, None, None, 0.0,
                    reason=f"preflight: waiting ({self.preflight_reason})",
                )
            self._transition(MissionState.S1_GATES, now, "preflight lulus; mulai misi")
        width, height = frame.shape[1], frame.shape[0]
        content_x, content_y, content_width, content_height = (
            content_rect if content_rect is not None else (0, 0, width, height)
        )
        if (content_width <= 0 or content_height <= 0
                or content_x < 0 or content_y < 0
                or content_x + content_width > width
                or content_y + content_height > height):
            raise ValueError("content_rect must be a positive region inside the frame")
        black, blue, square = (self._largest(detections, label) for label in ("bk", "be", "sy"))

        # Fase 1: pilih gate terdekat, konfirmasi kedekatan, lalu hitung gate saat hilang.
        if self.state == MissionState.S1_GATES:
            gate_pairs = self._gate_pairs(detections)
            selected_pair = gate_pairs[0] if gate_pairs else None
            if self.active_gate_pair is None and selected_pair is not None:
                self.active_gate_pair = selected_pair
            active_pair = next(
                (candidate for candidate in gate_pairs
                 if self.active_gate_pair is not None
                 and self._same_gate_pair(self.active_gate_pair, candidate, width)),
                None,
            )
            if active_pair is not None:
                self.active_gate_pair = active_pair
                self.gate_missing_frames = 0
                target_pair = active_pair
            else:
                if self.active_gate_pair is not None:
                    self.gate_missing_frames += 1
                target_pair = self.active_gate_pair or selected_pair

            green = self._largest(detections, "bg")
            red = self._largest(detections, "br")
            fresh_detections = [item for item in detections if not item.tracked]
            # Hanya deteksi segar yang boleh mengonfirmasi gate dekat; prediksi tracker
            # tidak cukup untuk menyatakan kapal benar-benar melewati gate.
            fresh_green = self._largest(fresh_detections, "bg")
            fresh_red = self._largest(fresh_detections, "br")
            gate_detection = None
            if target_pair is not None:
                green, red = target_pair
                gate_detection = max((green, red), key=lambda item: item.height)
                target = self._gate_target_x(green, red, width, self.gates_passed)
            elif green is not None and red is not None:
                # Both buoys are visible but their left/right order is reversed.
                target = None
            elif green is not None:
                gate_detection = green
                target = self._gate_target_x(green, None, width)
            elif red is not None:
                gate_detection = red
                target = self._gate_target_x(None, red, width)
            else:
                target = None
            if target is not None:
                # Batasi perpindahan target gate per frame untuk meredam jitter deteksi.
                max_step = width * 0.1
                if self.last_gate_target_x is not None:
                    target = self.last_gate_target_x + float(np.clip(
                        target - self.last_gate_target_x, -max_step, max_step,
                    ))
                self.last_gate_target_x = target
            else:
                self.last_gate_target_x = None
            distance = self._distance_to(gate_detection, frame)
            fresh_pairs = self._gate_pairs(fresh_detections)
            fresh_active_pair = next(
                (candidate for candidate in fresh_pairs
                 if self.active_gate_pair is not None
                 and self._same_gate_pair(self.active_gate_pair, candidate, width)),
                None,
            )
            fresh_gate_detection = (
                max(fresh_active_pair, key=lambda item: item.height)
                if fresh_active_pair is not None else None
            )
            fresh_distance = self._distance_to(fresh_gate_detection, frame)
            # Gate dianggap dekat dari tinggi box relatif konten atau jarak metrik
            # yang sudah dikalibrasi; hanya deteksi segar yang dihitung.
            fresh_near = (fresh_gate_detection is not None and (
                fresh_gate_detection.height / content_height >= self.config["gate_near_height_ratio"]
                or self._metric_near(fresh_distance, "gate_near_distance_m")
            ))
            self.gate_near_confirmations = (
                self.gate_near_confirmations + 1 if fresh_near else 0
            )
            if self.gate_near_confirmations >= self.config.get("gate_near_confirm_frames", 3):
                self.gate_was_near = True
            gate_missing = active_pair is None and self.active_gate_pair is not None
            if gate_missing and self.gate_missing_frames >= self.config["gate_missing_frames"]:
                if self.gate_was_near:
                    lockout_complete = (
                        self.gates_passed == 0
                        or now - self.last_gate_at >= self.config["gate_lockout_s"]
                    )
                    if lockout_complete:
                        self.gates_passed += 1
                        self.last_gate_at = now
                        self.gate_was_near = False
                        self.gate_near_confirmations = 0
                        self.gate_missing_frames = 0
                        self.active_gate_pair = selected_pair
                        if self.gates_passed >= self.config["gates_required"]:
                            self._transition(
                                MissionState.S2_APPROACH_BK, now,
                                f"gate {self.gates_passed}/{self.config['gates_required']} cleared",
                            )
                else:
                    self.active_gate_pair = selected_pair
                    self.gate_missing_frames = 0
            return MissionDecision(self.state, target, "gate", 1.0,
                                   reason=f"gate {self.gates_passed}/{self.config['gates_required']}",
                                   distance_m=distance)

        # Fase 2a: dekati bk sampai ukuran box atau jarak terkalibrasi mengonfirmasi dekat.
        if self.state == MissionState.S2_APPROACH_BK:
            fresh_black = black if black is not None and not black.tracked else None
            distance = self._distance_to(fresh_black, frame)
            bbox_near = (fresh_black is not None
                         and fresh_black.height / content_height >= self.config["black_near_height_ratio"])
            # Konfirmasi berturut-turut mencegah satu frame noisy memulai manuver pass.
            self.black_near_confirmations = (
                self.black_near_confirmations + 1 if bbox_near else 0
            )
            metric_near = self._metric_near(distance, "black_near_distance_m")
            near_confirmed = (
                self.black_near_confirmations
                >= self.config.get("black_near_confirm_frames", 1)
            )
            if metric_near or near_confirmed:
                self.black_heading = heading_deg
                self.last_black_pass_target_x = self._black_pass_target(black, width)
                self.black_exit_confirmations = 0
                self.black_pass_confirmed = False
                self._transition(
                    MissionState.S2_PASS_BK, now,
                    "black buoy close; begin right-side pass",
                )
            target = self._black_pass_target(black, width)
            return MissionDecision(
                self.state, target, "bk-pass-right", 0.75,
                reason="pass bk on its right", distance_m=distance,
            )

        # Fase 2b: lewati bk di sisi kanan; setelah terkonfirmasi keluar kiri, mulai busur.
        if self.state == MissionState.S2_PASS_BK:
            # Only a fresh detection proves the buoy; a tracker prediction must
            # not keep the boat pushing forever after bk has left the frame.
            fresh_black = black if black is not None and not black.tracked else None
            distance = self._distance_to(fresh_black, frame)
            # Buoy harus teramati segar di sisi kiri pada beberapa frame sebelum
            # dinyatakan terlewati; prediksi tracker tidak cukup untuk transisi.
            exited = (fresh_black is not None
                      and fresh_black.center_x / width <= self.config["black_exit_x_ratio"])
            self.black_exit_confirmations = (
                self.black_exit_confirmations + 1 if exited else 0
            )
            if (self.black_exit_confirmations
                    >= self.config.get("black_exit_confirm_frames", 1)):
                self.black_pass_confirmed = True
            passed = self.black_pass_confirmed
            photo_now = (
                self._maybe_capture_square(frame, square, detections)
                if passed else False
            )
            time_ok = now - self.state_started_at >= self.config["black_pass_s"]
            if passed and time_ok:
                self._set_arc_heading(heading_deg)
                self.blue_confirmations = 0
                self._transition(MissionState.S2_ARC_TO_BE, now, "black buoy cleared left; begin left arc")
            if passed:
                # Once bk is confirmed clear, follow the left waypoint even
                # while the minimum pass time is still elapsing.
                return MissionDecision(
                    self.state, self._left_waypoint(width), "left-waypoint", 0.65,
                    photo_taken=photo_now,
                    reason="bk clear; turn left toward sy/be",
                    distance_m=distance,
                )
            target = self._black_pass_target(black, width)
            steer_bias = 0.0
            if target is None and self.black_heading is not None and heading_deg is not None:
                delta = (self.black_heading - heading_deg + 180) % 360 - 180
                gain = self.config.get("black_heading_hold_gain", 0.35)
                steer_bias = max(-1.0, min(1.0, delta / 90.0)) * gain
            return MissionDecision(self.state, target, "bk-pass-right", 0.65,
                                   steer_bias=steer_bias, photo_taken=photo_now,
                                   reason=("track black buoy to pass on right"
                                           if target is not None
                                           else "continue visual pass path"),
                                   distance_m=distance)

        # Fase 2c: belok kiri menuju be dengan waypoint visual dan batas waktu.
        if self.state == MissionState.S2_ARC_TO_BE:
            photo_now = self._maybe_capture_square(frame, square, detections)
            distance = self._distance_to(blue, frame)
            self._confirm_blue(blue)
            if self.blue_confirmations >= self.config["blue_confirm_frames"]:
                self._transition(MissionState.S3_APPROACH_BE, now, "blue finish confirmed after arc")
                return MissionDecision(self.state, blue.center_x if blue else None, "be", 0.60,
                                       photo_taken=photo_now, reason="approach blue finish buoy",
                                       distance_m=distance)
            if self.arc_start_heading is None and heading_deg is not None:
                self._set_arc_heading(heading_deg)
            elif self.arc_target_heading is None and self.arc_start_heading is not None:
                self._set_arc_heading(self.arc_start_heading)
            limit = self.config.get("arc_search_heading_deg", 120.0)
            if (limit > 0 and self.arc_start_heading is not None and heading_deg is not None):
                left_turn = (self.arc_start_heading - heading_deg + 180) % 360 - 180
                if left_turn >= limit:
                    self._transition(MissionState.SEARCH, now, "arc exceeded heading limit without blue")
                    return MissionDecision(self.state, width / 2, "heading-hold", 0.35,
                                           steer_bias=self._heading_hold_bias(heading_deg),
                                           photo_taken=photo_now, reason="bounded search for finish",
                                           distance_m=distance)
            arc_timeout = self.config.get("arc_no_heading_timeout_s", 12.0)
            if (heading_deg is None and arc_timeout > 0
                    and now - self.state_started_at >= arc_timeout):
                self._transition(
                    MissionState.SEARCH, now,
                    "arc time limit reached without blue",
                )
                return MissionDecision(
                    self.state, width / 2, "search-forward", 0.35,
                    photo_taken=photo_now, reason="bounded search for finish",
                    distance_m=distance,
                )
            if blue:
                target, target_label = blue.center_x, "be"
                steer_bias = 0.0
                reason = "track blue finish during left arc"
            elif heading_deg is not None and self.arc_target_heading is not None:
                target, target_label = width / 2, "heading-hold"
                steer_bias = self._heading_hold_bias(heading_deg)
                reason = "turn toward bounded left-arc heading"
            else:
                target, target_label, steer_bias = self._left_waypoint(width), "left-waypoint", 0.0
                reason = "left arc search for finish"
            return MissionDecision(self.state, target, target_label, 0.70,
                                   steer_bias=steer_bias, photo_taken=photo_now, reason=reason,
                                   distance_m=distance)

        # Fallback pencarian finish; batas waktu berakhir dengan SAFE_STOP.
        if self.state == MissionState.SEARCH:
            self._confirm_blue(blue)
            photo_now = self._maybe_capture_square(frame, square, detections)
            distance = self._distance_to(blue, frame)
            if self.blue_confirmations >= self.config["blue_confirm_frames"]:
                self._transition(MissionState.S3_APPROACH_BE, now, "blue finish confirmed during search")
                return MissionDecision(self.state, blue.center_x if blue else None, "be", 0.55,
                                       photo_taken=photo_now, reason="approach blue finish buoy",
                                       distance_m=distance)
            timeout = self.config.get("search_timeout_s", 8.0)
            if now - self.state_started_at > timeout:
                return self.safe_stop("finish buoy not found during bounded search", now)
            if blue is not None:
                target, label, steer_bias = blue.center_x, "be", 0.0
                reason = "approach detected finish"
            elif self.arc_target_heading is not None and heading_deg is not None:
                target, label = width / 2, "heading-hold"
                steer_bias = self._heading_hold_bias(heading_deg)
                reason = "hold bounded heading while searching for finish"
            else:
                target, label, steer_bias = width / 2, "search-forward", 0.0
                reason = "search forward for finish"
            return MissionDecision(self.state, target, label, 0.35,
                                   steer_bias=steer_bias,
                                   photo_taken=photo_now, reason=reason,
                                   distance_m=distance)

        # Fase finish: hanya selesaikan setelah buoy dekat lalu hilang beberapa frame.
        if self.state == MissionState.S3_APPROACH_BE:
            photo_now = self._maybe_capture_square(frame, square, detections)
            fresh_blue = blue if blue is not None and not blue.tracked else None
            distance = self._distance_to(blue, frame)
            if fresh_blue is not None:
                self.last_blue_target_x = fresh_blue.center_x
                if distance is not None:
                    self.last_blue_distance_m = distance
                ratio = fresh_blue.area / (content_width * content_height)
                bottom = fresh_blue.y + fresh_blue.height
                bottom_limit = content_y + content_height * (
                    1 - self.config.get("finish_bottom_margin_ratio", 0.08))
                metric_contact = self._metric_near(distance, "finish_contact_distance_m")
                close_approach = (
                    ratio >= self.config["finish_area_ratio"]
                    or bottom >= bottom_limit
                    or metric_contact
                )
                if close_approach:
                    self.blue_was_large = True
                self.blue_missing_frames = 0
            else:
                if self.blue_was_large:
                    self.blue_missing_frames += 1
                lost_frames = self.config.get("finish_lost_frames", 3)
                if self.blue_was_large and self.blue_missing_frames >= lost_frames:
                    self._transition(MissionState.DONE, now,
                                     "finish buoy exited camera after close approach")
                    return MissionDecision(self.state, None, "be", 0.0, stop=True,
                                           photo_taken=photo_now, reason="finish buoy exited camera",
                                           distance_m=self.last_blue_distance_m)
            target_x = blue.center_x if blue is not None else (
                self.last_blue_target_x if self.blue_was_large else None
            )
            if target_x is not None:
                self.last_blue_target_x = target_x
            return MissionDecision(self.state, target_x, "be", 0.45,
                                   photo_taken=photo_now,
                                   reason=("continue finish contact approach"
                                           if self.blue_was_large else "approach blue finish buoy"),
                                   distance_m=distance or self.last_blue_distance_m)

        if self.state == MissionState.S3_CONTACT_STOP:
            photo_now = self._maybe_capture_square(frame, square, detections)
            self._transition(MissionState.DONE, now, "finish stop applied")
            return MissionDecision(self.state, None, None, 0, stop=True,
                                   photo_taken=photo_now, reason="finish stop applied")

        return MissionDecision(self.state, None, None, 0, stop=True, reason=self.state.value)

    def safe_stop(self, reason: str, now: float | None = None) -> MissionDecision:
        """Pindahkan FSM ke SAFE_STOP dan hasilkan keputusan throttle-stop."""
        self._transition(MissionState.SAFE_STOP, time.monotonic() if now is None else now, reason)
        return MissionDecision(self.state, None, None, 0, stop=True, reason=reason)
