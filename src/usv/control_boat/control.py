"""Hitung perintah steering dan throttle dari keputusan misi dan deteksi visual."""

from dataclasses import dataclass

from usv.core.types import MissionDecision
from usv.object_detection.distance import detection_distance_m


@dataclass(frozen=True)
class ActuatorCommand:
    """Pasangan PWM yang diminta untuk kemudi dan throttle."""

    steering_pwm: int
    throttle_pwm: int


class AdaptiveController:
    """Terjemahkan target FSM menjadi PWM dengan batas dan adaptasi jarak."""

    def __init__(self, config: dict):
        """Simpan konfigurasi dan nilai awal untuk kontrol berikutnya."""
        self.control = config["control"]
        self.speed = config["speed"]
        self.camera = config.get("camera", {})
        self.mission = config.get("mission", {})
        self.previous_error = 0.0
        self.previous_state = None
        self.previous_steer = float(self.control["steering_pwm_center"])
        self.previous_throttle = float(self.control["throttle_pwm_stop"])

    def _target_distance(self, decision: MissionDecision, detections,
                         frame_width: int) -> float | None:
        """Pakai jarak FSM jika ada; jika tidak, estimasikan dari deteksi target."""
        if decision.distance_m is not None and decision.distance_m > 0:
            return decision.distance_m

        # Pilih label yang relevan untuk target saat ini agar objek lain tidak
        # menentukan perlambatan.
        target_labels = {
            "gate": ("bg", "br"),
            "bk-pass-right": ("bk",),
            "be": ("be",),
        }.get(decision.target_label, ())
        candidates = [
            item for item in detections
            if item.label in target_labels and item.height > 0
        ]
        distances = (
            detection_distance_m(item, frame_width, self.camera, self.mission)
            for item in candidates
        )
        return min((distance for distance in distances if distance is not None),
                   default=None)

    def compute(self, decision: MissionDecision, detections, frame_shape, dt: float) -> ActuatorCommand:
        """Hitung PWM untuk satu iterasi, lalu simpan state bagi iterasi berikutnya."""
        # Batasi dt agar jeda frame ekstrem tidak menghasilkan lompatan kontrol.
        dt = max(0.01, min(dt, 0.25))
        distance = self._target_distance(decision, detections, frame_shape[1])
        near_distance = self.control.get("adaptive_near_distance_m", 0.8)
        far_distance = self.control.get("adaptive_far_distance_m", 4.0)
        proximity = 0.0
        # Jarak jauh menghasilkan 0, jarak dekat menghasilkan 1; clamp menjaga
        # interpolasi tetap di dalam rentang walau jarak berada di luar ambang.
        if distance is not None and far_distance > near_distance:
            proximity = max(0.0, min(
                1.0, (far_distance - distance) / (far_distance - near_distance),
            ))
        center = self.control["center_x"] * frame_shape[1] / self.control["frame_width"]
        # Target tanpa koordinat visual tetap dapat meminta bias steering,
        # misalnya saat FSM mempertahankan heading ketika buoy tertutup.
        if decision.stop:
            error = 0.0
        elif decision.target_x is None:
            error = decision.steer_bias
        else:
            # Normalisasi selisih posisi target terhadap setengah lebar gambar,
            # lalu gabungkan bias steering dari FSM.
            error = (decision.target_x - center) / max(center, 1.0) + decision.steer_bias
        # Reset turunan saat berganti state agar transisi FSM tidak membuat spike.
        derivative = (
            0.0 if decision.state != self.previous_state
            else (error - self.previous_error) / dt
        )
        steering_gain = 1.0
        if distance is not None:
            steering_gain = (
                self.control.get("far_object_steering_gain", 0.75) * (1 - proximity)
                + self.control.get("near_object_steering_gain", 1.5) * proximity
            )
        # PD: Kp mengoreksi error saat ini, Kd mengoreksi lajunya; gain jarak
        # menyesuaikan kekuatan belok tanpa mengubah batas PWM.
        delta = (self.control["kp"] * error + self.control["kd"] * derivative) * steering_gain
        if self.control["steering_inverted"]:
            delta = -delta
        # Konversi error menjadi PWM di sekitar center, lalu clamp agar servo
        # tidak menerima nilai di luar rentang yang sudah dikalibrasi.
        steer = self.control["steering_pwm_center"] + self.control.get("steering_pwm_per_error", 250) * delta
        steer = max(self.control["steering_pwm_min"], min(self.control["steering_pwm_max"], steer))

        # Pilih kecepatan dasar menurut fase misi; keadaan lain memakai throttle netral.
        state_speeds = {
            "S1_GATES": self.speed["cruise_pwm"],
            "S2_APPROACH_BK": self.speed["black_pass_pwm"],
            "S2_PASS_BK": self.speed["black_pass_pwm"],
            "S2_ARC_TO_BE": self.speed["arc_pwm"],
            "SEARCH": self.speed["arc_pwm"],
            "S3_APPROACH_BE": self.speed["finish_approach_pwm"],
        }
        phase_throttle = state_speeds.get(decision.state.value, self.control["throttle_pwm_stop"])
        throttle = phase_throttle
        if distance is not None and phase_throttle > self.speed["minimum_pwm"]:
            # Kurangi throttle saat objek mendekat: proximity 0 memakai nilai
            # fase, proximity 1 turun ke batas minimum.
            throttle = self.speed["minimum_pwm"] + (
                phase_throttle - self.speed["minimum_pwm"]
            ) * (1 - proximity)
        # State manuver tertentu tetap maju; state targetless lain berhenti.
        if decision.target_x is None and decision.state.value not in ("S2_PASS_BK", "S2_ARC_TO_BE", "S3_CONTACT_STOP"):
            throttle = self.control["throttle_pwm_stop"]
        force_stop = decision.stop or decision.state.value == "S3_CONTACT_STOP" or (
            decision.target_x is None
            and decision.state.value not in ("S2_PASS_BK", "S2_ARC_TO_BE", "S3_CONTACT_STOP")
        )
        max_cruise_error = max(
            float(self.control.get("max_steer_error_for_cruise", 0.2)), 1e-6,
        )
        turn_slowdown = max(0.0, min(
            1.0, float(self.speed.get("turn_slowdown", 0.35)),
        ))
        turn_fraction = max(0.0, min(1.0, abs(error) / max_cruise_error))
        speed_hint = max(0.0, min(1.0, float(decision.speed_hint)))
        throttle_scale = speed_hint * (1.0 - turn_slowdown * turn_fraction)
        throttle = self.control["throttle_pwm_stop"] + (
            throttle - self.control["throttle_pwm_stop"]
        ) * throttle_scale
        # Stop eksplisit selalu mengalahkan throttle fase atau recovery.
        if force_stop:
            throttle = self.control["throttle_pwm_stop"]

        # Batasi perubahan PWM antar iterasi untuk mencegah perintah mendadak.
        max_step = self.control["max_pwm_change_per_s"] * dt
        # Terapkan slew-rate limiter simetris pada steering dan throttle.
        steer = max(self.previous_steer - max_step, min(self.previous_steer + max_step, steer))
        if not force_stop:
            throttle = max(self.previous_throttle - max_step, min(self.previous_throttle + max_step, throttle))
            throttle = max(
                self.speed["minimum_pwm"],
                min(self.speed["maximum_pwm"], throttle),
            )
        else:
            throttle = self.control["throttle_pwm_stop"]
        # Simpan state kontrol agar error turunan dan batas laju iterasi berikutnya konsisten.
        self.previous_error = error
        self.previous_state = decision.state
        self.previous_steer, self.previous_throttle = steer, throttle
        return ActuatorCommand(round(steer), round(throttle))
