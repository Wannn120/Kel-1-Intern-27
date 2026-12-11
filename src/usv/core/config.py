"""Pemuatan konfigurasi USV beserta penggabungan dan validasi nilai."""

from pathlib import Path
from typing import Any

import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[3]  # Direktori akar repositori.
DEFAULT_CONFIG = PROJECT_ROOT / "config" / "default.yaml"  # Konfigurasi utama bawaan.


def apply_sitl_profile(config: dict[str, Any]) -> None:
    """Atur koneksi MAVLink untuk profil simulator SITL; tidak mengubah bagian lain."""
    config["mavlink"]["connection"] = "tcp:127.0.0.1:5762"


# Rentang PWM default RC Mission Planner/ArduRover untuk kanal steering dan throttle.
DEFAULT_RC_PWM_MIN = 1100
DEFAULT_RC_PWM_MAX = 1900

# Pasangan kunci speed: PWM -> kunci opsional dalam m/s yang menggantikannya.
_SPEED_MPS_OVERRIDES = {
    "cruise_pwm": "cruise_mps",
    "black_pass_pwm": "black_pass_mps",
    "arc_pwm": "arc_mps",
    "finish_approach_pwm": "finish_approach_mps",
    "finish_push_pwm": "finish_push_mps",
}


def pwm_to_speed_mps(pwm: float, control: dict[str, Any], speed: dict[str, Any]) -> float:
    """Konversi PWM throttle maju ke kecepatan (m/s) secara linear.

    throttle_pwm_stop bernilai 0 m/s dan speed.maximum_pwm bernilai speed.max_speed_mps.
    PWM di bawah netral dianggap 0 m/s karena mundur tidak dipakai.
    """
    stop = float(control["throttle_pwm_stop"])
    span = float(speed["maximum_pwm"]) - stop
    if span <= 0:
        raise ValueError("speed.maximum_pwm must exceed control.throttle_pwm_stop")
    fraction = max(0.0, min(1.0, (float(pwm) - stop) / span))
    return fraction * float(speed["max_speed_mps"])


def speed_mps_to_pwm(speed_mps: float, control: dict[str, Any], speed: dict[str, Any]) -> int:
    """Konversi kecepatan (m/s) ke PWM throttle maju; kebalikan pwm_to_speed_mps."""
    stop = float(control["throttle_pwm_stop"])
    span = float(speed["maximum_pwm"]) - stop
    max_speed = float(speed["max_speed_mps"])
    if span <= 0:
        raise ValueError("speed.maximum_pwm must exceed control.throttle_pwm_stop")
    if max_speed <= 0:
        raise ValueError("speed.max_speed_mps must be positive")
    fraction = max(0.0, min(1.0, float(speed_mps) / max_speed))
    return round(stop + fraction * span)


def _apply_speed_settings(control: dict[str, Any], speed: dict[str, Any]) -> None:
    """Terapkan pengaturan kecepatan m/s dan batas minimum sebelum validasi amplop.

    Hanya aktif jika speed.max_speed_mps ada, sehingga konfigurasi lama tetap berlaku.
    """
    if "max_speed_mps" not in speed:
        return
    max_speed = speed["max_speed_mps"]
    min_speed = speed.get("min_speed_mps", 0.1)
    for key, value in (("max_speed_mps", max_speed), ("min_speed_mps", min_speed)):
        if not isinstance(value, (int, float)) or isinstance(value, bool):
            raise ValueError(f"speed.{key} must be a number")
    if not 0 < min_speed < max_speed:
        raise ValueError("speed speed limits must satisfy 0 < min_speed_mps < max_speed_mps")
    # Kecepatan fase yang diisi dalam m/s menggantikan PWM yang bersesuaian.
    for pwm_key, mps_key in _SPEED_MPS_OVERRIDES.items():
        value = speed.get(mps_key)
        if value is None:
            continue
        if not isinstance(value, (int, float)) or isinstance(value, bool):
            raise ValueError(f"speed.{mps_key} must be a number or null")
        if not min_speed <= value <= max_speed:
            raise ValueError(f"speed.{mps_key} must be between min_speed_mps and max_speed_mps")
        speed[pwm_key] = speed_mps_to_pwm(value, control, speed)
    # Kecepatan di bawah minimum dinaikkan ke PWM setara min_speed_mps.
    minimum_pwm = speed_mps_to_pwm(min_speed, control, speed)
    speed["minimum_pwm"] = max(speed["minimum_pwm"], minimum_pwm)
    for pwm_key in _SPEED_MPS_OVERRIDES:
        speed[pwm_key] = max(speed["minimum_pwm"], speed[pwm_key])


def _deep_merge(base: dict, override: dict) -> None:
    """Gabungkan nilai override rekursif ke mapping base secara langsung."""
    # Mapping yang bertemu digabung; nilai overlay menggantikan nilai dasar lainnya.
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _deep_merge(base[key], value)
        else:
            base[key] = value


def _apply_overlay(config: dict[str, Any], path: Path, section: str) -> None:
    """Gabungkan berkas overlay opsional, misalnya hsv_ranges.yaml atau failsafe.yaml.

    config adalah mapping utama; path menunjuk berkas overlay; section adalah nama key tujuan.
    Isi dapat berupa mapping langsung atau dibungkus nama section. Berkas yang tidak ada
    diabaikan agar konfigurasi satu berkas tetap dapat dipakai.
    """
    if not path.is_file():
        return
    with path.open("r", encoding="utf-8") as overlay_file:
        overlay = yaml.safe_load(overlay_file)
    if overlay is None:
        return
    if not isinstance(overlay, dict):
        raise ValueError(f"Configuration overlay must be a mapping: {path}")
    # Jika overlay membungkus nama section, gunakan isinya; selain itu pakai mapping langsung.
    payload = overlay[section] if isinstance(overlay.get(section), dict) else overlay
    # Overlay diterapkan setelah konfigurasi utama sehingga nilainya menang saat konflik.
    _deep_merge(config.setdefault(section, {}), payload)


def load_config(path: str | Path | None = None) -> dict[str, Any]:
    """Muat YAML utama, overlay HSV/keamanan, lalu validasi batas konfigurasi.

    path dapat berupa jalur absolut atau relatif terhadap PROJECT_ROOT.
    """
    config_path = Path(path) if path else DEFAULT_CONFIG
    if not config_path.is_absolute():
        config_path = PROJECT_ROOT / config_path
    with config_path.open("r", encoding="utf-8") as config_file:
        config = yaml.safe_load(config_file)
    if not isinstance(config, dict):
        raise ValueError(f"Configuration root must be a mapping: {config_path}")
    _apply_overlay(config, config_path.parent / "hsv_ranges.yaml", "hsv")
    _apply_overlay(config, config_path.parent / "failsafe.yaml", "safety")
    # Pastikan seluruh bagian konfigurasi penting tersedia sebelum akses key.
    required = ("camera", "model", "perception", "hsv", "mavlink", "control", "mission", "speed", "safety")
    missing = [section for section in required if section not in config]
    if missing:
        raise ValueError(f"Missing configuration sections: {', '.join(missing)}")
    # Batasi backend ke implementasi deteksi yang tersedia.
    if config["perception"]["backend"] not in ("openvino", "hsv", "openvino_hsv"):
        raise ValueError("perception.backend must be 'openvino', 'hsv', or 'openvino_hsv'")
    # Mengatur frekuensi pengambilan keputusan untuk semua mesin.
    control_rate_hz = config["perception"].get("control_rate_hz", 15)
    if (
        not isinstance(control_rate_hz, (int, float))
        or isinstance(control_rate_hz, bool)
        or control_rate_hz <= 0
    ):
        raise ValueError("perception.control_rate_hz must be positive")
    # Laju sampling replay video SITL; null berarti memakai FPS asli video.
    replay_rate = config["perception"].get("replay_sample_rate_hz")
    if replay_rate is not None and (
        not isinstance(replay_rate, (int, float)) or isinstance(replay_rate, bool) or replay_rate <= 0
    ):
        raise ValueError("perception.replay_sample_rate_hz must be positive or null")
    # Nilai IoU menyatakan tumpang tindih kotak dan harus berada pada skala 0 hingga 1.
    refinement_iou = config["perception"].get("hsv_refinement_iou", 0.2)
    if not isinstance(refinement_iou, (int, float)) or not 0 <= refinement_iou <= 1:
        raise ValueError("perception.hsv_refinement_iou must be between 0 and 1")
    # Validasi batas PWM, zona kemudi, dan gain adaptif kontrol.
    control = config["control"]
    if control["throttle_pwm_min"] > control["throttle_pwm_max"]:
        raise ValueError("throttle_pwm_min must not exceed throttle_pwm_max")
    if not control["throttle_pwm_min"] <= control["throttle_pwm_stop"] <= control["throttle_pwm_max"]:
        raise ValueError("throttle_pwm_stop must be inside the throttle range")
    # Steering dan throttle tetap dalam rentang default RC Mission Planner.
    for key in ("steering_pwm_min", "steering_pwm_max", "throttle_pwm_min", "throttle_pwm_max"):
        if not DEFAULT_RC_PWM_MIN <= control[key] <= DEFAULT_RC_PWM_MAX:
            raise ValueError(
                f"control.{key} must be within {DEFAULT_RC_PWM_MIN}-{DEFAULT_RC_PWM_MAX}"
            )
    if not isinstance(control.get("manual_control", False), bool):
        raise ValueError("control.manual_control must be true or false")
    if not control["zone_left_x"] < control["zone_center_x"] < control["zone_right_x"]:
        raise ValueError("control zone thresholds must satisfy left < center < right")
    mission = config["mission"]
    green_target_x = mission.get("gate_single_green_x", control["center_x"] - 20)
    red_target_x = mission.get("gate_single_red_x", control["center_x"] + 20)
    if not 0 <= green_target_x < control["center_x"] < red_target_x <= control["frame_width"]:
        raise ValueError("single-buoy gate targets must straddle the frame center")
    gate_offset = mission.get("gate_route_offset_fraction", 0.08)
    if not 0 <= gate_offset <= 0.08:
        raise ValueError("mission.gate_route_offset_fraction must be between 0 and 0.08")
    # Jarak dekat harus lebih kecil daripada jarak jauh untuk interpolasi gain adaptif.
    near_distance = control.get("adaptive_near_distance_m", 0.8)
    far_distance = control.get("adaptive_far_distance_m", 4.0)
    if near_distance <= 0 or far_distance <= near_distance:
        raise ValueError("adaptive distance thresholds must satisfy 0 < near < far")
    # Gain objek dekat dibuat lebih besar agar kemudi lebih responsif pada jarak pendek.
    near_steering_gain = control.get("near_object_steering_gain", 1.5)
    far_steering_gain = control.get("far_object_steering_gain", 0.75)
    for key, gain in (
        ("near_object_steering_gain", near_steering_gain),
        ("far_object_steering_gain", far_steering_gain),
    ):
        if gain <= 0:
            raise ValueError(f"control.{key} must be positive")
    if near_steering_gain <= far_steering_gain:
        raise ValueError("near_object_steering_gain must exceed far_object_steering_gain")
    if control.get("max_steer_error_for_cruise", 0.2) <= 0:
        raise ValueError("control.max_steer_error_for_cruise must be positive")
    # Ambang confidence adalah proporsi keyakinan dan tidak boleh nol atau di atas satu.
    if not 0 < config["model"]["confidence"] <= 1:
        raise ValueError("model.confidence must be in (0, 1]")
    # MAVLink menomori kanal RC override dari 1 sampai 8.
    for channel in (config["mavlink"]["steering_channel"], config["mavlink"]["throttle_channel"]):
        if not 1 <= channel <= 8:
            raise ValueError("RC override channel numbers must be between 1 and 8")
    override_channel = config["mavlink"]["operator_override_channel"]
    # Kanal override operator boleh kosong, tetapi tidak boleh berbagi kanal aktuator.
    if override_channel is not None:
        if not 1 <= override_channel <= 18:
            raise ValueError("operator_override_channel must be between 1 and 18")
        if override_channel in (config["mavlink"]["steering_channel"], config["mavlink"]["throttle_channel"]):
            raise ValueError("operator override must use a separate RC channel")
    # Pastikan amplop kecepatan tidak melampaui limit aktuator.
    speed = config["speed"]
    _apply_speed_settings(control, speed)
    if not 0 <= speed.get("turn_slowdown", 0.35) <= 1:
        raise ValueError("speed.turn_slowdown must be between 0 and 1")
    if speed["minimum_pwm"] < control["throttle_pwm_min"] or speed["maximum_pwm"] > control["throttle_pwm_max"]:
        raise ValueError("speed PWM envelope must fit inside the actuator throttle limits")
    if speed["minimum_pwm"] < control["throttle_pwm_stop"]:
        raise ValueError("speed.minimum_pwm must be at or above throttle neutral to prevent reverse")
    if not speed["minimum_pwm"] <= speed["finish_push_pwm"] <= speed["maximum_pwm"]:
        raise ValueError("finish_push_pwm must fit inside the speed envelope")
    # Validasi timeout pemulihan dan ambang batas baterai.
    safety = config["safety"]
    if safety.get("no_buoy_timeout_s", 10.0) <= 0:
        raise ValueError("safety.no_buoy_timeout_s must be positive")
    if not 0 <= safety["minimum_battery_pct"] <= 100:
        raise ValueError("minimum_battery_pct must be between 0 and 100")
    if not safety["coast_s"] < safety["hold_s"] < safety["search_s"]:
        raise ValueError("recovery time thresholds must increase: coast < hold < search")
    if safety["frame_timeout_s"] <= 0 or safety["stall_timeout_s"] <= 0:
        raise ValueError("frame and stall timeouts must be positive")
    if safety["preflight_timeout_s"] <= 0:
        raise ValueError("safety.preflight_timeout_s must be positive")
    if safety.get("finish_neutral_hold_s", 1.0) <= 0:
        raise ValueError("safety.finish_neutral_hold_s must be positive")
    if safety.get("initial_target_timeout_s", 8.0) <= 0:
        raise ValueError("safety.initial_target_timeout_s must be positive")
    # Jumlah frame konfirmasi mengurangi perubahan status misi yang terlalu cepat.
    gate_confirm_frames = config["mission"].get("gate_near_confirm_frames", 3)
    if not isinstance(gate_confirm_frames, int) or isinstance(gate_confirm_frames, bool) or gate_confirm_frames < 1:
        raise ValueError("mission.gate_near_confirm_frames must be a positive integer")
    for key in ("black_near_confirm_frames", "black_exit_confirm_frames"):
        confirm_frames = config["mission"].get(key, 3)
        if not isinstance(confirm_frames, int) or isinstance(confirm_frames, bool) or confirm_frames < 1:
            raise ValueError(f"mission.{key} must be a positive integer")
    # Rasio ROI menentukan bagian atas frame yang diabaikan saat deteksi HSV.
    if not 0 <= config["hsv"]["roi_top_ratio"] < 1:
        raise ValueError("hsv.roi_top_ratio must be in [0, 1)")
    # Batas luas relatif menolak blob yang terlalu besar dibanding keseluruhan frame.
    if not 0 < config["hsv"]["maximum_area_ratio"] <= 1:
        raise ValueError("hsv.maximum_area_ratio must be in (0, 1]")
    if not 0 <= config["hsv"].get("bright_v", 245) <= 255:
        raise ValueError("hsv.bright_v must be between 0 and 255")
    if not 0 <= config["hsv"].get("max_mean_v", 0) <= 255:
        raise ValueError("hsv.max_mean_v must be between 0 and 255")
    if not 0 <= config["hsv"].get("max_bright_fraction", 0) <= 1:
        raise ValueError("hsv.max_bright_fraction must be between 0 and 1")
    if config["hsv"].get("max_rejected_s", 3.0) <= 0:
        raise ValueError("hsv.max_rejected_s must be positive")
    # Exposure bersifat opsional; FOV dan fokus kamera digunakan untuk estimasi geometri.
    exposure = config["camera"].get("exposure")
    if exposure is not None and not isinstance(exposure, (int, float)):
        raise ValueError("camera.exposure must be a number or null")
    if not 0 < config["camera"].get("horizontal_fov_deg", 60.0) < 180:
        raise ValueError("camera.horizontal_fov_deg must be in (0, 180)")
    focal = config["camera"].get("focal_length_px")
    if focal is not None and focal <= 0:
        raise ValueError("camera.focal_length_px must be positive or null")
    if config["camera"].get("focal_reference_width", 640) <= 0:
        raise ValueError("camera.focal_reference_width must be positive")
    # Riwayat minimal dua sampel diperlukan untuk pencocokan telemetri terhadap frame.
    if config["mavlink"].get("telemetry_history_size", 120) < 2:
        raise ValueError("mavlink.telemetry_history_size must be at least 2")
    if config["mavlink"].get("telemetry_sync_tolerance_s", 0.25) < 0:
        raise ValueError("mavlink.telemetry_sync_tolerance_s must be non-negative")
    # Timeout probe membatasi satu kandidat; discovery membatasi seluruh pencarian otomatis.
    for key, default in (("probe_timeout_s", 0.8), ("discovery_timeout_s", 5.0)):
        if config["mavlink"].get(key, default) <= 0:
            raise ValueError(f"mavlink.{key} must be positive")
    if config["mavlink"]["command_rate_hz"] <= 0:
        raise ValueError("mavlink.command_rate_hz must be positive")
    # Jarak metrik harus diaktifkan eksplisit; ambang jarak non-negatif dinyatakan dalam meter.
    if not isinstance(config["mission"].get("use_metric_distance", False), bool):
        raise ValueError("mission.use_metric_distance must be true or false")
    for key in ("gate_near_distance_m", "black_near_distance_m", "finish_contact_distance_m"):
        if config["mission"].get(key, 0.0) < 0:
            raise ValueError(f"mission.{key} must be non-negative")
    # Tinggi nyata tiap label harus positif karena menjadi pembagi estimasi jarak.
    heights = config["mission"].get("buoy_real_height_m", {})
    if not isinstance(heights, dict) or any(float(value) <= 0 for value in heights.values()):
        raise ValueError("mission.buoy_real_height_m values must be positive")
    if config["mission"].get("buoy_default_height_m", 0.45) <= 0:
        raise ValueError("mission.buoy_default_height_m must be positive")
    # Proteksi ekstra hanya aktif jika fitur mundur diizinkan.
    if config["control"].get("reverse_enabled", False):
        if not 1000 <= config["control"].get("reverse_pwm", 1450) < control["throttle_pwm_stop"]:
            raise ValueError("control.reverse_pwm must be below throttle_pwm_stop and at least 1000")
        if config["control"].get("reverse_pulse_s", 1.0) <= 0:
            raise ValueError("control.reverse_pulse_s must be positive")
        if config["control"].get("reverse_attempts", 1) < 1:
            raise ValueError("control.reverse_attempts must be at least 1")
    # Tiap label memerlukan rentang HSV dalam batas OpenCV: H 0-179, S/V 0-255.
    for label in ("be", "bg", "bk", "br", "sy"):
        if label not in config["hsv"]["ranges"] or not config["hsv"]["ranges"][label]:
            raise ValueError(f"hsv.ranges.{label} must contain at least one HSV range")
        for value_range in config["hsv"]["ranges"][label]:
            lower, upper = value_range["lower"], value_range["upper"]
            if len(lower) != 3 or len(upper) != 3 or any(low > high for low, high in zip(lower, upper)):
                raise ValueError(f"invalid HSV range for {label}")
            if lower[0] < 0 or upper[0] > 179 or lower[1] < 0 or upper[1] > 255 or lower[2] < 0 or upper[2] > 255:
                raise ValueError(f"HSV range for {label} is outside OpenCV HSV bounds")
    return config
