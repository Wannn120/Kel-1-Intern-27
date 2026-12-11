"""Entrypoint yang menyatukan kamera, deteksi, FSM misi, safety, dan aktuator."""

import argparse
import csv
from dataclasses import replace
import json
import signal
import sys
import time
from pathlib import Path

import cv2

from usv.core.config import PROJECT_ROOT, apply_sitl_profile, load_config
from usv.control_boat.control import AdaptiveController
from usv.control_boat.mission import MissionController
from usv.control_boat.safety import SafetyMonitor
from usv.hardware.devices import (
    LatestFrameCamera, MavlinkLink, VideoFileFrames, frame_content_rect, open_camera, resize_frame,
    video_source_fps,
)
from usv.visualization.overlay import FpsCounter, draw_overlay
from usv.object_detection.distance import detection_distances
from usv.object_detection.factory import create_detector
from usv.object_detection.tracking import ObjectTracker
from usv.object_detection.zones import classify_x
from usv.runtime.progress import ProgressReporter
from usv.core.types import VehicleTelemetry
from usv.visualization.video_output import create_mp4_writer


def _record_preflight_abort(log_dir: Path, reason: str) -> Path:
    """Simpan alasan kegagalan sebelum misi mulai sebagai satu transisi ABORT."""
    log_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("preflight_%Y%m%d_%H%M%S")
    path = log_dir / f"{stamp}_{time.time_ns() % 1_000_000_000:09d}.transitions.csv"
    with path.open("w", newline="", encoding="utf-8") as transitions_file:
        transitions_log = csv.writer(transitions_file)
        transitions_log.writerow(["elapsed_s", "from_state", "to_state", "reason"])
        transitions_log.writerow([0.0, "PREFLIGHT", "ABORT", reason])
    return path


def _warmup_detector(detector, frame) -> float:
    """Jalankan inferensi awal agar waktu warm-up tidak dihitung sebagai misi."""
    started = time.monotonic()
    detector.detect(frame)
    return time.monotonic() - started


def _video_writer_fps(camera_stream, fallback_fps: float) -> float:
    """Keep saved video playback at the rate frames were actually processed."""
    sample_rate_hz = getattr(camera_stream, "sample_rate_hz", None)
    if sample_rate_hz is not None:
        return sample_rate_hz
    return getattr(camera_stream, "fps", fallback_fps)


def _update_control_overrun_streak(elapsed_s: float, period_s: float,
                                   current_streak: int) -> int:
    """Track consecutive cycles over 150% of the configured control period."""
    return current_streak + 1 if elapsed_s > period_s * 1.5 else 0


def _control_overrun_duration_s(
    cycle_elapsed_s: float, frame_age_s: float, frame_clocked: bool,
) -> float:
    """Exclude media-clock pacing from SITL's per-frame processing budget."""
    return frame_age_s if frame_clocked else cycle_elapsed_s


def _wait_for_control_cycle(next_control_at: float, control_period_s: float,
                            frame_clocked: bool) -> float:
    """Wait for control deadlines unless the video stream already paces replay."""
    if frame_clocked:
        return next_control_at

    wait_s = next_control_at - time.monotonic()
    if wait_s > 0:
        time.sleep(wait_s)
    cycle_started_at = time.monotonic()
    next_control_at += control_period_s
    if next_control_at <= cycle_started_at:
        # Skip missed deadlines instead of running catch-up cycles.
        next_control_at = cycle_started_at + control_period_s
    return next_control_at


def _sitl_replay_mode_error(custom_mode: int | None) -> str | None:
    """Require the documented ArduRover MANUAL mode for comparable replay."""
    if custom_mode != 0:
        return "SITL replay requires ArduRover MANUAL mode (custom_mode=0)"
    return None


def _camera_navigation_telemetry(telemetry: VehicleTelemetry) -> VehicleTelemetry:
    """Remove compass heading from mission inputs; navigation is camera-only."""
    return replace(telemetry, heading_deg=None)


def _start_arm_state_error(
    armed: bool | None, preflight_armed: bool, allow_prearmed_sitl: bool,
) -> str | None:
    """Reject unexpected ARM transitions while allowing an already-armed local SITL."""
    if armed is None:
        return "Autopilot heartbeat does not report ARM status"
    if allow_prearmed_sitl and preflight_armed and armed:
        return None
    if armed:
        return "Vehicle armed unexpectedly while waiting for operator confirmation"
    if preflight_armed:
        return "Vehicle was DISARMED while waiting for operator confirmation"
    return None


def _finish_sitl_replay(link: MavlinkLink, config: dict) -> bool:
    """Send neutral and DISARM after every local SITL replay termination."""
    link.send_rc(
        config["control"]["steering_pwm_center"],
        config["control"]["throttle_pwm_stop"],
    )
    if link.poll_telemetry().armed is False:
        return False
    time.sleep(config["safety"].get("finish_neutral_hold_s", 1.0))
    link.set_armed(False, config["safety"]["preflight_timeout_s"])
    return True


def main(argv: list[str] | None = None) -> int:
    """Validasi opsi, siapkan hardware, lalu jalankan loop kontrol hingga berhenti."""
    parser = argparse.ArgumentParser(description="Vision-guided USV mission runner")
    parser.add_argument("--config")
    parser.add_argument("--camera", help="Camera index; auto-scans 0..9 by default")
    parser.add_argument("--video", help="Recorded video for replay")
    parser.add_argument("--backend", choices=("openvino", "hsv", "openvino_hsv"),
                        help="Perception backend; default is configured backend")
    parser.add_argument("--connection", help="MAVLink port or URL; default auto")
    parser.add_argument("--sitl", action="store_true",
                        help="Use ArduRover SITL profile; defaults to local TCP 5762 (remote TCP:IP:5762 allowed)")
    parser.add_argument("--check-connection", action="store_true", help="Scan ports and verify heartbeat without camera or RC output")
    parser.add_argument("--enable-actuators", action="store_true",
                        help="Enable RC output; auto-arms after confirmation and disarms on DONE (SITL replay also on exit)")
    parser.add_argument("--sitl-replay-actuators", action="store_true",
                        help="Allow a recorded video to command only the local SITL endpoint at tcp:127.0.0.1:5762")
    parser.add_argument("--start", action="store_true", help="Skip the operator-ready prompt")
    parser.add_argument("--dry-run", action="store_true",
                        help="Headless non-actuator run; prints commands and implies --no-display")
    parser.add_argument("--no-display", action="store_true")
    parser.add_argument("--save-video", action="store_true",
                        help="Save the annotated camera/replay feed to output/logs/run_*.mp4")
    args = parser.parse_args(argv)
    progress = ProgressReporter()
    # Tolak kombinasi opsi yang dapat mengaktifkan aktuator pada mode yang salah.
    if args.video and args.enable_actuators and not args.sitl_replay_actuators:
        parser.error("--video cannot be combined with --enable-actuators outside the explicit local SITL replay mode")
    if args.sitl_replay_actuators and not (args.video and args.sitl and args.enable_actuators):
        parser.error("--sitl-replay-actuators requires --video, --sitl, and --enable-actuators")
    if args.sitl_replay_actuators and args.connection not in (None, "tcp:127.0.0.1:5762"):
        parser.error("--sitl-replay-actuators is restricted to tcp:127.0.0.1:5762")
    if args.sitl_replay_actuators and args.start:
        parser.error("--sitl-replay-actuators cannot skip the operator-ready prompt")
    if args.dry_run and args.enable_actuators:
        parser.error("--dry-run cannot be combined with --enable-actuators")
    if args.enable_actuators and args.start:
        parser.error("--enable-actuators requires the operator-ready prompt; --start cannot skip auto-ARM confirmation")
    if args.dry_run:
        # Default already never sends actuator output; dry-run additionally
        # guarantees a headless run so it can be used on a terminal/CI host.
        args.no_display = True
    if args.sitl and args.connection and (
            not args.connection.startswith("tcp:") or not args.connection.endswith(":5762")):
        parser.error("--sitl accepts only a TCP SITL endpoint on port 5762")
    progress.stage("Memuat dan memvalidasi konfigurasi")
    config = load_config(args.config)
    # CLI hanya menimpa bagian konfigurasi yang diminta operator secara eksplisit.
    if args.sitl:
        apply_sitl_profile(config)
    if args.backend:
        config["perception"]["backend"] = args.backend
    if args.connection:
        config["mavlink"]["connection"] = args.connection
    if args.save_video:
        config["safety"]["save_video"] = True
    if args.sitl_replay_actuators:
        config["safety"]["require_operator_start"] = True
    if args.sitl_replay_actuators:
        print(
            "[SITL replay] OPEN-LOOP: every video frame drives a command update; "
            "live SITL heading is excluded from mission decisions. Map track is "
            "not the video's course."
        )

    # Diagnostik koneksi berhenti setelah membaca heartbeat/RC/servo; tidak membuka kamera.
    if args.check_connection:
        progress.stage("Mencari MAVLink dan menunggu heartbeat autopilot (baca-saja)")
        link = MavlinkLink(config["mavlink"])
        try:
            progress.stage("Mengumpulkan heartbeat, baterai, RC input, dan output servo")
            if args.sitl and (link.autopilot_id != 3 or link.vehicle_type_id not in (10, 11)):
                raise RuntimeError("SITL endpoint is not reporting an ArduPilot Rover/Boat heartbeat")
            if args.sitl:
                profile_parameters = link.verify_sitl_boat_profile()
                print(f"Canonical motorboat steering/throttle profile OK "
                      f"({len(profile_parameters)} read-only parameters)")
            telemetry = link.collect_diagnostics()
            autopilots = {3: "ArduPilot", 12: "PX4"}
            autopilot = autopilots.get(telemetry.autopilot_id, str(telemetry.autopilot_id))
            print("Heartbeat terverifikasi; mode pemeriksaan hanya membaca dan tidak mengirim RC override.")
            print(f"Autopilot ID/name: {telemetry.autopilot_id}/{autopilot}; "
                  f"vehicle type: {telemetry.vehicle_type_id}; firmware: {telemetry.firmware_version or 'unavailable'}")
            print(f"Custom mode: {telemetry.custom_mode}; battery: {telemetry.battery_remaining_pct}%")
            print(f"RC input PWM: {telemetry.rc_channels or 'not received'}")
            print(f"Servo output PWM: {telemetry.servo_outputs or 'not received'}")
            progress.finish("Pemeriksaan koneksi selesai; tidak ada perintah aktuator dikirim")
        finally:
            link.close()
        return 0

    if args.dry_run:
        print("Dry-run: aktuator nonaktif dan tampilan grafis dimatikan.")
    camera_index = None
    # Gunakan video untuk replay, atau buka kamera fisik untuk mode live.
    if args.video:
        progress.stage(f"Membuka sumber video: {args.video}")
        capture = cv2.VideoCapture(args.video)
        if not capture.isOpened():
            reason = f"Tidak dapat membuka video: {args.video}"
            _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], reason)
            raise RuntimeError(reason)
    else:
        index = args.camera if args.camera is not None else config["camera"]["index"]
        progress.stage(f"Mencari kamera (pilihan: {index})")
        try:
            capture, camera_index = open_camera(
                index, config["camera"]["width"], config["camera"]["height"],
                config["camera"]["fps"], return_index=True,
                exposure=config["camera"].get("exposure"),
            )
        except Exception as error:
            _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], str(error))
            raise

    try:
        # Buat backend setelah sumber frame tersedia agar kegagalan bisa dibersihkan.
        progress.stage(f"Menyiapkan backend persepsi: {config['perception']['backend']}")
        detector = create_detector(config)
    except Exception as error:
        capture.release()
        _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], str(error))
        raise
    reconnect_attempts = config["camera"].get("reconnect_attempts", 3)
    if args.video:
        replay_sample_rate = None
        if args.sitl_replay_actuators:
            # Laju tetap dari config bila ada; jika null pakai FPS asli video (setiap frame).
            replay_sample_rate = (
                config["perception"].get("replay_sample_rate_hz")
                or video_source_fps(capture, config["camera"]["fps"])
            )
        camera_stream = VideoFileFrames(
            capture, config["camera"]["fps"], sample_rate_hz=replay_sample_rate)
        runtime_control_rate_hz = config["perception"]["control_rate_hz"]
        if args.sitl_replay_actuators:
            runtime_control_rate_hz = (
                camera_stream.sample_rate_hz or runtime_control_rate_hz
            )
            print(
                f"[SITL replay] Sampling frame sumber pada "
                f"{runtime_control_rate_hz:.2f} Hz (FPS video {camera_stream.fps:.2f}); "
                f"atur perception.replay_sample_rate_hz di config."
            )
    else:
        reopen = None
        if reconnect_attempts > 0:
            reopen = lambda: open_camera(  # noqa: E731 - small closure for the camera thread
                camera_index, config["camera"]["width"], config["camera"]["height"],
                config["camera"]["fps"], exposure=config["camera"].get("exposure"),
            )
        camera_stream = LatestFrameCamera(
            capture, reopen=reopen,
            reconnect_attempts=reconnect_attempts,
            reconnect_delay_s=config["camera"].get("reconnect_delay_s", 0.5),
        )
        runtime_control_rate_hz = config["perception"]["control_rate_hz"]
    actuator_rate_hz = config["mavlink"]["command_rate_hz"]
    if args.sitl_replay_actuators and camera_stream.sample_rate_hz is not None:
        actuator_rate_hz = max(actuator_rate_hz, camera_stream.sample_rate_hz)
    progress.stage("Menunggu frame kamera pertama untuk pemeriksaan awal")
    first_frame = camera_stream.read(config["safety"]["frame_timeout_s"])
    if not first_frame[0]:
        camera_stream.close()
        reason = "Preflight gagal: kamera tidak menghasilkan frame baru"
        _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], reason)
        raise RuntimeError(reason)
    first_frame = (
        first_frame[0],
        resize_frame(first_frame[1], config["camera"]["width"], config["camera"]["height"]),
        first_frame[2],
    )
    progress.stage("Warm-up model persepsi (frame ini tidak dipakai untuk navigasi)")
    warmup_elapsed = _warmup_detector(detector, first_frame[1])
    progress.finish(f"Warm-up selesai dalam {warmup_elapsed:.2f} s")
    mission, controller = MissionController(config), AdaptiveController(config)
    tracker = ObjectTracker(config["mission"]["gate_missing_frames"])
    safety = SafetyMonitor(config)
    link = None
    sitl_prearmed = False
    if args.enable_actuators:
        # Link MAVLink dan preflight hanya diperlukan bila operator meminta output RC.
        progress.stage("Membuka MAVLink dan memeriksa preflight keselamatan")
        if args.sitl:
            print(
                "Aktuator SITL aktif. Setelah Enter, SITL yang belum ARM akan "
                "diminta ARM; SITL yang sudah ARM dilanjutkan."
            )
        else:
            print(
                "Aktuator live aktif. Setelah auto-check dan preflight, tekan "
                "Enter hanya jika kapal dan area uji siap."
            )
        try:
            link = MavlinkLink(config["mavlink"])
        except Exception as error:
            camera_stream.close()
            mission.mark_preflight(False, "MAVLink tidak dapat dibuka")
            _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], str(error))
            raise
        if args.sitl and (link.autopilot_id != 3 or link.vehicle_type_id not in (10, 11)):
            link.close()
            camera_stream.close()
            reason = "SITL endpoint is not reporting an ArduPilot Rover/Boat heartbeat"
            mission.mark_preflight(False, reason)
            _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], reason)
            raise RuntimeError(reason)
        if args.sitl:
            progress.stage("Memeriksa profil motorboat steering/throttle ArduRover (read-only)")
            try:
                profile_parameters = link.verify_sitl_boat_profile()
            except (TimeoutError, ValueError, ConnectionError) as error:
                link.close()
                camera_stream.close()
                reason = str(error)
                mission.mark_preflight(False, reason)
                _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], reason)
                raise RuntimeError(reason) from error
            print(f"[mavlink] Canonical motorboat steering/throttle profile OK "
                  f"({len(profile_parameters)} read-only parameters)")
        else:
            progress.stage("Mendeteksi mapping RC/servo dan kalibrasi autopilot (read-only)")
            try:
                live_mapping = link.auto_configure_live_boat(config)
            except (TimeoutError, ValueError, ConnectionError) as error:
                link.close()
                camera_stream.close()
                reason = str(error)
                mission.mark_preflight(False, reason)
                _record_preflight_abort(
                    PROJECT_ROOT / config["safety"]["log_directory"], reason,
                )
                raise RuntimeError(
                    f"Mapping aktuator live tidak dapat diverifikasi: {reason}"
                ) from error
            steering_outputs = "/".join(
                map(str, live_mapping["steering_servo_outputs"]),
            )
            throttle_outputs = "/".join(
                map(str, live_mapping["throttle_servo_outputs"]),
            )
            print(
                "[mavlink] Mapping terdeteksi: "
                f"RC{live_mapping['steering_rc_channel']} -> "
                f"SERVO{steering_outputs} steering, "
                f"RC{live_mapping['throttle_rc_channel']} -> "
                f"SERVO{throttle_outputs} throttle."
            )
            print(
                "[mavlink] Kalibrasi RC steering "
                f"{live_mapping['steering_rc_min']}/"
                f"{live_mapping['steering_rc_trim']}/"
                f"{live_mapping['steering_rc_max']}; throttle "
                f"{live_mapping['throttle_rc_min']}/"
                f"{live_mapping['throttle_rc_trim']}/"
                f"{live_mapping['throttle_rc_max']} (MIN/TRIM/MAX)."
            )
            print(
                "[mavlink] Kalibrasi RC MIN/TRIM/MAX dimuat ke konfigurasi "
                "runtime. Tidak ada parameter autopilot yang diubah."
            )
            print(
                "[safety] Pemeriksaan ini membaca konfigurasi, bukan kabel atau "
                "arah dorong fisik; Enter tetap menjadi konfirmasi operator."
            )
        deadline = time.monotonic() + config["safety"]["preflight_timeout_s"]
        # Tunggu heartbeat dan telemetry baterai sampai syarat lulus atau timeout.
        while True:
            progress.update(
                "Preflight",
                config["safety"]["preflight_timeout_s"] - max(0.0, deadline - time.monotonic()),
                config["safety"]["preflight_timeout_s"],
                "menunggu heartbeat/baterai",
            )
            telemetry = link.poll_telemetry()
            failures = safety.check_preflight(telemetry)
            if not failures:
                break
            if time.monotonic() >= deadline:
                link.send_rc(config["control"]["steering_pwm_center"], config["control"]["throttle_pwm_stop"])
                link.close()
                camera_stream.close()
                reason = "; ".join(failures)
                mission.mark_preflight(False, reason)
                _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], reason)
                raise RuntimeError("Preflight gagal: " + reason)
            time.sleep(0.1)
        telemetry = link.poll_telemetry()
        if telemetry.manual_override_active:
            link.close()
            camera_stream.close()
            reason = "Operator manual override aktif sebelum start; kendali otomatis dibatalkan"
            mission.mark_preflight(False, reason)
            _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], reason)
            raise RuntimeError(reason)
        if telemetry.armed is None:
            link.close()
            camera_stream.close()
            reason = "Autopilot heartbeat tidak melaporkan status ARM"
            mission.mark_preflight(False, reason)
            _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], reason)
            raise RuntimeError(reason)
        if telemetry.armed:
            if args.sitl_replay_actuators:
                sitl_prearmed = True
                print("[mavlink] SITL sudah ARM; akan melanjutkan tanpa mengirim perintah ARM.")
            else:
                link.close()
                camera_stream.close()
                reason = "Kendaraan sudah ARM sebelum konfirmasi operator; DISARM manual lalu mulai ulang"
                mission.mark_preflight(False, reason)
                _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], reason)
                raise RuntimeError(reason)
        if not args.start and (args.enable_actuators or config["safety"]["require_operator_start"]):
            progress.stage("Preflight lulus; menunggu operator menyatakan siap")
            try:
                prompt = (
                    "Preflight lulus. Pastikan area aman, lalu tekan Enter untuk melanjutkan misi SITL yang sudah ARM... "
                    if sitl_prearmed else
                    "Preflight lulus. Pastikan area aman, lalu tekan Enter untuk ARM dan memulai... "
                )
                input(prompt)
            except (EOFError, KeyboardInterrupt):
                link.close()
                camera_stream.close()
                raise
        telemetry = link.poll_telemetry()
        start_failures = safety.check_preflight(telemetry)
        replay_mode_error = (
            _sitl_replay_mode_error(telemetry.custom_mode)
            if args.sitl_replay_actuators else None
        )
        if args.sitl_replay_actuators:
            speed = telemetry.speed_mps
            speed_text = f"{speed:.3f} m/s" if speed is not None else "tidak tersedia"
            print(f"[mavlink] Kecepatan awal SITL: {speed_text} (diagnostik; tidak membatasi start)")
        arm_state_error = _start_arm_state_error(
            telemetry.armed, sitl_prearmed, args.sitl_replay_actuators)
        if (start_failures or not telemetry.heartbeat_ok or arm_state_error is not None
                or telemetry.manual_override_active or replay_mode_error):
            link.close()
            camera_stream.close()
            reason = (
                "; ".join(start_failures) or replay_mode_error
                or arm_state_error
                or "Status heartbeat berubah atau operator takeover aktif sebelum perintah start"
            )
            mission.mark_preflight(False, reason)
            _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], reason)
            raise RuntimeError(reason)
    if args.video:
        # Setup, model warm-up, and operator confirmation must not consume video time.
        try:
            camera_stream.restart()
        except Exception:
            if link:
                link.close()
            camera_stream.close()
            raise
    if link:
        try:
            link.start_background(actuator_rate_hz,
                                  config["safety"]["command_timeout_s"],
                                  config["control"]["steering_pwm_center"],
                                  config["control"]["throttle_pwm_stop"])
            # Kirim netral terlebih dahulu agar autopilot menerima RC aman sebelum ARM.
            link.send_rc(config["control"]["steering_pwm_center"],
                         config["control"]["throttle_pwm_stop"])
            time.sleep(1.0 / actuator_rate_hz)
            if sitl_prearmed:
                print("[mavlink] Misi dimulai tanpa mengubah status ARM SITL.")
            else:
                link.set_armed(True, config["safety"]["preflight_timeout_s"])
        except Exception as error:
            link.close()
            camera_stream.close()
            reason = (
                f"Auto-ARM gagal atau status ARM tidak terkonfirmasi: {error}; "
                "periksa status kendaraan dan lakukan DISARM manual bila perlu"
            )
            mission.mark_preflight(False, reason)
            _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], reason)
            raise RuntimeError(reason) from error
    # Mulai timer misi setelah warm-up dan prompt operator selesai.
    mission_started_at = time.monotonic()
    mission.start(mission_started_at)
    mission.mark_preflight(True, "")
    progress.stage("Misi berjalan: kamera -> persepsi -> tracking -> FSM -> kontrol")

    log_dir = PROJECT_ROOT / config["safety"]["log_directory"]
    log_dir.mkdir(parents=True, exist_ok=True)
    log_path = log_dir / time.strftime("run_%Y%m%d_%H%M%S.csv")
    log_file = log_path.open("w", newline="", encoding="utf-8")
    logger = csv.writer(log_file)
    logger.writerow(["elapsed_s", "state", "gates", "target", "target_x", "steering_pwm", "throttle_pwm",
                     "target_zone", "kp", "kd", "heading_deg", "speed_mps", "battery_pct",
                     "recovery_level", "frame_age_ms", "inference_ms", "loop_ms",
                     "fresh_detections", "tracked_detections", "photo_taken", "reason",
                     "target_distance_m", "frame_timestamp", "telemetry_timestamp", "sync_offset_ms",
                     "rc_channels", "servo_outputs"])
    print(f"Log: {log_file.name}; tekan q/Esc untuk SAFE_STOP")
    interrupted = False

    def stop_signal(_signum, _frame):
        nonlocal interrupted
        interrupted = True

    signal.signal(signal.SIGINT, stop_signal)
    signal.signal(signal.SIGTERM, stop_signal)
    previous_time = mission_started_at
    fps_counter = FpsCounter()
    pending_frame = None
    rejected_since = None
    video_writer = None
    stop_recorded = False
    operator_took_over = False
    # Keep decision sampling independent of CPU speed; actuator mode stops if
    # the configured cadence (or video source cadence for SITL) cannot be sustained.
    control_period_s = 1.0 / runtime_control_rate_hz
    next_control_at = time.monotonic()
    consecutive_control_overruns = 0
    safety.last_buoy_seen_at = mission_started_at

    def log_failsafe(reason: str, now: float, frame_age_ms: float | None = None,
                     inference_ms: float = 0.0, loop_ms: float = 0.0) -> None:
        nonlocal stop_recorded
        decision_now = (
            mission_started_at + camera_stream.media_time_s
            if args.sitl_replay_actuators else now
        )
        decision = mission.safe_stop(reason, decision_now)
        telemetry = link.poll_telemetry() if link else VehicleTelemetry(heartbeat_ok=True, timestamp=now)
        center = config["control"]["steering_pwm_center"]
        stop = config["control"]["throttle_pwm_stop"]
        if link:
            link.send_rc(center, stop)
        else:
            print(f"[SAFE_STOP] {reason}")
        logger.writerow([round(decision_now - mission.started_at, 3), decision.state.value, mission.gates_passed,
                         "", None, center, stop, None, config["control"]["kp"], config["control"]["kd"],
                         telemetry.heading_deg, telemetry.speed_mps,
                         telemetry.battery_remaining_pct, 0,
                         frame_age_ms, round(inference_ms, 2), round(loop_ms, 2), 0, 0,
                         int(mission.photo_taken), reason, "", round(now, 3),
                         round(telemetry.timestamp, 3), "",
                         json.dumps(telemetry.rc_channels), json.dumps(telemetry.servo_outputs)])
        stop_recorded = True

    try:
        # VideoFileFrames already paces SITL replay; do not add a second frame-rate wait.
        while not interrupted:
            next_control_at = _wait_for_control_cycle(
                next_control_at,
                control_period_s,
                frame_clocked=args.sitl_replay_actuators,
            )
            if pending_frame is not None:
                ok, frame, frame_time = pending_frame
                pending_frame = None
            else:
                ok, frame, frame_time = camera_stream.read(config["safety"]["frame_timeout_s"])
            now = time.monotonic()
            # Frame basi atau kamera gagal adalah kondisi stop, bukan input untuk steering.
            if not ok or frame is None or now - frame_time > config["safety"]["frame_timeout_s"]:
                if args.video and mission.state.value == "DONE":
                    break
                frame_age_ms = (now - frame_time) * 1000 if frame_time else None
                log_failsafe("camera frame timeout/read failed", now, frame_age_ms,
                             loop_ms=(now - previous_time) * 1000)
                break
            content_rect = frame_content_rect(
                frame.shape, config["camera"]["width"], config["camera"]["height"])
            frame = resize_frame(frame, config["camera"]["width"], config["camera"]["height"])
            inference_started = time.monotonic()
            # Jalur utama per frame: persepsi segar -> tracker -> sinkronisasi telemetry -> FSM.
            fresh_detections = detector.detect(frame)
            inference_elapsed = time.monotonic() - inference_started
            now = time.monotonic()
            if now - frame_time > config["safety"]["frame_timeout_s"]:
                log_failsafe("frame became stale during inference", now,
                             (now - frame_time) * 1000, inference_elapsed * 1000,
                             (now - previous_time) * 1000)
                break
            if getattr(detector, "last_frame_rejected", False):
                reject_time = (
                    mission_started_at + camera_stream.media_time_s
                    if args.sitl_replay_actuators else now
                )
                rejected_since = rejected_since or reject_time
                if reject_time - rejected_since > config["hsv"].get("max_rejected_s", 3.0):
                    log_failsafe("camera overexposed beyond allowed window", now,
                                 (now - frame_time) * 1000, inference_elapsed * 1000,
                                 (now - previous_time) * 1000)
                    break
                continue
            rejected_since = None
            decision_now = (
                mission_started_at + camera_stream.media_time_s
                if args.sitl_replay_actuators else now
            )
            missing_buoy_error = (
                None if mission.state.value in ("DONE", "SAFE_STOP")
                else safety.check_buoy_visibility(fresh_detections, decision_now)
            )
            if missing_buoy_error:
                if args.video:
                    mission.safe_stop(missing_buoy_error, decision_now)
                else:
                    log_failsafe(missing_buoy_error, now,
                                 (now - frame_time) * 1000, inference_elapsed * 1000,
                                 (now - previous_time) * 1000)
                    break
            detections = tracker.update(fresh_detections)
            telemetry_now = link.poll_telemetry() if link else VehicleTelemetry(heartbeat_ok=True, timestamp=now)
            telemetry = telemetry_now
            # Offset positif berarti snapshot telemetry lebih baru daripada frame.
            sync_offset_ms = (telemetry_now.timestamp - frame_time) * 1000
            if link:
                synced = link.telemetry_at(frame_time)
                if synced is not None:
                    telemetry = synced
                    sync_offset_ms = (synced.timestamp - frame_time) * 1000
            decision_telemetry = _camera_navigation_telemetry(telemetry)
            decision = mission.step(
                detections, frame, decision_now,
                heading_deg=decision_telemetry.heading_deg,
                content_rect=content_rect,
            )
            dt, previous_time = now - previous_time, now
            controller_dt = (
                1.0 / runtime_control_rate_hz if args.sitl_replay_actuators else dt
            )
            # Monitor tiga siklus lambat berurutan; satu spike saja tidak langsung stop.
            consecutive_control_overruns = _update_control_overrun_streak(
                _control_overrun_duration_s(
                    dt,
                    now - frame_time,
                    frame_clocked=args.sitl_replay_actuators,
                ),
                control_period_s,
                consecutive_control_overruns,
            )
            if args.enable_actuators and consecutive_control_overruns >= 3:
                reason = (
                    f"control loop missed {1 / control_period_s:.0f} Hz budget "
                    "for 3 consecutive frames"
                )
                print(f"[safety] {reason}; entering SAFE_STOP")
                decision = mission.safe_stop(reason, decision_now)
            if args.video and missing_buoy_error:
                decision = replace(decision, reason=missing_buoy_error)
            if link and not telemetry_now.heartbeat_ok:
                # Coba satu reconnect; jika heartbeat tetap hilang, hentikan misi.
                print("[mavlink] Heartbeat lost; attempting reconnect...")
                if link.reconnect():
                    telemetry_now = link.poll_telemetry()
                    synced = link.telemetry_at(frame_time)
                    telemetry = synced or telemetry_now
                    sync_offset_ms = (telemetry.timestamp - frame_time) * 1000
                if not telemetry_now.heartbeat_ok:
                    decision = mission.safe_stop("MAVLink heartbeat lost", decision_now)
                else:
                    print("[mavlink] Reconnected; resuming mission")
            safety_error = safety.check_runtime(telemetry_now, now) if link else None
            if safety_error:
                decision = mission.safe_stop(safety_error, decision_now)
            if link and telemetry_now.manual_override_active and not operator_took_over:
                # The plan requires manual takeover to regain authority, so stop
                # overriding and release the RC channels to the pilot.
                link.hand_over_control()
                operator_took_over = True
                print("[safety] Operator manual override; RC control released to pilot")
            recovery = safety.recover(
                decision, fresh_detections, decision_telemetry,
                decision_now, frame.shape[1])
            obstacle = None
            if decision.state.value != "SAFE_STOP":
                obstacle = safety.avoid_obstacle(
                    decision, fresh_detections, frame.shape, decision_now)
            if obstacle is not None and obstacle.stop:
                decision = mission.safe_stop(obstacle.reason, decision_now)
            elif obstacle is not None:
                decision = replace(decision, target_x=obstacle.target_x,
                                   speed_hint=obstacle.speed_hint, reason=obstacle.reason)
                recovery = replace(recovery, level=obstacle.level)
            elif recovery.stop and recovery.reason != "no initial visual target":
                decision = mission.safe_stop(recovery.reason, decision_now)
            elif recovery.target_x is not None or recovery.reason == "no initial visual target":
                decision = replace(decision, target_x=recovery.target_x,
                                   speed_hint=recovery.speed_hint, reason=recovery.reason)
            command = controller.compute(decision, detections, frame.shape, controller_dt)
            stall = safety.stall_response(command.throttle_pwm, telemetry, now) if link else None
            if stall and (stall.stop or stall.reverse):
                reason = stall.reason or "reverse recovery is disabled"
                decision = mission.safe_stop(reason, decision_now)
                command = controller.compute(
                    decision, detections, frame.shape, controller_dt)
            target_zone = None
            if decision.target_x is not None:
                zone_scale = frame.shape[1] / config["control"]["frame_width"]
                target_zone = int(classify_x(
                    decision.target_x,
                    config["control"]["zone_left_x"] * zone_scale,
                    config["control"]["zone_center_x"] * zone_scale,
                    config["control"]["zone_right_x"] * zone_scale,
                ))
            if link and not operator_took_over:
                # SAFE_STOP mengirim neutral; selain itu kirim perintah hasil controller.
                if decision.state.value == "SAFE_STOP":
                    link.send_rc(config["control"]["steering_pwm_center"], config["control"]["throttle_pwm_stop"])
                else:
                    link.send_rc(command.steering_pwm, command.throttle_pwm)
            else:
                progress.update(
                    "Dry-run" if args.dry_run else "Run tanpa aktuator",
                    decision_now - mission_started_at,
                    detail=f"state={decision.state.value}, gate={mission.gates_passed}/"
                    f"{config['mission']['gates_required']}, deteksi={len(fresh_detections)}, "
                    f"recovery={recovery.level}, steer={command.steering_pwm}, "
                    f"throttle={command.throttle_pwm}, loop={1 / max(dt, 0.001):.1f} FPS, "
                    f"aksi={decision.reason}",
                )
            if link:
                progress.update(
                    "Misi",
                    decision_now - mission_started_at,
                    detail=f"state={decision.state.value}, gate={mission.gates_passed}/"
                    f"{config['mission']['gates_required']}, deteksi={len(fresh_detections)}, "
                    f"recovery={recovery.level}, loop={1 / max(dt, 0.001):.1f} FPS, "
                    f"aksi={decision.reason}",
                )
            logger.writerow([round(decision_now - mission.started_at, 3), decision.state.value, mission.gates_passed,
                             decision.target_label or "", decision.target_x,
                             command.steering_pwm, command.throttle_pwm, target_zone,
                             config["control"]["kp"], config["control"]["kd"],
                             telemetry.heading_deg, telemetry.speed_mps,
                             telemetry.battery_remaining_pct, recovery.level,
                             round((now - frame_time) * 1000, 2),
                             round(inference_elapsed * 1000, 2), round(dt * 1000, 2),
                             len(fresh_detections), sum(item.tracked for item in detections),
                             int(mission.photo_taken), decision.reason,
                             "" if decision.distance_m is None else round(decision.distance_m, 2),
                             round(frame_time, 3), round(telemetry.timestamp, 3),
                             round(sync_offset_ms, 2),
                             json.dumps(telemetry.rc_channels),
                             json.dumps(telemetry.servo_outputs)])
            if decision.state.value == "SAFE_STOP":
                stop_recorded = True
            if args.sitl_replay_actuators and decision.state.value == "SAFE_STOP":
                break
            if (link and decision.stop and decision.state.value == "DONE"
                    and not operator_took_over):
                # Tahan throttle netral sebentar sebelum meminta autopilot DISARM.
                link.send_rc(config["control"]["steering_pwm_center"],
                             config["control"]["throttle_pwm_stop"])
                time.sleep(config["safety"].get("finish_neutral_hold_s", 1.0))
                try:
                    link.set_armed(False, config["safety"]["preflight_timeout_s"])
                except Exception as error:
                    raise RuntimeError(
                        f"Misi DONE tetapi autopilot tidak mengonfirmasi DISARM: {error}"
                    ) from error
                print("[mavlink] Misi selesai; DISARM dikonfirmasi oleh autopilot")
                break
            if (decision.stop and decision.state.value in ("DONE", "SAFE_STOP")
                    and not args.video):
                break
            if not args.no_display or config["safety"]["save_video"]:
                zone_scale = frame.shape[1] / config["control"]["frame_width"]
                distances = detection_distances(
                    detections, frame.shape[1], config["camera"], config["mission"])
                draw_overlay(
                    frame, detections, decision, command,
                    fps=fps_counter.update(now),
                    speed_mps=telemetry.speed_mps,
                    heading_deg=telemetry.heading_deg,
                    battery_pct=telemetry.battery_remaining_pct,
                    servo_outputs=telemetry.servo_outputs,
                    rc_channels=telemetry.rc_channels,
                    inference_ms=inference_elapsed * 1000,
                    loop_ms=dt * 1000,
                    zone=target_zone,
                    gates=mission.gates_passed,
                    sync_offset_ms=sync_offset_ms,
                    center_x=config["control"]["center_x"] * zone_scale,
                    zone_left_x=config["control"]["zone_left_x"] * zone_scale,
                    zone_center_x=config["control"]["zone_center_x"] * zone_scale,
                    zone_right_x=config["control"]["zone_right_x"] * zone_scale,
                    distances=distances,
                    reason=decision.reason,
                )
                if config["safety"]["save_video"]:
                    if video_writer is None:
                        video_path = log_dir / (log_path.stem + ".mp4")
                        height, width = frame.shape[:2]
                        writer_fps = _video_writer_fps(
                            camera_stream, config["camera"]["fps"])
                        video_writer = create_mp4_writer(
                            video_path, writer_fps, (width, height))
                    video_writer.write(frame)
                if not args.no_display:
                    cv2.imshow("USV mission", frame)
                    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                        log_failsafe("operator requested stop", time.monotonic(),
                                     (time.monotonic() - frame_time) * 1000,
                                     inference_elapsed * 1000, dt * 1000)
                        break
    finally:
        # Pastikan link/kamera/file ditutup meski loop berhenti karena error atau sinyal.
        pending_error = sys.exc_info()[1]
        shutdown_error = None
        if interrupted and not stop_recorded:
            log_failsafe("operator interrupt requested stop", time.monotonic())
        if link and not operator_took_over:
            try:
                if args.sitl_replay_actuators:
                    if _finish_sitl_replay(link, config):
                        print("[mavlink] SITL replay ended; DISARM confirmed by autopilot")
                else:
                    link.send_rc(
                        config["control"]["steering_pwm_center"],
                        config["control"]["throttle_pwm_stop"],
                    )
            except Exception as error:
                shutdown_error = error
            finally:
                link.close()
        camera_stream.close()
        if video_writer is not None:
            video_writer.release()
        log_file.close()
        transitions_path = log_dir / (log_path.stem + ".transitions.csv")
        with transitions_path.open("w", newline="", encoding="utf-8") as transitions_file:
            transitions_log = csv.writer(transitions_file)
            transitions_log.writerow(["elapsed_s", "from_state", "to_state", "reason"])
            for transition in mission.transitions:
                transitions_log.writerow([
                    round(transition.at - mission.started_at, 3),
                    transition.previous.value,
                    transition.current.value,
                    transition.reason,
                ])
        cv2.destroyAllWindows()
        if shutdown_error is not None:
            if args.sitl_replay_actuators:
                message = (
                    "Could not confirm DISARM after local SITL replay; "
                    f"check Mission Planner manually: {shutdown_error}"
                )
            else:
                message = f"Could not send neutral RC command during shutdown: {shutdown_error}"
            if pending_error is None:
                raise RuntimeError(message) from shutdown_error
            print(f"[mavlink] {message}", file=sys.stderr)
    progress.finish(
        f"Run selesai: state={mission.state.value}, gate={mission.gates_passed}/"
        f"{config['mission']['gates_required']}, foto_sy={'ya' if mission.photo_taken else 'tidak'}; "
        f"log {log_path}"
    )
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as error:
        print(f"[fatal] {error}", file=sys.stderr)
        raise SystemExit(1)
