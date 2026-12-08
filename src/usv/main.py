import argparse
import csv
from dataclasses import replace
import signal
import sys
import time
from pathlib import Path

import cv2

from usv.config import PROJECT_ROOT, apply_sitl_profile, load_config
from usv.color_perception import HSVColorDetector
from usv.control import ActuatorCommand, AdaptiveController
from usv.distance import detection_distances
from usv.hardware import LatestFrameCamera, MavlinkLink, VideoFileFrames, open_camera
from usv.mission import MissionController
from usv.overlay import FpsCounter, draw_overlay
from usv.perception import OpenVinoDetector
from usv.progress import ProgressReporter
from usv.safety import SafetyMonitor
from usv.tracking import ObjectTracker
from usv.types import VehicleTelemetry
from usv.zones import classify_x


def _record_preflight_abort(log_dir: Path, reason: str) -> Path:
    log_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("preflight_%Y%m%d_%H%M%S")
    path = log_dir / f"{stamp}_{time.time_ns() % 1_000_000_000:09d}.transitions.csv"
    with path.open("w", newline="", encoding="utf-8") as transitions_file:
        transitions_log = csv.writer(transitions_file)
        transitions_log.writerow(["elapsed_s", "from_state", "to_state", "reason"])
        transitions_log.writerow([0.0, "PREFLIGHT", "ABORT", reason])
    return path


def main() -> int:
    parser = argparse.ArgumentParser(description="Vision-guided USV mission runner")
    parser.add_argument("--config")
    parser.add_argument("--camera", help="Camera index; auto-scans 0..9 by default")
    parser.add_argument("--video", help="Recorded video for replay")
    parser.add_argument("--backend", choices=("openvino", "hsv"),
                        help="Perception backend; default is configured backend")
    parser.add_argument("--connection", help="MAVLink port or URL; default auto")
    parser.add_argument("--sitl", action="store_true",
                        help="Use ArduRover SITL profile; defaults to local TCP 5762 (remote TCP:IP:5762 allowed)")
    parser.add_argument("--check-connection", action="store_true", help="Scan ports and verify heartbeat without camera or RC output")
    parser.add_argument("--enable-actuators", action="store_true", help="Enable RC override output; never auto-arms")
    parser.add_argument("--start", action="store_true", help="Skip the operator-ready prompt")
    parser.add_argument("--dry-run", action="store_true",
                        help="Headless non-actuator run; prints commands and implies --no-display")
    parser.add_argument("--no-display", action="store_true")
    parser.add_argument("--save-video", action="store_true",
                        help="Save the annotated camera/replay feed to output/logs/run_*.mp4")
    args = parser.parse_args()
    progress = ProgressReporter()
    if args.video and args.enable_actuators:
        parser.error("--video cannot be combined with --enable-actuators")
    if args.dry_run and args.enable_actuators:
        parser.error("--dry-run cannot be combined with --enable-actuators")
    if args.dry_run:
        # Default already never sends actuator output; dry-run additionally
        # guarantees a headless run so it can be used on a terminal/CI host.
        args.no_display = True
    if args.sitl and args.connection and (
            not args.connection.startswith("tcp:") or not args.connection.endswith(":5762")):
        parser.error("--sitl accepts only a TCP SITL endpoint on port 5762")
    progress.stage("Memuat dan memvalidasi konfigurasi")
    config = load_config(args.config)
    if args.sitl:
        apply_sitl_profile(config)
    if args.backend:
        config["perception"]["backend"] = args.backend
    if args.connection:
        config["mavlink"]["connection"] = args.connection
    if args.save_video:
        config["safety"]["save_video"] = True
    if args.enable_actuators and not config["mavlink"]["mapping_confirmed"]:
        parser.error("actuators are locked until verified RC channels/PWM are recorded and mavlink.mapping_confirmed is true")

    if args.check_connection:
        progress.stage("Mencari MAVLink dan menunggu heartbeat autopilot (baca-saja)")
        link = MavlinkLink(config["mavlink"])
        try:
            progress.stage("Mengumpulkan heartbeat, GPS, baterai, RC input, dan output servo")
            if args.sitl and (link.autopilot_id != 3 or link.vehicle_type_id not in (10, 11)):
                raise RuntimeError("SITL endpoint is not reporting an ArduPilot Rover/Boat heartbeat")
            telemetry = link.collect_diagnostics()
            autopilots = {3: "ArduPilot", 12: "PX4"}
            autopilot = autopilots.get(telemetry.autopilot_id, str(telemetry.autopilot_id))
            print("Heartbeat terverifikasi; mode pemeriksaan hanya membaca dan tidak mengirim RC override.")
            print(f"Autopilot ID/name: {telemetry.autopilot_id}/{autopilot}; "
                  f"vehicle type: {telemetry.vehicle_type_id}; firmware: {telemetry.firmware_version or 'unavailable'}")
            print(f"Custom mode: {telemetry.custom_mode}; GPS fix: {telemetry.gps_fix_type}; "
                  f"HDOP: {telemetry.hdop}; battery: {telemetry.battery_remaining_pct}%")
            print(f"RC input PWM: {telemetry.rc_channels or 'not received'}")
            print(f"Servo output PWM: {telemetry.servo_outputs or 'not received'}")
            progress.finish("Pemeriksaan koneksi selesai; tidak ada perintah aktuator dikirim")
        finally:
            link.close()
        return 0

    if args.dry_run:
        print("Dry-run: aktuator nonaktif dan tampilan grafis dimatikan.")
    camera_index = None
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
        if config["perception"]["backend"] == "openvino":
            model_path = Path(config["model"]["xml"])
            if not model_path.is_absolute():
                model_path = PROJECT_ROOT / model_path
            progress.stage(f"Memuat model OpenVINO di CPU: {model_path}")
            detector = OpenVinoDetector(model_path, config["model"]["input_size"],
                                        config["model"]["confidence"], config["model"]["nms_iou"])
        else:
            progress.stage("Menyiapkan detektor HSV")
            detector = HSVColorDetector(config)
    except Exception as error:
        capture.release()
        _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], str(error))
        raise
    reconnect_attempts = config["camera"].get("reconnect_attempts", 3)
    if args.video:
        camera_stream = VideoFileFrames(capture, config["camera"]["fps"])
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
    progress.stage("Menunggu frame kamera pertama untuk pemeriksaan awal")
    first_frame = camera_stream.read(config["safety"]["frame_timeout_s"])
    if not first_frame[0]:
        camera_stream.close()
        reason = "Preflight gagal: kamera tidak menghasilkan frame baru"
        _record_preflight_abort(PROJECT_ROOT / config["safety"]["log_directory"], reason)
        raise RuntimeError(reason)
    mission, controller = MissionController(config), AdaptiveController(config)
    tracker = ObjectTracker(config["mission"]["gate_missing_frames"])
    safety = SafetyMonitor(config)
    link = None
    if args.enable_actuators:
        progress.stage("Membuka MAVLink dan memeriksa preflight keselamatan")
        print("Aktuator aktif. Pastikan area aman; ARM harus dilakukan manual di Mission Planner/RC.")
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
        deadline = time.monotonic() + config["safety"]["preflight_timeout_s"]
        while True:
            progress.update(
                "Preflight",
                config["safety"]["preflight_timeout_s"] - max(0.0, deadline - time.monotonic()),
                config["safety"]["preflight_timeout_s"],
                "menunggu heartbeat/GPS/baterai/geofence",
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
        if not args.start and config["safety"]["require_operator_start"]:
            progress.stage("Preflight lulus; menunggu operator menyatakan siap")
            input("Preflight lulus. Tekan Enter saat area aman dan operator siap... ")
        telemetry = link.poll_telemetry()
        safety.establish_home(telemetry)
        link.start_background(config["mavlink"]["command_rate_hz"],
                              config["safety"]["command_timeout_s"],
                              config["control"]["steering_pwm_center"],
                              config["control"]["throttle_pwm_stop"])
    mission.start()
    mission.mark_preflight(True, "")
    progress.stage("Misi berjalan: kamera -> persepsi -> tracking -> FSM -> kontrol")

    log_dir = PROJECT_ROOT / config["safety"]["log_directory"]
    log_dir.mkdir(parents=True, exist_ok=True)
    log_path = log_dir / time.strftime("run_%Y%m%d_%H%M%S.csv")
    log_file = log_path.open("w", newline="", encoding="utf-8")
    logger = csv.writer(log_file)
    logger.writerow(["elapsed_s", "state", "gates", "target", "target_x", "steering_pwm", "throttle_pwm",
                     "target_zone", "kp", "kd", "heading_deg", "latitude", "longitude", "speed_mps", "battery_pct",
                     "recovery_level", "hdop", "frame_age_ms", "inference_ms", "loop_ms",
                     "fresh_detections", "tracked_detections", "photo_taken", "reason",
                     "target_distance_m", "frame_timestamp", "telemetry_timestamp", "sync_offset_ms"])
    print(f"Log: {log_file.name}; tekan q/Esc untuk SAFE_STOP")
    interrupted = False

    def stop_signal(_signum, _frame):
        nonlocal interrupted
        interrupted = True

    signal.signal(signal.SIGINT, stop_signal)
    signal.signal(signal.SIGTERM, stop_signal)
    previous_time = time.monotonic()
    mission_started_at = previous_time
    fps_counter = FpsCounter()
    pending_frame = None
    rejected_since = None
    video_writer = None
    stop_recorded = False

    def log_failsafe(reason: str, now: float, frame_age_ms: float | None = None,
                     inference_ms: float = 0.0, loop_ms: float = 0.0) -> None:
        nonlocal stop_recorded
        decision = mission.safe_stop(reason, now)
        telemetry = link.poll_telemetry() if link else VehicleTelemetry(heartbeat_ok=True, timestamp=now)
        center = config["control"]["steering_pwm_center"]
        stop = config["control"]["throttle_pwm_stop"]
        if link:
            link.send_rc(center, stop)
        else:
            print(f"[SAFE_STOP] {reason}")
        logger.writerow([round(now - mission.started_at, 3), decision.state.value, mission.gates_passed,
                         "", None, center, stop, None, config["control"]["kp"], config["control"]["kd"],
                         telemetry.heading_deg, telemetry.latitude, telemetry.longitude,
                         telemetry.speed_mps, telemetry.battery_remaining_pct, 0, telemetry.hdop,
                         frame_age_ms, round(inference_ms, 2), round(loop_ms, 2), 0, 0,
                         int(mission.photo_taken), reason, "", round(now, 3),
                         round(telemetry.timestamp, 3), ""])
        stop_recorded = True

    try:
        while not interrupted:
            if pending_frame is not None:
                ok, frame, frame_time = pending_frame
                pending_frame = None
            else:
                ok, frame, frame_time = camera_stream.read(config["safety"]["frame_timeout_s"])
            now = time.monotonic()
            if not ok or frame is None or now - frame_time > config["safety"]["frame_timeout_s"]:
                frame_age_ms = (now - frame_time) * 1000 if frame_time else None
                log_failsafe("camera frame timeout/read failed", now, frame_age_ms,
                             loop_ms=(now - previous_time) * 1000)
                break
            inference_started = time.monotonic()
            fresh_detections = detector.detect(frame)
            inference_elapsed = time.monotonic() - inference_started
            now = time.monotonic()
            if now - frame_time > config["safety"]["frame_timeout_s"]:
                log_failsafe("frame became stale during inference", now,
                             (now - frame_time) * 1000, inference_elapsed * 1000,
                             (now - previous_time) * 1000)
                break
            if getattr(detector, "last_frame_rejected", False):
                rejected_since = rejected_since or now
                if now - rejected_since > config["hsv"].get("max_rejected_s", 3.0):
                    log_failsafe("camera overexposed beyond allowed window", now,
                                 (now - frame_time) * 1000, inference_elapsed * 1000,
                                 (now - previous_time) * 1000)
                    break
                continue
            rejected_since = None
            detections = tracker.update(fresh_detections)
            telemetry_now = link.poll_telemetry() if link else VehicleTelemetry(heartbeat_ok=True, timestamp=now)
            telemetry = telemetry_now
            sync_offset_ms = (telemetry_now.timestamp - frame_time) * 1000
            if link:
                synced = link.telemetry_at(frame_time)
                if synced is not None:
                    telemetry = synced
                    sync_offset_ms = (synced.timestamp - frame_time) * 1000
            position = safety.update_position(telemetry, now) if link else None
            gps_position = safety.gps_position(telemetry) if link else None
            decision = mission.step(detections, frame, now, heading_deg=telemetry.heading_deg,
                                    position=position, gps_position=gps_position)
            dt, previous_time = now - previous_time, now
            if link and not telemetry_now.heartbeat_ok:
                print("[mavlink] Heartbeat lost; attempting reconnect...")
                if link.reconnect():
                    telemetry_now = link.poll_telemetry()
                    synced = link.telemetry_at(frame_time)
                    telemetry = synced or telemetry_now
                    sync_offset_ms = (telemetry.timestamp - frame_time) * 1000
                if not telemetry_now.heartbeat_ok:
                    decision = mission.safe_stop("MAVLink heartbeat lost", now)
                else:
                    print("[mavlink] Reconnected; resuming mission")
            safety_error = safety.check_runtime(telemetry_now, now) if link else None
            if safety_error:
                decision = mission.safe_stop(safety_error, now)
            if link and telemetry_now.manual_override_active:
                # The plan requires manual takeover to regain authority, so stop
                # overriding and release the RC channels to the pilot.
                link.hand_over_control()
                print("[safety] Operator manual override; RC control released to pilot")
            recovery = safety.recover(decision, fresh_detections, telemetry, now, frame.shape[1])
            obstacle = None
            if decision.state.value != "SAFE_STOP":
                obstacle = safety.avoid_obstacle(decision, fresh_detections, frame.shape, now)
            if obstacle is not None and obstacle.stop:
                decision = mission.safe_stop(obstacle.reason, now)
            elif obstacle is not None:
                decision = replace(decision, target_x=obstacle.target_x,
                                   speed_hint=obstacle.speed_hint, reason=obstacle.reason)
                recovery = replace(recovery, level=obstacle.level)
            elif recovery.stop and recovery.reason != "no initial visual target":
                decision = mission.safe_stop(recovery.reason, now)
            elif recovery.target_x is not None or recovery.reason == "no initial visual target":
                decision = replace(decision, target_x=recovery.target_x,
                                   speed_hint=recovery.speed_hint, reason=recovery.reason)
            command = controller.compute(decision, detections, frame.shape, dt)
            stall = safety.stall_response(command.throttle_pwm, telemetry, now) if link else None
            if stall and stall.stop:
                decision = mission.safe_stop(stall.reason, now)
                command = controller.compute(decision, detections, frame.shape, dt)
            elif stall and stall.reverse:
                decision = replace(decision, reason=stall.reason)
                command = ActuatorCommand(config["control"]["steering_pwm_center"], stall.throttle_pwm)
            target_zone = None
            if decision.target_x is not None:
                zone_scale = frame.shape[1] / config["control"]["frame_width"]
                target_zone = int(classify_x(
                    decision.target_x,
                    config["control"]["zone_left_x"] * zone_scale,
                    config["control"]["zone_center_x"] * zone_scale,
                    config["control"]["zone_right_x"] * zone_scale,
                ))
            if link:
                if decision.state.value == "SAFE_STOP":
                    link.send_rc(config["control"]["steering_pwm_center"], config["control"]["throttle_pwm_stop"])
                else:
                    link.send_rc(command.steering_pwm, command.throttle_pwm)
            else:
                progress.update(
                    "Dry-run" if args.dry_run else "Run tanpa aktuator",
                    now - mission_started_at,
                    detail=f"state={decision.state.value}, gate={mission.gates_passed}/"
                    f"{config['mission']['gates_required']}, deteksi={len(fresh_detections)}, "
                    f"recovery={recovery.level}, steer={command.steering_pwm}, "
                    f"throttle={command.throttle_pwm}, loop={1 / max(dt, 0.001):.1f} FPS, "
                    f"aksi={decision.reason}",
                )
            if link:
                progress.update(
                    "Misi",
                    now - mission_started_at,
                    detail=f"state={decision.state.value}, gate={mission.gates_passed}/"
                    f"{config['mission']['gates_required']}, deteksi={len(fresh_detections)}, "
                    f"recovery={recovery.level}, loop={1 / max(dt, 0.001):.1f} FPS, "
                    f"aksi={decision.reason}",
                )
            logger.writerow([round(now - mission.started_at, 3), decision.state.value, mission.gates_passed,
                             decision.target_label or "", decision.target_x,
                             command.steering_pwm, command.throttle_pwm, target_zone,
                             config["control"]["kp"], config["control"]["kd"],
                             telemetry.heading_deg, telemetry.latitude, telemetry.longitude,
                             telemetry.speed_mps, telemetry.battery_remaining_pct,
                             recovery.level, telemetry.hdop,
                             round((now - frame_time) * 1000, 2),
                             round(inference_elapsed * 1000, 2), round(dt * 1000, 2),
                             len(fresh_detections), sum(item.tracked for item in detections),
                             int(mission.photo_taken), decision.reason,
                             "" if decision.distance_m is None else round(decision.distance_m, 2),
                             round(frame_time, 3), round(telemetry.timestamp, 3),
                             round(sync_offset_ms, 2)])
            if decision.state.value == "SAFE_STOP":
                stop_recorded = True
            if decision.stop and decision.state.value in ("DONE", "SAFE_STOP"):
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
                        writer_fps = getattr(camera_stream, "fps", config["camera"]["fps"])
                        video_writer = cv2.VideoWriter(str(video_path), cv2.VideoWriter_fourcc(*"mp4v"),
                                                       writer_fps, (width, height))
                    video_writer.write(frame)
                if not args.no_display:
                    cv2.imshow("USV mission", frame)
                    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                        log_failsafe("operator requested stop", time.monotonic(),
                                     (time.monotonic() - frame_time) * 1000,
                                     inference_elapsed * 1000, dt * 1000)
                        break
    finally:
        if interrupted and not stop_recorded:
            log_failsafe("operator interrupt requested stop", time.monotonic())
        if link:
            try:
                link.send_rc(config["control"]["steering_pwm_center"], config["control"]["throttle_pwm_stop"])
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
