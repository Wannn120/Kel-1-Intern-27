import argparse
import csv
import json
import time
from collections import Counter
from pathlib import Path

import cv2

from pymavlink import mavutil

from usv.color_perception import HSVColorDetector
from usv.config import PROJECT_ROOT, apply_sitl_profile, load_config
from usv.control import ActuatorCommand, AdaptiveController
from usv.distance import detection_distances
from usv.geo import distance_m
from usv.hardware import MavlinkLink
from usv.mission import MissionController
from usv.overlay import FpsCounter, draw_overlay
from usv.progress import ProgressReporter
from usv.tracking import ObjectTracker
from usv.types import VehicleTelemetry
from usv.zones import classify_x

ALLOWED_SITL_PORTS = (":5762", ":5763")


def validate_sitl_connection(connection: str) -> str:
    """Restrict actuator playback to local/remote SITL TCP endpoints only."""
    cleaned = connection.strip()
    if not cleaned.startswith("tcp:") or not cleaned.endswith(ALLOWED_SITL_PORTS):
        raise ValueError(
            "sitl_video_driver hanya mengizinkan endpoint TCP SITL pada port 5762/5763 "
            "(mis. tcp:127.0.0.1:5762) agar tidak mengirim video rekaman ke Pixhawk fisik."
        )
    return cleaned


def _build_detector(config: dict, progress: ProgressReporter):
    if config["perception"]["backend"] == "openvino":
        from usv.perception import OpenVinoDetector

        model_path = Path(config["model"]["xml"])
        if not model_path.is_absolute():
            model_path = PROJECT_ROOT / model_path
        progress.stage(f"Memuat model OpenVINO di CPU: {model_path}")
        return OpenVinoDetector(
            model_path,
            config["model"]["input_size"],
            config["model"]["confidence"],
            config["model"]["nms_iou"],
        )
    progress.stage("Menyiapkan detektor HSV")
    return HSVColorDetector(config)


def _channel_value(values: tuple[int | None, ...], channel: int) -> int | None:
    index = channel - 1
    if 0 <= index < len(values):
        return values[index]
    return None


def _configure_sitl_ackermann(link: MavlinkLink, config: dict,
                              progress: ProgressReporter) -> None:
    """Zero RC deadzones and ensure Ackermann Boat/Servo mapping in SITL."""
    if link.connection is None:
        return
    params = (
        ("FRAME_CLASS", 2.0),
        ("SERVO1_FUNCTION", 26.0),
        ("SERVO3_FUNCTION", 70.0),
        ("PILOT_STEER_TYPE", 0.0),
        ("RC1_DZ", 0.0),
        ("RC3_DZ", 0.0),
        ("RC1_MIN", float(config["control"]["steering_pwm_min"])),
        ("RC1_TRIM", float(config["control"]["steering_pwm_center"])),
        ("RC1_MAX", float(config["control"]["steering_pwm_max"])),
        ("RC3_MIN", 1100.0),
        ("RC3_TRIM", float(config["control"]["throttle_pwm_stop"])),
        ("RC3_MAX", 1900.0),
    )
    for name, value in params:
        link.connection.mav.param_set_send(
            link.connection.target_system,
            link.connection.target_component,
            name.encode("ascii"),
            float(value),
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        )
    progress.stage("Parameter SITL diset ke Ackermann Boat (RC1_DZ=0, RC3_DZ=0, SERVO1=26, SERVO3=70)")


def _open_sitl_link(config: dict, connection: str, progress: ProgressReporter) -> MavlinkLink:
    apply_sitl_profile(config)
    config["mavlink"]["connection"] = validate_sitl_connection(connection)
    progress.stage(f"Menghubungkan ke Mission Planner SITL ({config['mavlink']['connection']})")
    link = MavlinkLink(config["mavlink"])
    if link.autopilot_id != 3 or link.vehicle_type_id not in (10, 11):
        link.close()
        raise RuntimeError("Endpoint SITL tidak melaporkan heartbeat ArduPilot Rover/Boat")
    _configure_sitl_ackermann(link, config, progress)
    link.start_background(
        config["mavlink"]["command_rate_hz"],
        config["safety"]["command_timeout_s"],
        config["control"]["steering_pwm_center"],
        config["control"]["throttle_pwm_stop"],
    )
    return link


def _total_distance_m(points: list[tuple[float, float]]) -> float:
    if len(points) < 2:
        return 0.0
    return sum(
        distance_m(lat_a, lon_a, lat_b, lon_b)
        for (lat_a, lon_a), (lat_b, lon_b) in zip(points, points[1:])
    )


def _pace_to(wall_started: float, target_s: float, speed_factor: float) -> None:
    due = wall_started + target_s / speed_factor
    delay = due - time.monotonic()
    if delay > 0:
        time.sleep(delay)


def _telemetry_row_fields(telemetry: VehicleTelemetry | None, steering_ch: int,
                          throttle_ch: int) -> list:
    if telemetry is None:
        return [None, None, None, None, None, None, None, None]
    return [
        "" if telemetry.latitude is None else round(telemetry.latitude, 7),
        "" if telemetry.longitude is None else round(telemetry.longitude, 7),
        "" if telemetry.heading_deg is None else round(telemetry.heading_deg, 2),
        "" if telemetry.speed_mps is None else round(telemetry.speed_mps, 3),
        _channel_value(telemetry.rc_channels, steering_ch),
        _channel_value(telemetry.rc_channels, throttle_ch),
        _channel_value(telemetry.servo_outputs, steering_ch),
        _channel_value(telemetry.servo_outputs, throttle_ch),
    ]


def _drive_from_video(args, config: dict, link: MavlinkLink | None,
                      progress: ProgressReporter) -> dict:
    capture = cv2.VideoCapture(str(args.video))
    if not capture.isOpened():
        raise RuntimeError(f"Unable to open video: {args.video}")
    fps = capture.get(cv2.CAP_PROP_FPS)
    if not fps or fps <= 0:
        fps = config["camera"]["fps"]
    total_frames_estimate = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    progress.stage(f"Video siap: {fps:.2f} FPS, {total_frames_estimate or 'durasi tidak diketahui'} frame")

    detector = _build_detector(config, progress)
    mission = MissionController(config)
    controller = AdaptiveController(config)
    tracker = ObjectTracker(config["mission"]["gate_missing_frames"])
    mission.start(0.0)
    mission.mark_preflight(True, "SITL video playback")

    args.output.mkdir(parents=True, exist_ok=True)
    csv_path = args.output / "sitl_drive.csv"
    annotated_path = args.video_output or (args.output / "annotated.mp4")
    if args.save_video:
        annotated_path.parent.mkdir(parents=True, exist_ok=True)

    steering_ch = config["mavlink"]["steering_channel"]
    throttle_ch = config["mavlink"]["throttle_channel"]
    center_pwm = config["control"]["steering_pwm_center"]
    stop_pwm = config["control"]["throttle_pwm_stop"]

    states, detections_by_class = Counter(), Counter()
    gps_points: list[tuple[float, float]] = []
    trajectory: list[dict] = []
    total_frames = 0
    sent_commands = 0
    stopped_early = False
    fps_counter = FpsCounter()
    video_writer = None
    wall_started = time.monotonic()

    progress.stage("Mengirim perhitungan video ke Mission Planner SITL")
    try:
        with csv_path.open("w", newline="", encoding="utf-8") as log_file:
            writer = csv.writer(log_file)
            writer.writerow([
                "elapsed_s", "video_time_s", "state", "gates", "target_label",
                "target_x", "steering_pwm", "throttle_pwm", "sitl_lat", "sitl_lon",
                "sitl_heading_deg", "sitl_speed_mps", "rc_ch1", "rc_ch3",
                "servo1_out", "servo3_out", "reason",
            ])
            while True:
                ok, frame = capture.read()
                if not ok or frame is None:
                    break
                video_time = total_frames / fps
                _pace_to(wall_started, video_time, args.speed_factor)

                inf_started = time.monotonic()
                fresh = detector.detect(frame)
                inference_ms = (time.monotonic() - inf_started) * 1000
                for item in fresh:
                    detections_by_class[item.label] += 1

                telemetry = link.poll_telemetry() if link is not None else None
                tracked = tracker.update(fresh)
                decision = mission.step(
                    tracked, frame, now=video_time,
                    heading_deg=None if telemetry is None else telemetry.heading_deg,
                )
                command = controller.compute(decision, tracked, frame.shape, 1.0 / fps)

                if decision.stop or decision.state.value == "SAFE_STOP":
                    send_steer, send_throttle = center_pwm, stop_pwm
                else:
                    send_steer, send_throttle = command.steering_pwm, command.throttle_pwm

                if link is not None:
                    link.send_rc(send_steer, send_throttle)
                    sent_commands += 1
                    telemetry = link.poll_telemetry()
                    if telemetry.latitude is not None and telemetry.longitude is not None:
                        point = (telemetry.latitude, telemetry.longitude)
                        if not gps_points or gps_points[-1] != point:
                            gps_points.append(point)
                            trajectory.append({
                                "elapsed_s": round(time.monotonic() - wall_started, 3),
                                "lat": round(telemetry.latitude, 7),
                                "lon": round(telemetry.longitude, 7),
                                "heading_deg": telemetry.heading_deg,
                                "speed_mps": telemetry.speed_mps,
                            })
                else:
                    telemetry = None

                elapsed_s = time.monotonic() - wall_started
                writer.writerow([
                    round(elapsed_s, 3), round(video_time, 3), decision.state.value,
                    mission.gates_passed, decision.target_label or "",
                    "" if decision.target_x is None else round(decision.target_x, 2),
                    send_steer, send_throttle,
                    *_telemetry_row_fields(telemetry, steering_ch, throttle_ch),
                    decision.reason,
                ])
                states[decision.state.value] += 1
                total_frames += 1

                speed_text = "--" if telemetry is None or telemetry.speed_mps is None else f"{telemetry.speed_mps:.2f}m/s"
                progress.update(
                    "SITL-Video",
                    total_frames,
                    total_frames_estimate or None,
                    f"state={decision.state.value}, steer={send_steer}, thr={send_throttle}, spd={speed_text}",
                )

                if args.display or args.save_video:
                    zone_scale = frame.shape[1] / config["control"]["frame_width"]
                    zone = None
                    if decision.target_x is not None:
                        zone = int(classify_x(
                            decision.target_x,
                            config["control"]["zone_left_x"] * zone_scale,
                            config["control"]["zone_center_x"] * zone_scale,
                            config["control"]["zone_right_x"] * zone_scale,
                        ))
                    distances = detection_distances(
                        tracked, frame.shape[1], config["camera"], config["mission"]
                    )
                    draw_overlay(
                        frame, tracked, decision,
                        ActuatorCommand(send_steer, send_throttle),
                        fps=fps_counter.update(time.monotonic()),
                        speed_mps=None if telemetry is None else telemetry.speed_mps,
                        heading_deg=None if telemetry is None else telemetry.heading_deg,
                        battery_pct=None if telemetry is None else telemetry.battery_remaining_pct,
                        inference_ms=inference_ms,
                        zone=zone,
                        gates=mission.gates_passed,
                        center_x=config["control"]["center_x"] * zone_scale,
                        zone_left_x=config["control"]["zone_left_x"] * zone_scale,
                        zone_center_x=config["control"]["zone_center_x"] * zone_scale,
                        zone_right_x=config["control"]["zone_right_x"] * zone_scale,
                        distances=distances,
                        reason=decision.reason,
                    )
                    if args.save_video:
                        if video_writer is None:
                            height, width = frame.shape[:2]
                            video_writer = cv2.VideoWriter(
                                str(annotated_path),
                                cv2.VideoWriter_fourcc(*"mp4v"),
                                fps,
                                (width, height),
                            )
                            if not video_writer.isOpened():
                                raise RuntimeError(f"Unable to create annotated video: {annotated_path}")
                        video_writer.write(frame)
                    if args.display:
                        cv2.imshow("USV SITL video driver - q exits", frame)
                        if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                            stopped_early = True
                            break
    finally:
        capture.release()
        if video_writer is not None:
            video_writer.release()
        cv2.destroyAllWindows()

    transitions_path = args.output / "transitions.csv"
    with transitions_path.open("w", newline="", encoding="utf-8") as transitions_file:
        t_writer = csv.writer(transitions_file)
        t_writer.writerow(["video_time_s", "from_state", "to_state", "reason"])
        for item in mission.transitions:
            t_writer.writerow([
                round(item.at, 3), item.previous.value, item.current.value, item.reason
            ])

    return {
        "mode": "video",
        "source": str(Path(args.video).resolve()),
        "backend": config["perception"]["backend"],
        "connection": None if link is None else config["mavlink"]["connection"],
        "dry_run": link is None,
        "stopped_early": stopped_early,
        "frames": total_frames,
        "sent_commands": sent_commands,
        "wall_elapsed_s": round(time.monotonic() - wall_started, 3),
        "gates_passed": mission.gates_passed,
        "final_state": mission.state.value,
        "state_frames": dict(states),
        "detections_by_class": dict(detections_by_class),
        "start_position": gps_points[0] if gps_points else None,
        "end_position": gps_points[-1] if gps_points else None,
        "distance_traveled_m": round(_total_distance_m(gps_points), 2),
        "trajectory_points": len(trajectory),
        "trajectory": trajectory,
        "csv": str(csv_path.resolve()),
        "transitions_csv": str(transitions_path.resolve()),
        "annotated_video": str(annotated_path.resolve()) if args.save_video else None,
    }


def _drive_from_csv(args, config: dict, link: MavlinkLink | None,
                    progress: ProgressReporter) -> dict:
    with Path(args.from_csv).open(newline="", encoding="utf-8-sig") as csv_file:
        rows = list(csv.DictReader(csv_file))
    if not rows:
        raise ValueError(f"No rows in CSV: {args.from_csv}")
    required = {"video_time_s", "steering_pwm", "throttle_pwm"}
    missing = required.difference(rows[0])
    if missing:
        raise ValueError(f"{args.from_csv} lacks required columns: {', '.join(sorted(missing))}")

    args.output.mkdir(parents=True, exist_ok=True)
    out_csv_path = args.output / "sitl_drive.csv"
    steering_ch = config["mavlink"]["steering_channel"]
    throttle_ch = config["mavlink"]["throttle_channel"]
    steer_min = config["control"]["steering_pwm_min"]
    steer_max = config["control"]["steering_pwm_max"]
    thr_min = config["control"]["throttle_pwm_min"]
    thr_max = config["control"]["throttle_pwm_max"]

    gps_points: list[tuple[float, float]] = []
    trajectory: list[dict] = []
    sent_commands = 0
    wall_started = time.monotonic()

    progress.stage(f"Memutar {len(rows)} baris PWM dari {args.from_csv} ke Mission Planner SITL")
    with out_csv_path.open("w", newline="", encoding="utf-8") as log_file:
        writer = csv.writer(log_file)
        writer.writerow([
            "elapsed_s", "video_time_s", "state", "gates", "target_label",
            "target_x", "steering_pwm", "throttle_pwm", "sitl_lat", "sitl_lon",
            "sitl_heading_deg", "sitl_speed_mps", "rc_ch1", "rc_ch3",
            "servo1_out", "servo3_out", "reason",
        ])
        for index, row in enumerate(rows, start=1):
            video_time = float(row["video_time_s"])
            _pace_to(wall_started, video_time, args.speed_factor)
            steer = max(steer_min, min(steer_max, int(round(float(row["steering_pwm"])))))
            throttle = max(thr_min, min(thr_max, int(round(float(row["throttle_pwm"])))))

            if link is not None:
                link.send_rc(steer, throttle)
                sent_commands += 1
                telemetry = link.poll_telemetry()
                if telemetry.latitude is not None and telemetry.longitude is not None:
                    point = (telemetry.latitude, telemetry.longitude)
                    if not gps_points or gps_points[-1] != point:
                        gps_points.append(point)
                        trajectory.append({
                            "elapsed_s": round(time.monotonic() - wall_started, 3),
                            "lat": round(telemetry.latitude, 7),
                            "lon": round(telemetry.longitude, 7),
                            "heading_deg": telemetry.heading_deg,
                            "speed_mps": telemetry.speed_mps,
                        })
            else:
                telemetry = None

            elapsed_s = time.monotonic() - wall_started
            state_name = row.get("state", "")
            writer.writerow([
                round(elapsed_s, 3), round(video_time, 3), state_name,
                row.get("gates", ""), "", row.get("target_x", ""),
                steer, throttle,
                *_telemetry_row_fields(telemetry, steering_ch, throttle_ch),
                row.get("reason", ""),
            ])
            speed_text = "--" if telemetry is None or telemetry.speed_mps is None else f"{telemetry.speed_mps:.2f}m/s"
            progress.update(
                "SITL-CSV",
                index,
                len(rows),
                f"state={state_name or '-'}, steer={steer}, thr={throttle}, spd={speed_text}",
            )

    return {
        "mode": "from_csv",
        "source": str(Path(args.from_csv).resolve()),
        "connection": None if link is None else config["mavlink"]["connection"],
        "dry_run": link is None,
        "frames": len(rows),
        "sent_commands": sent_commands,
        "wall_elapsed_s": round(time.monotonic() - wall_started, 3),
        "final_state": rows[-1].get("state", ""),
        "start_position": gps_points[0] if gps_points else None,
        "end_position": gps_points[-1] if gps_points else None,
        "distance_traveled_m": round(_total_distance_m(gps_points), 2),
        "trajectory_points": len(trajectory),
        "trajectory": trajectory,
        "csv": str(out_csv_path.resolve()),
    }


def main(argv: list[str] | None = None, link_factory=None) -> int:
    parser = argparse.ArgumentParser(
        description="Drive Mission Planner SITL motorboat from video perception or replay.csv"
    )
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--video", type=Path, help="Video file to evaluate and stream to SITL")
    source.add_argument("--from-csv", type=Path, help="replay.csv from tools/replay_sim.py")
    parser.add_argument("--config", help="Optional YAML config path")
    parser.add_argument("--backend", choices=("openvino", "hsv"))
    parser.add_argument("--connection", default="tcp:127.0.0.1:5762",
                        help="SITL TCP endpoint (port 5762 or 5763)")
    parser.add_argument("--output", type=Path, default=Path("output/sitl-drive"))
    parser.add_argument("--speed-factor", type=float, default=1.0,
                        help="Playback speed multiplier (1.0 = real-time video FPS)")
    parser.add_argument("--start", action="store_true",
                        help="Skip the Enter confirmation prompt before sending PWM")
    parser.add_argument("--display", action="store_true",
                        help="Show annotated video window (--video mode only)")
    parser.add_argument("--save-video", action="store_true",
                        help="Save annotated video to <output>/annotated.mp4 (--video mode only)")
    parser.add_argument("--video-output", type=Path,
                        help="Explicit annotated video path (implies --save-video)")
    parser.add_argument("--dry-run", action="store_true",
                        help="Run timing/calculations without connecting to MAVLink")
    args = parser.parse_args(argv)

    if args.speed_factor <= 0:
        parser.error("--speed-factor must be positive")
    if args.video_output is not None:
        args.save_video = True
    if args.from_csv is not None and (args.display or args.save_video):
        parser.error("--display and --save-video require --video")

    progress = ProgressReporter()
    progress.stage("Memuat konfigurasi")
    config = load_config(args.config)
    if args.backend:
        config["perception"]["backend"] = args.backend

    link = None
    if not args.dry_run:
        validate_sitl_connection(args.connection)
        if link_factory is not None:
            apply_sitl_profile(config)
            config["mavlink"]["connection"] = args.connection
            link = link_factory(config, args.connection)
        else:
            link = _open_sitl_link(config, args.connection, progress)
        if not args.start:
            progress.stage("SITL terhubung. Pastikan di Mission Planner: mode MANUAL dan sudah ARM")
            input("Tekan Enter untuk mulai mengirim perintah video ke SITL... ")

    try:
        if args.video is not None:
            summary = _drive_from_video(args, config, link, progress)
        else:
            summary = _drive_from_csv(args, config, link, progress)
    finally:
        if link is not None:
            try:
                link.send_rc(
                    config["control"]["steering_pwm_center"],
                    config["control"]["throttle_pwm_stop"],
                )
            finally:
                link.close()

    summary_path = args.output / "summary.json"
    summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    progress.finish(
        f"SITL playback selesai: {summary['frames']} frame, "
        f"jarak tempuh SITL {summary['distance_traveled_m']:.2f} m; hasil di {args.output.resolve()}"
    )
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
