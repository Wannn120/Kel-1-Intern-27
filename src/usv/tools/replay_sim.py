"""Replay video melalui deteksi, pelacakan, state machine misi, dan kontrol tanpa aktuator."""

import argparse
import csv
import json
import time
from collections import Counter
from dataclasses import replace
from pathlib import Path

import cv2

from usv.core.config import load_config
from usv.core.types import VehicleTelemetry
from usv.hardware.devices import (
    effective_sample_rate, frame_content_rect, resize_frame, sampled_frame_index,
)
from usv.control_boat.control import AdaptiveController
from usv.control_boat.mission import MissionController
from usv.control_boat.safety import SafetyMonitor
from usv.visualization.overlay import FpsCounter, draw_overlay
from usv.object_detection.distance import detection_distances
from usv.object_detection.factory import create_detector
from usv.runtime.progress import ProgressReporter
from usv.object_detection.tracking import ObjectTracker
from usv.visualization.video_output import create_mp4_writer
from usv.object_detection.zones import classify_x


def main(argv: list[str] | None = None) -> int:
    """Proses video, buat log/summary/transisi, dan opsional tampilkan atau simpan hasil anotasi.

    argv dapat diisi untuk pemanggilan terprogram; None berarti membaca argumen CLI proses saat ini.
    """
    parser = argparse.ArgumentParser(description="Replay video through perception, mission FSM, and control without actuators")
    parser.add_argument("--video", required=True)
    parser.add_argument("--config")
    # Opsi output mengatur pratinjau/penyimpanan; backend opsional menimpa konfigurasi.
    parser.add_argument("--backend", choices=("openvino", "hsv", "openvino_hsv"))
    parser.add_argument("--output", type=Path, default=Path("output/replay"))
    parser.add_argument("--display", action="store_true",
                        help="Preview the annotated replay live in a window (q exits); combine with --save-video to save it too")
    parser.add_argument("--save-video", action="store_true",
                        help="Write the annotated replay to <output>/annotated.mp4 (can run together with --display)")
    parser.add_argument("--video-output", type=Path,
                        help="Explicit annotated video path (implies --save-video)")
    parser.add_argument("--all-frames", action="store_true",
                        help="Process every source frame instead of matching the configured control rate")
    args = parser.parse_args(argv)  # Set video-output otomatis mengaktifkan penyimpanan anotasi.
    progress = ProgressReporter()
    # Jalur video eksplisit selalu meminta penyimpanan meskipun --save-video tidak diberikan.
    if args.video_output is not None:
        args.save_video = True

    progress.stage("Membaca konfigurasi dan menyiapkan sumber video")
    config = load_config(args.config)
    if args.backend:
        config["perception"]["backend"] = args.backend
    capture = cv2.VideoCapture(args.video)  # Bersifat read-only; aktuator tidak dipanggil.
    if not capture.isOpened():
        raise RuntimeError(f"Unable to open replay video: {args.video}")
    fps = capture.get(cv2.CAP_PROP_FPS)
    # Metadata FPS yang hilang/tidak valid diganti dengan FPS kamera pada konfigurasi.
    if not fps or fps <= 0:
        fps = config["camera"]["fps"]
    total_frames_estimate = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    sample_rate_hz = fps if args.all_frames else effective_sample_rate(
        fps, config["perception"]["control_rate_hz"])
    if sample_rate_hz <= 0:
        capture.release()
        raise ValueError("Replay sample rate must be positive")
    estimated_samples = (
        round(total_frames_estimate * sample_rate_hz / fps)
        if total_frames_estimate else None
    )
    progress.stage(f"Video siap: {fps:.2f} FPS, "
                   f"{total_frames_estimate or 'durasi tidak diketahui'} frame")
    progress.stage(f"Menyiapkan backend persepsi: {config['perception']['backend']}")
    detector = create_detector(config)

    args.output.mkdir(parents=True, exist_ok=True)
    csv_path = args.output / "replay.csv"
    mission, controller = MissionController(config), AdaptiveController(config)  # FSM dan hukum kendali.
    tracker = ObjectTracker(config["mission"]["gate_missing_frames"])
    safety = SafetyMonitor(config)
    telemetry = VehicleTelemetry(heartbeat_ok=True, timestamp=0.0)
    mission.start(0.0)
    # Tandai preflight untuk FSM replay offline; jalur ini tidak membuka atau mengirim ke aktuator.
    mission.mark_preflight(True, "offline video replay")
    safety.last_buoy_seen_at = 0.0
    states, detections_by_class = Counter(), Counter()  # Akumulasi statistik ringkasan.
    total_frames = 0
    inference_seconds = 0.0
    wall_started = time.monotonic()
    fps_counter = FpsCounter()
    video_writer = None
    annotated_path = args.video_output or (args.output / "annotated.mp4")
    if args.save_video:
        annotated_path.parent.mkdir(parents=True, exist_ok=True)
    if args.save_video:
        progress.stage(f"Video anotasi akan disimpan ke {annotated_path.resolve()}")
    progress.stage(
        f"Memproses frame pada {sample_rate_hz:.2f} Hz: "
        "deteksi -> tracking -> FSM -> safety/recovery -> kontrol"
    )
    stopped_early = False
    source_frame_index = 0
    last_video_time = 0.0
    try:
        with csv_path.open("w", newline="", encoding="utf-8") as log_file:
            logger = csv.writer(log_file)
            logger.writerow(["video_time_s", "state", "gates", "target_x", "steering_pwm",
                             "throttle_pwm", "kp", "kd", "inference_ms", "fresh_detections",
                             "tracked_detections", "photo_taken", "reason", "target_distance_m"])
            while True:
                # Gunakan indeks sampel yang sama dengan jalur kontrol real-time;
                # keterlambatan inferensi tidak mengubah frame yang dipilih.
                target_frame_index = sampled_frame_index(
                    total_frames, fps, sample_rate_hz)
                frames_to_skip = max(0, target_frame_index - source_frame_index)
                ok, frame = False, None
                for _ in range(frames_to_skip):
                    if not capture.grab():
                        break
                    source_frame_index += 1
                else:
                    ok, frame = capture.read()
                    if ok and frame is not None:
                        source_frame_index += 1
                if not ok or frame is None:
                    break
                # Pertahankan koreksi frame agar koordinat target konsisten dengan resolusi kamera.
                content_rect = frame_content_rect(
                    frame.shape, config["camera"]["width"], config["camera"]["height"])
                frame = resize_frame(frame, config["camera"]["width"], config["camera"]["height"])
                # Waktu simulasi memakai timestamp media dari indeks sumber terpilih.
                video_time = target_frame_index / fps
                last_video_time = video_time
                started = time.monotonic()
                # Pipeline per-frame: deteksi baru -> tracking -> keputusan misi -> komando kontrol.
                fresh = detector.detect(frame)
                # Ukur hanya waktu detector agar metrik inferensi tidak mencakup tracking/kontrol.
                inference_ms = (time.monotonic() - started) * 1000
                inference_seconds += inference_ms / 1000
                for item in fresh:
                    detections_by_class[item.label] += 1
                missing_buoy_error = safety.check_buoy_visibility(fresh, video_time)
                if missing_buoy_error:
                    mission.safe_stop(missing_buoy_error, video_time)
                tracked = tracker.update(fresh)
                decision = mission.step(tracked, frame, now=video_time, content_rect=content_rect)
                if missing_buoy_error:
                    decision = replace(decision, reason=missing_buoy_error)
                recovery = safety.recover(
                    decision, fresh, telemetry, video_time, frame.shape[1])
                obstacle = None
                if decision.state.value != "SAFE_STOP":
                    obstacle = safety.avoid_obstacle(
                        decision, fresh, frame.shape, video_time)
                if obstacle is not None and obstacle.stop:
                    decision = mission.safe_stop(obstacle.reason, video_time)
                elif obstacle is not None:
                    decision = replace(
                        decision, target_x=obstacle.target_x,
                        speed_hint=obstacle.speed_hint, reason=obstacle.reason,
                    )
                    recovery = replace(recovery, level=obstacle.level)
                elif recovery.stop and recovery.reason != "no initial visual target":
                    decision = mission.safe_stop(recovery.reason, video_time)
                elif recovery.target_x is not None or recovery.reason == "no initial visual target":
                    decision = replace(
                        decision, target_x=recovery.target_x,
                        speed_hint=recovery.speed_hint, reason=recovery.reason,
                    )
                command = controller.compute(
                    decision, tracked, frame.shape, 1 / sample_rate_hz)
                tracked_count = sum(item.tracked for item in tracked)
                logger.writerow([round(video_time, 3), decision.state.value, mission.gates_passed,
                                 decision.target_x, command.steering_pwm, command.throttle_pwm,
                                 config["control"]["kp"], config["control"]["kd"],
                                 round(inference_ms, 2), len(fresh), tracked_count,
                                 decision.photo_taken, decision.reason,
                                 "" if decision.distance_m is None else round(decision.distance_m, 2)])
                states[decision.state.value] += 1
                total_frames += 1
                progress.update(
                    "Frame",
                    total_frames,
                    estimated_samples,
                    f"state={decision.state.value}, gate={mission.gates_passed}/"
                    f"{config['mission']['gates_required']}, deteksi={len(fresh)}",
                )
                if args.display or args.save_video:
                    # Skala koordinat zona dari lebar konfigurasi ke lebar frame aktual.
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
                        tracked, frame.shape[1], config["camera"], config["mission"])
                    draw_overlay(
                        frame, tracked, decision, command,
                        fps=fps_counter.update(time.monotonic()),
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
                            video_writer = create_mp4_writer(
                                annotated_path, sample_rate_hz, (width, height))
                        video_writer.write(frame)
                    if args.display:
                        cv2.imshow("USV video replay - q exits", frame)
                        if cv2.waitKey(1) & 0xFF == ord("q"):
                            stopped_early = True
                            break
                if decision.state.value == "SAFE_STOP":
                    break
    finally:
        capture.release()
        if video_writer is not None:
            video_writer.release()
        cv2.destroyAllWindows()

    wall_elapsed = time.monotonic() - wall_started
    transitions_path = args.output / "transitions.csv"
    with transitions_path.open("w", newline="", encoding="utf-8") as transitions_file:
        transitions_log = csv.writer(transitions_file)
        transitions_log.writerow(["video_time_s", "from_state", "to_state", "reason"])
        for transition in mission.transitions:
            transitions_log.writerow([round(transition.at, 3), transition.previous.value,
                                      transition.current.value, transition.reason])

    summary = {
        "video": str(Path(args.video).resolve()),
        "backend": config["perception"]["backend"],
        "frames": total_frames,
        "source_frames": total_frames_estimate or source_frame_index,
        "sampling_rate_hz": round(sample_rate_hz, 3),
        "video_duration_s": round(
            (total_frames_estimate or source_frame_index) / fps, 3),
        "processed_video_time_s": round(last_video_time, 3),
        "wall_elapsed_s": round(wall_elapsed, 3),
        # FPS pemrosesan memakai waktu dinding; durasi video tetap dihitung dari FPS sumber.
        "processing_fps": round(total_frames / wall_elapsed, 2) if wall_elapsed else 0,
        "mean_inference_ms": round(inference_seconds * 1000 / total_frames, 2) if total_frames else 0,
        "gates_passed": mission.gates_passed,
        "suspicious_gates": mission.suspicious_gate_count,
        "photo_taken": mission.photo_taken,
        "final_state": mission.state.value,
        "state_frames": dict(states),
        "detections_by_class": dict(detections_by_class),
        "csv": str(csv_path.resolve()),
        "annotated_video": str(annotated_path.resolve()) if args.save_video else None,
        "transitions_csv": str(transitions_path.resolve()),
        "transitions": [
            {"video_time_s": round(item.at, 3), "from": item.previous.value,
             "to": item.current.value, "reason": item.reason}
            for item in mission.transitions
        ],
    }
    summary_path = args.output / "summary.json"
    summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    progress.finish(
        f"Replay {'dihentikan pengguna' if stopped_early else 'selesai'}: "
        f"{total_frames} frame, state akhir {mission.state.value}; "
        f"hasil di {args.output.resolve()}"
    )
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
