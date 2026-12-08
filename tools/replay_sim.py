import argparse
import csv
import json
import time
from collections import Counter
from pathlib import Path

import cv2

from usv.color_perception import HSVColorDetector
from usv.config import PROJECT_ROOT, load_config
from usv.control import AdaptiveController
from usv.distance import detection_distances
from usv.mission import MissionController
from usv.overlay import FpsCounter, draw_overlay
from usv.perception import OpenVinoDetector
from usv.progress import ProgressReporter
from usv.tracking import ObjectTracker
from usv.zones import classify_x


def main() -> int:
    parser = argparse.ArgumentParser(description="Replay video through perception, mission FSM, and control without actuators")
    parser.add_argument("--video", required=True)
    parser.add_argument("--config")
    parser.add_argument("--backend", choices=("openvino", "hsv"))
    parser.add_argument("--output", type=Path, default=Path("output/replay"))
    parser.add_argument("--display", action="store_true",
                        help="Show the annotated replay in a window (q exits)")
    parser.add_argument("--save-video", action="store_true",
                        help="Write the annotated replay to <output>/annotated.mp4")
    parser.add_argument("--video-output", type=Path,
                        help="Explicit annotated video path (implies --save-video)")
    args = parser.parse_args()
    progress = ProgressReporter()
    if args.video_output is not None:
        args.save_video = True

    progress.stage("Membaca konfigurasi dan menyiapkan sumber video")
    config = load_config(args.config)
    if args.backend:
        config["perception"]["backend"] = args.backend
    capture = cv2.VideoCapture(args.video)
    if not capture.isOpened():
        raise RuntimeError(f"Unable to open replay video: {args.video}")
    fps = capture.get(cv2.CAP_PROP_FPS)
    if not fps or fps <= 0:
        fps = config["camera"]["fps"]
    total_frames_estimate = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    progress.stage(f"Video siap: {fps:.2f} FPS, "
                   f"{total_frames_estimate or 'durasi tidak diketahui'} frame")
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

    args.output.mkdir(parents=True, exist_ok=True)
    csv_path = args.output / "replay.csv"
    mission, controller = MissionController(config), AdaptiveController(config)
    tracker = ObjectTracker(config["mission"]["gate_missing_frames"])
    mission.start(0.0)
    mission.mark_preflight(True, "offline video replay")
    states, detections_by_class = Counter(), Counter()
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
    progress.stage("Memproses frame: deteksi -> tracking -> FSM -> kontrol")
    stopped_early = False
    try:
        with csv_path.open("w", newline="", encoding="utf-8") as log_file:
            logger = csv.writer(log_file)
            logger.writerow(["video_time_s", "state", "gates", "target_x", "steering_pwm",
                             "throttle_pwm", "kp", "kd", "inference_ms", "fresh_detections",
                             "tracked_detections", "photo_taken", "reason", "target_distance_m"])
            while True:
                ok, frame = capture.read()
                if not ok or frame is None:
                    break
                video_time = total_frames / fps
                started = time.monotonic()
                fresh = detector.detect(frame)
                inference_ms = (time.monotonic() - started) * 1000
                inference_seconds += inference_ms / 1000
                for item in fresh:
                    detections_by_class[item.label] += 1
                tracked = tracker.update(fresh)
                decision = mission.step(tracked, frame, now=video_time)
                command = controller.compute(decision, tracked, frame.shape, 1 / fps)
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
                    total_frames_estimate or None,
                    f"state={decision.state.value}, gate={mission.gates_passed}/"
                    f"{config['mission']['gates_required']}, deteksi={len(fresh)}",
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
                            video_writer = cv2.VideoWriter(
                                str(annotated_path), cv2.VideoWriter_fourcc(*"mp4v"),
                                fps, (width, height))
                            if not video_writer.isOpened():
                                raise RuntimeError(f"Unable to create annotated video: {annotated_path}")
                        video_writer.write(frame)
                    if args.display:
                        cv2.imshow("USV video replay - q exits", frame)
                        if cv2.waitKey(1) & 0xFF == ord("q"):
                            stopped_early = True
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
        "video_duration_s": round(total_frames / fps, 3),
        "wall_elapsed_s": round(wall_elapsed, 3),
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
