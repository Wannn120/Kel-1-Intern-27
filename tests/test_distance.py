import numpy as np

from usv.control_boat.mission import MissionController
from usv.object_detection.distance import (detection_distance_m, detection_distances,
                                           estimate_distance_m, focal_length_px)
from usv.core.types import Detection


def mission_config():
    return {
        "camera": {"horizontal_fov_deg": 60.0},
        "mission": {"gates_required": 1, "gate_near_height_ratio": 0.9,
                    "gate_near_confirm_frames": 1,
                    "gate_missing_frames": 2, "gate_lockout_s": 0,
                    "gate_single_green_x": 236, "gate_single_red_x": 276,
                    "black_buoy_target_x": 230, "black_near_height_ratio": 0.9,
                    "black_pass_s": 1, "black_exit_x_ratio": 0.15,
                    "black_arc_steer_bias": -0.25, "black_heading_hold_gain": 0.35,
                    "arc_search_heading_deg": 120, "search_timeout_s": 8,
                    "search_sweep_period_s": 2, "search_sweep_fraction": 0.25,
                    "blue_confirm_frames": 2,
                    "finish_area_ratio": 0.9, "finish_bottom_margin_ratio": 0.01,
                    "finish_lost_frames": 3, "square_margin_px": 12,
                    "square_min_area_ratio": 0.006, "square_max_aspect_error": 0.35,
                    "square_min_sharpness": 35, "photo_burst_frames": 3,
                    "photo_overlay": True, "photo_directory": "output/test-photos",
                    "use_metric_distance": True, "gate_near_distance_m": 4.0,
                    "black_near_distance_m": 4.0, "finish_contact_distance_m": 0.6,
                    "buoy_real_height_m": {"bg": 0.45, "br": 0.45, "bk": 0.45, "be": 0.45},
                    "buoy_default_height_m": 0.45},
        "safety": {"max_mission_s": 300},
    }


def test_pinhole_distance_uses_focal_and_real_height():
    assert abs(focal_length_px(100, 90.0) - 50.0) < 1e-9
    assert estimate_distance_m(50.0, 0.5, 500.0) == 5.0
    assert estimate_distance_m(0.0, 0.5, 500.0) is None


def test_detection_distance_uses_label_height():
    detection = Detection("bg", 0.9, 10, 10, 40, 100)
    distance = detection_distance_m(
        detection, 511, {"horizontal_fov_deg": 60.0},
        {"buoy_real_height_m": {"bg": 0.45}},
    )
    assert distance is not None
    assert 1.9 < distance < 2.1


def test_detection_distances_preserve_order_and_allow_missing():
    detections = [Detection("bg", 0.9, 10, 10, 40, 100),
                  Detection("br", 0.9, 300, 10, 40, 0)]
    distances = detection_distances(
        detections, 511, {"horizontal_fov_deg": 60.0},
        {"buoy_real_height_m": {"bg": 0.45, "br": 0.45}},
    )
    assert len(distances) == 2
    assert distances[0] is not None and 1.9 < distances[0] < 2.1
    assert distances[1] is None


def test_metric_distance_can_mark_gate_near_without_large_box():
    controller = MissionController(mission_config())
    controller.start(now=0)
    controller.mark_preflight(True)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    detections = [Detection("bg", 0.9, 180, 100, 30, 100),
                  Detection("br", 0.9, 300, 100, 30, 100)]
    decision = controller.step(detections, frame, now=1)
    assert controller.gate_was_near is True
    assert decision.distance_m is not None and decision.distance_m < 4.0


def test_metric_distance_can_confirm_black_buoy_approach():
    config = mission_config()
    config["mission"]["black_near_height_ratio"] = 0.9
    controller = MissionController(config)
    controller.state = controller.state.S2_APPROACH_BK
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    black = Detection("bk", 0.9, 220, 100, 40, 100)
    controller.step([black], frame, now=1)
    assert controller.state.value == "S2_PASS_BK"
