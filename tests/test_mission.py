import numpy as np

from usv.control_boat.mission import MissionController
from usv.core.types import Detection, MissionState


def config():
    return {
        "mission": {"gates_required": 1, "gate_near_height_ratio": 0.1, "gate_near_confirm_frames": 1,
                    "gate_missing_frames": 2,
                    "gate_lockout_s": 0, "gate_single_green_x": 236, "gate_single_red_x": 276,
                    "gate_route_offset_fraction": 0.08,
                    "black_buoy_target_x": 230, "black_near_height_ratio": 0.2,
                    "black_near_confirm_frames": 3, "black_pass_s": 1,
                    "black_exit_x_ratio": 0.15, "black_exit_confirm_frames": 3,
                    "black_arc_steer_bias": -0.60,
                    "black_heading_hold_gain": 0.35, "arc_search_heading_deg": 90,
                    "arc_heading_hold_gain": 0.35,
                    "search_timeout_s": 8, "search_sweep_period_s": 2, "search_sweep_fraction": 0.25,
                    "blue_confirm_frames": 2,
                    "finish_area_ratio": 0.48, "finish_bottom_margin_ratio": 0.08,
                    "finish_lost_frames": 3, "square_margin_px": 12, "square_min_area_ratio": 0.006,
                    "square_max_aspect_error": 0.35, "square_min_sharpness": 35,
                    "photo_burst_frames": 3, "photo_overlay": True,
                    "photo_directory": "output/test-photos"},
        "safety": {"max_mission_s": 300},
    }


def ready(controller, now=0):
    controller.start(now=now)
    controller.mark_preflight(True)


def test_gate_counts_after_near_pair_then_missing_frames():
    controller = MissionController(config())
    ready(controller)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    detections = [Detection("bg", 0.9, 180, 100, 30, 80), Detection("br", 0.9, 300, 100, 30, 80)]
    controller.step(detections, frame, now=1)
    controller.step([], frame, now=2)
    controller.step([Detection("bg", 0.9, 180, 100, 30, 80)], frame, now=2.5)
    controller.step([], frame, now=3)
    decision = controller.step([], frame, now=4)
    assert controller.gates_passed == 1
    assert decision.state == MissionState.S2_APPROACH_BK


def test_gate_near_requires_consecutive_fresh_detections():
    cfg = config()
    cfg["mission"]["gate_near_confirm_frames"] = 3
    controller = MissionController(cfg)
    ready(controller)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    pair = [Detection("bg", 0.9, 180, 100, 30, 80),
            Detection("br", 0.9, 300, 100, 30, 80)]

    controller.step(pair, frame, now=1.0)
    controller.step(pair, frame, now=1.1)
    assert controller.gate_was_near is False
    controller.step(pair, frame, now=1.2)
    assert controller.gate_was_near is True
    controller.step([], frame, now=2.0)
    decision = controller.step([], frame, now=3.0)
    assert controller.gates_passed == 1
    assert decision.state == MissionState.S2_APPROACH_BK


def test_gate_counts_active_pair_clear_while_next_gate_remains_visible():
    cfg = config()
    cfg["mission"]["gate_missing_frames"] = 2
    controller = MissionController(cfg)
    ready(controller)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    active_pair = [
        Detection("bg", 0.9, 180, 100, 30, 80),
        Detection("br", 0.9, 300, 100, 30, 80),
    ]
    next_pair = [
        Detection("bg", 0.8, 25, 30, 20, 25),
        Detection("br", 0.8, 450, 30, 20, 25),
    ]

    controller.step(active_pair + next_pair, frame, now=1.0)
    controller.step(next_pair, frame, now=1.1)
    decision = controller.step(next_pair, frame, now=1.2)

    assert controller.gates_passed == 1
    assert decision.state == MissionState.S2_APPROACH_BK


def test_gate_target_stays_on_active_pair_when_another_pair_is_visible():
    controller = MissionController(config())
    ready(controller)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    active_pair = [
        Detection("bg", 0.9, 100, 100, 20, 30),
        Detection("br", 0.9, 250, 100, 20, 30),
    ]
    next_pair = [
        Detection("bg", 0.9, 30, 30, 60, 60),
        Detection("br", 0.9, 400, 30, 60, 60),
    ]

    initial = controller.step(active_pair, frame, now=1.0)
    decision = controller.step(next_pair, frame, now=1.1)

    assert decision.target_x == initial.target_x


def test_gate_target_limits_jumps_when_switching_to_next_pair():
    cfg = config()
    cfg["mission"]["gates_required"] = 3
    cfg["mission"]["gate_missing_frames"] = 1
    controller = MissionController(cfg)
    ready(controller)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    active_pair = [
        Detection("bg", 0.9, 80, 100, 30, 30),
        Detection("br", 0.9, 250, 100, 30, 30),
    ]
    next_pair = [
        Detection("bg", 0.9, 300, 30, 30, 30),
        Detection("br", 0.9, 400, 30, 30, 30),
    ]

    initial = controller.step(active_pair, frame, now=1.0)
    controller.gate_was_near = True
    controller.step(next_pair, frame, now=1.1)
    decision = controller.step(next_pair, frame, now=1.2)

    assert np.isclose(decision.target_x, initial.target_x + frame.shape[1] * 0.1)


def test_invalid_gate_order_is_not_counted():
    controller = MissionController(config())
    ready(controller)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    reversed_pair = [Detection("bg", 0.9, 300, 100, 30, 80), Detection("br", 0.9, 180, 100, 30, 80)]
    decision = controller.step(reversed_pair, frame, now=1)
    assert controller.gates_passed == 0
    assert decision.target_x is None


def test_finish_state_stops_immediately():
    controller = MissionController(config())
    controller.state = MissionState.S3_CONTACT_STOP
    controller.state_started_at = 10
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    stopped = controller.step([], frame, now=10.01)
    assert stopped.state == MissionState.DONE
    assert stopped.stop is True
    assert stopped.speed_hint == 0


def test_arc_state_holds_left_arc_until_blue_finish_visible():
    controller = MissionController(config())
    controller.state = MissionState.S2_ARC_TO_BE
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)

    searching = controller.step([], frame, now=1)
    assert searching.state == MissionState.S2_ARC_TO_BE
    assert np.isclose(searching.target_x, 102.2)
    assert searching.steer_bias == 0.0
    assert searching.target_label == "left-waypoint"

    blue = Detection("be", 0.9, 380, 200, 40, 40)
    tracked = controller.step([blue], frame, now=2)
    assert tracked.target_x == blue.center_x
    assert tracked.steer_bias == 0.0
    confirmed = controller.step([blue], frame, now=3)
    assert confirmed.state == MissionState.S3_APPROACH_BE


def test_kalman_prediction_cannot_trigger_finish_contact():
    controller = MissionController(config())
    controller.state = MissionState.S3_APPROACH_BE
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    predicted_blue = Detection("be", 0.4, 55, 55, 400, 400, tracked=True)
    decision = controller.step([predicted_blue], frame, now=1)
    assert decision.state == MissionState.S3_APPROACH_BE

def test_gate_pair_selects_closest_ordered_pair():
    controller = MissionController(config())
    ready(controller)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    far_green = Detection("bg", 0.9, 40, 40, 30, 40)
    far_red = Detection("br", 0.9, 440, 40, 30, 40)
    near_green = Detection("bg", 0.9, 180, 200, 60, 80)
    near_red = Detection("br", 0.9, 260, 200, 60, 80)
    decision = controller.step([far_green, far_red, near_green, near_red], frame, now=1)
    assert decision.target_x == (near_green.center_x + near_red.center_x) / 2


def test_gate_offsets_right_when_center_is_clear_between_buoys():
    controller = MissionController(config())
    ready(controller)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    green = Detection("bg", 0.9, 100, 200, 60, 80)
    red = Detection("br", 0.9, 350, 200, 60, 80)

    decision = controller.step([green, red], frame, now=1)

    assert decision.target_x > frame.shape[1] / 2


def test_single_green_gate_target_matches_planned_image_offset():
    controller = MissionController(config())
    ready(controller)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    green = Detection("bg", 0.9, 220, 200, 70, 100)

    decision = controller.step([green], frame, now=1)

    expected_path_x = frame.shape[1] / 2 + green.center_x - 236 + frame.shape[1] * 0.08
    assert decision.target_x == expected_path_x


def test_single_red_gate_target_matches_planned_image_offset_at_any_distance():
    controller = MissionController(config())
    ready(controller)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    red = Detection("br", 0.9, 240, 100, 30, 30)

    decision = controller.step([red], frame, now=1)

    expected_path_x = frame.shape[1] / 2 + red.center_x - 276 + frame.shape[1] * 0.08
    assert decision.target_x == expected_path_x


def test_pass_black_heading_hold_uses_steering_bias_without_visual_target():
    controller = MissionController(config())
    controller.state = MissionState.S2_PASS_BK
    controller.state_started_at = 0
    controller.started_at = 0
    controller.black_heading = 90.0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    decision = controller.step([], frame, now=0.5, heading_deg=70.0)
    assert decision.state == MissionState.S2_PASS_BK
    assert decision.target_x is None
    assert decision.steer_bias > 0


def test_pass_black_tracks_visual_position_instead_of_heading_when_visible():
    controller = MissionController(config())
    controller.state = MissionState.S2_PASS_BK
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    black = Detection("bk", 0.9, 280, 180, 40, 40)

    decision = controller.step([black], frame, now=0.5, heading_deg=None)

    assert decision.state == MissionState.S2_PASS_BK
    assert decision.target_label == "bk-pass-right"
    assert decision.target_x == 325.5
    assert decision.steer_bias == 0
    assert decision.reason == "track black buoy to pass on right"


def test_pass_black_holds_last_visual_target_during_brief_detection_loss():
    controller = MissionController(config())
    controller.state = MissionState.S2_PASS_BK
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    black = Detection("bk", 0.9, 280, 180, 40, 40)
    controller.step([black], frame, now=0.2, heading_deg=None)

    decision = controller.step([], frame, now=0.5, heading_deg=None)

    assert decision.target_x == 325.5
    assert decision.steer_bias == 0


def test_black_dropout_does_not_confirm_pass_or_start_arc():
    cfg = config()
    controller = MissionController(cfg)
    controller.state = MissionState.S2_PASS_BK
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)

    decisions = [
        controller.step([], frame, now=timestamp)
        for timestamp in (0.5, 0.6, 0.7, 1.1)
    ]

    assert all(decision.state == MissionState.S2_PASS_BK for decision in decisions)
    assert all(decision.target_x is None for decision in decisions)
    assert all(decision.reason == "continue visual pass path"
               for decision in decisions)
    assert controller.black_exit_confirmations == 0
    assert controller.black_pass_confirmed is False


def test_tracked_black_buoy_does_not_confirm_passed_position():
    controller = MissionController(config())
    controller.state = MissionState.S2_PASS_BK
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    predicted_black = Detection("bk", 0.4, 20, 180, 40, 40, tracked=True)

    decision = controller.step([predicted_black], frame, now=1.1)

    assert decision.state == MissionState.S2_PASS_BK
    assert controller.black_exit_confirmations == 0
    assert controller.black_pass_confirmed is False


def test_black_pass_requires_consecutive_fresh_observations_left_of_exit_line():
    controller = MissionController(config())
    controller.state = MissionState.S2_PASS_BK
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    black_left = Detection("bk", 0.9, 20, 180, 40, 40)
    black_center = Detection("bk", 0.9, 120, 180, 40, 40)

    first = controller.step([black_left], frame, now=0.5)
    second = controller.step([black_center], frame, now=0.6)
    third = controller.step([black_left], frame, now=0.7)
    fourth = controller.step([black_left], frame, now=0.8)
    confirmed = controller.step([black_left], frame, now=0.9)
    arc = controller.step([], frame, now=1.1)

    assert first.state == MissionState.S2_PASS_BK
    assert second.state == MissionState.S2_PASS_BK
    assert third.state == MissionState.S2_PASS_BK
    assert fourth.state == MissionState.S2_PASS_BK
    assert confirmed.state == MissionState.S2_PASS_BK
    assert confirmed.target_label == "left-waypoint"
    assert controller.black_pass_confirmed is True
    assert arc.state == MissionState.S2_ARC_TO_BE


def test_bounded_finish_search_holds_course_and_tracks_be_when_seen():
    controller = MissionController(config())
    controller.state = MissionState.SEARCH
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)

    searching = controller.step([], frame, now=1)
    assert searching.target_label == "search-forward"
    assert searching.target_x == frame.shape[1] / 2

    blue = Detection("be", 0.9, 380, 200, 40, 40)
    tracking = controller.step([blue], frame, now=2)
    assert tracking.target_label == "be"
    assert tracking.target_x == blue.center_x


def test_black_approach_targets_clear_path_to_right_of_buoy():
    controller = MissionController(config())
    controller.state = MissionState.S2_APPROACH_BK
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    black = Detection("bk", 0.9, 350, 100, 40, 20)

    decision = controller.step([black], frame, now=0.1)

    assert decision.target_x == 395.5
    assert decision.target_x > black.center_x
    assert decision.target_label == "bk-pass-right"


def test_black_obstacle_pass_requires_confirmed_near_and_clear_frames():
    cfg = config()
    cfg["mission"]["black_near_height_ratio"] = 0.08
    controller = MissionController(cfg)
    controller.state = MissionState.S2_APPROACH_BK
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((100, 100, 3), dtype=np.uint8)
    black = Detection("bk", 0.9, 20, 30, 20, 9)

    controller.step([black], frame, now=0.1)
    controller.step([black], frame, now=0.2)
    assert controller.state == MissionState.S2_APPROACH_BK
    controller.step([black], frame, now=0.3)
    assert controller.state == MissionState.S2_PASS_BK

    black_left = Detection("bk", 0.9, 0, 30, 10, 9)
    controller.step([], frame, now=0.8)
    controller.step([black_left], frame, now=1.0)
    controller.step([black_left], frame, now=1.2)
    assert controller.state == MissionState.S2_PASS_BK
    controller.step([black_left], frame, now=1.3)
    assert controller.state == MissionState.S2_ARC_TO_BE


def test_square_photo_burst_keeps_sharp_frame_when_other_frames_are_blurry(tmp_path):
    cfg = config()
    cfg["mission"]["photo_directory"] = str(tmp_path)
    cfg["mission"]["square_max_aspect_error"] = 0.9
    controller = MissionController(cfg)
    controller.start(now=0)
    square = Detection("sy", 0.9, 100, 100, 80, 44)
    blurry = np.zeros((511, 511, 3), dtype=np.uint8)
    sharp = np.zeros_like(blurry)
    sharp[100:144, 100:180] = np.random.default_rng(42).integers(
        0, 256, (44, 80, 3), dtype=np.uint8)

    controller._maybe_capture_square(blurry, square, [square])
    controller._maybe_capture_square(sharp, square, [square])
    captured = controller._maybe_capture_square(blurry, square, [square])

    assert captured is True
    assert controller.photo_taken is True
    assert len(list(tmp_path.glob("photo_sy_*.jpg"))) == 2


def test_finish_contact_can_be_confirmed_from_bottom_frame_edge():
    controller = MissionController(config())
    controller.state = MissionState.S3_APPROACH_BE
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    blue_at_bottom = Detection("be", 0.9, 200, 420, 100, 100)
    decision = controller.step([blue_at_bottom], frame, now=1)
    assert decision.state == MissionState.S3_APPROACH_BE
    assert decision.stop is False
    assert decision.target_x == blue_at_bottom.center_x
    assert controller.blue_was_large is True


def test_finish_area_uses_active_letterboxed_image_region():
    controller = MissionController(config())
    controller.state = MissionState.S3_APPROACH_BE
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    blue = Detection("be", 0.9, 100, 110, 306, 240)

    decision = controller.step([blue], frame, now=1, content_rect=(0, 106, 511, 299))

    assert decision.state == MissionState.S3_APPROACH_BE
    assert decision.stop is False
    assert controller.blue_was_large is True


def test_finish_contact_after_large_blue_disappears():
    controller = MissionController(config())
    controller.state = MissionState.S3_APPROACH_BE
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    large_blue = Detection("be", 0.9, 50, 50, 400, 350)
    first = controller.step([large_blue], frame, now=1)
    first_missing = controller.step([], frame, now=1.1)
    second_missing = controller.step([], frame, now=1.2)
    final = controller.step([], frame, now=1.3)
    assert first.state == MissionState.S3_APPROACH_BE
    assert first_missing.state == MissionState.S3_APPROACH_BE
    assert first_missing.stop is False
    assert first_missing.target_x == large_blue.center_x
    assert second_missing.state == MissionState.S3_APPROACH_BE
    assert final.state == MissionState.DONE
    assert final.stop is True


def test_finish_disappearance_before_close_does_not_finish_mission():
    controller = MissionController(config())
    controller.state = MissionState.S3_APPROACH_BE
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    small_blue = Detection("be", 0.9, 220, 200, 40, 40)

    controller.step([small_blue], frame, now=1)
    decisions = [controller.step([], frame, now=1 + i * 0.1) for i in range(1, 5)]

    assert controller.blue_was_large is False
    assert all(decision.state == MissionState.S3_APPROACH_BE for decision in decisions)
    assert all(decision.stop is False for decision in decisions)


def test_arc_enters_bounded_search_then_times_out():
    controller = MissionController(config())
    controller.state = MissionState.S2_ARC_TO_BE
    controller.state_started_at = 0
    controller.started_at = 0
    controller.arc_start_heading = 90.0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    searching = controller.step([], frame, now=1, heading_deg=-40.0)
    assert searching.state == MissionState.SEARCH
    assert searching.target_x is not None
    stopped = controller.step([], frame, now=10, heading_deg=-40.0)
    assert stopped.state == MissionState.SAFE_STOP


def test_arc_without_heading_feedback_enters_bounded_search():
    cfg = config()
    cfg["mission"]["arc_no_heading_timeout_s"] = 3.0
    controller = MissionController(cfg)
    controller.state = MissionState.S2_ARC_TO_BE
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)

    turning = controller.step([], frame, now=2.9, heading_deg=None)
    searching = controller.step([], frame, now=3.0, heading_deg=None)

    assert turning.state == MissionState.S2_ARC_TO_BE
    assert turning.target_label == "left-waypoint"
    assert searching.state == MissionState.SEARCH
    assert searching.target_x is not None
    assert searching.target_label == "search-forward"
    assert "without blue" in controller.transitions[-1].reason


def test_arc_uses_heading_feedback_to_bound_left_turn_and_hold_course():
    controller = MissionController(config())
    controller.state = MissionState.S2_ARC_TO_BE
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)

    turning = controller.step([], frame, now=1, heading_deg=90.0)
    held = controller.step([], frame, now=2, heading_deg=45.0)
    searching = controller.step([], frame, now=3, heading_deg=0.0)

    assert turning.state == MissionState.S2_ARC_TO_BE
    assert turning.target_x == frame.shape[1] / 2
    assert turning.steer_bias < 0
    assert held.state == MissionState.S2_ARC_TO_BE
    assert held.steer_bias < 0
    assert abs(held.steer_bias) < abs(turning.steer_bias)
    assert searching.state == MissionState.SEARCH
    assert searching.target_x == frame.shape[1] / 2
    assert abs(searching.steer_bias) < 1e-9


def test_search_holds_arc_heading_instead_of_continuing_to_turn():
    controller = MissionController(config())
    controller.state = MissionState.S2_ARC_TO_BE
    controller.state_started_at = 0
    controller.started_at = 0
    controller._set_arc_heading(90.0)
    controller.state = MissionState.SEARCH
    controller.state_started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)

    decision = controller.step([], frame, now=1, heading_deg=0.0)

    assert decision.state == MissionState.SEARCH
    assert decision.target_x == frame.shape[1] / 2
    assert decision.steer_bias == 0
    assert decision.reason == "hold bounded heading while searching for finish"


def test_arc_keeps_processing_video_and_tracks_first_blue_detection():
    controller = MissionController(config())
    controller.state = MissionState.S2_ARC_TO_BE
    controller.state_started_at = 0
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    blue = Detection("be", 0.9, 350, 200, 40, 40)

    first = controller.step([blue], frame, now=1, heading_deg=60)
    second = controller.step([blue], frame, now=2, heading_deg=50)
    confirmed = controller.step([blue], frame, now=3, heading_deg=40)

    assert first.state == MissionState.S2_ARC_TO_BE
    assert first.target_x == blue.center_x
    assert second.target_x == blue.center_x
    assert confirmed.state == MissionState.S3_APPROACH_BE
    assert confirmed.target_x == blue.center_x


def test_arc_right_heading_change_does_not_trigger_left_turn_limit():
    cfg = config()
    cfg["mission"]["arc_search_heading_deg"] = 90
    controller = MissionController(cfg)
    controller.state = MissionState.S2_ARC_TO_BE
    controller.state_started_at = 0
    controller.started_at = 0
    controller.arc_start_heading = 90
    frame = np.zeros((511, 511, 3), dtype=np.uint8)

    decision = controller.step([], frame, now=2, heading_deg=180)

    assert decision.state == MissionState.S2_ARC_TO_BE
    assert decision.target_label == "heading-hold"


def test_state_transitions_are_recorded_with_reason():
    controller = MissionController(config())
    ready(controller)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    pair = [Detection("bg", 0.9, 180, 100, 30, 80), Detection("br", 0.9, 300, 100, 30, 80)]
    controller.step(pair, frame, now=1)
    controller.step([], frame, now=2)
    controller.step([], frame, now=2.1)
    assert controller.transitions
    transition = next(item for item in controller.transitions
                      if item.current == MissionState.S2_APPROACH_BK)
    assert transition.previous == MissionState.S1_GATES
    assert transition.current == MissionState.S2_APPROACH_BK
    assert "cleared" in transition.reason

def test_photo_taken_flag_prevents_duplicate_capture(tmp_path):
    import numpy as np

    cfg = config()
    cfg["mission"]["photo_directory"] = str(tmp_path)
    controller = MissionController(cfg)
    controller.start(now=0)
    square = Detection("sy", 0.95, 100, 100, 80, 80)
    frames = [np.random.default_rng(seed).integers(0, 256, (511, 511, 3), dtype=np.uint8)
              for seed in range(3)]
    for frame in frames:
        controller._maybe_capture_square(frame, square, [square])
    assert controller.photo_taken is True
    assert controller._maybe_capture_square(frames[0], square, [square]) is False
    originals = [path for path in tmp_path.glob("photo_sy_*.jpg") if "_overlay" not in path.name]
    assert len(originals) == 1


def test_start_resets_run_scoped_mission_state():
    controller = MissionController(config())
    controller.gates_passed = 2
    controller.photo_taken = True
    controller.state = MissionState.S3_APPROACH_BE
    controller.black_heading = 42.0
    controller.start(now=0)
    assert controller.state == MissionState.PREFLIGHT
    assert controller.gates_passed == 0
    assert controller.photo_taken is False
    assert controller.black_heading is None
    controller.mark_preflight(True)
    decision = controller.step([], np.zeros((10, 10, 3), dtype=np.uint8), now=1)
    assert decision.state == MissionState.S1_GATES


def test_failed_preflight_aborts_before_processing_mission():
    controller = MissionController(config())
    controller.start(now=0)
    controller.mark_preflight(False, "camera unavailable")
    decision = controller.step(
        [Detection("bg", 0.9, 180, 100, 30, 80)],
        np.zeros((511, 511, 3), dtype=np.uint8),
        now=1,
    )
    assert decision.state == MissionState.ABORT
    assert decision.stop is True
    assert controller.gates_passed == 0

def test_tracker_preserves_multiple_gate_pairs_for_mission_selection():
    from usv.object_detection.tracking import ObjectTracker

    tracker = ObjectTracker(max_missing_frames=2)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    far_green = Detection("bg", 0.9, 40, 40, 30, 40)
    far_red = Detection("br", 0.9, 440, 40, 30, 40)
    near_green = Detection("bg", 0.9, 180, 200, 60, 80)
    near_red = Detection("br", 0.9, 260, 200, 60, 80)
    tracked = tracker.update([far_green, far_red, near_green, near_red])
    controller = MissionController(config())
    ready(controller)
    decision = controller.step(tracked, frame, now=1)
    assert decision.target_x == (near_green.center_x + near_red.center_x) / 2

def test_gate_pair_prefers_coherent_pair_over_cross_gate_area():
    controller = MissionController(config())
    ready(controller)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    cross_green = Detection("bg", 0.9, 60, 10, 60, 100)
    cross_red = Detection("br", 0.9, 300, 300, 60, 100)
    coherent_green = Detection("bg", 0.9, 120, 200, 50, 60)
    coherent_red = Detection("br", 0.9, 240, 200, 50, 60)
    decision = controller.step(
        [cross_green, cross_red, coherent_green, coherent_red], frame, now=1)
    expected = min(
        (coherent_green.center_x + coherent_red.center_x) / 2
        + frame.shape[1] * config()["mission"]["gate_route_offset_fraction"],
        coherent_red.x - frame.shape[1] * 0.04,
    )
    assert decision.target_x == expected

def test_done_is_terminal_and_does_not_flip_to_timeout():
    controller = MissionController(config())
    controller.state = MissionState.DONE
    controller.started_at = 0
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    decision = controller.step([], frame, now=10_000)
    assert decision.state == MissionState.DONE
    assert decision.stop is True


def test_gate_pair_off_center_targets_its_midpoint():
    controller = MissionController(config())
    ready(controller)
    frame = np.zeros((511, 511, 3), dtype=np.uint8)
    green = Detection("bg", 0.9, 330, 200, 40, 60)
    red = Detection("br", 0.9, 400, 200, 50, 70)
    decision = controller.step([green, red], frame, now=1)
    assert decision.target_x == (green.center_x + red.center_x) / 2


def test_gate_route_offsets_alternate_right_left_right_and_stay_inside_opening():
    controller = MissionController(config())
    frame_width = 511
    green = Detection("bg", 0.9, 160, 200, 30, 60)
    red = Detection("br", 0.9, 320, 200, 30, 60)
    center = frame_width / 2
    offset = frame_width * config()["mission"]["gate_route_offset_fraction"]

    targets = [
        controller._gate_target_x(green, red, frame_width, gate_index)
        for gate_index in range(3)
    ]

    assert np.allclose(targets, [center + offset, center - offset, center + offset])
    assert green.x + green.width < min(targets)
    assert max(targets) < red.x
