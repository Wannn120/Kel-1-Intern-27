from usv.control_boat.control import AdaptiveController
from usv.core.types import Detection, MissionDecision, MissionState


def config():
    return {
        "control": {"center_x": 255.5, "frame_width": 511, "kp": 0.65, "kd": 0.08,
                    "steering_pwm_center": 1500, "steering_pwm_min": 1300, "steering_pwm_max": 1700,
                    "steering_inverted": False, "throttle_pwm_stop": 1500, "throttle_pwm_min": 1500,
                    "throttle_pwm_max": 1650, "max_pwm_change_per_s": 180,
                    "max_steer_error_for_cruise": 0.2, "close_object_area_ratio": 0.16},
        "speed": {"cruise_pwm": 1580, "turn_slowdown": 0.35, "near_object_slowdown": 0.4,
                  "low_confidence_slowdown": 0.25,
                  "minimum_pwm": 1540, "maximum_pwm": 1650, "black_pass_pwm": 1550,
                  "arc_pwm": 1540, "finish_approach_pwm": 1540, "finish_push_pwm": 1540},
    }


def test_missing_navigation_target_stops_throttle():
    controller = AdaptiveController(config())
    decision = MissionDecision(MissionState.S1_GATES, None, "gate", 1)
    for _ in range(10):
        result = controller.compute(decision, [], (511, 511, 3), 0.25)
    assert result.throttle_pwm == 1500


def test_safe_stop_bypasses_throttle_slew_limit():
    controller = AdaptiveController(config())
    centered = MissionDecision(MissionState.S1_GATES, 255.5, "gate", 1)
    for _ in range(10):
        controller.compute(centered, [], (511, 511, 3), 0.1)
    stopped = MissionDecision(MissionState.SAFE_STOP, None, None, 0, stop=True)
    assert controller.compute(stopped, [], (511, 511, 3), 0.01).throttle_pwm == 1500


def test_finish_contact_state_always_outputs_neutral_throttle():
    controller = AdaptiveController(config())
    decision = MissionDecision(MissionState.S3_CONTACT_STOP, None, None, 1)
    result = controller.compute(decision, [], (511, 511, 3), 0.25)
    assert result.throttle_pwm == 1500


def test_done_state_outputs_neutral_throttle_immediately():
    controller = AdaptiveController(config())
    decision = MissionDecision(MissionState.DONE, None, None, 0, stop=True)

    assert controller.compute(decision, [], (511, 511, 3), 0.01).throttle_pwm == 1500


def test_steering_pwm_scale_is_configurable_without_changing_center():
    settings = config()
    settings["control"]["steering_pwm_per_error"] = 100
    settings["control"]["kd"] = 0
    settings["control"]["max_pwm_change_per_s"] = 1000
    controller = AdaptiveController(settings)
    decision = MissionDecision(MissionState.S1_GATES, 355.5, "gate", 1)

    result = controller.compute(decision, [], (511, 511, 3), 0.25)

    assert result.steering_pwm == 1525


def test_state_change_resets_steering_derivative_kick():
    settings = config()
    settings["control"]["max_pwm_change_per_s"] = 10_000
    controller = AdaptiveController(settings)
    gate = MissionDecision(MissionState.S1_GATES, 355.5, "gate", 1)
    passing_black = MissionDecision(
        MissionState.S2_PASS_BK, None, "bk", 0.65, steer_bias=-0.25)
    controller.compute(gate, [], (511, 511, 3), 0.1)

    result = controller.compute(passing_black, [], (511, 511, 3), 0.1)

    assert result.steering_pwm == 1459


def test_off_center_target_slows_throttle_for_large_turn():
    settings = config()
    settings["control"]["max_pwm_change_per_s"] = 10_000
    settings["control"]["kd"] = 0
    controller = AdaptiveController(settings)
    centered = MissionDecision(MissionState.S1_GATES, 255.5, "gate", 1)
    off_center = MissionDecision(MissionState.S1_GATES, 100, "gate", 1)

    fast = controller.compute(centered, [], (511, 511, 3), 1 / 15)
    slower = controller.compute(off_center, [], (511, 511, 3), 1 / 15)

    assert fast.throttle_pwm == 1580
    assert slower.throttle_pwm == 1552


def test_black_pass_speed_is_fixed_and_forward_near_buoy():
    decision = MissionDecision(MissionState.S2_PASS_BK, None, "bk", 0.65)
    far_controller, near_controller = AdaptiveController(config()), AdaptiveController(config())
    far_buoy = Detection("bk", 0.95, 200, 150, 40, 50)
    near_buoy = Detection("bk", 0.95, 170, 100, 160, 220)
    for _ in range(10):
        far = far_controller.compute(decision, [far_buoy], (511, 511, 3), 0.1)
        near = near_controller.compute(decision, [near_buoy], (511, 511, 3), 0.1)
    assert near.throttle_pwm == far.throttle_pwm == 1540
    assert near.throttle_pwm > config()["control"]["throttle_pwm_stop"]


def test_large_turn_keeps_calibrated_forward_thrust_minimum():
    settings = config()
    settings["control"]["max_pwm_change_per_s"] = 10_000
    settings["control"]["kd"] = 0
    controller = AdaptiveController(settings)
    decision = MissionDecision(
        MissionState.S2_ARC_TO_BE, 127.75, "left-waypoint", 0.7,
    )

    result = controller.compute(decision, [], (511, 511, 3), 0.25)

    assert result.throttle_pwm == settings["speed"]["minimum_pwm"] == 1540


def test_mission_speed_hint_scales_throttle_above_neutral():
    settings = config()
    settings["control"]["max_pwm_change_per_s"] = 10_000
    settings["control"]["kd"] = 0
    full_speed = AdaptiveController(settings)
    reduced_speed = AdaptiveController(settings)
    full_decision = MissionDecision(MissionState.S1_GATES, 255.5, "gate", 1.0)
    reduced_decision = MissionDecision(MissionState.S1_GATES, 255.5, "gate", 0.5)

    full = full_speed.compute(full_decision, [], (511, 511, 3), 1 / 15)
    reduced = reduced_speed.compute(reduced_decision, [], (511, 511, 3), 1 / 15)

    assert full.throttle_pwm == 1580
    assert reduced.throttle_pwm == 1540


def test_same_replay_inputs_and_fixed_dt_produce_identical_commands():
    decisions = [
        MissionDecision(MissionState.S1_GATES, 255.5, "gate", 1.0),
        MissionDecision(MissionState.S1_GATES, 355.5, "gate", 0.8),
        MissionDecision(MissionState.S2_ARC_TO_BE, 180.0, "left-waypoint", 0.7),
    ]

    def replay_commands():
        controller = AdaptiveController(config())
        return [
            controller.compute(decision, [], (511, 511, 3), 1 / 15)
            for decision in decisions
        ]

    assert replay_commands() == replay_commands()


def test_bbox_distance_slowdown_and_close_range_steering_are_adaptive():
    settings = config()
    settings["control"].update({
        "adaptive_near_distance_m": 0.8,
        "adaptive_far_distance_m": 4.0,
        "near_object_steering_gain": 1.5,
        "far_object_steering_gain": 0.75,
        "kd": 0,
        "max_pwm_change_per_s": 10_000,
    })
    far_controller, near_controller = AdaptiveController(settings), AdaptiveController(settings)
    far_target = MissionDecision(
        MissionState.S1_GATES, 355.5, "gate", 1, distance_m=4.0)
    near_target = MissionDecision(
        MissionState.S1_GATES, 355.5, "gate", 1, distance_m=0.8)

    far = far_controller.compute(far_target, [], (511, 511, 3), 0.1)
    near = near_controller.compute(near_target, [], (511, 511, 3), 0.1)

    assert far.throttle_pwm == 1552
    assert near.throttle_pwm == settings["speed"]["minimum_pwm"]
    assert near.steering_pwm > far.steering_pwm > 1500


def test_controller_estimates_distance_from_detection_box_height():
    settings = config()
    settings["control"].update({
        "adaptive_near_distance_m": 0.8,
        "adaptive_far_distance_m": 4.0,
        "near_object_steering_gain": 1.5,
        "far_object_steering_gain": 0.75,
        "kd": 0,
        "max_pwm_change_per_s": 10_000,
    })
    controller = AdaptiveController(settings)
    decision = MissionDecision(MissionState.S1_GATES, 355.5, "gate", 1)
    far_gate = Detection("bg", 0.9, 20, 20, 30, 20)
    near_gate = Detection("bg", 0.9, 20, 20, 100, 220)

    far = controller.compute(decision, [far_gate], (511, 511, 3), 0.1)
    near = controller.compute(decision, [near_gate], (511, 511, 3), 0.1)

    assert near.throttle_pwm < far.throttle_pwm
    assert near.steering_pwm > far.steering_pwm


def test_active_mission_phase_pwm_never_commands_reverse():
    settings = config()
    controller = AdaptiveController(settings)
    phases = (
        (MissionState.S1_GATES, "gate", 1580),
        (MissionState.S2_APPROACH_BK, "bk-pass-right", 1550),
        (MissionState.S2_PASS_BK, "bk-pass-right", 1550),
        (MissionState.S2_ARC_TO_BE, "left-waypoint", 1540),
        (MissionState.SEARCH, "search-forward", 1540),
        (MissionState.S3_APPROACH_BE, "be", 1540),
    )
    for state, target_label, expected_pwm in phases:
        decision = MissionDecision(state, 255.5, target_label, 1)
        for _ in range(10):
            command = controller.compute(decision, [], (511, 511, 3), 0.1)
        assert command.throttle_pwm == expected_pwm
        assert command.throttle_pwm >= settings["control"]["throttle_pwm_stop"]
