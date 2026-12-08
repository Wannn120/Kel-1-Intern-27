from usv.control import AdaptiveController
from usv.types import Detection, MissionDecision, MissionState


def config():
    return {
        "control": {"center_x": 255.5, "frame_width": 511, "kp": 0.65, "kd": 0.08,
                    "steering_pwm_center": 1500, "steering_pwm_min": 1300, "steering_pwm_max": 1700,
                    "steering_inverted": False, "throttle_pwm_stop": 1500, "throttle_pwm_min": 1500,
                    "throttle_pwm_max": 1650, "max_pwm_change_per_s": 180,
                    "max_steer_error_for_cruise": 0.2, "close_object_area_ratio": 0.16},
        "speed": {"cruise_pwm": 1580, "turn_slowdown": 0.35, "near_object_slowdown": 0.4,
                  "low_confidence_slowdown": 0.25,
                  "minimum_pwm": 1520, "maximum_pwm": 1650, "black_pass_pwm": 1550,
                  "arc_pwm": 1540, "finish_approach_pwm": 1540, "finish_push_pwm": 1530},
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


def test_finish_push_uses_configured_limited_pwm():
    controller = AdaptiveController(config())
    decision = MissionDecision(MissionState.S3_CONTACT_STOP, None, None, 1)
    result = controller.compute(decision, [], (511, 511, 3), 0.25)
    assert result.throttle_pwm == 1530


def test_off_center_target_slows_adaptive_speed():
    controller = AdaptiveController(config())
    centered = MissionDecision(MissionState.S1_GATES, 255.5, "gate", 1)
    off_center = MissionDecision(MissionState.S1_GATES, 100, "gate", 1)
    for _ in range(20):
        fast = controller.compute(centered, [], (511, 511, 3), 0.1)
    slower = controller.compute(off_center, [], (511, 511, 3), 0.1)
    assert slower.throttle_pwm < fast.throttle_pwm


def test_black_pass_speed_cap_still_slows_for_near_buoy():
    decision = MissionDecision(MissionState.S2_PASS_BK, None, "bk", 0.65)
    far_controller, near_controller = AdaptiveController(config()), AdaptiveController(config())
    far_buoy = Detection("bk", 0.95, 200, 150, 40, 50)
    near_buoy = Detection("bk", 0.95, 170, 100, 160, 220)
    for _ in range(10):
        far = far_controller.compute(decision, [far_buoy], (511, 511, 3), 0.1)
        near = near_controller.compute(decision, [near_buoy], (511, 511, 3), 0.1)
    assert near.throttle_pwm < far.throttle_pwm
