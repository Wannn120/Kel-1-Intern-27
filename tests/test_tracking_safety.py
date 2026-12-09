import time

import numpy as np

from usv.hardware.devices import LatestFrameCamera
from usv.control_boat.safety import SafetyMonitor
from usv.object_detection.tracking import ObjectTracker
from usv.core.types import Detection, MissionDecision, MissionState, VehicleTelemetry


def safety_config():
    return {
        "mission": {
            "obstacle_area_ratio": 0.30,
            "obstacle_center_fraction": 0.18,
            "obstacle_min_confidence": 0.55,
            "obstacle_avoid_s": 2.0,
            "obstacle_avoid_fraction": 0.50,
        },
        "control": {"reverse_enabled": False},
        "safety": {
            "require_battery_telemetry": True,
            "minimum_battery_pct": 20,
            "coast_s": 0.5,
            "hold_s": 2.0,
            "search_s": 5.0,
            "telemetry_stale_s": 2.0,
            "stall_throttle_pwm": 1520,
            "stall_speed_mps": 0.1,
            "stall_timeout_s": 5.0,
            "search_sweep_period_s": 1.0,
            "search_sweep_fraction": 0.2,
            "initial_target_timeout_s": 8.0,
            "no_buoy_timeout_s": 10.0,
        },
    }


def test_tracker_coasts_briefly_then_expires():
    tracker = ObjectTracker(max_missing_frames=1)
    observed = tracker.update([Detection("be", 0.9, 10, 20, 30, 40)])
    predicted = tracker.update([])
    expired = tracker.update([])
    assert observed[0].tracked is False
    assert predicted[0].tracked is True
    assert expired == []


def test_recovery_resets_target_context_when_mission_stage_changes():
    monitor = SafetyMonitor(safety_config())
    telemetry = VehicleTelemetry(heading_deg=90.0)
    gate = MissionDecision(MissionState.S1_GATES, 200, "gate", 1)
    monitor.recover(gate, [Detection("bg", 0.9, 180, 100, 30, 80)],
                    telemetry, now=1.0, frame_width=511)

    black_buoy = MissionDecision(MissionState.S2_APPROACH_BK, None, "bk", 0)
    waiting = monitor.recover(black_buoy, [], telemetry, now=1.1, frame_width=511)
    assert waiting.stop is False
    assert waiting.target_x > 511 / 2
    assert waiting.reason == "bounded initial sweep while searching for bk"

    timed_out = monitor.recover(black_buoy, [], telemetry, now=10.0, frame_width=511)
    assert timed_out.stop is True
    assert timed_out.level == 5


def test_tracked_prediction_does_not_restart_initial_target_timeout():
    config = safety_config()
    config["safety"]["initial_target_timeout_s"] = 2.0
    monitor = SafetyMonitor(config)
    decision = MissionDecision(MissionState.S1_GATES, 200, "gate", 1)
    predicted = Detection("bg", 0.4, 180, 100, 30, 80, tracked=True)

    waiting = monitor.recover(decision, [predicted], VehicleTelemetry(),
                              now=1.0, frame_width=511)
    assert waiting.reason == "no initial visual target"
    timed_out = monitor.recover(decision, [predicted], VehicleTelemetry(),
                                now=3.1, frame_width=511)
    assert timed_out.stop is True


def test_missing_black_target_uses_bounded_initial_sweep_then_stops():
    config = safety_config()
    config["safety"]["initial_target_timeout_s"] = 2.0
    monitor = SafetyMonitor(config)
    decision = MissionDecision(MissionState.S2_APPROACH_BK, None, "bk", 0.75)

    first = monitor.recover(decision, [], VehicleTelemetry(), now=1.0, frame_width=511)
    second = monitor.recover(decision, [], VehicleTelemetry(), now=2.1, frame_width=511)
    timed_out = monitor.recover(decision, [], VehicleTelemetry(), now=3.1, frame_width=511)

    assert first.target_x > 511 / 2
    assert first.speed_hint == 0.15
    assert first.stop is False
    assert second.target_x < 511 / 2
    assert timed_out.stop is True


def test_bk_pass_right_steering_label_maps_to_real_black_buoy_detection():
    monitor = SafetyMonitor(safety_config())
    decision = MissionDecision(
        MissionState.S2_APPROACH_BK, 320, "bk-pass-right", 0.75)
    black = Detection("bk", 0.9, 250, 150, 40, 50)

    action = monitor.recover(
        decision, [black], VehicleTelemetry(), now=1.0, frame_width=511)

    assert action.stop is False
    assert action.reason == "visual target visible"


def test_fresh_target_resumes_recovery_tracking_after_initial_wait():
    monitor = SafetyMonitor(safety_config())
    decision = MissionDecision(MissionState.S1_GATES, 200, "gate", 1)
    telemetry = VehicleTelemetry(heading_deg=90.0)
    monitor.recover(decision, [], telemetry, now=1.0, frame_width=511)
    visible = monitor.recover(
        decision, [Detection("bg", 0.9, 180, 100, 30, 80)],
        telemetry, now=2.0, frame_width=511,
    )
    lost = monitor.recover(decision, [], telemetry, now=2.6, frame_width=511)
    assert visible.reason == "visual target visible"
    assert lost.level == 2
    assert lost.reason.startswith("level 2")


def test_preflight_checks_battery_only():
    monitor = SafetyMonitor(safety_config())
    missing = monitor.check_preflight(VehicleTelemetry(heartbeat_ok=True))
    assert any("heartbeat" not in item.lower() for item in missing)
    assert any("battery telemetry" in item for item in missing)

    valid = VehicleTelemetry(
        heartbeat_ok=True,
        battery_remaining_pct=80,
        battery_age_s=0.1,
    )
    assert monitor.check_preflight(valid) == []


def test_runtime_stops_for_low_or_stale_battery():
    monitor = SafetyMonitor(safety_config())
    low = VehicleTelemetry(heartbeat_ok=True, battery_remaining_pct=10,
                           battery_age_s=0.1)
    stale = VehicleTelemetry(heartbeat_ok=True, battery_remaining_pct=80,
                             battery_age_s=5)
    assert monitor.check_runtime(low) == "battery below configured minimum"
    assert monitor.check_runtime(stale) == "battery telemetry stale while required"


def test_operator_takeover_stops_autonomy():
    monitor = SafetyMonitor(safety_config())
    telemetry = VehicleTelemetry(manual_override_active=True)
    assert monitor.check_runtime(telemetry) == "operator manual override activated"


def test_missing_buoys_stop_only_after_configured_continuous_timeout():
    monitor = SafetyMonitor(safety_config())
    buoy = Detection("bg", 0.9, 180, 100, 30, 80)

    assert monitor.check_buoy_visibility([buoy], 0.0) is None
    assert monitor.check_buoy_visibility([], 9.99) is None
    assert monitor.check_buoy_visibility([], 10.0) == "no buoy detections for 10.0s"


def test_tracked_predictions_do_not_reset_missing_buoy_timeout():
    monitor = SafetyMonitor(safety_config())
    buoy = Detection("bk", 0.4, 180, 100, 30, 80, tracked=True)

    assert monitor.check_buoy_visibility([], 0.0) is None
    assert monitor.check_buoy_visibility([buoy], 9.0) is None
    assert monitor.check_buoy_visibility([], 10.0) == "no buoy detections for 10.0s"


def test_fresh_buoy_detection_resets_missing_timeout():
    monitor = SafetyMonitor(safety_config())
    buoy = Detection("be", 0.9, 180, 100, 30, 80)

    assert monitor.check_buoy_visibility([], 0.0) is None
    assert monitor.check_buoy_visibility([buoy], 9.0) is None
    assert monitor.check_buoy_visibility([], 18.99) is None
    assert monitor.check_buoy_visibility([], 19.0) == "no buoy detections for 10.0s"


def test_recovery_state_resets_do_not_restart_missing_buoy_timeout():
    monitor = SafetyMonitor(safety_config())
    decision = MissionDecision(MissionState.S2_PASS_BK, None, "bk", 0.65)

    assert monitor.check_buoy_visibility([], 0.0) is None
    for now in (2.0, 5.0, 9.0):
        monitor.recover(decision, [], VehicleTelemetry(), now, frame_width=511)

    assert monitor.check_buoy_visibility([], 9.99) is None
    assert monitor.check_buoy_visibility([], 10.0) == "no buoy detections for 10.0s"


def test_stall_detection_is_disabled_without_dedicated_sensor():
    monitor = SafetyMonitor(safety_config())
    telemetry = VehicleTelemetry(speed_mps=0.0)
    assert monitor.check_stall(1580, telemetry, 1.0) is None
    assert monitor.stall_response(1580, telemetry, 5.9).stop is False


def test_large_centered_nontarget_obstacle_triggers_bounded_recovery():
    monitor = SafetyMonitor(safety_config())
    decision = MissionDecision(MissionState.S1_GATES, 255, "gate", 1)
    frame_shape = (511, 511, 3)
    obstacle = Detection("bk", 0.9, 55, 55, 400, 400)
    action = monitor.avoid_obstacle(decision, [obstacle], frame_shape, now=1.0)
    assert action is not None
    assert action.stop is False
    assert action.target_x != decision.target_x
