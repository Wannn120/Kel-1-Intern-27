import time

import numpy as np

from usv.hardware import LatestFrameCamera
from usv.geo import DeadReckoner
from usv.safety import SafetyMonitor, bearing_deg, distance_m
from usv.tracking import ObjectTracker
from usv.types import Detection, MissionDecision, MissionState, VehicleTelemetry


def safety_config():
    return {
        "mission": {},
        "safety": {"require_gps_fix": True, "require_battery_telemetry": True,
                   "minimum_battery_pct": 20, "geofence_radius_m": 20,
                   "coast_s": 0.5, "hold_s": 2.0, "search_s": 5.0, "return_s": 8.0,
                   "search_sweep_period_s": 1.0, "search_sweep_fraction": 0.2,
                   "telemetry_stale_s": 2.0, "max_hdop": 2.5,
                   "stall_throttle_pwm": 1520, "stall_speed_mps": 0.1, "stall_timeout_s": 5.0},
    }


def test_tracker_coasts_briefly_then_expires():
    tracker = ObjectTracker(max_missing_frames=1)
    observed = tracker.update([Detection("be", 0.9, 10, 20, 30, 40)])
    predicted = tracker.update([])
    expired = tracker.update([])
    assert observed[0].tracked is False
    assert predicted[0].tracked is True
    assert expired == []


def test_recovery_progresses_from_search_to_gps_return_and_stop():
    monitor = SafetyMonitor(safety_config())
    monitor.home = (0.0, 0.0)
    monitor.last_visual_at = 1.0
    monitor.last_target_x = 200.0
    monitor.last_visual_context = (MissionState.S1_GATES, "gate")
    decision = MissionDecision(MissionState.S1_GATES, 200, "gate", 1)
    telemetry = VehicleTelemetry(heartbeat_ok=True, latitude=0.001, longitude=0.0,
                                 heading_deg=0.0, timestamp=4.0, gps_fix_type=3,
                                 hdop=1.0, gps_age_s=0.1)
    search = monitor.recover(decision, [], telemetry, now=4.0, frame_width=511)
    returning = monitor.recover(decision, [], telemetry, now=7.0, frame_width=511)
    stopped = monitor.recover(decision, [], telemetry, now=9.5, frame_width=511)
    assert search.level == 3 and search.target_x is not None
    assert returning.level == 4 and returning.target_x is not None
    assert stopped.level == 5 and stopped.stop


def test_recovery_resets_target_context_when_mission_stage_changes():
    monitor = SafetyMonitor(safety_config())
    telemetry = VehicleTelemetry(heading_deg=90.0)
    gate = MissionDecision(MissionState.S1_GATES, 200, "gate", 1)
    monitor.recover(gate, [Detection("bg", 0.9, 180, 100, 30, 80)],
                    telemetry, now=1.0, frame_width=511)

    black_buoy = MissionDecision(MissionState.S2_APPROACH_BK, None, "bk", 0)
    waiting = monitor.recover(black_buoy, [], telemetry, now=1.1, frame_width=511)
    assert waiting.stop is True
    assert waiting.level == 0
    assert waiting.reason == "no initial visual target"

    timed_out = monitor.recover(black_buoy, [], telemetry, now=10.0, frame_width=511)
    assert timed_out.stop is True
    assert timed_out.level == 5
    assert "S2_APPROACH_BK" in timed_out.reason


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
    assert timed_out.level == 5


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


def test_preflight_checks_gps_and_battery_and_geofence():
    monitor = SafetyMonitor(safety_config())
    missing = monitor.check_preflight(VehicleTelemetry(heartbeat_ok=True))
    assert any("GPS" in item for item in missing)
    assert any("battery telemetry" in item for item in missing)
    monitor.home = (0.0, 0.0)
    outside = VehicleTelemetry(heartbeat_ok=True, latitude=0.001, longitude=0.0,
                               gps_fix_type=3, battery_remaining_pct=80,
                               hdop=1.0, gps_age_s=0.1, battery_age_s=0.1)
    assert monitor.check_geofence(outside) is not None


def test_preflight_establishes_home_before_geofence_check():
    monitor = SafetyMonitor(safety_config())
    valid = VehicleTelemetry(heartbeat_ok=True, gps_fix_type=3, latitude=0.0,
                             longitude=0.0, battery_remaining_pct=80,
                             hdop=1.0, gps_age_s=0.1, battery_age_s=0.1)
    assert monitor.check_preflight(valid) == []
    assert monitor.home == (0.0, 0.0)


def test_stale_gps_or_battery_blocks_preflight():
    monitor = SafetyMonitor(safety_config())
    stale = VehicleTelemetry(heartbeat_ok=True, gps_fix_type=3, latitude=0.0,
                             longitude=0.0, battery_remaining_pct=80,
                             hdop=1.0, gps_age_s=5, battery_age_s=5)
    failures = monitor.check_preflight(stale)
    assert "GPS telemetry is stale" in failures
    assert "battery telemetry is stale" in failures


def test_runtime_stops_for_low_or_stale_battery():
    monitor = SafetyMonitor(safety_config())
    low = VehicleTelemetry(heartbeat_ok=True, gps_fix_type=3, latitude=0.0,
                           longitude=0.0, battery_remaining_pct=10,
                           hdop=1.0, gps_age_s=0.1, battery_age_s=0.1)
    stale = VehicleTelemetry(heartbeat_ok=True, gps_fix_type=3, latitude=0.0,
                             longitude=0.0, battery_remaining_pct=80,
                             hdop=1.0, gps_age_s=0.1, battery_age_s=5)
    assert monitor.check_runtime(low) == "battery below configured minimum"
    assert monitor.check_runtime(stale) == "battery telemetry stale while required"


def test_operator_takeover_stops_autonomy():
    monitor = SafetyMonitor(safety_config())
    telemetry = VehicleTelemetry(manual_override_active=True)
    assert monitor.check_runtime(telemetry) == "operator manual override activated"


def test_preflight_rejects_bad_hdop():
    monitor = SafetyMonitor(safety_config())
    telemetry = VehicleTelemetry(heartbeat_ok=True, gps_fix_type=3, latitude=0.0,
                                 longitude=0.0, hdop=4.0, battery_remaining_pct=80,
                                 gps_age_s=0.1, battery_age_s=0.1)
    assert "GPS HDOP unavailable or above configured maximum" in monitor.check_preflight(telemetry)


def test_runtime_gps_without_hdop_is_not_usable():
    monitor = SafetyMonitor(safety_config())
    telemetry = VehicleTelemetry(
        heartbeat_ok=True, gps_fix_type=3, latitude=0.0, longitude=0.0,
        hdop=None, gps_age_s=0.1, battery_remaining_pct=80, battery_age_s=0.1,
    )
    assert monitor.gps_position(telemetry) is None
    assert monitor.check_geofence(telemetry, now=1.0) is None
    assert monitor.gps_degraded_since == 1.0


def test_stall_is_detected_only_after_sustained_throttle():
    monitor = SafetyMonitor(safety_config())
    telemetry = VehicleTelemetry(
        speed_mps=0.0, gps_fix_type=3, latitude=0.0, longitude=0.0,
        hdop=1.0, gps_age_s=0.1,
    )
    assert monitor.check_stall(1580, telemetry, 1.0) is None
    assert monitor.check_stall(1580, telemetry, 5.9) is None
    assert monitor.check_stall(1580, telemetry, 6.1) is not None
    assert monitor.check_stall(1500, telemetry, 6.2) is None


def test_stall_reverse_pulse_is_bounded_then_stops_when_still_stuck():
    config = safety_config()
    config["control"] = {"reverse_enabled": True, "reverse_pwm": 1450,
                         "reverse_pulse_s": 1.0, "reverse_attempts": 1}
    monitor = SafetyMonitor(config)
    telemetry = VehicleTelemetry(
        speed_mps=0.0, gps_fix_type=3, latitude=0.0, longitude=0.0,
        hdop=1.0, gps_age_s=0.1,
    )
    assert monitor.stall_response(1580, telemetry, 1.0).stop is False
    first = monitor.stall_response(1580, telemetry, 6.1)
    assert first.reverse is True and first.throttle_pwm == 1450
    assert monitor.stall_response(1580, telemetry, 6.5).reverse is True
    assert monitor.stall_response(1580, telemetry, 7.2).stop is False
    stopped = monitor.stall_response(1580, telemetry, 12.3)
    assert stopped.stop is True
    assert "SAFE_STOP" in stopped.reason


def test_stall_detection_is_disabled_when_gps_quality_is_degraded():
    monitor = SafetyMonitor(safety_config())
    telemetry = VehicleTelemetry(
        speed_mps=0.0, gps_fix_type=2, latitude=0.0, longitude=0.0,
        hdop=1.0, gps_age_s=0.1,
    )
    assert monitor.check_stall(1580, telemetry, 1.0) is None
    assert monitor.check_stall(1580, telemetry, 10.0) is None


def test_large_centered_non_target_is_a_safe_stop():
    monitor = SafetyMonitor({
        "mission": {"obstacle_area_ratio": 0.30, "obstacle_center_fraction": 0.18,
                    "obstacle_min_confidence": 0.55},
        "safety": {},
    })
    obstacle = Detection("bk", 0.9, 105, 100, 300, 300)
    target = Detection("be", 0.9, 105, 100, 300, 300)
    assert monitor.check_obstacle([obstacle], "be", (511, 511, 3)) is not None
    assert monitor.check_obstacle([target], "be", (511, 511, 3)) is None


def test_gps_geometry_helpers():
    assert distance_m(0.0, 0.0, 0.0, 0.0) == 0
    assert 85 < distance_m(0.0, 0.0, 0.001, 0.0) < 115
    assert 89 < bearing_deg(0.0, 0.0, 0.0, 1.0) < 91


class SlowCapture:
    def __init__(self):
        self.count = 0

    def read(self):
        time.sleep(0.01)
        self.count += 1
        return True, np.full((2, 2, 3), self.count % 255, dtype=np.uint8)

    def release(self):
        pass


def test_camera_worker_returns_new_frames_not_duplicates():
    camera = LatestFrameCamera(SlowCapture())
    try:
        first = camera.read(1.0)
        second = camera.read(1.0)
    finally:
        camera.close()
    assert first[0] and second[0]
    assert second[2] > first[2]


def test_square_photo_saves_sharpest_valid_frame(tmp_path):
    from usv.mission import MissionController

    config = {
        "mission": {"square_margin_px": 12, "square_max_aspect_error": 0.35,
                    "square_min_area_ratio": 0.006, "square_min_sharpness": 1,
                    "photo_burst_frames": 3, "photo_directory": str(tmp_path)},
        "safety": {"max_mission_s": 30},
    }
    mission = MissionController(config)
    square = Detection("sy", 0.95, 100, 100, 80, 80)
    frames = [np.random.default_rng(seed).integers(0, 256, (511, 511, 3), dtype=np.uint8)
              for seed in range(3)]
    assert mission._capture_square_burst(frames[0], square) is False
    assert mission._capture_square_burst(frames[1], square) is False
    assert mission._capture_square_burst(frames[2], square) is True
    assert list(tmp_path.glob("photo_sy_*.jpg"))
    assert len(list(tmp_path.glob("photo_sy_*_overlay.jpg"))) == 1


def test_square_focus_is_measured_inside_the_target():
    from usv.mission import MissionController

    config = {"mission": {"square_margin_px": 12, "square_max_aspect_error": 0.35,
                           "square_min_area_ratio": 0.006, "square_min_sharpness": 35,
                           "photo_burst_frames": 3, "photo_directory": "unused"},
              "safety": {"max_mission_s": 30}}
    mission = MissionController(config)
    frame = np.random.default_rng(42).integers(0, 256, (511, 511, 3), dtype=np.uint8)
    frame[100:180, 100:180] = 127
    square = Detection("sy", 0.95, 100, 100, 80, 80)
    sharpness = mission._square_sharpness(frame, square)
    assert sharpness is not None and sharpness < config["mission"]["square_min_sharpness"]

def test_recovery_coast_is_level_one_and_keeps_last_target():
    monitor = SafetyMonitor(safety_config())
    monitor.last_visual_at = 1.0
    monitor.last_target_x = 200.0
    monitor.last_visual_context = (MissionState.S1_GATES, "gate")
    decision = MissionDecision(MissionState.S1_GATES, 200, "gate", 1)
    telemetry = VehicleTelemetry(heartbeat_ok=True, timestamp=1.2)
    action = monitor.recover(decision, [], telemetry, now=1.2, frame_width=511)
    assert action.level == 1
    assert action.target_x == 200.0
    assert action.stop is False


def test_gps_return_prefers_last_visual_fix_over_home():
    monitor = SafetyMonitor(safety_config())
    monitor.home = (0.0, 0.0)
    monitor.last_visual_at = 1.0
    monitor.last_target_x = 200.0
    monitor.last_visual_gps = (0.002, 0.002)
    monitor.last_visual_context = (MissionState.S1_GATES, "gate")
    decision = MissionDecision(MissionState.S1_GATES, 200, "gate", 1)
    telemetry = VehicleTelemetry(heartbeat_ok=True, latitude=0.001, longitude=0.0,
                                 heading_deg=0.0, timestamp=7.0, gps_fix_type=3,
                                 hdop=1.0, gps_age_s=0.1)
    action = monitor.recover(decision, [], telemetry, now=7.0, frame_width=511)
    assert action.level == 4
    assert "last visual fix" in action.reason


def test_obstacle_avoidance_steers_away_then_escalates():
    monitor = SafetyMonitor({
        "mission": {"obstacle_area_ratio": 0.30, "obstacle_center_fraction": 0.18,
                    "obstacle_min_confidence": 0.55, "obstacle_avoid_s": 2.0,
                    "obstacle_avoid_fraction": 0.5},
        "safety": {},
    })
    decision = MissionDecision(MissionState.S1_GATES, 255.5, "be", 1)
    obstacle = Detection("bk", 0.9, 160, 100, 200, 400)
    first = monitor.avoid_obstacle(decision, [obstacle], (511, 511, 3), now=1.0)
    assert first is not None and not first.stop
    assert first.target_x < 255.5
    escalated = monitor.avoid_obstacle(decision, [obstacle], (511, 511, 3), now=3.1)
    assert escalated is not None and escalated.stop


class FailingCapture:
    def read(self):
        return False, None

    def release(self):
        pass


class RecoveredCapture:
    def read(self):
        time.sleep(0.01)
        return True, np.zeros((2, 2, 3), dtype=np.uint8)

    def release(self):
        pass


def test_camera_reconnects_after_read_failure():
    camera = LatestFrameCamera(FailingCapture(), reopen=RecoveredCapture,
                               reconnect_attempts=1, reconnect_delay_s=0.01)
    try:
        ok, frame, _ = camera.read(2.0)
    finally:
        camera.close()
    assert ok and frame is not None

def test_tracker_keeps_multiple_objects_of_same_class():
    tracker = ObjectTracker(max_missing_frames=2)
    observed = tracker.update([
        Detection("bg", 0.9, 10, 10, 20, 20),
        Detection("bg", 0.8, 300, 200, 30, 30),
    ])
    assert len([item for item in observed if item.label == "bg"]) == 2
    predicted = tracker.update([])
    assert len([item for item in predicted if item.label == "bg"]) == 2
    assert all(item.tracked for item in predicted if item.label == "bg")

def test_recovery_sweep_starts_toward_last_seen_side():
    monitor = SafetyMonitor(safety_config())
    monitor.home = (0.0, 0.0)
    monitor.last_visual_at = 0.0
    monitor.last_target_x = 100.0
    monitor.last_visual_context = (MissionState.S1_GATES, "gate")
    decision = MissionDecision(MissionState.S1_GATES, 100, "gate", 1)
    telemetry = VehicleTelemetry(heartbeat_ok=True, latitude=0.001, longitude=0.0,
                                 heading_deg=0.0, timestamp=2.1)
    action = monitor.recover(decision, [], telemetry, now=2.1, frame_width=511)
    assert action.level == 3
    assert action.target_x < 511 / 2


def test_runtime_gps_loss_has_vision_only_grace_then_stops():
    monitor = SafetyMonitor(safety_config())
    lost = VehicleTelemetry(heartbeat_ok=True, gps_fix_type=1,
                            battery_remaining_pct=80, battery_age_s=0.1)
    assert monitor.check_runtime(lost, now=100.0) is None
    assert monitor.check_runtime(lost, now=105.0) is None
    assert "grace" in monitor.check_runtime(lost, now=111.0)

    restored = VehicleTelemetry(heartbeat_ok=True, gps_fix_type=3, latitude=0.0,
                                longitude=0.0, hdop=1.0, gps_age_s=0.1,
                                battery_remaining_pct=80, battery_age_s=0.1)
    assert monitor.check_runtime(restored, now=112.0) is None
    assert monitor.gps_degraded_since is None


def test_dead_reckoning_estimates_motion_when_gps_is_lost():
    reckoner = DeadReckoner()
    fresh = VehicleTelemetry(latitude=0.0, longitude=0.0, speed_mps=1.0, heading_deg=90.0)
    reckoner.update(fresh, now=0.0, gps_fresh=True)
    lost = VehicleTelemetry(gps_fix_type=1, speed_mps=1.0, heading_deg=90.0)
    position = reckoner.update(lost, now=1.0, gps_fresh=False)
    assert reckoner.active
    assert position is not None
    assert position[1] > 0.0
    assert abs(position[0]) < 1e-6
    restored = VehicleTelemetry(latitude=0.0, longitude=0.0, speed_mps=1.0, heading_deg=90.0)
    position = reckoner.update(restored, now=2.0, gps_fresh=True)
    assert not reckoner.active
    assert position == (0.0, 0.0)
