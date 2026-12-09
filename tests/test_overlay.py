import numpy as np

from usv.control_boat.control import ActuatorCommand
from usv.visualization.overlay import FpsCounter, draw_overlay
from usv.core.types import Detection, MissionDecision, MissionState


def test_fps_counter_reports_rate_and_ignores_single_sample():
    counter = FpsCounter(window_s=1.0)
    assert counter.update(0.0) is None
    for step in range(1, 11):
        fps = counter.update(step * 0.1)
    assert fps is not None
    assert 9.0 <= fps <= 11.0


def test_draw_overlay_handles_missing_telemetry():
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    detections = [Detection("bg", 0.8, 200, 150, 40, 90)]
    decision = MissionDecision(MissionState.S1_GATES, 260.0, "bg", 0.5)
    command = ActuatorCommand(1520, 1560)

    result = draw_overlay(
        frame, detections, decision, command,
        fps=30.0, zone=2, gates=0,
        center_x=320, zone_left_x=288, zone_center_x=320, zone_right_x=352,
        distances=[3.2], reason="test reason",
    )

    assert result is frame
    assert frame.shape == (480, 640, 3)
    assert frame.any(), "overlay should draw something"


def test_draw_overlay_without_decision_or_target():
    frame = np.zeros((240, 320, 3), dtype=np.uint8)
    result = draw_overlay(frame)
    assert result.shape == (240, 320, 3)
    assert frame.any()


def test_draw_overlay_keeps_guidance_line_during_heading_hold():
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    decision = MissionDecision(
        MissionState.S2_PASS_BK, None, "bk", 0.65, steer_bias=0.2)

    draw_overlay(frame, decision=decision, center_x=320)

    assert tuple(frame[200, 384]) == (0, 200, 255)


def test_draw_overlay_displays_actual_servo_outputs_when_available():
    frame = np.zeros((480, 640, 3), dtype=np.uint8)

    result = draw_overlay(
        frame,
        command=ActuatorCommand(1560, 1520),
        rc_channels=(1550, None, 1510),
        servo_outputs=(1500, None, 1600),
    )
    assert result is frame
    assert frame.any()
    assert frame.any()
