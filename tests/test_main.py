import csv
from types import SimpleNamespace
import pytest

from usv.main import (
    _finish_sitl_replay,
    _record_preflight_abort,
    _sitl_replay_mode_error,
    _camera_navigation_telemetry,
    _control_overrun_duration_s,
    _start_arm_state_error,
    _update_control_overrun_streak,
    _wait_for_control_cycle,
    _video_writer_fps,
    _warmup_detector,
    main,
)
from usv.core.types import VehicleTelemetry
from usv.hardware.devices import video_source_fps


def test_sitl_replay_uses_valid_source_fps_or_configured_fallback():
    assert video_source_fps(SimpleNamespace(get=lambda _: 29.97), 30) == 29.97
    assert video_source_fps(SimpleNamespace(get=lambda _: float("nan")), 30) == 30
    assert video_source_fps(SimpleNamespace(get=lambda _: 0), 30) == 30
    assert video_source_fps(SimpleNamespace(get=lambda _: None), 30) == 30


def test_preflight_abort_writes_transition_log(tmp_path):
    path = _record_preflight_abort(tmp_path, "kamera unavailable")
    with path.open(newline="", encoding="utf-8") as log_file:
        rows = list(csv.reader(log_file))

    assert rows[0] == ["elapsed_s", "from_state", "to_state", "reason"]
    assert rows[1] == ["0.0", "PREFLIGHT", "ABORT", "kamera unavailable"]


def test_detector_warmup_runs_once_and_returns_elapsed_time():
    class Detector:
        def __init__(self):
            self.frames = []

        def detect(self, frame):
            self.frames.append(frame)
            return []

    detector = Detector()
    frame = object()

    elapsed = _warmup_detector(detector, frame)

    assert detector.frames == [frame]
    assert elapsed >= 0


def test_video_writer_fps_matches_actual_replay_sampling_rate():
    sampled = SimpleNamespace(sample_rate_hz=15.0, fps=29.97)
    unsampled = SimpleNamespace(sample_rate_hz=None, fps=29.97)

    assert _video_writer_fps(sampled, 30.0) == 15.0
    assert _video_writer_fps(unsampled, 30.0) == 29.97
    assert _video_writer_fps(object(), 30.0) == 30.0


def test_control_loop_overrun_requires_three_consecutive_missed_budgets():
    """A timely cycle resets the consecutive-overrun safety counter."""
    period = 0.1
    streak = _update_control_overrun_streak(0.16, period, 0)
    assert streak == 1
    streak = _update_control_overrun_streak(0.15, period, streak)
    assert streak == 0
    streak = _update_control_overrun_streak(0.16, period, streak)
    streak = _update_control_overrun_streak(0.17, period, streak)
    assert streak == 2
    assert _update_control_overrun_streak(0.16, period, streak) == 3


def test_sitl_overrun_budget_excludes_video_frame_pacing():
    assert _control_overrun_duration_s(
        cycle_elapsed_s=0.12,
        frame_age_s=0.028,
        frame_clocked=True,
    ) == pytest.approx(0.028)


def test_live_overrun_budget_keeps_wall_clock_cycle_duration():
    assert _control_overrun_duration_s(
        cycle_elapsed_s=0.12,
        frame_age_s=0.028,
        frame_clocked=False,
    ) == pytest.approx(0.12)


def test_frame_clocked_replay_does_not_add_a_second_control_wait(monkeypatch):
    class Clock:
        now = 12.5

        def monotonic(self):
            return self.now

        def sleep(self, _duration):
            raise AssertionError("frame-clocked replay must not sleep here")

    clock = Clock()
    monkeypatch.setattr("usv.main.time", clock)

    next_control_at = _wait_for_control_cycle(
        next_control_at=100.0,
        control_period_s=1 / 30,
        frame_clocked=True,
    )

    assert next_control_at == 100.0
    assert clock.now == 12.5


def test_live_control_cycle_keeps_deadline_wait(monkeypatch):
    class Clock:
        now = 10.0
        slept = 0.0

        def monotonic(self):
            return self.now

        def sleep(self, duration):
            self.slept += duration
            self.now += duration

    clock = Clock()
    monkeypatch.setattr("usv.main.time", clock)

    next_control_at = _wait_for_control_cycle(
        next_control_at=10.05,
        control_period_s=0.1,
        frame_clocked=False,
    )

    assert clock.slept == pytest.approx(0.05)
    assert next_control_at == pytest.approx(10.15)


def test_sitl_replay_requires_manual_mode():
    assert _sitl_replay_mode_error(0) is None
    assert _sitl_replay_mode_error(3) == (
        "SITL replay requires ArduRover MANUAL mode (custom_mode=0)"
    )
    assert _sitl_replay_mode_error(None) is not None


def test_camera_navigation_telemetry_discards_heading_but_preserves_other_data():
    telemetry = VehicleTelemetry(
        heading_deg=78.0, speed_mps=0.05, battery_remaining_pct=85, heartbeat_ok=True
    )

    navigation_telemetry = _camera_navigation_telemetry(telemetry)

    assert navigation_telemetry.heading_deg is None
    assert navigation_telemetry.speed_mps == telemetry.speed_mps
    assert navigation_telemetry.battery_remaining_pct == telemetry.battery_remaining_pct
    assert navigation_telemetry.heartbeat_ok == telemetry.heartbeat_ok


def test_sitl_prearmed_state_can_continue_without_rearming_or_unexpected_arm():
    assert _start_arm_state_error(True, preflight_armed=True, allow_prearmed_sitl=True) is None
    assert _start_arm_state_error(True, preflight_armed=False, allow_prearmed_sitl=True)
    assert _start_arm_state_error(True, preflight_armed=True, allow_prearmed_sitl=False)
    assert _start_arm_state_error(False, preflight_armed=False, allow_prearmed_sitl=False) is None
    assert _start_arm_state_error(False, preflight_armed=True, allow_prearmed_sitl=True)


def test_sitl_replay_finish_neutralizes_and_confirms_disarm(monkeypatch):
    class Link:
        armed = True

        def __init__(self):
            self.commands = []

        def send_rc(self, steering, throttle):
            self.commands.append(("neutral", steering, throttle))

        def poll_telemetry(self):
            return type("Telemetry", (), {"armed": self.armed})()

        def set_armed(self, armed, _timeout):
            self.commands.append(("armed", armed))
            self.armed = armed

    link = Link()
    monkeypatch.setattr("usv.main.time.sleep", lambda _seconds: None)
    config = {
        "control": {"steering_pwm_center": 1500, "throttle_pwm_stop": 1500},
        "safety": {"finish_neutral_hold_s": 1.0, "preflight_timeout_s": 2.0},
    }

    assert _finish_sitl_replay(link, config) is True
    assert link.commands == [("neutral", 1500, 1500), ("armed", False)]
    assert link.armed is False


def test_sitl_replay_finish_does_not_repeat_disarm_when_already_disarmed(monkeypatch):
    class Link:
        def __init__(self):
            self.commands = []

        def send_rc(self, steering, throttle):
            self.commands.append(("neutral", steering, throttle))

        def poll_telemetry(self):
            return type("Telemetry", (), {"armed": False})()

        def set_armed(self, *_args):
            raise AssertionError("already-disarmed SITL should not get another command")

    link = Link()
    monkeypatch.setattr("usv.main.time.sleep", lambda _seconds: None)
    config = {
        "control": {"steering_pwm_center": 1500, "throttle_pwm_stop": 1500},
        "safety": {"finish_neutral_hold_s": 1.0, "preflight_timeout_s": 2.0},
    }

    assert _finish_sitl_replay(link, config) is False
    assert link.commands == [("neutral", 1500, 1500)]


def test_video_replay_actuators_require_explicit_local_sitl_mode():
    with pytest.raises(SystemExit) as error:
        main(["--video", "lintasan.mp4", "--enable-actuators"])
    assert error.value.code == 2


def test_sitl_video_actuators_reject_nonlocal_endpoints():
    with pytest.raises(SystemExit) as error:
        main([
            "--video", "lintasan.mp4", "--sitl", "--sitl-replay-actuators",
            "--enable-actuators", "--connection", "tcp:192.0.2.1:5762",
        ])
    assert error.value.code == 2


def test_sitl_video_actuators_cannot_skip_operator_prompt():
    with pytest.raises(SystemExit) as error:
        main([
            "--video", "lintasan.mp4", "--sitl", "--sitl-replay-actuators",
            "--enable-actuators", "--start",
        ])
    assert error.value.code == 2


def test_actuators_cannot_skip_auto_arm_confirmation():
    with pytest.raises(SystemExit) as error:
        main(["--enable-actuators", "--start"])
    assert error.value.code == 2
