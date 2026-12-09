import csv
import pytest

from usv.main import _record_preflight_abort, _warmup_detector, main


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
