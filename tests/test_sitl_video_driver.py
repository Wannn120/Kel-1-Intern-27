import csv
import json

import cv2
import numpy as np
import pytest

from tools.sitl_video_driver import main, validate_sitl_connection
from usv.types import VehicleTelemetry


class FakeSitlLink:
    def __init__(self):
        self.sent: list[tuple[int, int]] = []
        self.closed = False
        self._step = 0

    def send_rc(self, steering_pwm: int, throttle_pwm: int) -> None:
        self.sent.append((steering_pwm, throttle_pwm))

    def poll_telemetry(self) -> VehicleTelemetry:
        self._step += 1
        return VehicleTelemetry(
            heartbeat_ok=True,
            gps_fix_type=3,
            latitude=-7.5600 + self._step * 0.00001,
            longitude=110.8500,
            heading_deg=90.0,
            speed_mps=1.2,
            rc_channels=(1500, None, 1550),
            servo_outputs=(1500, None, 1550),
        )

    def close(self) -> None:
        self.closed = True


def test_validate_sitl_connection_rejects_non_sitl_endpoints():
    assert validate_sitl_connection("tcp:127.0.0.1:5762") == "tcp:127.0.0.1:5762"
    assert validate_sitl_connection("tcp:192.168.1.50:5763") == "tcp:192.168.1.50:5763"
    for invalid in ("COM7", "/dev/ttyACM0", "udp:127.0.0.1:14550", "tcp:127.0.0.1:5760"):
        with pytest.raises(ValueError):
            validate_sitl_connection(invalid)


def test_sitl_video_driver_from_csv_streams_pwm_and_records_trajectory(tmp_path):
    replay_csv = tmp_path / "replay.csv"
    with replay_csv.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["video_time_s", "state", "gates", "target_x",
                         "steering_pwm", "throttle_pwm", "reason"])
        writer.writerow([0.0, "S1_GATES", 0, 260, 1520, 1560, "gate 0/3"])
        writer.writerow([0.02, "S1_GATES", 0, 290, 1999, 1580, "gate 0/3"])

    out_dir = tmp_path / "out-csv"
    fake_link = FakeSitlLink()
    rc = main(
        [
            "--from-csv", str(replay_csv),
            "--output", str(out_dir),
            "--speed-factor", "100.0",
            "--start",
        ],
        link_factory=lambda _cfg, _conn: fake_link,
    )
    assert rc == 0
    assert fake_link.closed is True
    # Clamped steering (1999 -> 1900) followed by neutral stop on exit.
    assert fake_link.sent == [(1520, 1560), (1900, 1580), (1500, 1500)]
    summary = json.loads((out_dir / "summary.json").read_text(encoding="utf-8"))
    assert summary["mode"] == "from_csv"
    assert summary["sent_commands"] == 2
    assert summary["distance_traveled_m"] > 0.5
    assert summary["trajectory_points"] == 2
    assert (out_dir / "sitl_drive.csv").is_file()


def test_sitl_video_driver_video_hsv_runs_without_torch(tmp_path):
    video_path = tmp_path / "clip.mp4"
    writer = cv2.VideoWriter(
        str(video_path), cv2.VideoWriter_fourcc(*"mp4v"), 30.0, (320, 240)
    )
    assert writer.isOpened()
    frame = np.zeros((240, 320, 3), dtype=np.uint8)
    for _ in range(3):
        writer.write(frame)
    writer.release()

    out_dir = tmp_path / "out-video"
    fake_link = FakeSitlLink()
    rc = main(
        [
            "--video", str(video_path),
            "--backend", "hsv",
            "--output", str(out_dir),
            "--speed-factor", "100.0",
            "--start",
        ],
        link_factory=lambda _cfg, _conn: fake_link,
    )
    assert rc == 0
    assert fake_link.closed is True
    # 3 video frames + final neutral stop command.
    assert len(fake_link.sent) == 4
    assert fake_link.sent[-1] == (1500, 1500)
    summary = json.loads((out_dir / "summary.json").read_text(encoding="utf-8"))
    assert summary["mode"] == "video"
    assert summary["backend"] == "hsv"
    assert summary["frames"] == 3
    assert (out_dir / "transitions.csv").is_file()
    assert (out_dir / "sitl_drive.csv").is_file()
