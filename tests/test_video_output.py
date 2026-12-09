import cv2
import numpy as np
import pytest

from usv.visualization.video_output import create_mp4_writer


def test_mp4_writer_creates_readable_video_and_pads_odd_dimensions(tmp_path):
    path = tmp_path / "preview.mp4"
    writer = create_mp4_writer(path, 10, (63, 63))
    try:
        for value in range(5):
            writer.write(np.full((63, 63, 3), value * 30, dtype=np.uint8))
    finally:
        writer.release()

    capture = cv2.VideoCapture(str(path))
    try:
        assert capture.isOpened()
        fourcc = round(capture.get(cv2.CAP_PROP_FOURCC))
        assert fourcc in {
            cv2.VideoWriter_fourcc(*"mp4v"),
            cv2.VideoWriter_fourcc(*"FMP4"),
        }
        assert capture.get(cv2.CAP_PROP_FRAME_WIDTH) == 64
        assert capture.get(cv2.CAP_PROP_FRAME_HEIGHT) == 64
        frames = 0
        while capture.read()[0]:
            frames += 1
        assert frames == 5
    finally:
        capture.release()


def test_mp4_writer_rejects_non_mp4_path(tmp_path):
    with pytest.raises(ValueError, match=r"\.mp4"):
        create_mp4_writer(tmp_path / "preview.avi", 10, (64, 64))


def test_mp4_writer_rejects_frame_size_mismatch(tmp_path):
    writer = create_mp4_writer(tmp_path / "preview.mp4", 10, (64, 64))
    try:
        with pytest.raises(ValueError, match="Expected video frame"):
            writer.write(np.zeros((32, 32, 3), dtype=np.uint8))
    finally:
        writer.release()
