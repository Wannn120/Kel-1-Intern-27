import cv2
import numpy as np
import pytest

from usv.video_output import create_h264_mp4_writer


def test_h264_writer_creates_readable_avc_mp4(tmp_path):
    path = tmp_path / "preview.mp4"
    writer = create_h264_mp4_writer(path, 10, (64, 64))
    try:
        for value in range(5):
            writer.write(np.full((64, 64, 3), value * 30, dtype=np.uint8))
    finally:
        writer.release()

    capture = cv2.VideoCapture(str(path))
    try:
        assert capture.isOpened()
        fourcc = round(capture.get(cv2.CAP_PROP_FOURCC))
        assert fourcc in {
            cv2.VideoWriter_fourcc(*"avc1"),
            cv2.VideoWriter_fourcc(*"h264"),
        }
        frames = 0
        while capture.read()[0]:
            frames += 1
        assert frames == 5
    finally:
        capture.release()


def test_h264_writer_rejects_non_mp4_path(tmp_path):
    with pytest.raises(ValueError, match=r"\.mp4"):
        create_h264_mp4_writer(tmp_path / "preview.avi", 10, (64, 64))
