from pathlib import Path

import cv2
import numpy as np


class Mp4Writer:
    def __init__(self, writer: cv2.VideoWriter, frame_size: tuple[int, int]):
        self.writer = writer
        self.frame_size = frame_size
        self.output_width = frame_size[0] + frame_size[0] % 2
        self.output_height = frame_size[1] + frame_size[1] % 2

    def write(self, frame: np.ndarray) -> None:
        height, width = frame.shape[:2]
        if (width, height) != self.frame_size:
            raise ValueError(
                f"Expected video frame {self.frame_size[0]}x{self.frame_size[1]}, "
                f"received {width}x{height}"
            )
        if self.output_width != width or self.output_height != height:
            frame = cv2.copyMakeBorder(
                frame, 0, self.output_height - height, 0, self.output_width - width,
                cv2.BORDER_REPLICATE,
            )
        self.writer.write(frame)

    def release(self) -> None:
        self.writer.release()


def create_mp4_writer(path: str | Path, fps: float,
                      frame_size: tuple[int, int]) -> Mp4Writer:
    """Create an MP4 writer with MPEG-4 Part 2 and even-dimension padding."""
    output_path = Path(path)
    if output_path.suffix.lower() != ".mp4":
        raise ValueError(f"MP4 output path must use .mp4: {output_path}")
    if fps <= 0 or frame_size[0] <= 0 or frame_size[1] <= 0:
        raise ValueError("Video FPS and frame dimensions must be positive")

    output_path.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(
        str(output_path),
        cv2.VideoWriter_fourcc(*"mp4v"),
        fps,
        (frame_size[0] + frame_size[0] % 2, frame_size[1] + frame_size[1] % 2),
    )
    if not writer.isOpened():
        writer.release()
        raise RuntimeError(f"Unable to create MPEG-4 MP4: {output_path}")
    return Mp4Writer(writer, frame_size)
