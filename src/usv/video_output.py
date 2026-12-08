from pathlib import Path

import cv2


def create_h264_mp4_writer(path: str | Path, fps: float,
                           frame_size: tuple[int, int]) -> cv2.VideoWriter:
    """Create an MP4 writer using H.264; fail instead of silently using another codec."""
    output_path = Path(path)
    if output_path.suffix.lower() != ".mp4":
        raise ValueError(f"H.264 output path must use .mp4: {output_path}")
    if fps <= 0 or frame_size[0] <= 0 or frame_size[1] <= 0:
        raise ValueError("Video FPS and frame dimensions must be positive")

    output_path.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(
        str(output_path),
        cv2.VideoWriter_fourcc(*"avc1"),
        fps,
        frame_size,
    )
    if not writer.isOpened():
        writer.release()
        raise RuntimeError(
            f"Unable to create H.264 MP4: {output_path}. "
            "Install/enable an OpenCV FFmpeg build with an H.264 encoder."
        )
    return writer
