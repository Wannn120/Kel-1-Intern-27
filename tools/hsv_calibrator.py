import argparse

import cv2
import numpy as np

from usv.config import load_config
from usv.hardware import open_camera


def main() -> int:
    parser = argparse.ArgumentParser(description="Inspect HSV masks and print a candidate YAML range")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--camera", type=int, help="OpenCV camera index")
    source.add_argument("--video", help="Recorded video path")
    parser.add_argument("--label", choices=("be", "bg", "bk", "br", "sy"), required=True)
    parser.add_argument("--config")
    args = parser.parse_args()
    config = load_config(args.config)
    if args.video:
        capture = cv2.VideoCapture(args.video)
        if not capture.isOpened():
            raise RuntimeError(f"Unable to open video: {args.video}")
    else:
        capture = open_camera(args.camera, config["camera"]["width"],
                              config["camera"]["height"], config["camera"]["fps"])

    window = "HSV calibrator - p prints candidate, q exits"
    cv2.namedWindow(window)
    for name, value, maximum in (
        ("H low", 0, 179), ("S low", 70, 255), ("V low", 35, 255),
        ("H high", 179, 179), ("S high", 255, 255), ("V high", 255, 255),
    ):
        cv2.createTrackbar(name, window, value, maximum, lambda _: None)

    try:
        while True:
            ok, frame = capture.read()
            if not ok or frame is None:
                if args.video:
                    capture.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                raise RuntimeError("Camera stopped producing frames")
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            lower = np.array([cv2.getTrackbarPos(name, window) for name in ("H low", "S low", "V low")])
            upper = np.array([cv2.getTrackbarPos(name, window) for name in ("H high", "S high", "V high")])
            mask = cv2.inRange(hsv, lower, upper)
            masked = cv2.bitwise_and(frame, frame, mask=mask)
            cv2.imshow(window, frame)
            cv2.imshow(f"{args.label} mask", masked)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("p"):
                print(f"{args.label}:")
                print(f"  - lower: [{int(lower[0])}, {int(lower[1])}, {int(lower[2])}]")
                print(f"    upper: [{int(upper[0])}, {int(upper[1])}, {int(upper[2])}]")
            elif key == ord("q"):
                break
    finally:
        capture.release()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
