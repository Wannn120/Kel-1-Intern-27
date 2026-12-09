import argparse
from pathlib import Path

from usv.tools.replay_sim import main as run_replay


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Replay a recorded course with live preview and annotated-video output"
    )
    parser.add_argument("--video", type=Path, default=Path("video/lintasan.mp4"))
    parser.add_argument("--config")
    parser.add_argument("--output", type=Path, default=Path("output/runTestvideoDummy"))
    parser.add_argument("--backend", choices=("openvino", "hsv", "openvino_hsv"),
                        default="openvino")
    args = parser.parse_args()
    forwarded = [
        "--video", str(args.video),
        "--output", str(args.output),
        "--backend", args.backend,
        "--display",
        "--save-video",
    ]
    if args.config:
        forwarded.extend(("--config", args.config))
    return run_replay(forwarded)


if __name__ == "__main__":
    raise SystemExit(main())
