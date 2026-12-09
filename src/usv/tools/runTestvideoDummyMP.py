import argparse
from pathlib import Path

from usv.main import main as run_mission


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Replay a course and send its commands only to local Mission Planner SITL"
    )
    parser.add_argument("--video", type=Path, default=Path("video/lintasan.mp4"))
    parser.add_argument("--config")
    parser.add_argument("--backend", choices=("openvino", "hsv", "openvino_hsv"),
                        default="openvino")
    parser.add_argument("--enable-actuators", action="store_true", required=True,
                        help="Explicitly authorize RC override to local SITL; operator prompt remains active")
    args = parser.parse_args()
    forwarded = [
        "--video", str(args.video),
        "--backend", args.backend,
        "--sitl",
        "--sitl-replay-actuators",
        "--enable-actuators",
        "--save-video",
    ]
    if args.config:
        forwarded.extend(("--config", args.config))
    return run_mission(forwarded)


if __name__ == "__main__":
    raise SystemExit(main())
