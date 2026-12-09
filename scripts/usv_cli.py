"""Short cross-platform dispatcher for the USV command-line tools."""

import os
import subprocess
import sys
from pathlib import Path


MODULES = {
    "run": "usv.main",
    "replay": "usv.tools.replay_sim",
    "dummy": "usv.tools.runTestvideoDummy",
    "sitl": "usv.tools.runTestvideoDummyMP",
    "live": "usv.tools.realMission",
    "check": "usv.tools.connectionTest",
    "record": "usv.tools.record_video",
    "hsv": "usv.tools.hsv_calibrator",
    "tune": "usv.tools.pid_tuner",
    "test": "pytest",
}


def main() -> None:
    if len(sys.argv) < 2 or sys.argv[1] in {"help", "--help", "-h"}:
        print(
            "Usage: usv <tool> [arguments]\n"
            "Tools: run, replay, dummy, sitl, live, check, record, hsv, tune, test\n"
            "Examples:\n"
            "  usv replay --video video/lintasan.mp4 --save-video\n"
            "  usv sitl --enable-actuators\n"
            "  usv test -q"
        )
        return

    tool = sys.argv[1]
    module = MODULES.get(tool)
    if module is None:
        raise SystemExit(
            f"Unknown tool '{tool}'. Run 'usv help' to list available tools."
        )

    root = Path(__file__).resolve().parents[1]
    environment = os.environ.copy()
    src_path = str(root / "src")
    environment["PYTHONPATH"] = os.pathsep.join(filter(
        None, (src_path, environment.get("PYTHONPATH")),
    ))
    result = subprocess.run(
        [sys.executable, "-m", module, *sys.argv[2:]],
        cwd=root,
        env=environment,
        check=False,
    )
    raise SystemExit(result.returncode)


if __name__ == "__main__":
    main()
