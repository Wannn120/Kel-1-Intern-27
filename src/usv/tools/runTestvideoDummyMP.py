"""Preset replay video untuk mengirim perintah simulasi ke Mission Planner SITL lokal."""

import argparse
from pathlib import Path

from usv.main import main as run_mission


def main() -> int:
    """Aktifkan replay SITL hanya setelah izin aktuator diberikan secara eksplisit."""
    parser = argparse.ArgumentParser(
        description="Replay a course and send its commands only to local Mission Planner SITL"
    )
    parser.add_argument("--video", type=Path, default=Path("video/lintasan.mp4"))
    parser.add_argument("--config")
    parser.add_argument("--backend", choices=("openvino", "hsv", "openvino_hsv"),
                        default="openvino")
    # Izin ini wajib dinyatakan di CLI; target tetap dibatasi ke SITL lokal oleh argumen berikutnya.
    parser.add_argument("--enable-actuators", action="store_true", required=True,
                        help="Explicitly authorize RC override to local SITL; operator prompt remains active")
    args = parser.parse_args()
    # SITL dan mekanisme konfirmasi utama menentukan batas aman pengiriman perintah.
    forwarded = [
        "--video", str(args.video),
        "--backend", args.backend,
        "--sitl",
        # Aktifkan jalur replay aktuator SITL; argumen ini tidak mengubah tujuan koneksi menjadi perangkat nyata.
        "--sitl-replay-actuators",
        "--enable-actuators",
        "--save-video",
    ]
    if args.config:
        forwarded.extend(("--config", args.config))
    return run_mission(forwarded)


if __name__ == "__main__":
    raise SystemExit(main())
