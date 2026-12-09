"""Wrapper aman untuk meneruskan opsi misi nyata ke entry point utama aplikasi."""

import argparse

from usv.main import main as run_mission


def main() -> int:
    """Kumpulkan opsi CLI, set pengendali aktuator aktif secara eksplisit, lalu jalankan misi."""
    parser = argparse.ArgumentParser(
        description="Run the real camera-guided boat mission with the flight controller"
    )
    parser.add_argument("--config")
    parser.add_argument("--camera", default="auto")
    parser.add_argument("--connection")
    parser.add_argument("--backend", choices=("openvino", "hsv", "openvino_hsv"),
                        default="openvino")
    parser.add_argument("--save-video", action="store_true")
    parser.add_argument("--no-display", action="store_true")
    # required=True memaksa operator menyertakan flag izin; prompt/preflight utama tetap berlaku.
    parser.add_argument("--enable-actuators", action="store_true", required=True,
                        help="Explicitly enable RC override; preflight and operator prompt remain active")
    args = parser.parse_args()

    # Argumen diteruskan ke usv.main agar mekanisme preflight tetap ditangani oleh titik masuk utama.
    forwarded = [
        "--camera", args.camera,
        "--backend", args.backend,
        "--enable-actuators",
    ]
    if args.config:
        forwarded.extend(("--config", args.config))
    if args.connection:
        forwarded.extend(("--connection", args.connection))
    if args.save_video:
        forwarded.append("--save-video")
    if args.no_display:
        forwarded.append("--no-display")
    return run_mission(forwarded)


if __name__ == "__main__":
    raise SystemExit(main())
