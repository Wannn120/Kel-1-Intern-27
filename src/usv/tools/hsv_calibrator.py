"""Alat interaktif untuk menyetel rentang warna HSV dan mencetak kandidat YAML."""

import argparse

import cv2
import numpy as np

from usv.core.config import load_config
from usv.hardware.devices import open_camera
from usv.runtime.progress import ProgressReporter


def main() -> int:
    """Tampilkan frame/mask HSV dan cetak batas kandidat saat tombol p ditekan."""
    parser = argparse.ArgumentParser(description="Inspect HSV masks and print a candidate YAML range")
    # Sumber dapat berupa satu indeks kamera atau satu berkas video.
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--camera", type=int, help="OpenCV camera index")
    source.add_argument("--video", help="Recorded video path")
    parser.add_argument("--label", choices=("be", "bg", "bk", "br", "sy"), required=True)
    parser.add_argument("--config")
    args = parser.parse_args()
    progress = ProgressReporter()
    progress.stage("Memuat konfigurasi kalibrasi HSV")
    config = load_config(args.config)  # Resolusi ukuran/kecepatan frame diambil dari konfigurasi.
    if args.video:
        progress.stage(f"Membuka video: {args.video}")
        capture = cv2.VideoCapture(args.video)
        if not capture.isOpened():
            raise RuntimeError(f"Unable to open video: {args.video}")
    else:
        progress.stage(f"Membuka kamera index {args.camera}")
        capture = open_camera(args.camera, config["camera"]["width"],
                              config["camera"]["height"], config["camera"]["fps"])

    # Trackbar mengubah batas HSV secara langsung tanpa mengubah posisi logika loop.
    window = "HSV calibrator - p prints candidate, q exits"
    cv2.namedWindow(window)
    # Sesuaikan batas awal H/S/V dengan warna sasaran; rentang OpenCV H adalah 0–179.
    for name, value, maximum in (
        ("H low", 0, 179), ("S low", 70, 255), ("V low", 35, 255),
        ("H high", 179, 179), ("S high", 255, 255), ("V high", 255, 255),
    ):
        cv2.createTrackbar(name, window, value, maximum, lambda _: None)

    frame_count = 0  # Hanya dipakai untuk ringkasan akhir dan progres video.
    progress.stage(
        f"Kalibrasi aktif untuk label {args.label}; sesuaikan trackbar, "
        "tekan p untuk mencetak rentang, q untuk selesai"
    )
    try:
        while True:
            ok, frame = capture.read()
            if not ok or frame is None:
                if args.video:
                    # Ulangi video dari frame pertama agar kalibrasi terus berjalan.
                    capture.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                raise RuntimeError("Camera stopped producing frames")
            # Konversi frame ke HSV, lalu terapkan batas bawah dan atas dari trackbar.
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            frame_count += 1
            lower = np.array([cv2.getTrackbarPos(name, window) for name in ("H low", "S low", "V low")])
            upper = np.array([cv2.getTrackbarPos(name, window) for name in ("H high", "S high", "V high")])
            # Mask bernilai putih untuk piksel di dalam rentang; hitungannya menjadi umpan balik.
            mask = cv2.inRange(hsv, lower, upper)
            masked = cv2.bitwise_and(frame, frame, mask=mask)
            progress.update(
                "Kalibrasi",
                frame_count,
                int(capture.get(cv2.CAP_PROP_FRAME_COUNT)) if args.video else None,
                f"label={args.label}, mask={np.count_nonzero(mask) / mask.size:.1%}",
            )
            cv2.imshow(window, frame)
            cv2.imshow(f"{args.label} mask", masked)
            key = cv2.waitKey(1) & 0xFF
            # Tampilkan kandidat dalam format siap disalin ke hsv_ranges.yaml.
            if key == ord("p"):
                progress.stage(f"Rentang kandidat {args.label} (salin ke config/hsv_ranges.yaml)")
                print(f"{args.label}:")
                print(f"  - lower: [{int(lower[0])}, {int(lower[1])}, {int(lower[2])}]")
                print(f"    upper: [{int(upper[0])}, {int(upper[1])}, {int(upper[2])}]")
            elif key == ord("q"):
                break
    finally:
        capture.release()
        cv2.destroyAllWindows()
    progress.finish(f"Kalibrasi {args.label} selesai setelah {frame_count} frame")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
