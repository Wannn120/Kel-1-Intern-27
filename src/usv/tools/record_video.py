"""Perekam frame kamera untuk menghasilkan berkas MP4 replay offline."""

import argparse
from pathlib import Path

import cv2

from usv.runtime.progress import ProgressReporter
from usv.hardware.devices import resize_frame
from usv.visualization.video_output import create_mp4_writer


def open_camera(index: int, width: int, height: int, fps: float):
    """Cari kamera (atau buka indeks tertentu) dan kembalikan capture beserta frame awal yang terbaca.

    index=-1 memindai indeks 0–9; width/height/fps adalah format target OpenCV.
    """
    # Indeks negatif meminta pemindaian; indeks nonnegatif hanya mencoba kamera tersebut.
    candidates = range(10) if index < 0 else (index,)
    for candidate in candidates:
        capture = cv2.VideoCapture(candidate)
        # Dimensi dan FPS adalah permintaan format kamera; driver dapat menyesuaikannya.
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        capture.set(cv2.CAP_PROP_FPS, fps)
        if capture.isOpened():
            ok, frame = capture.read()
            if ok and frame is not None:
                print(f"Camera {candidate}: {frame.shape[1]}x{frame.shape[0]}")
                return capture, frame
        capture.release()
    raise RuntimeError("No camera produced a readable frame")


def main() -> int:
    """Validasi opsi, buka kamera, dan tulis frame ke MP4 sampai berhenti atau waktu habis."""
    parser = argparse.ArgumentParser(description="Record a camera stream for offline replay")
    # Nilai default berikut dapat diubah untuk menyesuaikan kamera dan kualitas rekaman.
    parser.add_argument("--camera", type=int, default=-1, help="Camera index; -1 scans 0..9")
    parser.add_argument("--output", type=Path, default=Path("data/captures/capture.mp4"))
    parser.add_argument("--width", type=int, default=511)
    parser.add_argument("--height", type=int, default=511)
    parser.add_argument("--fps", type=float, default=30)
    parser.add_argument("--seconds", type=float, default=0, help="Stop after N seconds; 0 records until q")
    args = parser.parse_args()
    # Durasi nol berarti rekam sampai tombol q; ukuran dan FPS harus positif.
    if args.width <= 0 or args.height <= 0 or args.fps <= 0 or args.seconds < 0:
        parser.error("width, height, and fps must be positive; seconds cannot be negative")

    progress = ProgressReporter()  # Beri indikator tahapan pencarian, encoder, dan perekaman.
    progress.stage("Mencari kamera dan membaca frame awal")
    capture, first_frame = open_camera(args.camera, args.width, args.height, args.fps)
    first_frame = resize_frame(first_frame, args.width, args.height)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    height, width = first_frame.shape[:2]
    progress.stage(f"Menyiapkan encoder MP4 {width}x{height} @ {args.fps:g} FPS")
    try:
        writer = create_mp4_writer(args.output, args.fps, (width, height))
    except (RuntimeError, ValueError):
        capture.release()
        raise
    frames = 0  # Jumlah frame berhasil ditulis ke encoder.
    try:
        progress.stage("Merekam video; tekan q untuk berhenti")
        started = cv2.getTickCount()
        frame = first_frame
        while True:
            writer.write(frame)
            frames += 1
            # Batas durasi dihitung dari waktu tick OpenCV, bukan jumlah frame.
            elapsed = (cv2.getTickCount() - started) / cv2.getTickFrequency()
            progress.update(
                "Perekaman",
                min(elapsed, args.seconds) if args.seconds else elapsed,
                args.seconds or None,
                f"{frames} frame",
            )
            cv2.imshow("USV camera recording - q to stop", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
            if args.seconds and elapsed >= args.seconds:
                break
            ok, frame = capture.read()
            if not ok or frame is None:
                raise RuntimeError("Camera stopped producing frames during recording")
            frame = resize_frame(frame, args.width, args.height)
    finally:
        writer.release()
        capture.release()
        cv2.destroyAllWindows()
    progress.finish(f"Perekaman selesai: {frames} frame disimpan ke {args.output.resolve()}")
    print(f"Saved {frames} frames to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
