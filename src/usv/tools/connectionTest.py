"""Uji diagnostik koneksi kamera, persepsi, dan MAVLink tanpa menggerakkan aktuator."""

import argparse

from usv.core.config import load_config
from usv.hardware.devices import MavlinkLink, open_camera, resize_frame
from usv.object_detection.factory import create_detector


def main() -> int:
    """Jalankan pemeriksaan satu per satu; nilai kembali 0 jika semua lulus, selain itu 1."""
    # Parser memisahkan jalur konfigurasi dan pemilihan sumber/persepsi.
    parser = argparse.ArgumentParser(
        description="Read-only diagnostics for camera, perception model, and MAVLink"
    )
    parser.add_argument("--config")
    parser.add_argument("--camera", default="auto")
    parser.add_argument("--connection")
    parser.add_argument("--backend", choices=("openvino", "hsv", "openvino_hsv"),
                        default="openvino")
    args = parser.parse_args()
    config = load_config(args.config)
    config["perception"]["backend"] = args.backend
    if args.connection:
        config["mavlink"]["connection"] = args.connection

    failures = []  # Kumpulkan kegagalan agar alat tetap menguji semua komponen.
    camera_frame = None
    # Pemeriksaan kamera hanya membaca satu frame uji, lalu melepas perangkat.
    try:
        capture, camera_index = open_camera(
            args.camera, config["camera"]["width"], config["camera"]["height"],
            config["camera"]["fps"], return_index=True,
            exposure=config["camera"].get("exposure"),
        )
        try:
            ok, camera_frame = capture.read()
            if not ok or camera_frame is None:
                raise RuntimeError(f"Camera {camera_index} opened but returned no test frame")
            camera_frame = resize_frame(
                camera_frame, config["camera"]["width"], config["camera"]["height"])
            print(f"[OK] Webcam index {camera_index} menghasilkan frame.")
        finally:
            capture.release()
    except Exception as error:
        failures.append(f"Webcam: {error}")
        print(f"[FAIL] Webcam: {error}")

    # Gunakan detektor sesuai backend yang dipilih untuk menguji inferensi.
    try:
        detector = create_detector(config)
        if camera_frame is not None:
            detections = detector.detect(camera_frame)
            print(f"[OK] Backend/model {args.backend} melakukan inferensi; "
                  f"{len(detections)} objek ditemukan pada frame uji.")
        else:
            print(f"[OK] Backend/model persepsi siap: {args.backend}; inferensi dilewati "
                  "karena kamera gagal diuji.")
    except Exception as error:
        failures.append(f"Perception: {error}")
        print(f"[FAIL] Perception: {error}")

    link = None  # Ditutup di finally meskipun pengambilan diagnostik gagal.
    try:
        link = MavlinkLink(config["mavlink"])
        # Ambil telemetri saja: pemeriksaan ini tidak mengirim perintah RC/servo.
        telemetry = link.collect_diagnostics()
        print("[OK] Heartbeat MAVLink diterima (pemeriksaan read-only).")
        print(f"     Autopilot={telemetry.autopilot_id}, vehicle={telemetry.vehicle_type_id}, "
              f"battery={telemetry.battery_remaining_pct}%")
        print(f"     RC input={telemetry.rc_channels or 'unavailable'}")
        print(f"     Servo output={telemetry.servo_outputs or 'unavailable'}")
    except Exception as error:
        failures.append(f"MAVLink: {error}")
        print(f"[FAIL] MAVLink: {error}")
    finally:
        if link is not None:
            link.close()

    if failures:
        print(f"Connection test gagal: {len(failures)} pemeriksaan perlu diperbaiki.")
        return 1
    print("Semua pemeriksaan koneksi lulus. Tidak ada aktuator yang dikendalikan.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
