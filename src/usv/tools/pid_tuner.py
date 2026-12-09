"""Analisis log replay/run untuk membandingkan hasil pengaturan kontrol secara terukur."""

import argparse
import csv
import json
import sys
from pathlib import Path

from usv.runtime.progress import ProgressReporter


def _number(row: dict[str, str], key: str) -> float | None:
    """Konversi nilai CSV ke float; kosong atau tidak valid dikembalikan sebagai None."""
    value = row.get(key, "").strip()
    if not value:
        return None
    try:
        return float(value)
    except ValueError:
        return None


def analyze_log(path: Path, center_x: float, steering_min: int, steering_max: int,
                gates_required: int) -> dict:
    """Baca satu log CSV dan hitung metrik penyelesaian, pelacakan, saturasi, serta penghentian aman.

    Parameter utama adalah pusat frame, batas PWM kemudi, dan jumlah gerbang yang diperlukan.
    """
    # Baca seluruh baris agar urutan state dan waktu final dapat dianalisis.
    with path.open(newline="", encoding="utf-8-sig") as file:
        rows = list(csv.DictReader(file))
    if not rows:
        raise ValueError(f"No data rows in {path}")
    required = {"state", "gates", "steering_pwm", "target_x"}  # Kolom minimum untuk analisis.
    missing = required.difference(rows[0])
    if missing:
        raise ValueError(f"{path} lacks required columns: {', '.join(sorted(missing))}")

    errors = []
    steering = []
    throttle = []
    recovery_frames = 0
    for row in rows:
        target_x = _number(row, "target_x")
        if target_x is not None:
            # Galat dibagi setengah lebar frame (center_x) agar dapat dibandingkan sebagai persen.
            errors.append(abs(target_x - center_x) / max(center_x, 1.0))
        steer = _number(row, "steering_pwm")
        if steer is not None:
            steering.append(steer)
        throttle_value = _number(row, "throttle_pwm")
        if throttle_value is not None:
            throttle.append(throttle_value)
        # Kedua nama kolom didukung karena versi logger dapat memakai recovery_level atau level.
        if (_number(row, "recovery_level") or _number(row, "level") or 0) > 0:
            recovery_frames += 1

    # Hitung waktu selesai, saturasi kemudi, status gerbang, dan indikator pemulihan.
    states = [row["state"] for row in rows]
    # Gunakan jumlah gerbang tertinggi yang tercatat, bukan hanya nilai pada baris terakhir.
    gates = max((_number(row, "gates") or 0) for row in rows)
    finish_time = None
    for row in rows:
        if row["state"] == "DONE":
            finish_time = _number(row, "elapsed_s") or _number(row, "video_time_s")
            break
    kp, kd = _number(rows[-1], "kp"), _number(rows[-1], "kd")
    # Nilai tepat pada batas PWM juga dihitung saturasi; batas dapat disesuaikan untuk servo.
    saturated = sum(value <= steering_min or value >= steering_max for value in steering)
    photo_taken = max((_number(row, "photo_taken") or 0) for row in rows) > 0
    return {
        "log": str(path.resolve()),
        "kp": kp,
        "kd": kd,
        "frames": len(rows),
        "gates_passed": int(gates),
        "completed": states[-1] == "DONE" and gates >= gates_required,
        "safe_stopped": "SAFE_STOP" in states,
        "finish_time_s": finish_time,
        # Rata-rata galat absolut dalam persen terhadap setengah lebar frame.
        "mean_abs_steering_error_pct_half_frame": (
            round(sum(errors) / len(errors) * 100, 2) if errors else None
        ),
        # Persentase sampel kemudi yang menyentuh atau melewati batas PWM.
        "steering_saturation_pct": (
            round(saturated / len(steering) * 100, 2) if steering else None
        ),
        "mean_throttle_pwm": round(sum(throttle) / len(throttle), 1) if throttle else None,
        "recovery_frames": recovery_frames,
        "photo_taken": photo_taken,
    }


def main() -> int:
    """Validasi argumen, rangking semua log, lalu tampilkan dan opsional simpan laporan JSON."""
    parser = argparse.ArgumentParser(
        description="Compare observed controller runs; this reports evidence and does not auto-change gains"
    )
    # Sesuaikan pusat frame, batas PWM servo, dan target gerbang dengan konfigurasi run yang dianalisis.
    parser.add_argument("--logs", nargs="+", type=Path, required=True,
                        help="One or more CSV files from main.py or replay_sim.py")
    parser.add_argument("--center-x", type=float, default=255.5)
    parser.add_argument("--steering-min", type=int, default=1300)
    parser.add_argument("--steering-max", type=int, default=1700)
    parser.add_argument("--gates-required", type=int, default=3)
    parser.add_argument("--output", type=Path, help="Optional JSON report path")
    args = parser.parse_args()
    # Tolak batas yang tidak masuk akal agar persentase dan syarat selesai dapat dihitung dengan benar.
    if args.center_x <= 0 or args.steering_min >= args.steering_max or args.gates_required < 1:
        parser.error("center-x must be positive, steering limits ordered, and gates-required at least 1")
    progress = ProgressReporter(stream=sys.stderr)
    progress.stage(f"Menganalisis {len(args.logs)} file log")
    reports = []
    for index, path in enumerate(args.logs, start=1):
        progress.update("Log", index, len(args.logs), path.name, force=True)
        reports.append(analyze_log(path, args.center_x, args.steering_min,
                                   args.steering_max, args.gates_required))
    # Urutan: sukses, tidak SAFE_STOP, waktu selesai terpendek, lalu galat pelacakan.
    ranked = sorted(reports, key=lambda report: (
        not report["completed"],
        report["safe_stopped"],
        report["finish_time_s"] if report["finish_time_s"] is not None else float("inf"),
        report["mean_abs_steering_error_pct_half_frame"] or float("inf"),
    ))
    result = {"ranking_basis": "successful completion, no SAFE_STOP, shortest observed finish time, then tracking error",
              "reports": ranked}
    rendered = json.dumps(result, indent=2)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered, encoding="utf-8")
        progress.stage(f"Laporan JSON disimpan ke {args.output.resolve()}")
    progress.finish("Analisis selesai; menampilkan peringkat run berdasarkan hasil yang terukur")
    print(rendered)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
