# 15. Safety dan recovery — `src/usv/control_boat/safety.py`

> Bagian 15 dari 23 · [Daftar isi](README.md)

Dataclass: `RecoveryAction(target_x, speed_hint, stop, level, reason)` dan
`StallResponse(reverse, stop, throttle_pwm, reason)`.

`SafetyMonitor(config)`:

- `check_preflight(telemetry)` memeriksa heartbeat serta status baterai
  (wajib/segar/minimum).
- `check_runtime(telemetry, now)` → manual override lalu status baterai.
- Navigasi tidak memiliki geofence atau posisi GPS.
- Deteksi stall default dinonaktifkan karena kecepatan MAVLink saja tidak cukup
  membuktikan macet pada kapal ini; alat khusus sensor kecepatan/arus perlu
  ditambahkan sebelum fitur ini diaktifkan.
- `check_stall(...)` / `stall_response(...)` → deteksi macet; pulsa reverse
  terbatas bila `control.reverse_enabled`, lalu SAFE_STOP bila tetap macet.
- `_find_obstacle` / `check_obstacle` → objek non-target besar & terpusat.
- `avoid_obstacle(...)` → koreksi menjauh terbatas (`obstacle_avoid_fraction`),
  SAFE_STOP bila tetap terpusat > `obstacle_avoid_s`.
- `recover(decision, fresh, telemetry, now, frame_width)` — recovery ladder:

  - Konteks target direset saat state atau target misi berubah; target gate
    sebelumnya tidak dapat dipakai untuk mencari buoy berikutnya.
  - Hanya deteksi aktual (bukan prediksi tracker) yang memperbarui waktu target
    terakhir terlihat.
  - Jika target stage baru tidak pernah terlihat selama
    `initial_target_timeout_s` (default 10 detik), sistem melakukan SAFE_STOP.
  - Pencarian target awal di `S2_APPROACH_BK` memakai sweep ke kanan/kiri
    berkecepatan rendah; jika bk tetap tidak ditemukan sebelum timeout, tetap
    masuk SAFE_STOP.

| Level | Waktu sejak visual terakhir | Aksi |
| --- | --- | --- |
| 1 | ≤ `coast_s` | coasting target terakhir, throttle 0.35 |
| 2 | ≤ `hold_s` | tahan bearing visual terakhir; runtime tidak memberi heading ke recovery |
| 3 | ≤ `search_s` | sweep terbatas dari sisi terakhir terlihat |
| 4 | Reserved kompatibilitas | Tidak dipakai; kapal tidak memiliki navigasi posisi |
| 5 | > `search_s`, atau target tahap tidak muncul sebelum timeout awal | SAFE_STOP |

Recovery dilewati pada `S2_PASS_BK`, `S2_ARC_TO_BE`, `SEARCH`, `S3_CONTACT_STOP`,
`DONE`, `SAFE_STOP` (state ini punya manuver terbatas sendiri).

---


← [Kontrol — `src/usv/control_boat/control.py`](14-kontrol-src-usv-control-py.md) · [Tools](16-tools.md) →
