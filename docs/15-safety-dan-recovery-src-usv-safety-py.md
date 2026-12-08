# 15. Safety dan recovery — `src/usv/safety.py`

> Bagian 15 dari 23 · [Daftar isi](README.md)

Dataclass: `RecoveryAction(target_x, speed_hint, stop, level, reason)` dan
`StallResponse(reverse, stop, throttle_pwm, reason)`.

`SafetyMonitor(config)`:

- `establish_home(telemetry)` menyimpan home + GPS terakhir + heading.
- `check_preflight(telemetry)` memeriksa heartbeat, GPS fix, HDOP, kesegaran
  GPS, baterai (wajib/segar/minimum), dan home untuk geofence.
- `_gps_usable(telemetry)` = fix ≥ 3, GPS segar, lat/lon ada, HDOP ≤ batas.
- Jika batas HDOP aktif, nilai HDOP yang hilang juga membuat GPS degraded;
  deteksi stall hanya memakai kecepatan dari GPS yang memenuhi syarat tersebut.
- `update_position(telemetry, now)` → GPS segar atau dead reckoning.
- `gps_position(telemetry)` → GPS segar saja (untuk verifikasi).
- `check_geofence(telemetry, now)` → grace vision-only saat GPS hilang
  (`gps_loss_timeout_s`), lalu cek radius dari home.
- `check_runtime(telemetry, now)` → manual override, baterai, lalu geofence.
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
    `initial_target_timeout_s` (default 8 detik), sistem melakukan SAFE_STOP.

| Level | Waktu sejak visual terakhir | Aksi |
| --- | --- | --- |
| 1 | ≤ `coast_s` | coasting target terakhir, throttle 0.35 |
| 2 | ≤ `hold_s` | heading hold (atau tahan bearing terakhir bila tanpa kompas) |
| 3 | ≤ `search_s` | sweep terbatas dari sisi terakhir terlihat |
| 4 | ≤ `return_s` | arahkan ke GPS visual terakhir / home via bearing + heading |
| 5 | > `return_s`, atau target tahap tidak muncul sebelum timeout awal | SAFE_STOP |

Recovery dilewati pada `S2_PASS_BK`, `S2_ARC_TO_BE`, `SEARCH`, `S3_CONTACT_STOP`,
`DONE`, `SAFE_STOP` (state ini punya manuver terbatas sendiri).

---


← [Kontrol — `src/usv/control.py`](14-kontrol-src-usv-control-py.md) · [Tools](16-tools.md) →
