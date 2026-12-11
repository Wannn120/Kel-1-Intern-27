# 4. Konfigurasi — `src/usv/core/config.py` dan `config/*.yaml`

> Bagian 4 dari 23 · [Daftar isi](README.md)

`load_config(path)`:

1. Baca YAML utama (`config/default.yaml` atau `--config`).
2. Gabungkan overlay `hsv_ranges.yaml` ke section `hsv` dan `failsafe.yaml` ke
   section `safety` (`_apply_overlay` + `_deep_merge`). Overlay boleh berupa
   mapping langsung atau dibungkus nama section; file yang tidak ada diabaikan.
3. Pastikan semua section wajib ada: `camera`, `model`, `perception`, `hsv`,
   `mavlink`, `control`, `mission`, `speed`, `safety`.
4. Validasi menyeluruh (lihat tabel di bawah).

`apply_sitl_profile(config)` hanya mengubah `mavlink.connection` ke
`tcp:127.0.0.1:5762` **di memori proses**; tidak menulis YAML/parameter.
Saat live ArduPilot, aplikasi membaca mapping RC, fungsi output servo, dan
kalibrasi MIN/TRIM/MAX melalui MAVLink lalu menyesuaikan batas perintah di
memori saja. Beberapa output servo dengan fungsi sama didukung dan kalibrasi
masing-masing dibaca. Fungsi steering/throttle yang tidak ditemukan atau
parameter yang tidak didukung ditolak sebelum RC override. Pemeriksaan software
tidak dapat memverifikasi kabel atau arah dorong fisik.

### Aturan validasi penting

| Kelompok | Aturan |
| --- | --- |
| perception | `backend` ∈ {`openvino`,`hsv`} |
| control | `throttle_pwm_min ≤ throttle_pwm_stop ≤ throttle_pwm_max`; `zone_left_x < zone_center_x < zone_right_x`; `steering_pwm_min ≤ center ≤ max` (implisit lewat clamp); `0 < adaptive_near_distance_m < adaptive_far_distance_m`; gain steering adaptif positif |
| mavlink | channel kemudi/throttle 1–8; `operator_override_channel` 1–18 dan beda dari channel kemudi/throttle; `telemetry_history_size ≥ 2`; `telemetry_sync_tolerance_s ≥ 0` |
| speed | envelope `minimum_pwm`/`maximum_pwm` di dalam limit throttle; `finish_push_pwm` di dalam envelope |
| safety | `minimum_battery_pct` 0–100; `coast_s < hold_s < search_s`; `frame_timeout_s`, `stall_timeout_s` > 0 |
| mission | `gate_min_distance_m`, `black_pass_distance_m`, `*_distance_m` ≥ 0; `use_metric_distance` boolean; tinggi buoy > 0 |
| camera | `exposure` angka atau null; `horizontal_fov_deg` (0,180); `focal_length_px` > 0 atau null; `focal_reference_width` > 0 |
| hsv | `roi_top_ratio` [0,1); `maximum_area_ratio` (0,1]; `bright_v`/`max_mean_v` 0–255; `max_bright_fraction` 0–1; `max_rejected_s` > 0; tiap label punya ≥1 rentang HSV valid dalam batas OpenCV |
| reverse | bila `reverse_enabled`: `1000 ≤ reverse_pwm < throttle_pwm_stop`; `reverse_pulse_s` > 0; `reverse_attempts ≥ 1` |

### `config/default.yaml`

Bagian: `camera`, `model`, `perception`, `hsv` (termasuk `clahe`, `buoy`,
`square`, ambang silau), `mavlink`, `control`, `mission`, `speed`. Semua nilai
adalah titik awal yang wajib dikalibrasi (lihat [bagian 21](21-referensi-konfigurasi-lengkap.md)).

### `config/hsv_ranges.yaml`

Rentang HSV per label. `br` memakai dua segmen karena hue merah melingkar.
Nilai bawaan generik; wajib dikalibrasi dari video kolam.

### `config/failsafe.yaml`

Ambang watchdog/recovery/preflight: `max_mission_s`, `command_timeout_s`,
`preflight_timeout_s`, `require_operator_start`, `require_battery_telemetry`,
`minimum_battery_pct`, `telemetry_stale_s`, `stall_*`, `frame_timeout_s`,
`coast_s`/`hold_s`/`search_s`, `search_sweep_*`,
`obstacle_avoid_*`, `save_video`, `log_directory`.

---


← [Tipe data dasar — `src/usv/core/types.py`](03-tipe-data-dasar-src-usv-types-py.md) · [Discovery port — `src/usv/hardware/ports.py`](05-discovery-port-src-usv-ports-py.md) →
