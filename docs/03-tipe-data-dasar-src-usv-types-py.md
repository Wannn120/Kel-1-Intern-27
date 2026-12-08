# 3. Tipe data dasar — `src/usv/types.py`

> Bagian 3 dari 23 · [Daftar isi](README.md)

| Simbol | Isi | Dipakai oleh |
| --- | --- | --- |
| `MissionState` (Enum str) | `S1_GATES`, `S2_APPROACH_BK`, `S2_PASS_BK`, `S2_ARC_TO_BE`, `SEARCH`, `S3_APPROACH_BE`, `S3_CONTACT_STOP`, `DONE`, `SAFE_STOP` | mission, main, control, safety, tools |
| `Detection` (frozen) | `label`, `confidence`, `x`, `y`, `width`, `height`, `tracked`; properti `center_x`, `area` | persepsi, tracking, mission, safety, control |
| `MissionTransition` (frozen) | `at`, `previous`, `current`, `reason` | mission, main, replay |
| `MissionDecision` (frozen) | `state`, `target_x`, `target_label`, `speed_hint`, `steer_bias`, `stop`, `photo_taken`, `reason`, `distance_m` | mission → control/safety/main |
| `VehicleTelemetry` (frozen) | `heartbeat_ok`, `gps_fix_type`, `hdop`, `latitude`, `longitude`, `heading_deg`, `speed_mps`, `battery_remaining_pct`, `gps_age_s`, `battery_age_s`, `manual_override_active`, `timestamp`, `autopilot_id`, `vehicle_type_id`, `custom_mode`, `firmware_version`, `rc_channels`, `servo_outputs` | hardware → safety/mission/main |

Label objek konsisten di seluruh program: `be` (biru/finish), `sy` (kuning/kotak
foto), `bg` (hijau/gate kiri), `br` (merah/gate kanan), `bk` (hitam/obstacle).

---


← [Titik masuk dan alur eksekusi — `src/usv/main.py`](02-titik-masuk-dan-alur-eksekusi-src-usv-main-py.md) · [Konfigurasi — `src/usv/config.py` dan `config/*.yaml`](04-konfigurasi-src-usv-config-py-dan-config-yaml.md) →
