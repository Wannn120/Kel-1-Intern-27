# 20. Pemetaan perencanaan → implementasi

> Bagian 20 dari 23 · [Daftar isi](README.md)

| Rencana | Implementasi |
| --- | --- |
| 4. Arsitektur berlapis, 3 thread | `LatestFrameCamera` (thread kamera), loop utama, `MavlinkLink` service thread |
| 5. Struktur modular | Paket datar `src/usv/` dengan tanggung jawab per file (lihat [bagian 1](01-peta-sistem-dan-dependensi.md)) |
| 6.1 Persepsi (blur, CLAHE, HSV, morfologi, kontur, bentuk, Kalman, sharpness, debounce) | `color_perception.py`, `perception.py`, `tracking.py`, `mission.py` |
| 6.2 PD, clamp, slew, speed profile, heading hold, dead reckoning | `control.py`, `mission.py`, `safety.py`, `geo.py` |
| 6.3 A Gate, B Black buoy, C Foto sy, D Finish | `mission.py` state machine |
| 7 FSM state + transition log | `types.MissionState`, `mission.py`, `main.py`/`replay_sim.py` transitions.csv |
| 8 Flowchart preflight/ARM | preflight di `main.py` sebelum `mission.start()` |
| 9 Recovery ladder + tabel kondisi | `safety.py` (`recover`, `check_*`, `avoid_obstacle`, `stall_response`) |
| 10 Parameter kalibrasi | `config/default.yaml`, `hsv_ranges.yaml`, `failsafe.yaml` |
| 11 Pengujian bertahap | `tests/`, `tools/replay_sim.py`, `--check-connection`, SITL, bench, uji air |
| 12 Jadwal | — (dokumen proses, bukan kode) |
| 13 Risiko/mitigasi | CLAHE/exposure/ROI, dua rentang merah, filter bentuk, tracking, radius busur terukur |

---


← [Alur data end-to-end](19-alur-data-end-to-end.md) · [Referensi konfigurasi lengkap](21-referensi-konfigurasi-lengkap.md) →
