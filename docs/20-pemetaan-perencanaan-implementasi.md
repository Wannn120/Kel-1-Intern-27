# 20. Pemetaan perencanaan → implementasi

> Bagian 20 dari 23 · [Daftar isi](README.md)

| Rencana | Implementasi saat ini | Status |
| --- | --- | --- |
| 4. Arsitektur berlapis, 3 thread | `LatestFrameCamera`, loop utama, dan service thread `MavlinkLink` | Diimplementasikan; persepsi/FSM/kontrol berjalan berurutan pada thread utama |
| 5. Struktur modular | Paket datar `src/usv/`; kamera dan MAVLink ada di `hardware.py`, CSV/logging terutama dirangkai di `main.py` | Tanggung jawab terpisah, tetapi tidak memakai subpaket `core/`, `hardware/`, dan seterusnya; tidak ada `FakePixhawk` khusus |
| 6.1 Persepsi | `color_perception.py`, `perception.py`, `tracking.py`, `mission.py` | OpenVINO dan HSV tersedia; CLAHE opsional dan default nonaktif. Gate kini mensyaratkan observasi fresh dekat selama 3 frame (dapat dikonfigurasi); rentang HSV/bentuk harus divalidasi dengan video lokasi |
| 6.2 Kendali | `control.py`, `mission.py`, `safety.py`, `geo.py` | PD untuk error target-x, heading hold pada state yang sesuai, limiter PWM/slew, dan throttle adaptif berbasis aturan tersedia. Belum ada regulator kecepatan tertutup setpoint m/s; kecepatan optimal belum dibuktikan lewat uji lintasan |
| 6.3 Gate, buoy hitam, foto sy, finish | FSM di `mission.py` | Diimplementasikan dan diuji unit; radius busur, sisi lewat, foto, serta kontak finish tetap perlu validasi fisik |
| 7. FSM dan transition log | `types.MissionState`, `mission.py`, `main.py`, `tools/replay_sim.py` | State `PREFLIGHT`/`ABORT` tersedia; kegagalan preflight disimpan sebagai `preflight_*.transitions.csv` |
| 8. Preflight/ARM | Pemeriksaan kamera, heartbeat, GPS, baterai, geofence di `main.py`/`safety.py`; misi mulai setelah operator siap | Perintah program tidak melakukan auto-ARM; preflight gagal menghentikan startup. `--start` hanya melewati prompt |
| 9. Recovery dan kondisi gagal | `safety.py` (`recover`, `check_*`, `avoid_obstacle`, `stall_response`) | Ladder, timeout target per tahap, kualitas GPS, geofence, obstacle, stall, dan takeover tersedia; ambang perlu tuning lapangan |
| 10. Parameter kalibrasi | `config/default.yaml`, `config/hsv_ranges.yaml`, `config/failsafe.yaml` | Parameter kamera, model, kendali, misi, speed PWM, dan safety dapat diubah lewat config. Estimasi jarak monokular tersedia, tetapi pemakaian ambang metrik nonaktif secara default; nilai default bukan nilai operasional tervalidasi |
| 11. Pengujian bertahap | `tests/`, `tools/replay_sim.py`, `--check-connection` | Unit test berjalan. SITL Mission Planner, bench test, dan uji air belum dijalankan pada sesi audit ini |
| 12. Jadwal enam minggu | Dokumen perencanaan | Rencana kerja, bukan fitur program; status pekerjaan lapangan tidak dapat disimpulkan dari kode |
| 13. Risiko/mitigasi | Filter HSV/bentuk, tracking, watchdog, geofence dan recovery | Mitigasi perangkat lunak tersedia; cahaya, radius putar, latency, serta threshold masih harus diuji pada kapal sebenarnya |

## Kesimpulan audit

Fitur perangkat lunak inti pada gambar rancangan—deteksi objek, tiga gate,
lintasan kanan buoy hitam lalu busur kiri, foto sy, finish, kontrol adaptif,
telemetri/port fallback, preflight, logging, dan recovery—sudah memiliki
implementasi. Audit juga memperketat validasi HDOP runtime: HDOP yang hilang
sekarang membuat GPS dianggap degraded, dan deteksi stall hanya memakai GPS
yang masih layak.

Proyek **belum dapat dinyatakan selesai untuk operasi kapal**: belum ada hasil
SITL Mission Planner, bench, atau uji air yang membuktikan konfigurasi kanal,
PWM netral, arah servo/thruster, geofence, waktu finish tercepat, maupun
keberhasilan lintasan. Replay/unit test tidak menggantikan pengujian tersebut.
Pemetaan struktur direktori berbeda dari gambar, tetapi penyederhanaan ke
paket datar disengaja dan dijelaskan di [bagian 22](22-penyimpangan-sadar-dari-rencana-dan-batasan.md).

---


← [Alur data end-to-end](19-alur-data-end-to-end.md) · [Referensi konfigurasi lengkap](21-referensi-konfigurasi-lengkap.md) →
