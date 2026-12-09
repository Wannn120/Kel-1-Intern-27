# 20. Pemetaan perencanaan → implementasi

> Bagian 20 dari 23 · [Daftar isi](README.md)

| Rencana | Implementasi saat ini | Status |
| --- | --- | --- |
| 4. Arsitektur berlapis, 3 thread | `LatestFrameCamera`, loop utama, dan service thread `MavlinkLink` | Diimplementasikan; persepsi/FSM/kontrol berjalan berurutan pada thread utama |
| 5. Struktur modular | `src/usv/core/`, `hardware/`, `object_detection/`, `control_boat/`, `visualization/`, dan `runtime/`; `main.py` tetap menjadi entry point | Tanggung jawab dipisah menurut domain; tidak ada `FakePixhawk` khusus |
| 6.1 Persepsi | `object_detection/color_perception.py`, `perception.py`, `tracking.py`; FSM di `control_boat/mission.py` | OpenVINO dan HSV tersedia sebagai backend alternatif; CLAHE opsional dan default nonaktif. Gate kini mensyaratkan observasi fresh dekat selama 3 frame (dapat dikonfigurasi); rentang HSV/bentuk harus divalidasi dengan video lokasi |
| 6.2 Kendali | `control_boat/control.py`, `mission.py`, `safety.py`; jarak visual di `object_detection/distance.py` | PD target-x dengan gain steering adaptif terhadap jarak bbox, PWM dasar per tahap yang diperlambat saat objek dekat, limiter dan slew tersedia. Jalur heading opsional di modul tidak digunakan oleh runtime `main.py`. Belum ada regulator kecepatan tertutup setpoint m/s; kecepatan optimal belum dibuktikan lewat uji lintasan |
| 6.3 Gate, buoy hitam, foto sy, finish | FSM di `control_boat/mission.py` | Finish terus didekati setelah ambang dekat dan berhenti setelah `be` tak lagi terdeteksi; tetap perlu validasi fisik |
| 7. FSM dan transition log | `core/types.py`, `control_boat/mission.py`, `main.py`, `usv.tools.replay_sim` | State `PREFLIGHT`/`ABORT` tersedia; kegagalan preflight disimpan sebagai `preflight_*.transitions.csv` |
| 8. Preflight/ARM | Pemeriksaan kamera, heartbeat, dan baterai di `main.py`/`safety.py`; misi mulai setelah operator siap | Perintah program tidak melakukan auto-ARM; preflight gagal menghentikan startup. Kapal tidak memiliki GPS atau geofence |
| 9. Recovery dan kondisi gagal | `safety.py` (`recover`, `check_*`, `avoid_obstacle`, `stall_response`) | Recovery visual, obstacle, timeout target, baterai, heartbeat, dan takeover tersedia; ambang perlu tuning lapangan |
| 10. Parameter kalibrasi | `config/default.yaml`, `config/hsv_ranges.yaml`, `config/failsafe.yaml` | Parameter kamera, model, kendali, misi, speed PWM, dan safety dapat diubah lewat config. Estimasi jarak monokular tersedia, tetapi pemakaian ambang metrik nonaktif secara default; nilai default bukan nilai operasional tervalidasi |
| 11. Pengujian bertahap | `tests/`, `src/usv/tools/`, `--check-connection` | Unit test berjalan. SITL Mission Planner, bench test, dan uji air belum dijalankan pada sesi audit ini |
| 12. Jadwal enam minggu | Dokumen perencanaan | Rencana kerja, bukan fitur program; status pekerjaan lapangan tidak dapat disimpulkan dari kode |
| 13. Risiko/mitigasi | Filter HSV/bentuk, tracking, watchdog, obstacle dan recovery | Mitigasi perangkat lunak tersedia; cahaya, radius putar, latency, serta threshold masih harus diuji pada kapal sebenarnya |

## Kesimpulan audit

Fitur perangkat lunak inti pada gambar rancangan—deteksi objek, tiga gate,
lintasan kanan buoy hitam lalu busur kiri, foto sy, finish, kontrol steering PD
dan throttle adaptif berbasis bbox di atas PWM dasar per tahap,
telemetri/port fallback, preflight, logging,
dan recovery—sudah memiliki
Proyek **belum dapat dinyatakan selesai untuk operasi kapal**: belum ada hasil
SITL Mission Planner, bench, atau uji air yang membuktikan konfigurasi kanal,
PWM netral, arah servo/thruster, waktu finish tercepat, maupun
keberhasilan lintasan. Replay/unit test tidak menggantikan pengujian tersebut.
Pengelompokan modul mengikuti domain deteksi dan kendali kapal; batasan lain
yang masih berbeda dari rancangan dijelaskan di
[bagian 22](22-penyimpangan-sadar-dari-rencana-dan-batasan.md).

---


← [Alur data end-to-end](19-alur-data-end-to-end.md) · [Referensi konfigurasi lengkap](21-referensi-konfigurasi-lengkap.md) →
