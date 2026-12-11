# 2. Titik masuk dan alur eksekusi — `src/usv/main.py`

> Bagian 2 dari 23 · [Daftar isi](README.md)

`main()` adalah satu-satunya titik masuk. Urutan kerjanya:

Tahap startup (konfigurasi, koneksi, kamera, detektor, preflight) dan loop
operasi melaporkan progres berkala ke terminal. Saat misi berjalan, status
menyertakan elapsed time, state, hitungan gate, jumlah deteksi, recovery level,
loop FPS dan alasan aksi terakhir. Pembaruan dibatasi agar tidak memenuhi
terminal setiap frame.

1. **Parsing argumen** (`argparse`):
   - `--config` : path YAML alternatif.
   - `--camera` : index kamera; default `camera.index` (`auto` = scan 0..9).
   - `--video` : jalankan dari rekaman (tidak boleh digabung `--enable-actuators`).
   - `--backend` : `openvino` atau `hsv`.
   - `--connection` : port/URL MAVLink eksplisit.
   - `--sitl` : profil ArduRover SITL lokal (`tcp:127.0.0.1:5762`).
   - `--check-connection` : mode baca-saja, tanpa kamera/aktuator.
   - `--enable-actuators` : mengaktifkan jalur RC; ARM diminta setelah prompt
     operator, dan hanya jika preflight lulus.
   - `--start` : melewati prompt operator pada run tanpa aktuator; ditolak
     bila aktuator diaktifkan.
   - `--dry-run` : headless, tanpa aktuator, mencetak perintah; menyiratkan `--no-display`.
   - `--no-display` : matikan jendela OpenCV.
   - `--save-video` : simpan feed beranotasi ke `output/logs/run_*.mp4` (setara
     memaksa `safety.save_video: true` untuk run ini).
2. **Validasi kombinasi**:
   - `--video` + `--enable-actuators` → error.
   - `--dry-run` + `--enable-actuators` → error.
   - `--sitl` hanya menerima endpoint TCP port 5762.
   - `--enable-actuators` pada live otomatis membaca mapping RC, fungsi servo,
     dan kalibrasi MIN/TRIM/MAX ArduPilot secara read-only. Beberapa output
     servo dengan fungsi yang sama didukung; mapping yang hilang atau tidak
     didukung ditolak sebelum RC override atau ARM.
3. **Muat konfigurasi** (`load_config`) lalu terapkan override CLI (`--backend`,
   `--connection`, profil `--sitl`).
4. **Mode `--check-connection`**: buka `MavlinkLink`, verifikasi heartbeat
   (khusus `--sitl`: autopilot ID 3 + tipe Rover/Boat), dan baca profil
   ArduRover `motorboat` (`SERVO1_FUNCTION=26` steering /
   `SERVO3_FUNCTION=70` throttle); cetak autopilot, baterai,
   channel RC input, dan servo output; lalu tutup dan keluar. Tidak mengirim
   RC override atau menulis parameter. Mode live menggunakan pembacaan parameter
   serupa untuk menyesuaikan pemetaan dan PWM di memori proses sebelum prompt.
5. **Siapkan sumber frame**: `cv2.VideoCapture` untuk video, atau `open_camera`
   + `LatestFrameCamera` (dengan reconnect) untuk kamera langsung.
6. **Siapkan detektor**: `OpenVinoDetector` atau `HSVColorDetector` sesuai backend.
7. **Baca frame pertama**; gagal → preflight error.
8. **Bangun objek**: `MissionController`, `AdaptiveController`, `ObjectTracker`,
   `SafetyMonitor`.
9. **Bila aktuator aktif**:
   - buka `MavlinkLink`, verifikasi SITL dan mapping output servo (read-only),
   - loop preflight (`safety.check_preflight`) sampai lulus atau timeout,
   - prompt operator wajib bila aktuator aktif,
   - `link.start_background(...)`; kamera live memakai `command_rate_hz`,
     sedangkan replay SITL memakai minimal FPS video sumber.
10. **`mission.start()`**, tandai hasil preflight berhasil dengan
    `mission.mark_preflight(True, "")`, lalu buka CSV log
    `output/logs/run_*.csv`. Kegagalan preflight menghentikan startup sebelum
    file log run dibuat, tetapi transisi `PREFLIGHT → ABORT` disimpan dalam
    `output/logs/preflight_*.transitions.csv`.
11. **Loop utama** (detail di bawah).
12. **Shutdown** (`finally`): SAFE_STOP bila perlu, kirim netral, tutup link,
    kamera, video writer, CSV, tulis `run_*.transitions.csv`, tutup jendela.

### Loop utama (per frame)

1. Ambil frame terbaru (`camera_stream.read`), hitung `now`.
2. Bila frame basi/timeout → `log_failsafe("camera frame timeout/read failed")` lalu keluar.
3. Inferensi (`detector.detect`), ukur `inference_elapsed`.
4. Bila frame jadi basi selama inferensi → `log_failsafe`.
5. Bila detektor menandai frame overexposed (`last_frame_rejected`): lewati frame;
   bila melewati `hsv.max_rejected_s` → `log_failsafe`.
6. `tracker.update(fresh_detections)` → deteksi halus + coasting.
7. `telemetry_now = link.poll_telemetry()`; pilih snapshot terdekat dengan
   `frame_time` lewat `link.telemetry_at(frame_time)` → `telemetry` + `sync_offset_ms`.
9. `decision = mission.step(...)`.
10. Bila heartbeat hilang: cetak, `link.reconnect()`; gagal → SAFE_STOP.
11. `safety.check_runtime(telemetry_now)` → SAFE_STOP bila manual override,
    baterai rendah/basi, atau keadaan runtime lain.
12. Bila `manual_override_active` → `link.hand_over_control()` (lepas RC ke pilot).
13. `safety.recover(...)` → aksi recovery berjenjang.
14. `safety.avoid_obstacle(...)` → koreksi menjauh terbatas / SAFE_STOP.
15. `controller.compute(...)` → `ActuatorCommand`.
16. `safety.stall_response(...)` → pulsa reverse terbatas atau SAFE_STOP.
17. Klasifikasi `target_zone` (1–4) via `zones.classify_x`.
18. Kirim RC (`link.send_rc`) atau cetak perintah (tanpa link).
19. Tulis baris CSV (termasuk `target_distance_m`, timestamp frame/telemetry,
    `sync_offset_ms`).
20. Bila `DONE`/`SAFE_STOP` → keluar loop.
21. Opsional (bila jendela aktif atau video disimpan): gambar HUD lewat
    `overlay.draw_overlay` (garis tengah, garis error kiri/kanan, target + error,
    box deteksi + jarak, FPS/state/PWM/speed/dsb.), simpan video
    (`safety.save_video`), tampilkan jendela, tangkap `q`/Esc → SAFE_STOP.
    Detail HUD ada di [bagian 23](23-overlay-hud-dan-video-uji.md).

### `log_failsafe(...)`

Helper lokal yang memanggil `mission.safe_stop(reason)`, mengirim netral,
menulis satu baris CSV SAFE_STOP, dan menandai `stop_recorded` agar tidak dobel.

---


← [Peta sistem dan dependensi](01-peta-sistem-dan-dependensi.md) · [Tipe data dasar — `src/usv/core/types.py`](03-tipe-data-dasar-src-usv-types-py.md) →
