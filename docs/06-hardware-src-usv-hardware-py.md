# 6. Hardware — `src/usv/hardware/devices.py`

> Bagian 6 dari 23 · [Daftar isi](README.md)

### 6.1 `TelemetryHistory`

Buffer `deque` snapshot `VehicleTelemetry` bertimestamp (default 120 sampel).
- `append(sample)` menambah snapshot.
- `at(timestamp)` mengembalikan sampel dengan selisih waktu terkecil **di dalam**
  `tolerance_s`, atau `None`. Dipakai untuk menyelaraskan frame kamera dengan
  telemetry (bukan sinkronisasi hardware).
- `clear()`, `__len__`.

### 6.2 `wait_autopilot_heartbeat(connection, timeout)`

Menunggu `HEARTBEAT` dan **mengabaikan** heartbeat GCS (Mission Planner) /
`MAV_AUTOPILOT_INVALID`, sehingga ground station tidak menutupi hilangnya
heartbeat autopilot.

### 6.3 `open_camera(index, width, height, fps, return_index, exposure)`

Mencoba `index` (`"auto"` = 0..9), set resolusi/FPS/exposure, baca satu frame.
Mengembalikan `VideoCapture` (dan index bila diminta) atau melempar `RuntimeError`.

### 6.4 `LatestFrameCamera`

Thread capture yang menyimpan **hanya frame terbaru** (tanpa antrean) beserta
`frame_time` dan `sequence`.
- `read(timeout_s)` menunggu frame baru (`sequence > read_sequence`), mengembalikan
  `(ok, frame, frame_time)`.
- `_try_reconnect()` mencoba `reopen()` hingga `reconnect_attempts` kali dengan
  jeda `reconnect_delay_s`; gagal → set `error` dan berhenti.
- `close()` menghentikan thread dan melepas capture.

### 6.5 `VideoFileFrames`

Membaca video replay mengikuti clock media dan timestamp frame sumber. `restart()`
mengembalikan posisi ke frame pertama dan memulai clock tepat sebelum misi,
sehingga warm-up/preflight tidak menghabiskan video. Jika inferensi terlambat,
frame yang sudah kedaluwarsa dilewati agar durasi perintah tetap mengikuti
durasi video, bukan melambat sesuai kecepatan CPU. Timestamp frame memakai
waktu frame benar-benar dikirim oleh decoder agar failsafe tidak menganggap
frame baru stale hanya karena deadline media terlewat. Gunakan tool `replay`
untuk analisis offline yang memproses semua frame.

### 6.6 `MavlinkLink`

Wrapper MAVLink untuk satu autopilot.

**Konstruksi & koneksi**
- `discover_mavlink_candidates` → `_open_connection()` mencoba tiap kandidat,
  menunggu heartbeat autopilot, lalu set `target_system/component`, `autopilot_id`,
  `vehicle_type_id`, `custom_mode`.
- Mode `connection: auto` membatasi seluruh pemindaian dengan
  `discovery_timeout_s` (default 5 detik), membagi budget ke seluruh kandidat
  tersisa (maksimum `probe_timeout_s`) dan menghentikan percobaan saat budget
  habis. Koneksi eksplisit hanya menggunakan timeout heartbeat
  `probe_timeout_s`.
- Gagal semua → `ConnectionError` dengan petunjuk Mission Planner/Pixhawk.

**Pembacaan telemetry (`_read_messages`)**
- `HEARTBEAT` (bukan GCS) → update heartbeat/autopilot/mode.
- `AUTOPILOT_VERSION` → `firmware_version`.
- `VFR_HUD` → heading + groundspeed.
- `GLOBAL_POSITION_INT` → heading dari `hdg` bila pesan tersebut tersedia.
- `SYS_STATUS` → `battery_remaining_pct`.
- `RC_CHANNELS` → `manual_override_active` (bila `operator_override_channel`
  diset) dan snapshot channel input.
- `SERVO_OUTPUT_RAW` → snapshot output servo.

**Snapshot & sinkronisasi**
- `_telemetry_snapshot()` membangun `VehicleTelemetry` (usia baterai,
  heartbeat OK, heading/speed jika tersedia) dan **menambahkan** ke `history`.
- `poll_telemetry()` membaca pesan (bila tanpa service) lalu snapshot.
- `telemetry_at(timestamp)` → snapshot terdekat untuk frame tertentu.

**Pengiriman perintah**
- `start_background(rate_hz, timeout, steering_center, throttle_stop)` menjalankan
  thread service: membaca pesan, lalu setiap interval mengirim perintah terbaru;
  bila perintah basi/timeout atau heartbeat hilang → kirim netral.
- `send_rc(steer, throttle)` menyimpan perintah terbaru (mode service) atau
  mengirim langsung (mode tanpa service). Diabaikan setelah handover.
- `_send_rc_now` menulis `rc_channels_override_send` dengan channel kemudi/throttle,
  sisanya 0 (tidak di-override).
- `release_rc()` mengirim semua channel 0 (melepas override).
- `hand_over_control()` (baru) menghentikan service dan melepas RC ke pilot —
  dipakai saat operator mengambil alih.
- `reconnect()` menutup link mati, mengirim netral, membersihkan history,
  menemukan heartbeat lagi, dan me-restart service bila berhasil.
- `close()` menghentikan service, mengirim netral + release, lalu menutup koneksi.
- `collect_diagnostics(duration_s)` membaca telemetry selama durasi tertentu
  (dipakai `--check-connection`).

---


← [Discovery port — `src/usv/hardware/ports.py`](05-discovery-port-src-usv-ports-py.md) · [Persepsi OpenVINO — `src/usv/object_detection/perception.py`](07-persepsi-openvino-src-usv-perception-py.md) →
