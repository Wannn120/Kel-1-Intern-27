# USV Mission Control

Implementasi sistem kapal Ackermann berdasarkan rancangan pada `docs/PerencanaanProjek.md`. Persepsi default memakai model YOLO26n OpenVINO; tersedia juga backend HSV klasik dengan rentang terpisah di `config/hsv_ranges.yaml`. FSM mengatur tiga gate (pasangan terdekat), buoy hitam, busur kiri, pencarian finish terbatas (`SEARCH`), foto SquareYellow, dan kontak buoy finish; pengendali PD menghasilkan steering dan throttle adaptif. Kalman tracker multi-objek per kelas, telemetry/preflight, recovery berjenjang, watchdog frame, reconnect kamera, reconnect MAVLink terbatas, obstacle avoidance terbatas, penolakan frame silau, estimasi jarak monokular opsional, sinkronisasi frame-telemetry, logging performa + transition log, recorder, replay tanpa aktuator, dan HUD beranotasi (garis tengah, garis error kiri/kanan, target + error piksel, box + jarak, FPS, state, PWM, kecepatan) untuk kamera live maupun video uji tersedia. Kapal tidak memakai GPS; navigasi runtime hanya memakai kamera. Heading MAVLink hanya informasi diagnostik, bukan input kendali. MAVLink RC override hanya digunakan setelah diaktifkan secara eksplisit.

## Keselamatan dan status

Mode default adalah dry-run; autopilot mode tidak diubah pada operasi umum.
Pemeriksaan `--check-connection` hanya membaca heartbeat, autopilot ID, channel
input, dan output servo. Aktuator terkunci sampai RC mapping dan PWM aktual
diverifikasi lalu `mavlink.mapping_confirmed: true` diatur eksplisit. Setelah
itu, `--enable-actuators` meminta preflight kamera/MAVLink/baterai dan konfirmasi
operator; Enter meminta ARM dan aplikasi menunggu konfirmasi autopilot sebelum
memulai. Pada operasi biasa, DISARM otomatis diminta saat misi mencapai `DONE`.
Replay video SITL lokal juga mengirim neutral lalu meminta DISARM saat proses
berakhir, termasuk EOF dan `SAFE_STOP`, kecuali kontrol sudah dilepas karena
takeover; kegagalan konfirmasi dilaporkan agar operator memeriksa Mission
Planner. Operasi kapal fisik tetap tidak otomatis DISARM saat SAFE_STOP/error.
Tanpa konfigurasi channel takeover, aplikasi tidak dapat mendeteksi pilot
mengambil alih. Output kamera live dikirim 15 Hz; replay SITL mengikuti FPS
video sumber (minimal `command_rate_hz`). Jika perintah basi lebih dari 0,5 detik,
ia kembali netral. Jika heartbeat hilang saat misi, perintah dihentikan,
reconnect MAVLink dicoba terbatas, lalu sistem masuk SAFE_STOP bila gagal.
Deteksi stall berbasis sensor khusus dinonaktifkan sampai sensor yang dapat
dipercaya tersedia; pulsa reverse hanya dikirim bila `control.reverse_enabled`
diaktifkan setelah ESC/thruster dua arah terbukti. Operator harus memegang RC.
Nilai PWM default hanyalah titik awal; kalibrasikan kanal dan aktuator di bench.

## Setup

Python 3.10+ disarankan. Dari folder `Intern-BUV`:

```powershell
py -3.10 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
$env:PYTHONPATH = "src"
```

Linux: jalankan `bash scripts/usv.sh setup` untuk membuat `.venv` dan memasang requirements; launcher memilih venv otomatis dan melengkapi paket yang hilang. PyTorch CPU-only digunakan agar tidak mengunduh CUDA yang tidak diperlukan oleh inferensi OpenVINO/CPU. Jalankan setup sebelum hari pengujian. Model harus berupa pasangan `.xml` dan `.bin` dalam folder `best_int8_openvino_model`; jangan load arsip ZIP langsung.

## Menjalankan

Panduan langkah demi langkah ada di [How to Run](<how to run.md>).

```powershell
.\usv.cmd help
.\usv.cmd test -q
.\usv.cmd run --dry-run
.\usv.cmd run --video .\video\lintasan.mp4 --dry-run
.\usv.cmd run --camera 0 --backend openvino
.\usv.cmd replay --video .\video\lintasan.mp4 --output .\output\replay --save-video
.\usv.cmd replay --video .\video\lintasan.mp4 --backend hsv --display
.\usv.cmd tune --logs .\output\logs\run_a.csv .\output\logs\run_b.csv
.\usv.cmd hsv --video .\video\lintasan.mp4 --label br
.\usv.cmd record --camera -1 --output .\data\kolam.mp4 --seconds 60
.\usv.cmd check
.\usv.cmd dummy
.\usv.cmd run --check-connection
```

Launcher menerima semua argumen setelah nama tool dan mengatur `PYTHONPATH`
sendiri. Di Linux gunakan `scripts/usv.sh` dengan nama tool yang sama.
Contoh unit systemd ada di `scripts/usv.service` (default dry-run, tanpa ARM
otomatis). `--dry-run` berjalan headless (setara `--no-display`), mencetak
perintah, dan tidak boleh digabung dengan `--enable-actuators`.

`--check-connection` memindai serial COM/tty, endpoint TCP SITL lokal (`tcp:127.0.0.1:5762`/`5763`), lalu endpoint UDP sampai heartbeat ditemukan. Karena itu, saat Mission Planner menjalankan SITL ArduRover, `--check-connection` biasa sudah bisa menemukannya tanpa `--sitl`. Ia tidak membuka kamera dan tidak mengirim RC override. Untuk setup SITL pada referensi `Referensi/connect_sitl`, `--sitl` memakai `tcp:127.0.0.1:5762`; bila SITL ada di device lain, gunakan `--sitl --connection tcp:IP_DEVICE:5762`. Profil memverifikasi heartbeat ArduPilot Rover/Boat dan hanya mengubah mapping di memori proses. Itu tidak menyimpan parameter atau mengizinkan penggunaan profil ke Pixhawk fisik. Panduan konfigurasi, state, recovery, dan batas implementasi ada di [docs/PANDUAN.md](docs/PANDUAN.md).

Pemrosesan default menggunakan OpenVINO saja agar HSV tidak menambah beban tiap frame; pilih `--backend openvino_hsv` bila ingin refinement warna. Frame kamera dan video dinormalisasi ke 511x511 sebelum deteksi dan video output. Kalibrasikan HSV dengan video di beberapa kondisi cahaya, lalu salin rentang teruji ke `config/hsv_ranges.yaml`. Replay biasa (`replay_sim` dan `runTestvideoDummy`) tanpa hardware. Runner `runTestvideoDummyMP` secara khusus mengirim override hanya ke ArduRover SITL lokal untuk playback open-loop, bukan kapal fisik atau closed-loop test. Jika replay MP masuk SAFE_STOP, kontrol tetap netral tetapi pemrosesan video berlanjut sampai EOF.

Estimasi jarak monokular (`distance.py`) memakai tinggi bounding box, `mission.buoy_real_height_m`, dan `camera.horizontal_fov_deg`/`camera.focal_length_px`. Aktifkan `mission.use_metric_distance` hanya setelah kalibrasi. Setiap frame live dipasangkan dengan snapshot telemetry terdekat dalam `mavlink.telemetry_sync_tolerance_s`, dan offsetnya dicatat di CSV. Reverse untuk stall hanya aktif bila `control.reverse_enabled: true` setelah ESC dua arah dan arah dorong diverifikasi.

`pid_tuner.py` membandingkan log run/replay berdasarkan penyelesaian misi, aktivasi SAFE_STOP, waktu finish teramati, error tracking, saturasi steering, throttle, dan recovery. Ini alat analisis komparatif, bukan auto-tuner; hanya bandingkan run dengan kondisi lintasan yang setara dan jangan mengejar waktu dengan mengorbankan keselamatan.

Hanya setelah pemeriksaan koneksi, pemetaan PWM terverifikasi, preflight,
operator siap, dan pengujian bench yang sesuai, jalankan misi kapal live:

```powershell
.\usv.cmd live --enable-actuators
```

Runner ini menggunakan webcam live dan flight controller; setelah konfirmasi
operator, ARM dilakukan otomatis dan statusnya harus dikonfirmasi autopilot.
Untuk playback lintasan yang menguji output servo/PWM, gunakan Mission Planner
ArduRover SITL lokal saja:

```powershell
.\usv.cmd sitl --enable-actuators
```

Mode replay tersebut mengirim command open-loop ke SITL `tcp:127.0.0.1:5762`
saja; preview, video, dan CSV menampilkan RC command serta output servo yang
dilaporkan autopilot. Replay memakai profil ArduRover `motorboat`
(`SERVO1_FUNCTION=26` steering, `SERVO3_FUNCTION=70` throttle), memeriksa
parameter profil dan keadaan awal heading/kecepatan, memakai clock media serta
`dt` kontrol tetap, dan mengabaikan heading live untuk keputusan navigasi. Ini
membantu menyamakan urutan command, bukan menjamin kendali closed-loop atau
lintasan peta identik antarversi/perangkat. Samakan firmware,
parameter fisika, home, video, dan model. Jangan sambungkan ke Pixhawk kapal.

Dokumentasi setup, alur setiap modul, port, tuning kecepatan, pengujian Mission Planner, keterbatasan, dan troubleshooting: [docs/PANDUAN.md](docs/PANDUAN.md). Dokumentasi lengkap seluruh kode dipecah per bagian menjadi file bernomor `docs/01-*.md` … `docs/23-*.md` dengan daftar isi di [docs/README.md](docs/README.md) (setiap modul, kelas, fungsi, konfigurasi, alur data, dan pemetaan ke perencanaan). HUD dan video uji beranotasi dijelaskan di [docs/23-overlay-hud-dan-video-uji.md](docs/23-overlay-hud-dan-video-uji.md).

## Branching dan kolaborasi tim

Gunakan `main` sebagai integrasi lengkap dan branch fitur/topic untuk commit
yang hanya menyentuh area tugasnya. Buat branch kerja dari `main` terbaru;
jangan salin atau push commit integrasi `main` ke semua branch fitur, dan
jangan force-push/menimpa branch remote untuk "menyamakan" isinya. Perubahan
fitur masuk ke `main` melalui Pull Request. Branch yang tidak dikerjakan tetap
tidak berubah. Pembagian kepemilikan file dan alur tim ada di
[rancangantugas.md](rancangantugas.md).

Contoh PowerShell:

```powershell
git switch main
git pull --ff-only origin main
git switch -c feature/nama-tugas
# edit dan test hanya file dalam lingkup tugas
git add src/usv/control_boat/control.py tests/test_control.py
git commit -m "control: sesuaikan kendali jarak"
git push -u origin feature/nama-tugas
```

Buat Pull Request dari branch tugas ke `main`; integrasikan melalui review.
Commit dibuat dengan `user.name` dan `user.email` Git lokal yang sudah
disiapkan pemilik repository—jangan mengganti identitas ke milik kontributor
lain atau mengubah konfigurasi global bersama.