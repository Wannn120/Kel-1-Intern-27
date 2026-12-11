# How to Run — USV Mission Control

Panduan menjalankan aplikasi dan tools dari root repository. Launcher mengatur
`PYTHONPATH` otomatis, jadi tidak perlu mengetik `python -m usv...`.

## 1. Persiapan

Pastikan Python 3.10+ tersedia. Dari PowerShell di folder proyek:

```powershell
py -3.10 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

Jika PowerShell memblokir aktivasi virtual environment, gunakan Python
environment yang sudah aktif atau jalankan executable environment secara
langsung. Launcher Windows adalah `usv.cmd`, sehingga tidak perlu menjalankan
file `.ps1`.

Linux — setup otomatis, membuat `.venv` dan memasang requirements. Launcher
memakai environment proyek itu pada setiap perintah dan melengkapi dependency
yang hilang bila diperlukan:

```bash
bash scripts/usv.sh setup
```

Jika tersedia `uv`, launcher menggunakannya; jika tidak, launcher memakai
`python3 -m venv` dan `pip`. PyTorch dipasang versi CPU-only karena inferensi
model diarahkan ke CPU/OpenVINO, sehingga tidak mengunduh paket CUDA NVIDIA
yang besar. Setup pertama tetap perlu koneksi internet dan bisa memakan waktu;
jalankan sebelum hari pengujian. `bash scripts/usv.sh help` tidak memasang paket.

Model OpenVINO harus sudah diekstrak sebagai pasangan `.xml` dan `.bin` di
`best_int8_openvino_model/`; file ZIP tidak dibaca langsung.

## 2. Windows — PowerShell atau CMD

Jalankan dari root proyek. Lihat semua alias:

```powershell
.\usv.cmd help
```

| Alias | Fungsi |
|---|---|
| `run` | Menjalankan aplikasi utama `usv.main` |
| `replay` | Replay video offline tanpa aktuator |
| `dummy` | Replay video contoh dengan preview dan laporan |
| `sitl` | Replay yang mengirim output hanya ke Mission Planner SITL lokal |
| `live` | Misi kamera langsung dengan flight controller |
| `check` | Diagnostik kamera, model, dan MAVLink read-only |
| `record` | Merekam video dari kamera |
| `hsv` | Kalibrasi/inspeksi rentang HSV |
| `tune` | Membandingkan file log |
| `test` | Menjalankan pytest |

Argumen setelah alias diteruskan ke tool tersebut. Contoh:

```powershell
# Tes seluruh suite
.\usv.cmd test -q

# Mode dry-run tanpa aktuator
.\usv.cmd run --dry-run
.\usv.cmd run --video .\video\lintasan.mp4 --dry-run

# Benchmark replay pada PC/NUC (tanpa aktuator; semua perangkat gunakan konfigurasi yang sama)
.\usv.cmd run --video .\video\lintasan.mp4 --dry-run --no-display

# Replay offline, simpan video beranotasi
.\usv.cmd replay --video .\video\lintasan.mp4 --output .\output\replay --save-video

# Preview replay dengan backend HSV
.\usv.cmd replay --video .\video\lintasan.mp4 --backend openvino --display

# Replay contoh dengan output dan preview
.\usv.cmd dummy

# Kamera langsung tanpa mengaktifkan aktuator
.\usv.cmd run --camera 0 --backend openvino

# Misi kapal live (auto-discovery dan baca mapping autopilot)
.\usv.cmd live --enable-actuators

# Diagnostik koneksi (read-only)
.\usv.cmd check
.\usv.cmd run --check-connection

# Rekam kamera selama 60 detik
.\usv.cmd record --camera -1 --output .\data\kolam.mp4 --seconds 60

# Inspeksi HSV untuk label br dari video
.\usv.cmd hsv --video .\data\kolam.mp4 --label br

# Bandingkan beberapa log
.\usv.cmd tune --logs .\output\logs\run_a.csv .\output\logs\run_b.csv
```

## 3. Linux

Gunakan `bash scripts/usv.sh` dengan alias dan argumen yang sama. Launcher
memilih `.venv` proyek secara otomatis, jadi aktivasi manual tidak wajib.
Jalankan dari root proyek:

```bash
bash scripts/usv.sh help

# Siapkan environment dan dependency sebelum pengujian
bash scripts/usv.sh setup

# Tes seluruh suite
bash scripts/usv.sh test -q

# Mode dry-run tanpa aktuator
bash scripts/usv.sh run --dry-run
bash scripts/usv.sh run --video video/lintasan.mp4 --dry-run

# Benchmark replay pada PC/NUC (tanpa aktuator)
bash scripts/usv.sh run --video video/lintasan.mp4 --dry-run --no-display

# Replay offline, simpan video beranotasi
bash scripts/usv.sh replay --video video/lintasan.mp4 --output output/replay --save-video

# Preview replay
bash scripts/usv.sh replay --video video/lintasan.mp4 --backend openvino --display

# Replay offline default memakai sampling 15 Hz; --all-frames memproses semua
# frame untuk analisis. Replay SITL beraktuator selalu memproses tiap frame
# sumber dan menyamakan cadence kontrol/kirim RC dengan FPS video.

# Replay contoh dengan output dan preview
bash scripts/usv.sh dummy

# Kamera langsung tanpa mengaktifkan aktuator
bash scripts/usv.sh run --camera 0 --backend openvino

# Misi kapal live (auto-discovery dan baca mapping autopilot)
bash scripts/usv.sh live --enable-actuators

# Diagnostik koneksi (read-only)
bash scripts/usv.sh check
bash scripts/usv.sh run --check-connection

# Rekam kamera selama 60 detik
bash scripts/usv.sh record --camera -1 --output data/kolam.mp4 --seconds 60

# Inspeksi HSV untuk label br dari video
bash scripts/usv.sh hsv --video data/kolam.mp4 --label br

# Bandingkan beberapa log
bash scripts/usv.sh tune --logs output/logs/run_a.csv output/logs/run_b.csv
```

## 4. Kapal live (Pixhawk langsung) dan Mission Planner SITL

> **Peringatan:** Perintah berikut dapat mengirim RC override. Gunakan hanya
> setelah memeriksa pemetaan kanal/PWM, menjalankan preflight, memastikan
> operator memegang kontrol, dan menyiapkan prosedur berhenti yang aman.

Untuk kapal asli, Mission Planner tidak wajib dijalankan. Hubungkan Pixhawk ke
komputer yang menjalankan program melalui USB/telemetry; `live` mencari port
MAVLink dan kamera secara otomatis. Jangan buka port serial yang sama di aplikasi
lain secara bersamaan. Jalankan:

```powershell
.\usv.cmd live --enable-actuators
```

Padanan Linux:

```bash
bash scripts/usv.sh live --enable-actuators
```

Mission Planner diperlukan hanya untuk menjalankan replay SITL. Untuk itu,
aktifkan ArduRover SITL dan endpoint lokal `tcp:127.0.0.1:5762`, lalu jalankan:

```powershell
.\usv.cmd sitl --enable-actuators
```

Di Linux, jalankan perintah yang sama melalui launcher Linux:

```bash
bash scripts/usv.sh sitl --enable-actuators
```

Kedua mode meminta flag `--enable-actuators` secara eksplisit dan tetap
menjalankan preflight serta prompt operator. Live
ArduPilot membaca mapping RC, fungsi servo, dan kalibrasi PWM dari parameter
autopilot lalu menyesuaikan konfigurasi hanya di memori; tidak mengubah parameter
autopilot. Beberapa output servo untuk fungsi yang sama (misalnya SERVO1/2
steering dan SERVO3/4 throttle) didukung; tiap output diperiksa kalibrasinya.
Jika fungsi tidak terbaca, autopilot tidak didukung, atau kalibrasi tidak valid,
program berhenti sebelum ARM/RC override. Pemeriksaan software tidak dapat
mendeteksi kabel lepas atau arah dorong fisik.
Tekan Enter hanya setelah area aman: program lalu meminta ARM dan menunggu
konfirmasi autopilot; saat misi
mencapai `DONE`, throttle dinetralkan sebentar lalu DISARM diminta otomatis.
`SAFE_STOP`, kegagalan, dan takeover yang terdeteksi oleh channel RC tidak memicu
DISARM otomatis. Tanpa konfigurasi `operator_override_channel`, aplikasi tidak
dapat mendeteksi takeover manual.
Khusus replay `sitl`, akhir video, `SAFE_STOP`, maupun akhir proses juga
mengirim throttle neutral lalu meminta DISARM dan memeriksa konfirmasi
Mission Planner; jika gagal, periksa status DISARM secara manual. Replay
memeriksa profil penuh ArduRover `motorboat` dengan `SERVO1_FUNCTION=26`
(steering) dan `SERVO3_FUNCTION=70` (throttle), termasuk frame, RC, kalibrasi
servo, dan parameter lingkungan. Profil skid `73/74` berbeda dan tidak
digunakan. Mode harus `MANUAL`; kecepatan awal ditampilkan sebagai diagnostik
dan tidak membatasi start replay. Heading tidak diperiksa atau digunakan untuk
navigasi. Atur/reset profil dan samakan
home/parameter fisika bila ingin
membandingkan lintasan peta; heading tidak diperiksa atau digunakan untuk
navigasi. Arahkan kapal manual ke arena. Jika SITL sudah ARM, runner melanjutkan
tanpa mengirim ARM lagi; saat replay berakhir, DISARM otomatis tetap dilakukan.
Runner `sitl` hanya untuk SITL lokal—jangan
arahkan ke Pixhawk/kapal fisik. Replay memakai clock media dan `dt` tetap serta
mengabaikan heading telemetri untuk keputusan navigasi; lintasan fisik tetap
dapat berbeda jika firmware, lokasi home, parameter fisika, video, atau hasil
deteksi berbeda.
Lakukan uji bench dengan propeller dilepas/diisolasi sebelum uji air.

## 5. Hasil dan troubleshooting

- Hasil replay, video, dan log disimpan di `output/` (diabaikan Git).
- Sebelum `live --enable-actuators` pada NUC, jalankan benchmark dry-run di atas
  memakai video dan model yang sama. Pastikan misi tidak masuk `SAFE_STOP` karena
  keterlambatan loop; bandingkan kolom `state`, `reason`, `inference_ms`,
  `loop_ms`, dan `frame_age_ms` pada `output/logs/run_*.csv`. Loop kontrol
  kamera live berjalan pada 15 Hz secara default. Replay SITL memakai FPS video
  sumber (sekitar 29.97 Hz untuk `lintasan.mp4`). Watchdog replay mengukur waktu
  pemrosesan setiap frame tanpa menghitung jeda pacing atau startup; tiga frame
  berturut-turut yang melebihi 1,5 periode kontrol memicu `SAFE_STOP`. Jika
  PC tertinggal, frame tidak dibuang dan replay berjalan lebih lambat dari
  waktu nyata. Timeout umur frame dan heartbeat tetap aktif.
- Setelah benchmark video, uji kamera NUC tanpa aktuator:
  `.\usv.cmd run --camera 0 --dry-run --no-display`. Ini menguji jalur live
  kamera/model, tetapi bukan pengganti bench test dan uji air bertahap.
- Padanan Linux untuk uji kamera NUC:
  `bash scripts/usv.sh run --camera 0 --dry-run --no-display`.
- Jika perintah `usv` tidak dikenal, jalankan `.\usv.cmd ...` di Windows atau
  `bash scripts/usv.sh ...` di Linux dari root proyek.
- Untuk memeriksa opsi sebuah tool, tambahkan `--help`, misalnya:
  `.\usv.cmd replay --help` di Windows atau
  `bash scripts/usv.sh replay --help` di Linux.
- Jika launcher tidak menemukan Python, aktifkan virtual environment terlebih
  dahulu atau pastikan `python` tersedia di `PATH`.
- Dokumentasi operasional lebih lengkap tersedia di
  [`docs/PANDUAN.md`](docs/PANDUAN.md).
