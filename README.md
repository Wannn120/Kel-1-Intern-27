# USV Mission Control

Implementasi sistem kapal Ackermann berdasarkan rancangan pada `docs/PerencanaanProjek.md`. Perception default memakai model YOLO26n OpenVINO; tersedia juga backend HSV klasik dengan rentang terpisah di `config/hsv_ranges.yaml`. FSM mengatur tiga gate (pasangan terdekat), buoy hitam dengan heading hold, busur kiri, pencarian finish terbatas (`SEARCH`), foto SquareYellow, dan kontak buoy finish; pengendali PD menghasilkan steering dan throttle adaptif. Kalman tracker multi-objek per kelas, telemetry/preflight, recovery berjenjang, geofence, watchdog frame, reconnect kamera, reconnect MAVLink terbatas, obstacle avoidance terbatas, deteksi macet dengan reverse opsional, grace GPS vision-only + dead reckoning, penolakan frame silau, verifikasi gate dengan GPS, estimasi jarak monokular opsional, sinkronisasi frame-telemetry, logging performa + transition log, recorder, replay tanpa aktuator, dan HUD beranotasi (garis tengah, garis error kiri/kanan, target + error piksel, box + jarak, FPS, state, PWM, kecepatan) untuk kamera live maupun video uji tersedia. MAVLink RC override hanya digunakan setelah diaktifkan secara eksplisit.

## Keselamatan dan status

Mode default adalah dry-run; program tidak pernah ARM atau mengubah mode autopilot secara otomatis. Pemeriksaan `--check-connection` hanya membaca heartbeat, autopilot ID, channel input, dan output servo. Aktuator terkunci sampai RC mapping dan PWM aktual diverifikasi lalu `mavlink.mapping_confirmed: true` diatur eksplisit. Setelah itu, `--enable-actuators` tetap meminta preflight kamera/MAVLink/GPS/baterai, operator start, dan manual ARM. Output dikirim 10 Hz; jika perintah basi lebih dari 0,5 detik, ia kembali netral. Jika heartbeat hilang saat misi, perintah dihentikan, reconnect MAVLink dicoba terbatas, lalu sistem masuk SAFE_STOP bila gagal. Deteksi stall menghentikan misi; pulsa reverse hanya dikirim bila `control.reverse_enabled` diaktifkan setelah ESC/thruster dua arah terbukti. Operator harus memegang RC. Nilai PWM/geofence default hanyalah titik awal; kalibrasikan kanal dan aktuator di bench.

## Setup

Python 3.10+ disarankan. Dari folder `Intern-BUV`:

```powershell
py -3.10 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
$env:PYTHONPATH = "src"
```

Linux: buat/aktifkan venv dengan `python3 -m venv .venv` dan `source .venv/bin/activate`, install requirements, lalu `export PYTHONPATH=src`. Model harus berupa pasangan `.xml` dan `.bin` dalam folder `best_int8_openvino_model`; jangan load arsip ZIP langsung.

## Menjalankan

```powershell
python -m pytest -q
python -m usv.main --dry-run
python -m usv.main --video .\video\lintasan.mp4 --dry-run
python -m usv.main --video .\video\lintasan.mp4 --backend hsv --save-video
python -m usv.main --camera 0 --backend hsv
python tools\replay_sim.py --video .\video\lintasan.mp4 --output .\output\replay
python tools\replay_sim.py --video .\video\lintasan.mp4 --backend hsv --output .\output\replay --save-video
python tools\replay_sim.py --video .\video\lintasan.mp4 --backend hsv --display
python tools\pid_tuner.py --logs .\output\replay\replay.csv .\output\logs\run_a.csv .\output\logs\run_b.csv
python tools\hsv_calibrator.py --video .\video\lintasan.mp4 --label br
python tools\record_video.py --camera -1 --output .\data\kolam.mp4 --seconds 60
python -m usv.main --check-connection
python -m usv.main --check-connection --connection tcp:127.0.0.1:5762
python -m usv.main --sitl --check-connection
```

Di Linux, `scripts/run_mission.sh` sudah mengatur `PYTHONPATH`; di PowerShell gunakan `scripts\run_mission.ps1`. Contoh unit systemd ada di `scripts/usv.service` (default dry-run, tanpa ARM otomatis). `--dry-run` berjalan headless (setara `--no-display`), mencetak perintah, dan tidak boleh digabung dengan `--enable-actuators`.

`--check-connection` memindai serial COM/tty, endpoint TCP SITL lokal (`tcp:127.0.0.1:5762`/`5763`), lalu endpoint UDP sampai heartbeat ditemukan. Karena itu, saat Mission Planner menjalankan SITL ArduRover, `--check-connection` biasa sudah bisa menemukannya tanpa `--sitl`. Ia tidak membuka kamera dan tidak mengirim RC override. Untuk setup SITL pada referensi `Referensi/connect_sitl`, `--sitl` memakai `tcp:127.0.0.1:5762`; bila SITL ada di device lain, gunakan `--sitl --connection tcp:IP_DEVICE:5762`. Profil memverifikasi heartbeat ArduPilot Rover/Boat dan hanya mengubah mapping di memori proses. Itu tidak menyimpan parameter atau mengizinkan penggunaan profil ke Pixhawk fisik. Panduan konfigurasi, state, recovery, dan batas implementasi ada di [docs/PANDUAN.md](docs/PANDUAN.md).

Backend HSV adalah titik awal yang belum dikalibrasi untuk kolam Anda. Gunakan kalibrator dengan video di beberapa kondisi cahaya, salin nilai rentang ke `config/hsv_ranges.yaml`, lalu validasi lewat replay. Ambang watchdog/recovery berada di `config/failsafe.yaml`; loader menggabungkan kedua overlay itu dengan `config/default.yaml` secara otomatis. Replay menulis CSV per-frame, `transitions.csv`, dan `summary.json` berisi jumlah deteksi, state, gate, transisi, waktu inferensi, serta FPS pemrosesan; ia tidak menghubungkan MAVLink atau menggerakkan aktuator.

Estimasi jarak monokular (`distance.py`) memakai tinggi bounding box, `mission.buoy_real_height_m`, dan `camera.horizontal_fov_deg`/`camera.focal_length_px`. Aktifkan `mission.use_metric_distance` hanya setelah kalibrasi. Setiap frame live dipasangkan dengan snapshot telemetry terdekat dalam `mavlink.telemetry_sync_tolerance_s`, dan offsetnya dicatat di CSV. Reverse untuk stall hanya aktif bila `control.reverse_enabled: true` setelah ESC dua arah dan arah dorong diverifikasi.

`pid_tuner.py` membandingkan log run/replay berdasarkan penyelesaian misi, aktivasi SAFE_STOP, waktu finish teramati, error tracking, saturasi steering, throttle, dan recovery. Ini alat analisis komparatif, bukan auto-tuner; hanya bandingkan run dengan kondisi lintasan yang setara dan jangan mengejar waktu dengan mengorbankan keselamatan.

Hanya setelah pemeriksaan dan uji SITL/bench:

```powershell
python -m usv.main --enable-actuators --sitl
```

Contoh tersebut hanya untuk SITL ArduRover lokal yang sudah dijalankan di Mission Planner. Untuk Pixhawk fisik, jangan pakai `--sitl`; aktifkan output hanya setelah channel dan PWM aktual diverifikasi.

Dokumentasi setup, alur setiap modul, port, tuning kecepatan, pengujian Mission Planner, keterbatasan, dan troubleshooting: [docs/PANDUAN.md](docs/PANDUAN.md). Dokumentasi lengkap seluruh kode dipecah per bagian menjadi file bernomor `docs/01-*.md` … `docs/23-*.md` dengan daftar isi di [docs/README.md](docs/README.md) (setiap modul, kelas, fungsi, konfigurasi, alur data, dan pemetaan ke perencanaan). HUD dan video uji beranotasi dijelaskan di [docs/23-overlay-hud-dan-video-uji.md](docs/23-overlay-hud-dan-video-uji.md).

## Branching dan kolaborasi tim

Repo ini menggunakan strategi branching per fitur sehingga tugas mudah dibagi dan dipelihara.
Untuk pembagian kerja khusus tiga anggota (Orang 1–3), daftar kepemilikan file,
branch tim, perintah test, dan langkah Pull Request ada di
[rancangantugas.md](rancangantugas.md). Jika mengikuti pembagian tersebut,
gunakan branch `team/orang-*` yang ditentukan di dokumen itu; tabel branch fitur
di bawah adalah referensi pembagian per modul dan bukan branch yang harus
digunakan bersamaan oleh anggota yang sama.

### Struktur branch

| Branch | Tanggung jawab |
|---|---|
| `main` | Kode terintegrasi, siap digabung. Hanya menerima hasil merge dari branch fitur. |
| `feature/perception` | `src/usv/perception.py`, `src/usv/color_perception.py` |
| `feature/tracking` | `src/usv/tracking.py`, `src/usv/zones.py` |
| `feature/mission` | `src/usv/mission.py` |
| `feature/control` | `src/usv/control.py` |
| `feature/safety` | `src/usv/safety.py` |
| `feature/overlay` | `src/usv/overlay.py` (HUD, FPS, overlay video uji) |
| `feature/config` | `src/usv/config.py`, `config/*.yaml` |
| `feature/tools` | `tools/replay_sim.py`, `tools/pid_tuner.py` |
| `feature/docs` | `docs/*.md` (dokumentasi per modul) |

Semua branch fitur dibuat dari `main` dan otomatis menyimpan semua file dasar dari main. **Itu tidak berarti semua file harus diedit.** Setiap anggota tim hanya mengedit dan commit file-file yang menjadi tanggung jawab branchnya.

### Alur kerja anggota tim (CMD)

```cmd
:: Clone repo (sekali saja)
cd /d D:\Project
git clone https://github.com/Wannn120/Kel-1-Intern-27.git Intern-BUV
cd Intern-BUV

:: Set nama dan email (satu kali)
git config --global user.name "Nama Kamu"
git config --global user.email "email@kamu.com"

:: Pindah ke branch tanggung jawab
git checkout feature/control
git pull origin feature/control

:: Edit hanya file milik kamu (jangan sentuh file orang lain)
notepad src\usv\control.py

:: Commit hanya file yang diubah
git add src\usv\control.py
git commit -m "control: perbaiki PD steering gate"
git push origin feature/control
```

### Gabung fitur ke main (setelah selesai)

```cmd
git checkout main
git pull origin main
git merge feature/control
git push origin main
```

Atau buat **Pull Request** di GitHub: pilih branch fitur → tujuan `main` → review → merge.

Jangan `git push --force` ke `main` kecuali kamu yakin. `main` adalah branch default dan terlindungi; semua perubahan harus melalui branch fitur + PR/merge.