# 23. Overlay HUD dan video uji beranotasi — `src/usv/visualization/overlay.py`

> Bagian 23 dari 23 · [Daftar isi](README.md)

`overlay.py` adalah satu-satunya modul penggambar HUD. Modul ini **hanya
menggambar** dan tidak pernah mengubah keputusan misi, perintah aktuator, atau
data telemetry. Karena bebas dari akses kamera/MAVLink/konfigurasi, modul yang
sama dipakai oleh:

- `main.py` — kamera live, video, dan feed yang dilihat di Mission Planner;
- `usv.tools.replay_sim` — video uji offline yang disimpan beranotasi.

Tampilan mengikuti referensi `Referensi/magang-image-processing` (garis tengah,
garis bantu error, FPS di pojok kiri atas, teks aksi/kecepatan), lalu ditambah
informasi yang dibutuhkan untuk menguji jarak dan arah kemudi.

## 23.1 `FpsCounter`

Estimator FPS berbasis jendela geser (`window_s`, default 1 detik) memakai
timestamp `time.monotonic()`.

- `update(now)` menambah sampel, membuang sampel lebih lama dari jendela, dan
  mengembalikan `(n-1) / (t_akhir - t_awal)` atau `None` bila sampel < 2.
- Nilainya adalah FPS **nyata** (capture/pemrosesan), bukan FPS nominal file.

## 23.2 `draw_overlay(...)`

`draw_overlay(frame, detections=(), decision=None, command=None, *, ...)`
menggambar langsung ke `frame` (in-place) dan mengembalikan `frame`.

Argumen opsional:

| Argumen | Arti |
| --- | --- |
| `fps` | FPS nyata untuk baris pertama HUD. |
| `speed_mps`, `heading_deg`, `battery_pct` | Telemetry; `None` ditampilkan `--`. |
| `inference_ms`, `loop_ms` | Waktu inferensi dan loop per frame. |
| `zone` | Zona horizontal target (1–4) dari `zones.classify_x`. |
| `gates` | Jumlah gate yang sudah dilewati. |
| `sync_offset_ms` | Selisih timestamp snapshot telemetry terhadap frame. |
| `center_x` | Posisi garis tengah (default `lebar/2`). |
| `zone_left_x`, `zone_center_x`, `zone_right_x` | Batas zona error kiri/tengah/kanan. |
| `distances` | List jarak estimasi sejajar `detections`; entri boleh `None`. |
| `reason` | Alasan keputusan FSM, dicetak di kiri bawah. |
| `show_zones`, `show_horizon` | Nyalakan/matikan garis bantu. |

Yang digambar:

1. **Garis horizon** tipis di tengah tinggi frame (mirip referensi).
2. **Garis zona** abu-abu di `zone_left_x` dan `zone_right_x`, plus garis
   tengah zona (`zone_center_x`).
3. **Garis tengah putus-putus** sian di `center_x` — acuan kemudi.
4. **Box deteksi** per objek: warna per label, label + confidence, penanda `~`
   bila hasil prediksi tracker (`tracked=True`), dan jarak meter bila tersedia.
   Titik tengah objek juga ditandai.
5. **Garis target oranye** di `decision.target_x` dan **panah error** dari garis
   tengah ke target, dengan teks `err=±Npx`.
6. **Panel HUD** kiri atas:
   - `FPS`
   - `STATE <state> gates <n>`
   - `target <label> x=<px> err=<±px> zone <z>`
   - `steer <pwm> throttle <pwm>`
   - `RC IN ch1=<pwm> ch3=<pwm>` saat telemetry RC tersedia
   - `SERVO OUT` dengan nilai output aktual yang tersedia
   - `speed <m/s> hdg <deg>`
   - `batt <pct> inf <ms> loop <ms>`
   - `sync <±ms> objects <n>` (atau `objects <n>` tanpa telemetry)
7. **Alasan FSM** di kiri bawah (dipotong sesuai lebar frame).

Pada frame sempit (mis. klip uji 320×240) seluruh HUD diperkecil otomatis agar
teks tidak keluar dari tepi kanan.

Warna label konsisten dengan misi: `be` biru, `bg` hijau, `br` merah, `bk`
abu terang, `sy` kuning.

## 23.3 Integrasi di `main.py`

- HUD digambar pada blok yang sama dengan penyimpanan video, jadi aktif bila
  jendela ditampilkan (`--no-display` tidak dipakai) **atau** video disimpan.
- `--save-video` memaksa `safety.save_video: true` untuk satu run dan menulis
  `output/logs/run_*.mp4` berisi frame beranotasi, dikodekan MPEG-4 Part 2.
- FPS HUD memakai `FpsCounter`; FPS penulis video memakai FPS stream
  (`VideoFileFrames.fps`) atau `camera.fps` untuk kamera.
- `distances` dihitung dengan `distance.detection_distances` hanya untuk
  tampilan. Keputusan misi tetap memakai jarak metrik hanya bila
  `mission.use_metric_distance: true`.
- Overlay tidak menambah kolom CSV dan tidak memengaruhi safety.

## 23.4 Integrasi di `usv.tools.replay_sim`

- `--display` menampilkan preview replay beranotasi secara langsung (tekan `q`
  untuk berhenti); opsi ini dapat dipakai bersamaan dengan `--save-video`.
- `--save-video` menulis `<output>/annotated.mp4` dengan codec MPEG-4 Part 2
  (`mp4v`). Satu baris/kolom tepi direplikasi bila dimensi frame ganjil karena
  codec memerlukan ukuran genap.
- `--video-output PATH` memilih path video beranotasi (menyiratkan
  `--save-video`).
- `summary.json` menambah field `annotated_video` (atau `null`).
- HUD replay menampilkan FPS pemrosesan, state, target, error, zona, PWM, dan
  jarak; speed/heading/battery `--` karena replay tidak punya telemetry.

## 23.5 Contoh pemakaian

```powershell
# Video uji -> video beranotasi (tanpa jendela, tanpa hardware)
.\usv.cmd replay --video video\lintasan.mp4 --backend hsv `
    --output output\replay --save-video

# Preview HUD langsung sambil menyimpan MP4, CSV, dan ringkasan.
# Tekan q untuk berhenti lebih awal; output/ tidak dilacak Git.
.\usv.cmd replay --video video\lintasan.mp4 --backend openvino_hsv `
    --output output\replay-openvino-live --display --save-video

# Webcam sebagai pengganti video: uji deteksi/jarak/arah, tanpa aktuator
.\usv.cmd run --camera 0 --backend hsv

# Simpan feed webcam beranotasi tanpa menampilkan jendela
.\usv.cmd run --camera 0 --backend hsv --no-display --save-video

# Video lewat jalur main.py (HUD sama seperti kamera live)
.\usv.cmd run --video video\lintasan.mp4 --backend hsv --save-video

# Di kapal: runner realMission memakai kamera + flight controller.
# Mapping dibaca otomatis; preflight dan prompt operator tetap diwajibkan.
.\usv.cmd live --enable-actuators

# Uji replay dan RC override SITL lokal saja; bukan untuk Pixhawk fisik.
.\usv.cmd sitl --enable-actuators
```

Runner kamera live dan replay SITL meminta konfirmasi operator sebelum ARM, lalu
menunggu ACK dan heartbeat autopilot. `realMission` otomatis mendeteksi mapping
RC dan output servo ArduPilot serta kalibrasi PWM secara read-only; konfigurasi
yang tidak terbaca atau tidak didukung ditolak sebelum RC override. Beberapa
output servo dengan fungsi steering/throttle yang sama didukung. Pemeriksaan ini
tidak bisa membuktikan kabel atau arah dorong fisik. Replay video hanya menerima endpoint lokal
`tcp:127.0.0.1:5762`, profil ArduRover `motorboat` (`SERVO1_FUNCTION=26`
steering, `SERVO3_FUNCTION=70` throttle), mode MANUAL dan kecepatan awal
maksimal tidak dibatasi (kecepatan hanya diagnostik). Heading kompas tidak
diperiksa atau digunakan untuk navigasi; arahkan kapal manual ke arena. Samakan home/parameter fisika untuk
membandingkan lintasan peta.
SITL yang sudah ARM saat preflight dilanjutkan tanpa perintah ARM baru; akhir
replay tetap meminta DISARM. replay memakai sampling
dan `dt` kontrol tetap serta tidak memakai heading telemetri untuk navigasi.
Heading telemetri hanya tersedia sebagai informasi HUD/log. Replay
bersifat open-loop terhadap pose video dan tidak menguji respons visual kapal
secara closed-loop; jangan arahkan mode ini ke Pixhawk fisik. Saat replay SITL
berakhir, termasuk EOF atau `SAFE_STOP`, runner meminta DISARM dan melaporkan
bila autopilot tidak mengonfirmasinya.

## 23.6 Batasan

- Jarak pada box adalah estimasi monokular (tinggi bounding box + FOV/focal);
  nilainya untuk debugging dan bisa berbeda dari jarak sebenarnya.
- HUD menambah beban gambar kecil; pada perangkat lambat, ukur FPS nyata di
  pojok kiri atas sebelum menilai performa.
- Overlay bersifat kosmetik: menghapus/mematikannya tidak mengubah keselamatan
  maupun keputusan misi.

---

← [Penyimpangan sadar dari rencana dan batasan](22-penyimpangan-sadar-dari-rencana-dan-batasan.md)
