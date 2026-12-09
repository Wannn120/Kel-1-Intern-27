# 16. Tools

> Bagian 16 dari 23 · [Daftar isi](README.md)

Semua CLI sekarang berada di `src/usv/tools/`. Gunakan pintasan `.\usv.cmd`
di PowerShell atau `scripts/usv.sh` di Linux, diikuti nama tool:
`record`, `hsv`, `replay`, `tune`, `live`, `check`, `dummy`, atau `sitl`.
Alias `run` menjalankan `usv.main`; `test` menjalankan pytest. Argumen setelah
alias diteruskan ke tool. Perintah yang memproses video atau log menampilkan
tahap kerja/progres ke terminal; diagnostik koneksi melaporkan hasil tiap
perangkat secara langsung.

### `usv.tools.record_video`
Merekam kamera ke MP4 MPEG-4 Part 2 (`--camera -1` scan 0..9, `--seconds 0` =
sampai `q`). Default frame 511x511; MP4 menambah satu baris/kolom tepi bila
perlu agar dimensi codec genap.
Status terminal menunjukkan pencarian kamera, setup encoder, durasi/frame
rekaman, dan lokasi file akhir. Hanya mengakses kamera; tidak ada aktuator.

### `usv.tools.hsv_calibrator`
Trackbar HSV untuk video/kamera per label; tekan `p` mencetak rentang kandidat
YAML, `q` keluar. Status terminal menunjukkan label aktif, frame yang diproses,
dan proporsi mask yang lolos threshold.

### `usv.tools.replay_sim`
Memutar video melalui persepsi + tracker + FSM + kontrol **tanpa hardware**.
Menulis `replay.csv` per frame, `transitions.csv`, dan `summary.json`
(frames, FPS, mean inference, gate, suspicious gate, foto, state final,
distribusi state, deteksi per kelas, transisi). Tidak menghubungkan MAVLink.
Terminal menunjukkan setup sumber/model, progres frame, state FSM dan jumlah
gate, lalu lokasi laporan saat selesai.

Opsi tampilan/uji:

- `--display` : tampilkan replay beranotasi (HUD sama dengan kamera live; `q`
  keluar).
- `--save-video` : tulis `<output>/annotated.mp4` berisi HUD (garis
  tengah, garis error kiri/kanan, target + error, box + jarak, FPS, state, PWM).
- `--video-output PATH` : path video beranotasi eksplisit (menyiratkan
  `--save-video`).
- `summary.json` menambah field `annotated_video`.

Detail HUD: [bagian 23](23-overlay-hud-dan-video-uji.md).

### `usv.tools.pid_tuner`
Menganalisis satu/lebih CSV log secara komparatif: penyelesaian misi, SAFE_STOP,
waktu finish, error tracking, saturasi steering, throttle, recovery. Progres
nama log yang sedang dianalisis ditulis ke stderr; JSON di stdout tetap valid.
Bukan auto-tuner.

### `usv.tools.realMission`
Menjalankan kamera live dan backend persepsi, misi, serta koneksi flight
controller. Flag `--enable-actuators` wajib diberikan secara eksplisit; mapping
PWM yang terverifikasi, preflight, dan konfirmasi operator tetap diwajibkan.

### `usv.tools.connectionTest`
Memeriksa kamera, model/backend, heartbeat MAVLink, RC input, dan servo output
dalam mode read-only. Tidak mengirim perintah aktuator.

### `usv.tools.runTestvideoDummy`
Replay `video/lintasan.mp4` dengan preview live serta menyimpan video anotasi
dan laporan hasil. Default menggunakan OpenVINO saja; pilih `--backend
openvino_hsv` bila perlu refinement HSV. Frame input/output dinormalisasi ke
511x511 dengan letterbox agar aspect ratio kamera tidak berubah; rasio deteksi
finish/gate dihitung terhadap area gambar aktif, bukan bar letterbox. Runner ini
hanya memproses video; tidak membuka MAVLink atau mengirim
kendali.

### `usv.tools.runTestvideoDummyMP`
Memproses rekaman sambil mengirim RC override hanya ke ArduRover SITL lokal
`tcp:127.0.0.1:5762`. Jalankan Mission Planner SITL lebih dulu; `--enable-actuators`
dan konfirmasi operator wajib. Ini open-loop playback ke SITL, bukan closed-loop
test kapal fisik. Preview dan MP4 tersimpan bersama CSV di `output/logs/`;
HUD/CSV mencatat RC input dan output servo yang dilaporkan autopilot agar bisa
dibandingkan dengan steering/throttle yang diminta. Tidak menerima endpoint
remote atau Pixhawk fisik.

Replay adalah open-loop: pose dan heading SITL bukan hasil dari frame video.
Deteksi dan urutan target video menentukan target jalur. Video tetap berjalan
saat busur; target kiri membatasi belokan awal hingga `mission.arc_search_heading_deg`.
Begitu `be` terlihat, kemudi langsung mengikuti pusat `be`, lalu FSM berpindah
ke pendekatan finish setelah konfirmasi deteksi.
Fase pass buoy hitam baru dianggap selesai setelah deteksi aktual (bukan
tracker prediction atau dropout) berada di kiri garis keluar selama beberapa
frame berturut-turut. Hal ini mencegah dropout singkat memicu belokan busur
terlalu awal.
Jika heading busur mencapai batas tanpa `be`, sistem masuk SEARCH dan menahan
haluan terakhir sambil video terus diproses; tanpa telemetry heading, sistem
melaju lurus selama pencarian terbatas, bukan terus berputar.
PWM dasar throttle ditentukan per tahap, lalu estimasi jarak bounding box
menurunkan kecepatan saat objek dekat; gain steering juga meningkat pada jarak
dekat. Adaptasi dibatasi dan tidak pernah memerintah PWM di bawah netral.
Permintaan reverse dari recovery menjadi SAFE_STOP.
SAFE_STOP mengakhiri replay segera agar frame sisa tidak terlihat seperti misi masih aktif.
Jejak posisi pada peta Mission Planner tetap bukan representasi koordinat
jalur pada video.

Sebelum replay, runner membaca `SERVO1_FUNCTION` dan `SERVO3_FUNCTION`.
Pasangan yang didukung ialah `26/70` (kemudi dan throttle terpisah) serta
`73/74` (throttle kiri/kanan diferensial). Mapping campuran atau tidak dikenal
ditolak sebelum RC override dikirim; pemeriksaan ini read-only.

Replay waktu nyata memproses keputusan kontrol pada 10 Hz yang sama untuk
setiap perangkat, mengikuti FPS media dan melewati frame yang tertinggal bila
inferensi lebih lambat dari video. Jika perangkat beraktuator melewatkan budget
kontrol selama tiga siklus berturut-turut, sistem masuk `SAFE_STOP`, bukan
meneruskan kendali dengan tempo yang berbeda. Untuk analisis offline semua
frame, gunakan tool `replay`. Default OpenVINO-only menghindari biaya HSV di
setiap frame. Jika uji misi masuk SAFE_STOP, replay MP tetap menampilkan dan
merekam seluruh berkas video dengan kendali netral setelah stop. Saat box `be`
box besar menandai pendekatan dekat tetapi kapal terus bergerak; setelah `be`
hilang dari deteksi fresh selama ambang miss, aktuator menjadi netral.

---


← [Safety dan recovery — `src/usv/control_boat/safety.py`](15-safety-dan-recovery-src-usv-safety-py.md) · [Scripts dan layanan](17-scripts-dan-layanan.md) →
