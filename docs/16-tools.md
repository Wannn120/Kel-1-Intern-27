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
Deteksi dan urutan target video menentukan target jalur. Heading MAVLink
dibuang dari input FSM dan recovery, sama seperti pada kamera live; waypoint
kiri visual dan batas waktu membatasi pencarian. Begitu `be` terlihat, kemudi
langsung mengikuti pusat `be`, lalu FSM berpindah ke pendekatan finish setelah
konfirmasi deteksi.
Fase pass buoy hitam baru dianggap selesai setelah deteksi aktual (bukan
tracker prediction atau dropout) berada di kiri garis keluar selama beberapa
frame berturut-turut. Hal ini mencegah dropout singkat memicu belokan busur
terlalu awal.
Jika batas waktu busur tercapai tanpa `be`, sistem masuk SEARCH dan melaju
lurus dengan throttle rendah selama pencarian terbatas, bukan terus berputar.
PWM dasar throttle ditentukan per tahap, lalu estimasi jarak bounding box
menurunkan kecepatan saat objek dekat; gain steering juga meningkat pada jarak
dekat. Adaptasi dibatasi dan tidak pernah memerintah PWM di bawah netral.
Permintaan reverse dari recovery menjadi SAFE_STOP.
SAFE_STOP mengakhiri replay segera agar frame sisa tidak terlihat seperti misi masih aktif.
Jejak posisi pada peta Mission Planner tetap bukan representasi koordinat
jalur pada video.

Sebelum ARM, runner membaca profil ArduRover `motorboat`: `FRAME_CLASS`,
pemetaan RC, fungsi dan kalibrasi servo/RC, serta parameter tide/wind/wave.
Profil ini memakai `SERVO1_FUNCTION=26` untuk steering dan
`SERVO3_FUNCTION=70` untuk throttle. Pasangan `73/74` adalah profil
`motorboat-skid` dua-thruster yang berbeda dan ditolak di konfigurasi ini;
pemeriksaan ini read-only. Replay juga mensyaratkan ArduRover `MANUAL`
(`custom_mode=0`); kecepatan awal ditampilkan sebagai diagnostik dan tidak
membatasi start replay. Tidak ada heading kompas referensi yang diperlukan;
arahkan kapal manual ke arena. Samakan home
dan reset/load parameter defaults model bila ingin membandingkan lintasan peta.
Jika SITL lokal sudah ARM saat
preflight, replay melanjutkan tanpa mengirim perintah ARM baru; akhir replay
tetap meminta DISARM otomatis.

Replay offline default mengambil indeks frame pada laju kontrol (15 Hz);
`--all-frames` memproses seluruh frame untuk analisis. Keduanya tidak mengirim
aktuator. Replay SITL beraktuator memproses setiap frame sumber, menyamakan laju
loop kontrol dengan FPS video, dan mengirim pembaruan RC setidaknya pada FPS
tersebut (atau `command_rate_hz` bila nilainya lebih tinggi). Ini mencegah
sampling 15 Hz melewatkan kira-kira setiap frame kedua pada video 29.97 FPS.
Clock video menjadi satu-satunya scheduler laju frame pada replay SITL; loop
kontrol tidak menambahkan jeda kedua untuk periode yang sama.
Pada SITL, FSM dan recovery memakai waktu media video, `dt` kontrol tetap, dan
tidak memakai heading live sebagai masukan kendali; overrun, heartbeat, baterai,
serta umur frame tetap dipantau dengan waktu nyata untuk keselamatan. Replay
offline menjalankan simulasi secepat mungkin tanpa aktuator. SITL mengikuti
clock media saat mampu; bila pemrosesan tertinggal, semua frame tetap diproses
dan replay berjalan lebih lambat dari waktu nyata. Watchdog mengukur waktu
pemrosesan sejak frame diterima, bukan jeda pacing antar-frame; tiga frame
berturut-turut yang memerlukan lebih dari 1,5 periode kontrol memicu
`SAFE_STOP`. Timeout frame dan watchdog heartbeat tetap aktif.
Dengan video, model/backend, konfigurasi, dan hasil deteksi yang sama, kontrol
memakai setiap frame dan langkah waktu media tetap; perbedaan kecepatan inferensi
perangkat tidak mengubah indeks frame yang diproses selama runtime mampu
mempertahankan laju tersebut.
Lintasan fisik di peta tetap bergantung pada kondisi awal, kalibrasi servo/ESC,
firmware, dan fisika SITL, sehingga tidak dijanjikan identik.
`--all-frames` hanya mengatur replay offline; SITL beraktuator selalu memakai
semua frame sumber. Jika perangkat beraktuator melewatkan budget kontrol selama
tiga siklus berturut-turut, sistem masuk `SAFE_STOP`. State dan alasan
visual serta urutan perintah menjadi konsisten selama video, model, backend,
dan hasil deteksi sama. Jejak fisik/peta tetap tidak bisa dijamin identik antar
perangkat: lokasi home, firmware SITL, versi runtime/model, dan respons fisika
simulator juga harus disamakan. Default OpenVINO-only menghindari biaya HSV di
setiap frame. Pada
replay SITL, EOF, `SAFE_STOP`, atau akhir proses mengirim neutral lalu meminta
DISARM dan menunggu konfirmasi; bila konfirmasi gagal, periksa status Mission
Planner secara manual. Saat box `be`
box besar menandai pendekatan dekat tetapi kapal terus bergerak; setelah `be`
hilang dari deteksi fresh selama ambang miss, aktuator menjadi netral.

### Catatan aktivitas: frame replay SITL

Investigasi menemukan video `lintasan.mp4` berjalan sekitar 29.97 FPS, sedangkan
runner SITL sebelumnya mengambil sampel dan mengirim perintah pada 15 Hz.
Akibatnya, sekitar separuh frame sumber tidak sempat memperbarui keputusan dan
perintah. Replay SITL kini memakai FPS metadata video (dengan fallback ke FPS
konfigurasi bila metadata tidak valid) untuk sampling frame, periode kontrol,
`dt` kontrol, dan cadence pengiriman RC. Kamera live tetap memakai cadence
konfigurasi dan perilaku latest-frame; replay offline tetap 15 Hz secara default
dengan `--all-frames` untuk analisis khusus.

Validasi perubahan: 160 tes lulus. Replay offline `--all-frames` memproses
1.088/1.088 frame pada video 29.97 FPS, melewati ketiga gate, dan mencapai
`DONE`; throughput pemrosesan 25.58 FPS dengan rata-rata inferensi 26.45 ms.
Karena throughput offline ini di bawah FPS sumber, hasilnya tidak membuktikan
runner aktuator dapat mengikuti cadence real-time. Run SITL beraktuator setelah
perubahan ini belum dijalankan; uji tersebut tetap memerlukan operator dan
lingkungan SITL lokal.

---


← [Safety dan recovery — `src/usv/control_boat/safety.py`](15-safety-dan-recovery-src-usv-safety-py.md) · [Scripts dan layanan](17-scripts-dan-layanan.md) →
