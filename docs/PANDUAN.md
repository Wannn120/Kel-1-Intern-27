# Panduan Implementasi dan Operasi

## 1. Tujuan dan batas sistem

Program ini merupakan sistem perangkat lunak kapal Ackermann dengan Intel NUC, satu kamera, Pixhawk, servo, dan thruster. Kamera menjadi sumber deteksi objek; Pixhawk menyediakan MAVLink telemetry, GPS dan heading. GPS dipakai untuk preflight, geofence, dan arahan kembali ke home ketika visual hilang; heading dipakai untuk heading hold. Bounding box tetap acuan utama kedekatan visual. Estimasi jarak monokular opsional (`mission.use_metric_distance`) memakai tinggi box, tinggi buoy nyata, dan focal length/FOV kamera; nilai itu harus dikalibrasi dan bukan pengganti sensor jarak.

Sistem terdiri dari konfigurasi (`config.py` dan `config/default.yaml`), deteksi model (`perception.py`), tracker (`tracking.py`), FSM (`mission.py`), kontrol (`control.py`), safety/recovery (`safety.py`), pemilihan perangkat dan IO (`ports.py`, `hardware.py`), serta wiring/logging (`main.py`). Modul mission, kontrol, tracking dan safety dapat diuji tanpa aktuator.

## 2. Model OpenVINO

Model `best_int8_openvino_model/best.xml` adalah YOLO26n INT8 dan memerlukan pasangan bobot `.bin`. Metadata model menetapkan urutan kelas `be`, `bg`, `bk`, `br`, `sy`, input 1×3×512×512, dan output 1×9×5376. Backend OpenVINO dijalankan melalui API Ultralytics `YOLO.predict` pada CPU; Ultralytics menangani letterbox, decode, confidence, dan NMS. Ambang confidence 0.10 dan IoU 0.70 mengikuti skrip pembanding pengguna. Perception hanya memetakan hasil Ultralytics ke tipe `Detection` internal. Backend HSV tidak memakai kedua ambang model ini.

Confidence 0.10 meningkatkan recall, tetapi dapat menambah false positive. Rencana menghitung tiga gate yang dilewati; tiap gate harus terbentuk dari pasangan buoy hijau `bg` di kiri dan merah `br` di kanan. Program tidak memalsukan jumlah objek tetap (3 `bg`, 3 `br`, 1 `bk`, 1 `sy`, 1 `be`): visibilitas, crop, dan occlusion berubah dari frame ke frame. Periksa preview/log pada video misi dan pastikan tiga transisi gate yang teramati sebelum mengaktifkan aktuator; screenshot contoh saja bukan validasi keselamatan.

Preprocessing inferensi tidak mengubah warna frame tampilan atau rekaman: konversi BGR→RGB hanya dilakukan pada salinan input model. Statistik video sumber dan hasil beranotasi menunjukkan cast hangat sudah ada di sumber; jika citra langsung kamera berbeda, periksa white balance kamera/pengaturan warna pemutar. Overlay hanya menggambar panel, garis, dan label.

Jika ekspor model berubah, cek ulang urutan kelas, dimensi input/output, aktivasi score, dan skala box. Jangan hanya mengandalkan nama file. Berkas XML memerlukan berkas bobot BIN yang cocok. Arsip `.zip` harus diekstrak terlebih dahulu.

Alternatif sesuai rancangan awal adalah backend `hsv`, dipilih dengan `--backend hsv` atau `perception.backend: hsv`. Detektor klasik melakukan Gaussian blur opsional, CLAHE opsional pada V, HSV threshold (termasuk dua rentang merah), opening/closing, contour extraction, circularity/aspect filter untuk buoy, dan approxPolyDP/solidity untuk sy. HSV default hanya nilai awal generik; backend ini tidak boleh dianggap terkalibrasi sebelum dites memakai video kolam.

## 3. Instalasi dan pemeriksaan

Ikuti setup pada README. Jalankan `python -m pytest -q`; tes tidak memerlukan kamera, Pixhawk, maupun inferensi model. Tambahkan `src` ke `PYTHONPATH` sebelum menjalankan `python -m usv.main`. Mulai dari replay video, lalu tinjau preview, state, CSV, dan foto sebelum mengaktifkan aktuator. `--check-connection` hanya memeriksa heartbeat; ia sengaja melewati kamera dan tidak mengirim kontrol. `--dry-run` menjalankan mode tanpa aktuator secara headless.

## 4. Kamera dan fallback index

`camera.index: auto` mencoba index OpenCV 0 sampai 9 dan menerima kamera pertama yang menghasilkan frame. Windows umumnya memberi index untuk kamera USB. Linux biasanya menampilkan `/dev/video*`, yang sering tetap terbaca lewat index OpenCV. Pilih index khusus melalui `--camera 1` atau YAML. `--video path.mp4` menggunakan rekaman sebagai sumber frame.

Resolusi dan FPS diminta kepada driver, tetapi resolusi aktual dapat berbeda. Semua target dikonversi relatif ke lebar frame aktual berdasarkan acuan dokumen 511 px. Framing/crop saat uji harus sama dengan saat tuning.

## 5. MAVLink, port COM/tty, dan Mission Planner

`mavlink.connection: auto` memakai pyserial untuk menemukan seluruh port serial yang tersedia di Windows, Linux, dan macOS, mencoba baud rate YAML satu per satu, menunggu heartbeat dengan timeout singkat, lalu mencoba endpoint TCP SITL lokal (`mavlink.tcp_endpoints`, default `tcp:127.0.0.1:5762` dan `5763`), dan terakhir endpoint UDP. Ini mencakup COMx dan perangkat seperti `/dev/ttyACM*`/`/dev/ttyUSB*` tanpa mengunci satu nama port. Saat Mission Planner menjalankan SITL ArduRover, endpoint TCP 5762 sudah aktif sehingga `--check-connection` biasa dapat menemukannya. Gunakan `--connection COM7`, `--connection /dev/ttyACM0`, atau `--connection udp:127.0.0.1:14550` untuk memilih langsung.

Untuk Mission Planner, hubungkan Pixhawk/SITL ke MP lebih dulu, lalu atur forwarding MAVLink ke host/port UDP yang sama dengan config, contohnya `127.0.0.1:14550`. Port 14550/14551/14552 hanyalah kandidat default; cocokkan dengan konfigurasi forwarding aktual dan firewall. Hindari dua aplikasi mengirim RC override bersamaan.

Saat misi aktif, thread MAVLink membaca telemetry/heartbeat terus-menerus dan mengirim steering/throttle dengan frekuensi `command_rate_hz` (default 10 Hz), terpisah dari laju kamera/inferensi. Main thread hanya memperbarui perintah terbaru. Bila tidak ada pembaruan dalam `command_timeout_s` (default 0,5 s), heartbeat hilang, atau service error, thread mengirim steering center dan throttle stop. Ini lapisan software; failsafe internal Pixhawk tetap harus diuji.

Sebelum loop misi, preflight menunggu kamera memberi frame baru, heartbeat, GPS 3D fix, posisi GPS untuk geofence, dan persentase baterai. `require_gps_fix` serta `require_battery_telemetry` default aktif saat aktuator dinyalakan. `minimum_battery_pct` default 20. Setelah preflight lulus, operator menekan Enter untuk memulai. `--start` melewati prompt saja, bukan ARM otomatis. Untuk SITL tanpa GPS/baterai, ubah flag hanya pada konfigurasi simulasi. Jangan menurunkan persyaratan pada kapal fisik tanpa prosedur alternatif.

`python -m usv.main --check-connection` melakukan scan serial, TCP SITL lokal, dan UDP, lalu melaporkan heartbeat autopilot, autopilot ID, telemetry, nilai channel RC input, dan output servo tanpa kamera dan tanpa RC override. Probe mengabaikan heartbeat ground-station (Mission Planner) dan menargetkan system/component autopilot. Ini mode read-only untuk mengidentifikasi autopilot/mapping sebelum setup; nilai channel input saja tidak membuktikan fungsi output servo. Auto-scan dapat memakan waktu sebanding jumlah serial port × baud rate; gunakan endpoint eksplisit jika port radio lambat. Jika gagal, periksa kabel/driver, baud, konflik COM, izin `dialout` Linux, alamat UDP, firewall, dan heartbeat di MP.

Untuk SITL pada `Referensi/connect_sitl`, jalankan model `motorboat-skid` di Mission Planner lalu pakai `--sitl`. Flag ini default ke `tcp:127.0.0.1:5762`; jika SITL berada di device lain, tentukan `--sitl --connection tcp:IP_DEVICE:5762`. Program memeriksa heartbeat ArduPilot (autopilot ID 3) dan jenis Rover/Boat, serta mengaktifkan mapping standar hanya dalam memori proses. Uji koneksi read-only dengan `python -m usv.main --sitl --check-connection`. Setelah endpoint dan simulator terverifikasi, alur override SITL dapat dicoba dengan `python -m usv.main --sitl --enable-actuators`; ARM tetap manual dan operator tetap harus menekan Enter. Flag tidak menulis YAML atau parameter flight controller dan dilarang untuk Pixhawk fisik.

Referensi SITL menggunakan model `motorboat-skid` dua thruster differential (servo output 1 dan 3). Model itu menguji sambungan/arus MAVLink, bukan dinamika Ackermann satu rudder/servo dan satu thruster pada kapal fisik. SITL Mission Planner pada Windows serta integrasi kamera visual perlu diuji di lingkungan pengguna; video replay tidak pernah boleh dipasangkan dengan output aktuator.

Istilah “motor diputar searah/berlawanan jarum jam” tidak cukup untuk menyimpulkan mode reverse aman. Arah dorong dipengaruhi jenis ESC dua arah, konfigurasi propeller, wiring/fase motor, dan kalibrasi `SERVOx_MIN/TRIM/MAX`. Pada model dua thruster differential, satu motor bisa maju dan satu mundur untuk berputar; kapal Ackermann satu thruster dengan rudder tidak bisa pivot seperti itu—reverse hanya memberi dorongan mundur, sementara rudder tetap membutuhkan laju aliran air. Karena model ESC, channel, dan neutral PWM kapal fisik belum diberikan, kode tidak mengirim reverse pulse.

Aplikasi tidak auto-arm, tidak mengubah flight mode, dan tidak disarm. `mavlink.mapping_confirmed` default `false`; CLI menolak `--enable-actuators` sampai mapping diverifikasi dan flag sengaja diubah, kecuali profil `--sitl` lokal yang dibatasi pada heartbeat ArduPilot Rover/Boat. Channel 1/3 dan rentang PWM di config tetap asumsi awal, bukan rekomendasi universal; sesuaikan dengan autopilot, SERVO function, pemetaan receiver, ESC, serta mode firmware. PWM netral bisa bukan 1500 µs. Verifikasi perintah dan failsafe dengan kapal tertahan sebelum tes air.

Manual takeover tersedia sebagai input RC opsional: isi `mavlink.operator_override_channel` dengan channel switch yang terpisah dari steering/throttle dan set `operator_override_pwm` sesuai posisi aktif. Nilai default channel `null` karena pemetaan transmitter belum diberikan; dalam kondisi itu takeover switch tidak dimonitor software. Saat switch aktif, otonomi masuk SAFE_STOP, service override dihentikan, lalu seluruh channel RC dilepas (nilai 0) agar kontrol kembali sepenuhnya ke pilot. Uji kanal dan threshold ini di SITL/bench sebelum mengandalkannya.

## 6. Alur FSM misi

1. `S1_GATES`: pilih pasangan bg di kiri dan br di kanan yang koheren, lalu arahkan titik tengah pasangan agar kapal melewati celah di antaranya. Pasangan dengan urutan terbalik ditolak; bila hanya satu buoy terlihat, gunakan acuan sementara 236 px untuk bg atau 276 px untuk br pada frame 511 px. Pasangan aktif dilacak terpisah dari gate berikutnya, jadi gate dihitung setelah pasangan aktif mendekat lalu hilang beberapa frame meskipun buoy gate lain masih terlihat. Bila GPS tersedia, counter diverifikasi ulang dengan perpindahan minimum `gate_min_distance_m`; kandidat yang belum bergerak cukup ditahan dan dicatat sebagai suspicious. Setelah tiga gate, masuk stage berikutnya.
2. `S2_APPROACH_BK`: `black_buoy_target_x` (default 230 px pada lebar acuan 511 px) adalah posisi yang diinginkan untuk buoy di gambar, bukan target kemudi. Target jalur digeser ke kanan dari posisi buoy agar kapal melewatinya dari sisi kanan. Tinggi box atau estimasi jarak metrik (hanya bila `use_metric_distance` aktif) memicu pendekatan dekat dan mengunci heading terakhir; deteksi dekat harus terkonfirmasi pada beberapa frame.
3. `S2_PASS_BK`: saat bk masih terdeteksi, kapal maju dengan heading hold bila heading telemetry tersedia. Setelah bk hilang/keluar kiri selama beberapa frame, sistem mulai mengikuti waypoint visual kiri walaupun durasi/jarak minimum manuver masih menunggu. `black_pass_distance_m` bila aktif dan posisi tersedia dapat memenuhi syarat jarak. Deteksi sy tetap dipantau; burst foto memilih frame paling tajam setelah box sy penuh, cukup besar, dan sekurangnya satu frame mencapai ambang ketajaman.
4. `S2_ARC_TO_BE`: ikuti waypoint kiri untuk mencari be; saat be terdeteksi, target beralih ke pusat box be dan perlu dikonfirmasi beberapa frame. Jika perubahan heading melewati `arc_search_heading_deg` tanpa be, FSM masuk `SEARCH`; timeout `search_timeout_s` memicu SAFE_STOP. Deteksi sy dipantau paralel.
5. `SEARCH`: lanjut mengikuti waypoint kiri sampai be terlihat; setelah terlihat, arahkan target ke be. Konfirmasi be memindahkan state ke `S3_APPROACH_BE`. Ini bukan sweep kiri-kanan.
6. `S3_APPROACH_BE`: pusatkan be dan turunkan kecepatan saat box membesar. Kontak dipicu oleh luas box, tepi bawah box yang mencapai batas bawah frame, atau estimasi jarak metrik di bawah `finish_contact_distance_m` bila diaktifkan. Bila foto sy belum diambil pada stage obstacle/busur, sistem tetap mencoba burst foto dengan margin bingkai, aspek, dan luas minimum; frame paling tajam dipilih dan harus melewati `square_min_sharpness`.
7. `S3_CONTACT_STOP`: dorong selama `finish_push_s`, lalu masuk `DONE` dan kirim throttle stop.
8. `SAFE_STOP`: dipakai saat timeout misi, kegagalan kamera, heartbeat hilang, atau operator menekan q/Esc. Output stop memakai nilai YAML.

Gate crossing dari hilangnya deteksi dapat salah hitung bila tertutup percikan atau terhalang. Uji transisi dengan video replay dan kalibrasikan threshold sebelum misi penuh. Kontak finish diperkirakan dari geometri box, bukan sensor kontak.

`ObjectTracker` menjalankan beberapa filter Kalman constant-velocity per kelas, sehingga dua gate atau beberapa buoy berwarna sama tetap terpisah dan pemilihan pasangan terdekat bekerja pada deteksi nyata. Saat deteksi hilang, tracker memprediksi maksimum `gate_missing_frames` frame dan menurunkan confidence. Prediksi hanya untuk memperhalus keputusan sesaat; confidence rendah atau box hasil tracking mengurangi throttle. Counter gate masih memakai debounce: buoy harus dekat lalu hilang beberapa frame.

## 7. Kontrol dan profil kecepatan dinamis

Steering memakai PD atas error horizontal ternormalisasi, opsi pembalikan arah, batas PWM, dan slew-rate limiter. Uji tanda steering dengan aktuator aman: buoy di kanan harus menghasilkan koreksi yang sesuai pemasangan mekanik.

Throttle beradaptasi terhadap error steering, ukuran buoy terdekat, confidence deteksi/tracker, `speed_hint`, dan batas per-state. Penurunan throttle berdasarkan jarak memerlukan `control.metric_slowdown_start_m > 0`; default `0` berarti nonaktif. Estimasi jarak monokular sendiri perlu kalibrasi. Saat target dekat pusat dan objek tidak memenuhi kriteria perlambatan, throttle dapat mendekati cruise; saat kapal perlu berbelok atau objek membesar, throttle dikurangi. Stage lintas bk, busur, pendekatan finish, dan dorongan akhir memiliki batas tersendiri. Kehilangan target memicu recovery berjenjang; bila recovery meminta stop, throttle berhenti. Jika stall terdeteksi dan `control.reverse_enabled` aktif, sistem mengirim pulsa reverse terbatas lalu mencoba lagi; bila tetap macet, SAFE_STOP. Reverse default nonaktif karena kapal Ackermann memakai satu thruster dan kemampuan ESC dua arah harus diverifikasi.

Profil ini adalah throttle PWM adaptif berbasis aturan, **bukan** regulator
kecepatan tertutup: kode belum menggunakan telemetry speed untuk menjaga
setpoint kecepatan kapal dalam m/s. `speed.maximum_pwm` juga batas aktuator,
bukan jaminan kecepatan atau waktu finish tertentu. Kecepatan optimal harus
diukur dengan uji lintasan yang setara dan bertahap.

Pengendali adaptif ini bukan bukti waktu finish optimal. Kecepatan tercepat bergantung pada hull, arus, radius belok, latency, dan stopping distance. Optimalkan bertahap memakai rekaman/SITL dan run terkontrol: ubah satu kelompok parameter tiap percobaan, catat waktu finish, keberhasilan gate, clearance bk, foto sy, kontak be, dan failsafe. Naikkan `speed.maximum_pwm` hanya setelah ESC/thruster, steering, dan stopping distance terukur; nilai tersebut merupakan batas konfigurasi, bukan target wajib. Jangan matikan failsafe demi mengejar waktu.

## 8. Urutan pengujian

1. Unit test: `python -m pytest -q`.
2. Rekam atau siapkan video: `python tools\record_video.py --camera -1 --output data\kolam.mp4 --seconds 60`. Recorder hanya mengakses kamera dan menyimpan MP4 H.264/AVC; dibutuhkan OpenCV FFmpeg dengan encoder H.264.
3. Kalibrasi HSV: `python tools\hsv_calibrator.py --video data\kolam.mp4 --label br`; tekan `p` untuk mencetak rentang kandidat, lalu masukkan ke `config/hsv_ranges.yaml` dan ulangi pada kondisi cahaya berbeda. `config/failsafe.yaml` memuat ambang watchdog/recovery terpisah; keduanya digabung otomatis oleh loader config.
4. Replay deterministik tanpa aktuator: `python tools\replay_sim.py --video data\kolam.mp4 --backend openvino --output output\replay`. Tinjau `replay.csv`, `summary.json`, state, deteksi, gate count, inferensi, dan foto. Bandingkan dengan `--backend hsv` setelah kalibrasi. Untuk melihat/menyimpan video uji beranotasi (garis tengah, garis error kiri/kanan, target + error piksel, box + jarak, FPS, state, PWM), tambahkan `--display` atau `--save-video` (menulis `output/replay/annotated.mp4`). Webcam bisa dipakai sebagai pengganti video lewat `python -m usv.main --camera 0 --backend hsv` (tanpa `--enable-actuators`, jadi tidak ada output aktuator).
5. Bandingkan parameter dari beberapa log: `python tools\pid_tuner.py --logs output\logs\run_a.csv output\logs\run_b.csv`. Hasil mengurutkan hanya waktu finish yang benar-benar terekam; tidak menyimulasikan dinamika kapal dan tidak otomatis menulis gain baru.
6. Link check: `PYTHONPATH=src python -m usv.main --check-connection --connection udp:127.0.0.1:14550`.
7. SITL Mission Planner: periksa heartbeat, channel output, arah servo, failsafe, lalu uji override hanya di simulasi terisolasi.
8. Bench test: amankan kapal, lepaskan/isolasi propeller jika memungkinkan, kalibrasi center/min/max dan cek RC manual override.
9. Uji air per tahap: operator tetap memegang RC dan mulai dari lintasan sederhana. Hentikan jika kamera, deteksi, link, atau arah steering meragukan.

Perintah aktuator hanya setelah safety check: `PYTHONPATH=src python -m usv.main --enable-actuators --connection auto`. Jangan gunakan `--start` untuk melewati pemeriksaan operator.

## 9. Output dan troubleshooting

Setiap run menghasilkan `output/logs/run_*.csv` berisi elapsed time, state, jumlah gate, target/target_x/zona 1-4, steering/throttle PWM, gain Kp/Kd, heading, posisi GPS, ground speed, baterai, HDOP, level recovery, usia frame, durasi inferensi, durasi loop, jumlah deteksi segar/tracked, flag foto sy, alasan keputusan, estimasi jarak target, timestamp frame, timestamp telemetry, dan offset sinkronisasi. `safety.save_video: true` (atau `--save-video`) menyimpan video MP4 ber-HUD di samping CSV; HUD memuat garis tengah, garis error kiri/kanan, target + error piksel, box deteksi + jarak, FPS, state, PWM, speed, heading, baterai, dan offset sinkronisasi. File `run_*.transitions.csv` mencatat timestamp, state asal, state tujuan, dan alasan setiap transisi. Foto tersimpan di `output/photos/photo_sy_*.jpg` beserta `photo_sy_*_overlay.jpg`. Replay menghasilkan CSV per-frame, `transitions.csv`, dan ringkasan JSON yang mencakup FPS pemrosesan, mean inference, gate, foto, state final, distribusi state, serta daftar transisi.

- OpenVINO gagal membuka model: pastikan XML dan BIN satu pasangan serta interpreter memasang `openvino`.
- Tidak ada deteksi: validasi kelas/output model, fokus kamera, ukuran objek, confidence threshold, dan rekaman aktual.
- Kamera yang salah: pilih index eksplisit dan tutup aplikasi lain yang memakai webcam.
- Heartbeat tidak ada: jalankan `--check-connection`, pastikan baud/izin serial dan Mission Planner meneruskan UDP ke endpoint yang benar. Pada Windows, SITL Mission Planner berhenti bila koneksi SERIAL0 (port 5760) putus; pastikan Simulation > Start SITL masih berjalan dan Mission Planner tetap terhubung. Tanpa SITL, port 5762/5763 menolak koneksi dan log menampilkan `[WinError 10061]`.
- Kemudi berlawanan: hentikan uji, periksa kanal dan `steering_inverted` pada bench.
- Throttle tidak berhenti/netral: hentikan uji dan kalibrasi `throttle_pwm_stop`, rentang PWM, mode, serta failsafe firmware.
- Foto sy tidak tersimpan: cek kotak penuh di frame, margin, rasio aspek, luas, fokus, dan `square_min_sharpness`.
- HSV mask tidak sesuai: periksa rentang dari kalibrator, exposure, ROI, minimum luas, morfologi, dan deteksi pada video aktual. Threshold bawaan bukan hasil kalibrasi.
- Obstacle di tengah: sistem mencoba koreksi menjauh terbatas selama `obstacle_avoid_s`; jika box non-target besar tetap terpusat, SAFE_STOP dipicu. Verifikasi apakah itu obstacle nyata atau false positive sebelum mengulang.
- Stall terdeteksi: throttle aktif sementara ground speed GPS di bawah batas selama `stall_timeout_s`; sistem berhenti. Jika `control.reverse_enabled` aktif dan ESC mendukung dua arah, pulsa reverse terbatas dicoba lebih dulu; bila tetap macet, SAFE_STOP.

## 10. Recovery dan geofence

`SafetyMonitor` mengukur waktu sejak target visual valid terakhir. Level 1 (0–0,5 detik) meneruskan target terakhir dengan kecepatan rendah. Level 2 (0,5–2 detik) mempertahankan yaw terakhir melalui heading hold; bila kompas tidak tersedia, target visual terakhir ditahan pada throttle rendah agar sweep level 3 tetap dapat mengambil alih. Level 3 (2–5 detik) melakukan sweep kiri/kanan terbatas pada throttle pencarian rendah, dimulai dari sisi tempat target terakhir terlihat. Level 4 (5–8 detik), bila posisi GPS/dead reckoning dan heading tersedia, kapal diarahkan menuju titik GPS visual terakhir yang valid, atau home bila titik itu belum pernah tercatat. Setelah itu level 5 masuk SAFE_STOP. Level recovery 1–5 dicatat di CSV. Recovery tidak digunakan pada state pass bk/arc/search yang memang memakai manuver terbatas sendiri.

Home ditetapkan dari GPS aktual setelah preflight. `geofence_radius_m` default 50 m dan dapat diubah; melewati radius men-trigger SAFE_STOP. Radius 0 menonaktifkan geofence, tetapi tidak disarankan untuk kapal fisik. `max_hdop` default 2.5; HDOP buruk atau GPS tidak tersedia menolak preflight. Pengembalian ke home hanya mengubah target steering memakai bearing GPS/dead reckoning dan heading; speed rendah dan batas throttle tetap berlaku. Misi sengaja tidak memakai waypoint Guided-mode: buoy menjadi pemandu sesuai rancangan, sehingga tidak ada perintah waypoint ke autopilot.

Selama misi, GPS idealnya tetap 3D-fix dengan HDOP di bawah batas. Jika GPS hilang sesaat, sistem mengikuti rencana: lanjut dengan vision dan kompas, sementara geofence dan deteksi stall dinonaktifkan. Posisi diperkirakan dengan dead reckoning dari fix terakhir, speed, dan heading; level 4 memakai estimasi itu bila masih tersedia. Setelah `gps_loss_timeout_s` (default 10 detik) tanpa GPS valid, misi masuk SAFE_STOP. Telemetry baterai tetap wajib segar; baterai di bawah `minimum_battery_pct` langsung menghentikan misi. Kecepatan GPS yang tetap di bawah `stall_speed_mps` saat throttle di atas `stall_throttle_pwm` selama `stall_timeout_s` juga menghentikan misi. Reverse hanya dikirim bila `control.reverse_enabled` diaktifkan setelah kemampuan thruster/ESC diverifikasi.

`check_obstacle` mendeteksi objek non-target ber-confidence cukup, box besar, dan berada di zona tengah. `avoid_obstacle` menggeser target visual ke sisi berlawanan secara terbatas (`obstacle_avoid_fraction`) dengan throttle rendah. Jika obstacle tetap terpusat melewati `obstacle_avoid_s`, sistem masuk SAFE_STOP. Arah dan besaran koreksi tetap harus diuji pada hull sebenarnya.

## 11. Referensi modul dan konfigurasi

Dokumentasi rinci setiap modul dipecah per bagian menjadi file bernomor `01-*.md` … `23-*.md`; mulai dari daftar isi [`docs/README.md`](README.md) (mencakup kelas, fungsi, alur data, tabel konfigurasi lengkap, dan pemetaan ke `PerencanaanProjek.md`). Ringkasan modul:

- `types.py`: enum state, Detection, MissionDecision, dan snapshot VehicleTelemetry.
- `config.py`: baca YAML, gabung overlay `hsv_ranges.yaml`/`failsafe.yaml`, dan validasi channel, PWM, baterai, confidence, zona, timeout, serta rentang HSV.
- `ports.py`: serial discovery lintas OS dan fallback UDP.
- `hardware.py`: pemilihan webcam, LatestFrameCamera (buffer satu frame, timestamp/sequence, reconnect capture), video replay berurutan, MAVLink telemetry termasuk HDOP, buffer telemetry bertimestamp untuk sinkronisasi frame, background polling, reconnect MAVLink terbatas, serta RC override periodik.
- `perception.py`: BGR→RGB/NCHW/normalisasi, inference OpenVINO CPU, decode YOLO 1×9×5376, NMS per kelas.
- `color_perception.py`: pipeline HSV alternatif, CLAHE opsional, penolakan frame overexposed (dilewati tanpa memicu hitung gate; `max_rejected_s` lalu SAFE_STOP), mask morfologi, contour, filter circularity dan persegi.
- `zones.py`: klasifikasi posisi target menurut garis x=230/256/280 px pada frame acuan 511 px.
- `geo.py`: haversine distance/bearing dan estimator dead reckoning.
- `distance.py`: estimasi jarak monokular dari tinggi bounding box, tinggi buoy nyata, dan focal length/FOV kamera.
- `tracking.py`: beberapa filter Kalman per label dengan pencocokan posisi dan coasting terbatas.
- `mission.py`: state/transisi misi, pemilihan pasangan gate terdekat dengan verifikasi jarak GPS, heading hold bk, syarat jarak/waktu lewat bk, busur dan SEARCH terbatas, syarat box/tepi bawah/jarak finish, foto burst + overlay, transition log, finish push, timeout.
- `control.py`: PD steering, throttle profile, confidence/ukuran/jarak object slowdown, PWM clamp, slew-rate, dan override reverse untuk pemulihan stall.
- `safety.py`: preflight HDOP, haversine distance/bearing, geofence, grace GPS vision-only, dead reckoning, recovery berjenjang, obstacle avoidance terbatas, deteksi stall, dan respons reverse terbatas.
- `overlay.py`: HUD bersama untuk kamera live/video/Mission Planner — garis tengah, garis error kiri/kanan, target + error piksel, box + jarak, FPS, state, PWM, speed, heading, baterai, dan offset sinkronisasi; `FpsCounter` untuk FPS nyata; tidak memengaruhi kontrol.
- `main.py`: argumen CLI, wiring, sesi operator, sinkronisasi telemetry-frame, main loop, rekam CSV/video ber-HUD (`--save-video`), dan clean shutdown.
- `tools/record_video.py`: rekam kamera untuk dataset/replay.
- `tools/hsv_calibrator.py`: trackbar HSV untuk video/kamera dan cetak rentang kandidat.
- `tools/replay_sim.py`: replay tanpa hardware, menulis CSV/ringkasan metrik, serta video beranotasi lewat `--display`/`--save-video`.
- `tools/pid_tuner.py`: membandingkan log gain/mission secara observasional tanpa mengklaim autotuning atau hasil optimal.

Parameter utama: `mavlink.command_rate_hz` untuk frekuensi override; `mavlink.tcp_endpoints` untuk endpoint SITL lokal; `mavlink.telemetry_sync_tolerance_s` untuk toleransi pencocokan frame-telemetry; `operator_override_channel/pwm` untuk switch takeover; `safety.command_timeout_s` untuk netral saat perintah basi; `require_gps_fix`/`require_battery_telemetry` untuk preflight; `gps_loss_timeout_s` untuk jendela vision-only saat GPS runtime hilang; `geofence_radius_m` untuk batas dari home; `coast_s`, `hold_s`, `search_s`, `return_s` harus meningkat berurutan; `mission.*` mengatur deteksi/transisi termasuk `gate_min_distance_m`, `black_pass_distance_m`, `black_arc_steer_bias`, `black_heading_hold_gain`, `arc_search_heading_deg`, `search_timeout_s`, `finish_bottom_margin_ratio`, `finish_lost_frames`, `use_metric_distance`, `gate_near_distance_m`, `black_near_distance_m`, `finish_contact_distance_m`, `buoy_real_height_m`, dan `obstacle_avoid_s`; `control.*` mengatur kemudi, limit, `metric_slowdown_start_m`, serta `reverse_enabled/reverse_pwm/reverse_pulse_s/reverse_attempts`; `speed.*` menentukan amplop throttle dinamis termasuk `metric_near_slowdown`; `camera.reconnect_attempts/delay_s` mengatur reconnect capture; `camera.exposure` menurunkan exposure bila kamera mendukung; `camera.horizontal_fov_deg` atau `camera.focal_length_px` mengkalibrasi jarak monokular; `hsv.bright_v/max_mean_v/max_bright_fraction` menolak frame terlalu silau; `hsv.max_rejected_s` membatasi berapa lama frame silau boleh diabaikan. Semua PWM wajib disesuaikan dengan firmware dan ESC.

## 12. Batas yang masih ada

Estimasi jarak metrik memakai model pinhole dari tinggi bounding box dan tinggi buoy nyata. Nilainya sensitif terhadap focal length/FOV, pitch kamera, jarak nyata, dan bagian buoy yang terlihat; kalibrasi memakai beberapa jarak ukur sebelum mengaktifkan `mission.use_metric_distance`. Differential thrust tidak diterapkan karena desain kapal adalah Ackermann dengan satu servo kemudi dan satu thruster. Waypoint Guided-mode juga tidak dipakai: misi memang dipandu buoy, bukan waypoint. Reverse tersedia sebagai pulsa pemulihan stall yang dibatasi, tetapi default nonaktif sampai ESC dua arah dan arah dorong terbukti. Sinkronisasi video-telemetry mencocokkan snapshot telemetry terdekat dengan timestamp frame di dalam `mavlink.telemetry_sync_tolerance_s`; ini bukan sinkronisasi hardware, sehingga latensi kamera dan autopilot tetap harus diukur. Dead reckoning hanya memakai speed/heading terakhir dan dapat melenceng bila arus atau slip besar; ia bukan pengganti GPS. Kontak finish masih ditaksir dari geometri bounding box/jarak monokular; tidak ada sensor kontak. Kamera mencoba reconnect sesuai `camera.reconnect_attempts`, tetapi bila tetap gagal sistem stop aman. MAVLink mencoba reconnect terbatas sekali saat heartbeat hilang; bila gagal, sistem SAFE_STOP dan menyerahkan failsafe ke Pixhawk. Deteksi/persepsi/FSM tetap satu main thread meski kamera dan MAVLink berjalan terpisah. Manual takeover software memerlukan konfigurasi kanal transmitter yang benar. Nilai HSV, HDOP, stall, obstacle, gain PD, dan kecepatan belum terkalibrasi untuk perahu; pengujian SITL, bench, serta uji air bertahap wajib dilakukan sebelum operasi.