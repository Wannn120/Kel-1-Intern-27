# Panduan Implementasi dan Operasi

## 1. Tujuan dan batas sistem

Program ini merupakan sistem perangkat lunak kapal Ackermann dengan Intel NUC, satu kamera, Pixhawk, servo, dan thruster. Kamera menjadi sumber navigasi; Pixhawk menyediakan MAVLink telemetry untuk status baterai, heartbeat, kecepatan, dan diagnostik. Heading tidak dipakai untuk keputusan kendali atau recovery; arah awal kapal diarahkan manual ke arena. Kapal tidak memiliki GPS, sehingga tidak ada geofence atau estimasi posisi home. Bounding box tetap acuan utama kedekatan visual. Estimasi jarak monokular opsional (`mission.use_metric_distance`) memakai tinggi box, tinggi buoy nyata, dan focal length/FOV kamera; nilai itu harus dikalibrasi dan bukan pengganti sensor jarak.

Kode dikelompokkan berdasarkan tanggung jawab: `src/usv/object_detection/`
berisi OpenVINO, HSV, tracking, zona gambar, dan estimasi jarak visual;
`src/usv/control_boat/` berisi FSM misi, kendali steering/throttle, dan
safety/recovery. `main.py` menghubungkan kelompok tersebut dengan konfigurasi,
hardware (`hardware/ports.py`, `hardware/devices.py`), logging, serta kamera. Modul-modul
tersebut dapat diuji tanpa aktuator. OpenVINO dan HSV masih merupakan backend
alternatif, bukan dua detektor yang otomatis digabung.

## 2. Model OpenVINO

Model `best_int8_openvino_model/best.xml` adalah YOLO26n INT8 dan memerlukan pasangan bobot `.bin`. Metadata model menetapkan urutan kelas `be`, `bg`, `bk`, `br`, `sy`, input 1×3×512×512, dan output 1×9×5376. Backend OpenVINO dijalankan melalui API Ultralytics `YOLO.predict` pada CPU; Ultralytics menangani letterbox, decode, confidence, dan NMS. Ambang confidence 0.10 dan IoU 0.70 mengikuti skrip pembanding pengguna. Perception hanya memetakan hasil Ultralytics ke tipe `Detection` internal. Backend HSV tidak memakai kedua ambang model ini.

Confidence 0.10 meningkatkan recall, tetapi dapat menambah false positive. Rencana menghitung tiga gate yang dilewati; tiap gate harus terbentuk dari pasangan buoy hijau `bg` di kiri dan merah `br` di kanan. Program tidak memalsukan jumlah objek tetap (3 `bg`, 3 `br`, 1 `bk`, 1 `sy`, 1 `be`): visibilitas, crop, dan occlusion berubah dari frame ke frame. Periksa preview/log pada video misi dan pastikan tiga transisi gate yang teramati sebelum mengaktifkan aktuator; screenshot contoh saja bukan validasi keselamatan.

Preprocessing inferensi tidak mengubah warna frame tampilan atau rekaman: konversi BGR→RGB hanya dilakukan pada salinan input model. Statistik video sumber dan hasil beranotasi menunjukkan cast hangat sudah ada di sumber; jika citra langsung kamera berbeda, periksa white balance kamera/pengaturan warna pemutar. Overlay hanya menggambar panel, garis, dan label.

Jika ekspor model berubah, cek ulang urutan kelas, dimensi input/output, aktivasi score, dan skala box. Jangan hanya mengandalkan nama file. Berkas XML memerlukan berkas bobot BIN yang cocok. Arsip `.zip` harus diekstrak terlebih dahulu.

Alternatif sesuai rancangan awal adalah backend `hsv`, dipilih dengan `--backend hsv` atau `perception.backend: hsv`. Detektor klasik melakukan Gaussian blur opsional, CLAHE opsional pada V, HSV threshold (termasuk dua rentang merah), opening/closing, contour extraction, circularity/aspect filter untuk buoy, dan approxPolyDP/solidity untuk sy. HSV default hanya nilai awal generik; backend ini tidak boleh dianggap terkalibrasi sebelum dites memakai video kolam.

## 3. Instalasi dan pemeriksaan

Ikuti setup pada README. Jalankan `.\usv.cmd test -q`; tes tidak memerlukan kamera, Pixhawk, maupun inferensi model. Launcher mengatur `PYTHONPATH` untuk Anda. Mulai dari replay video, lalu tinjau preview, state, CSV, dan foto sebelum mengaktifkan aktuator. `--check-connection` hanya memeriksa heartbeat; ia sengaja melewati kamera dan tidak mengirim kontrol. `--dry-run` menjalankan mode tanpa aktuator secara headless.

## 4. Kamera dan fallback index

`camera.index: auto` mencoba index OpenCV 0 sampai 9 dan menerima kamera pertama yang menghasilkan frame. Windows umumnya memberi index untuk kamera USB. Linux biasanya menampilkan `/dev/video*`, yang sering tetap terbaca lewat index OpenCV. Pilih index khusus melalui `--camera 1` atau YAML. `--video path.mp4` menggunakan rekaman sebagai sumber frame.

Resolusi dan FPS diminta kepada driver, tetapi resolusi aktual dapat berbeda. Semua target dikonversi relatif ke lebar frame aktual berdasarkan acuan dokumen 511 px. Framing/crop saat uji harus sama dengan saat tuning.

## 5. MAVLink, port COM/tty, dan Mission Planner

`mavlink.connection: auto` memakai pyserial untuk menemukan seluruh port serial yang tersedia di Windows, Linux, dan macOS, mencoba baud rate YAML satu per satu, lalu mencoba endpoint TCP SITL lokal (`mavlink.tcp_endpoints`, default `tcp:127.0.0.1:5762` dan `5763`), dan terakhir endpoint UDP. Ini mencakup COMx dan perangkat seperti `/dev/ttyACM*`/`/dev/ttyUSB*` tanpa mengunci satu nama port. Seluruh daftar berbagi satu budget `mavlink.discovery_timeout_s` (default 5 detik); sisa waktu dibagi di antara kandidat sehingga pemindaian tidak menghabiskan 0,8 detik pada setiap port. Pembukaan perangkat yang tertahan oleh sistem operasi dapat membuat durasi nyata sedikit melewati budget. Saat Mission Planner menjalankan SITL ArduRover, endpoint TCP 5762 sudah aktif sehingga `--check-connection` biasa dapat menemukannya. Gunakan `--connection COM7`, `--connection /dev/ttyACM0`, atau `--connection udp:127.0.0.1:14550` untuk memilih langsung.

Loop persepsi dan keputusan kamera live dibatasi `perception.control_rate_hz` (default 15 Hz). Replay SITL beraktuator memproses setiap frame video pada FPS sumber; layanan MAVLink mengirim setidaknya pada FPS sumber. Watchdog replay SITL mengukur waktu pemrosesan sejak frame diterima, bukan jeda pacing video atau waktu startup; tiga frame berturut-turut yang memerlukan lebih dari 1,5 periode kontrol memicu `SAFE_STOP`. Jika pemrosesan tertinggal dari FPS sumber, semua frame tetap diproses sehingga replay berjalan lebih lambat dari waktu nyata. Timeout umur frame dan heartbeat tetap aktif. Log mencatat FPS, `inference_ms`, `loop_ms`, dan umur frame; periksa metrik ini saat benchmark pada Intel NUC. Ini mengurangi variasi akibat performa komputasi, bukan menjamin jalur fisik identik karena kamera, pencahayaan, dinamika kapal, dan komunikasi tetap bervariasi.

Kapal live tidak memerlukan Mission Planner: sambungkan Pixhawk langsung ke komputer misi melalui USB/telemetry. `connection: auto` mencari port serial dan endpoint jaringan yang dikonfigurasi. Jangan biarkan aplikasi lain membuka port serial yang sama atau mengirim RC override bersamaan. Mission Planner opsional untuk memantau koneksi; untuk SITL, jalankan simulatornya sebelum replay. Jika memakai forwarding MAVLink dari Mission Planner, cocokkan host/port UDP dengan config (contoh `127.0.0.1:14550`) dan firewall.

Saat misi aktif, thread MAVLink membaca telemetry/heartbeat terus-menerus dan mengirim steering/throttle dengan frekuensi `command_rate_hz` (default 15 Hz). Pada replay SITL, cadence kirim minimal menyamai FPS video sumber agar setiap frame dapat memperbarui perintah; kamera live tetap memakai konfigurasi. Main thread hanya memperbarui perintah terbaru. Bila tidak ada pembaruan dalam `command_timeout_s` (default 0,5 s), heartbeat hilang, atau service error, thread mengirim steering center dan throttle stop. Ini lapisan software; failsafe internal Pixhawk tetap harus diuji.

Sebelum loop misi, preflight menunggu kamera memberi frame baru, heartbeat, dan persentase baterai. `require_battery_telemetry` default aktif saat aktuator dinyalakan. `minimum_battery_pct` default 20. Pada run dengan `--enable-actuators`, kendaraan harus sudah DISARMED sebelum prompt. Setelah preflight lulus, operator menekan Enter untuk meminta ARM; aplikasi menunggu ACK dan heartbeat berstatus armed sebelum mulai mengirim perintah misi. `--start` tidak diizinkan bersama aktuator karena tidak boleh melewati konfirmasi operator.

`python -m usv.main --check-connection` melakukan scan serial, TCP SITL lokal, dan UDP, lalu melaporkan heartbeat autopilot, autopilot ID, telemetry, nilai channel RC input, dan output servo tanpa kamera dan tanpa RC override. Probe mengabaikan heartbeat ground-station (Mission Planner) dan menargetkan system/component autopilot. Ini mode read-only untuk mengidentifikasi autopilot/mapping sebelum setup; nilai channel input saja tidak membuktikan fungsi output servo. Gunakan endpoint eksplisit bila port radio diketahui lambat membuka. Jika gagal, periksa kabel/driver, baud, konflik COM, izin `dialout` Linux, alamat UDP, firewall, dan heartbeat di MP.

Untuk replay SITL Mission Planner, runner memeriksa profil ArduRover `motorboat` secara read-only: `FRAME_CLASS`, pemetaan RC, fungsi/kalibrasi servo dan RC, serta parameter tide/wind/wave. Profil ini menggunakan `SERVO1_FUNCTION=26` untuk steering dan `SERVO3_FUNCTION=70` untuk throttle. Pasangan `73/74` adalah profil `motorboat-skid` dua-thruster yang berbeda dan bukan drop-in pengganti profil ini. Mode harus `MANUAL` (`custom_mode=0`); kecepatan awal hanya ditampilkan sebagai diagnostik dan tidak membatasi start replay. Tidak ada heading kompas referensi yang wajib atau diperiksa; arahkan kapal manual ke arena. Jika SITL lokal sudah ARM saat preflight, runner melanjutkan tanpa mengirim perintah ARM baru; akhir replay tetap meminta DISARM otomatis. Dengan argumen `--home`, gunakan koordinat/altitude yang sama bila ingin membandingkan lintasan peta; heading home bukan input navigasi. Runner memproses setiap frame video pada FPS sumber, memakai clock media dan `dt` kontrol tetap, serta tidak memakai heading live untuk keputusan navigasi. Pengiriman RC mengikuti FPS sumber atau `command_rate_hz` jika lebih tinggi. Heartbeat, umur frame, baterai, serta overrun tetap diawasi dengan waktu nyata; watchdog tidak menghitung jeda pacing, dan jika pemrosesan tertinggal semua frame tetap diproses dengan replay yang berjalan lebih lambat, bukan membuang frame. Pemeriksaan dengan `.\usv.cmd run --sitl --check-connection` bersifat read-only. Untuk uji, jalankan `.\usv.cmd sitl --enable-actuators`; runner tetap meminta konfirmasi operator sebelum mulai. Runner ini hanya untuk SITL lokal, bukan Pixhawk/kapal fisik.

Urutan frame dan perintah akan sama antarperangkat jika video, model/backend, hasil deteksi, profil parameter, dan kondisi awal cocok. Lintasan fisik/peta tetap tidak dijamin identik apabila versi firmware/runtime, koordinat home, atau dinamika simulator berbeda.

Model `motorboat-skid` memakai dua output throttle diferensial (`73/74`) dan bukan profil replay default ini. Replay menggunakan `motorboat` steering/throttle (`26/70`), yang lebih sesuai dengan konfigurasi aktuator yang telah diuji pengguna. SITL Mission Planner pada Windows serta integrasi kamera visual tetap perlu diuji di lingkungan pengguna. Replay video hanya boleh mengirim output melalui runner khusus ke endpoint SITL lokal; replay tersebut open-loop dan tidak boleh dipakai untuk mengendalikan Pixhawk/kapal fisik.

Istilah “motor diputar searah/berlawanan jarum jam” tidak cukup untuk menyimpulkan mode reverse aman. Arah dorong dipengaruhi jenis ESC dua arah, konfigurasi propeller, wiring/fase motor, dan kalibrasi `SERVOx_MIN/TRIM/MAX`. Pada model dua thruster differential, satu motor bisa maju dan satu mundur untuk berputar; kapal Ackermann satu thruster dengan rudder tidak bisa pivot seperti itu—reverse hanya memberi dorongan mundur, sementara rudder tetap membutuhkan laju aliran air. Karena model ESC, channel, dan neutral PWM kapal fisik belum diberikan, kode tidak mengirim reverse pulse.

Aplikasi meminta DISARM pada FSM `DONE`, menahan throttle netral terlebih dahulu, lalu menunggu ACK dan heartbeat DISARM. Khusus replay SITL lokal, setiap akhir proses—termasuk EOF atau `SAFE_STOP`—juga mengirim neutral dan meminta DISARM; kegagalan ACK/heartbeat menghasilkan error eksplisit. Jika pilot takeover terdeteksi, aplikasi melepas kendali dan tidak mengirim DISARM. Operasi kapal fisik tidak otomatis DISARM saat `SAFE_STOP`/error. Bila channel takeover belum dikonfigurasi, aplikasi tidak dapat mengetahui pilot mengambil alih. `finish_neutral_hold_s` mengatur jeda throttle netral sebelum DISARM; ini bukan jaminan kapal sudah berhenti secara fisik. Untuk live ArduPilot Rover/Boat, program otomatis membaca RCMAP, fungsi SERVO, dan kalibrasi MIN/TRIM/MAX, lalu menyesuaikan channel/PWM dalam memori sebelum prompt operator. Beberapa output servo dengan fungsi steering/throttle yang sama didukung dan kalibrasi masing-masing dibaca. Fungsi yang tidak ditemukan atau tidak didukung akan menghentikan startup sebelum RC override. Ini tidak mendeteksi kabel terputus atau arah dorong secara fisik; operator tetap harus menekan Enter setelah memastikan kondisi kapal aman.

Manual takeover tersedia sebagai input RC opsional: isi `mavlink.operator_override_channel` dengan channel switch yang terpisah dari steering/throttle dan set `operator_override_pwm` sesuai posisi aktif. Nilai default channel `null` karena pemetaan transmitter belum diberikan; dalam kondisi itu takeover switch tidak dimonitor software. Saat switch aktif, otonomi masuk SAFE_STOP, service override dihentikan, lalu seluruh channel RC dilepas (nilai 0) agar kontrol kembali sepenuhnya ke pilot. Uji kanal dan threshold ini di SITL/bench sebelum mengandalkannya.

## 6. Alur FSM misi

1. `S1_GATES`: pilih pasangan bg di kiri dan br di kanan yang koheren, lalu arahkan titik jalur bergantian ke kanan, kiri, kanan untuk gate 1–3. Offset dibatasi tetap di dalam bukaan gate. Jika hanya satu marker terlihat, jaga bg sekitar x=236 atau br sekitar x=276 sambil menerapkan arah offset gate yang sama. Pasangan dengan urutan terbalik ditolak. Pasangan aktif dilacak terpisah dari gate berikutnya, jadi gate dihitung setelah pasangan aktif mendekat lalu hilang beberapa frame meskipun buoy gate lain masih terlihat. Perpindahan GPS tidak digunakan karena kapal tidak memiliki GPS. Setelah tiga gate, masuk stage berikutnya.
2. `S2_APPROACH_BK`: `black_buoy_target_x` (default 230 px pada lebar acuan 511 px) adalah posisi yang diinginkan untuk buoy di gambar, bukan target kemudi. Target jalur digeser ke kanan dari posisi buoy agar kapal melewatinya dari sisi kanan. Tinggi box atau estimasi jarak metrik (hanya bila `use_metric_distance` aktif) memicu pendekatan dekat; deteksi dekat harus terkonfirmasi pada beberapa frame.
3. `S2_PASS_BK`: saat bk terlihat, target visual ditempatkan agar buoy berada di kiri jalur dan kapal melewatinya dari sisi kanan. Target terakhir dipakai selama dropout singkat; recovery visual menjadi fallback bila target tidak tersedia. Pass hanya terkonfirmasi setelah deteksi bk **fresh** berada di sisi kiri garis keluar selama beberapa frame berturut-turut. Deteksi yang hilang atau hanya diprediksi tracker tidak dihitung sebagai bukti pass. Setelah pass terkonfirmasi, kapal mulai membelok sambil video terus diproses; pengambilan foto sy dimulai setelah tahap pass ini.
4. `S2_ARC_TO_BE`: video tidak dijeda. Setelah melewati `bk`, runtime mempertahankan busur kiri sambil mencari `be`, tanpa memakai heading kompas. Begitu deteksi `be` muncul, target kemudi langsung diarahkan ke `be`, tanpa menunggu konfirmasi transisi FSM. Setelah beberapa deteksi fresh berurutan, masuk ke tahap pendekatan finish.
5. `SEARCH`: jika `be` belum muncul setelah belokan terbatas, terus proses video dan maju lurus dengan throttle pencarian rendah. Setelah `be` terlihat, target langsung diarahkan kepadanya. Pencarian dibatasi `search_timeout_s`, lalu SAFE_STOP; tidak ada sweep kiri-kanan berulang.
6. `S3_APPROACH_BE`: pusatkan be dan terus maju. Box besar, tepi bawah frame, atau estimasi jarak metrik di bawah `finish_contact_distance_m` bila diaktifkan hanya menandai bahwa kapal sudah dekat; sistem tetap mengejar `be` dan mempertahankan target terakhir selama dropout singkat. Bila foto sy belum diambil pada stage obstacle/busur, sistem tetap mencoba burst foto dengan margin bingkai, aspek, dan luas minimum; frame paling tajam dipilih dan harus melewati `square_min_sharpness`.
7. `S3_APPROACH_BE`: setelah pendekatan dekat terkonfirmasi, `be` harus hilang dari deteksi fresh selama `finish_lost_frames` untuk dianggap keluar kamera/kontak finish; baru saat itu state menjadi `DONE` dan throttle netral. Kehilangan `be` sebelum pendekatan dekat tidak menyelesaikan misi.
8. `SAFE_STOP`: dipakai saat timeout misi, kegagalan kamera, heartbeat hilang, atau operator menekan q/Esc. Output stop memakai nilai YAML.

Gate crossing dari hilangnya deteksi dapat salah hitung bila tertutup percikan atau terhalang. Uji transisi dengan video replay dan kalibrasikan threshold sebelum misi penuh. Kontak finish diperkirakan dari geometri box, bukan sensor kontak.

`ObjectTracker` menjalankan beberapa filter Kalman constant-velocity per kelas, sehingga dua gate atau beberapa buoy berwarna sama tetap terpisah dan pemilihan pasangan terdekat bekerja pada deteksi nyata. Saat deteksi hilang, tracker memprediksi maksimum `gate_missing_frames` frame dan menurunkan confidence. Prediksi hanya untuk memperhalus keputusan sesaat; prediksi tracker tidak dapat mengonfirmasi bahwa buoy hitam sudah dilewati. Counter gate masih memakai debounce: buoy harus dekat lalu hilang beberapa frame.

PWM dasar throttle dipilih per tahap misi (`cruise_pwm`, `black_pass_pwm`,
`arc_pwm`, dan `finish_approach_pwm`). Estimasi jarak dari tinggi bounding box
menurunkan throttle saat objek mendekat, dan gain steering meningkat agar
koreksi belok lebih tajam. Saat jauh, kontrol kembali mendekati PWM dasar dan
gain steering lebih lembut. Adaptasi tetap dibatasi `speed.minimum_pwm` hingga
batas PWM aktif; PWM di bawah netral tidak pernah dikirim sebagai manuver.
Gangguan stall yang meminta reverse akan masuk SAFE_STOP.

## 7. Kontrol dan profil kecepatan adaptif berbasis bounding box

Steering memakai PD atas error horizontal ternormalisasi, gain yang meningkat
ketika objek dekat, opsi pembalikan arah, batas PWM, dan slew-rate limiter. Uji
tanda steering dengan aktuator aman: buoy di kanan harus menghasilkan koreksi
yang sesuai pemasangan mekanik.

Throttle memakai PWM dasar per tahap, kemudian estimasi jarak bounding box
menginterpolasi menuju `speed.minimum_pwm` saat objek dekat. Default minimum
1540 didasarkan pada log SITL: perintah 1520 hanya menghasilkan keluaran servo
thruster 1500 dan laju kapal sekitar 0,6 m/s, sehingga otoritas belok berkurang.
Kalibrasikan ulang nilai ini untuk ESC dan kapal yang digunakan. Recovery dapat
menurunkan PWM tetapi tetap di atas netral; SAFE_STOP mengirim throttle netral.
Runner tidak mengirim reverse: jika recovery meminta reverse, sistem masuk
SAFE_STOP. Kehilangan target tetap ditangani recovery berjenjang dan dapat
menurunkan kecepatan.

Profil ini **bukan** regulator kecepatan tertutup: kode belum menggunakan
telemetry speed untuk menjaga setpoint kecepatan kapal dalam m/s.
`speed.maximum_pwm` juga batas aktuator,
bukan jaminan kecepatan atau waktu finish tertentu. Kecepatan optimal harus
diukur dengan uji lintasan yang setara dan bertahap.

Profil PWM tetap ini bukan bukti waktu finish optimal. Kecepatan tercepat bergantung pada hull, arus, radius belok, latency, dan stopping distance. Kalibrasikan bertahap memakai rekaman/SITL dan run terkontrol: ubah satu kelompok parameter tiap percobaan, catat waktu finish, keberhasilan gate, clearance bk, foto sy, kontak be, dan failsafe. Naikkan `speed.maximum_pwm` hanya setelah ESC/thruster, steering, dan stopping distance terukur; nilai tersebut merupakan batas konfigurasi, bukan target wajib. Jangan matikan failsafe demi mengejar waktu.

## 8. Urutan pengujian

1. Unit test: `.\usv.cmd test -q`.
2. Rekam atau siapkan video: `.\usv.cmd record --camera -1 --output data\kolam.mp4 --seconds 60`. Recorder hanya mengakses kamera dan menyimpan MP4; default frame 511x511.
3. Kalibrasi HSV: `.\usv.cmd hsv --video data\kolam.mp4 --label br`; tekan `p` untuk mencetak rentang kandidat, lalu masukkan ke `config/hsv_ranges.yaml` dan ulangi pada kondisi cahaya berbeda.
4. Replay deterministik tanpa aktuator: `.\usv.cmd replay --video data\kolam.mp4 --backend openvino --output output\replay --display --save-video`. Tinjau `replay.csv`, `summary.json`, state, deteksi, gate count, inferensi, dan foto. Webcam live tanpa aktuator dapat diuji dengan `.\usv.cmd run --camera 0 --backend openvino`.
5. Bandingkan log: `.\usv.cmd tune --logs output\logs\run_a.csv output\logs\run_b.csv`. Hasil hanya membandingkan run yang terekam; tidak menulis gain otomatis.
6. Pemeriksaan komponen (webcam, model, MAVLink read-only): `.\usv.cmd check`; opsi `--connection` dan `--camera` dapat dipakai.
7. Misi kapal live: `.\usv.cmd live --enable-actuators`. Tetap memerlukan preflight/operator prompt; Enter meminta ARM otomatis dan autopilot harus mengonfirmasi statusnya. Verifikasi pemetaan PWM dan arah servo di bench.
8. Dummy video dengan preview/anotasi: `.\usv.cmd dummy`. Replay memakai `video/lintasan.mp4` secara default. Box `be` besar hanya menandai pendekatan dekat; finish setelah deteksi fresh `be` hilang beberapa frame.
9. SITL Mission Planner: pastikan ArduRover SITL lokal aktif di `tcp:127.0.0.1:5762`, lalu `.\usv.cmd sitl --enable-actuators`. Runner menunggu operator start, mengirim hanya ke SITL lokal, dan bukan uji kapal fisik.
10. Bench test: amankan kapal, lepaskan/isolasi propeller jika memungkinkan, kalibrasi center/min/max dan cek RC manual override.
11. Uji air per tahap: operator tetap memegang RC dan mulai dari lintasan sederhana. Hentikan jika kamera, deteksi, link, atau arah steering meragukan.

Di Linux gunakan nama tool yang sama melalui `scripts/usv.sh`, misalnya
`scripts/usv.sh replay --video video/lintasan.mp4 --save-video`.

Jangan gunakan `--start` untuk melewati pemeriksaan operator. Jangan gunakan runner `runTestvideoDummyMP` dengan Pixhawk fisik.

## 9. Output dan troubleshooting

Setiap run menghasilkan `output/logs/run_*.csv` berisi elapsed time, state, jumlah gate, target/target_x/zona 1-4, steering/throttle PWM, gain Kp/Kd, heading, ground speed bila tersedia, baterai, level recovery, usia frame, durasi inferensi, durasi loop, jumlah deteksi segar/tracked, flag foto sy, alasan keputusan, estimasi jarak target, timestamp frame, timestamp telemetry, offset sinkronisasi, RC input, dan servo output. Jika tidak ada deteksi segar pada buoy `be/bg/bk/br` terus-menerus selama `safety.no_buoy_timeout_s` (default 10 detik), sistem melakukan SAFE_STOP; prediksi tracker tidak mereset timer. `safety.save_video: true` (atau `--save-video`) menyimpan video MP4 ber-HUD di samping CSV; HUD memuat garis tengah, garis error kiri/kanan, target + error piksel, box deteksi + jarak, FPS, state, PWM, speed, heading, baterai, dan offset sinkronisasi. File `run_*.transitions.csv` mencatat timestamp, state asal, state tujuan, dan alasan setiap transisi. Foto tersimpan di `output/photos/photo_sy_*.jpg` beserta `photo_sy_*_overlay.jpg`. Replay menghasilkan CSV per-frame, `transitions.csv`, dan ringkasan JSON yang mencakup FPS pemrosesan, mean inference, gate, foto, state final, distribusi state, serta daftar transisi.

- OpenVINO gagal membuka model: pastikan XML dan BIN satu pasangan serta interpreter memasang `openvino`.
- Tidak ada deteksi: validasi kelas/output model, fokus kamera, ukuran objek, confidence threshold, dan rekaman aktual.
- Kamera yang salah: pilih index eksplisit dan tutup aplikasi lain yang memakai webcam.
- Heartbeat tidak ada: jalankan `--check-connection`, pastikan baud/izin serial dan Mission Planner meneruskan UDP ke endpoint yang benar. Pada Windows, SITL Mission Planner berhenti bila koneksi SERIAL0 (port 5760) putus; pastikan Simulation > Start SITL masih berjalan dan Mission Planner tetap terhubung. Tanpa SITL, port 5762/5763 menolak koneksi dan log menampilkan `[WinError 10061]`.
- Kemudi berlawanan: hentikan uji, periksa kanal dan `steering_inverted` pada bench.
- Throttle tidak berhenti/netral: hentikan uji dan kalibrasi `throttle_pwm_stop`, rentang PWM, mode, serta failsafe firmware.
- Foto sy tidak tersimpan: cek kotak penuh di frame, margin, rasio aspek, luas, fokus, dan `square_min_sharpness`.
- HSV mask tidak sesuai: periksa rentang dari kalibrator, exposure, ROI, minimum luas, morfologi, dan deteksi pada video aktual. Threshold bawaan bukan hasil kalibrasi.
- Obstacle di tengah: sistem mencoba koreksi menjauh terbatas selama `obstacle_avoid_s`; jika box non-target besar tetap terpusat, SAFE_STOP dipicu. Verifikasi apakah itu obstacle nyata atau false positive sebelum mengulang.
- Stall: deteksi berbasis ground-speed dinonaktifkan sampai sensor/indikator stall khusus tersedia. Runner tidak pernah mengirim reverse; permintaan reverse dari handler akan menjadi SAFE_STOP.

## 10. Recovery visual

`SafetyMonitor` mengukur waktu sejak target visual valid terakhir. Level 1 meneruskan target terakhir sebentar dengan throttle rendah. Level 2 menahan bearing visual terakhir; heading telemetry sengaja tidak diberikan ke navigasi. Level 3 melakukan sweep visual terbatas pada throttle rendah; bila target tidak kembali sebelum `search_s`, level 5 meminta SAFE_STOP. Kapal tidak mempunyai GPS, geofence, posisi home, atau dead reckoning. Karena itu, recovery tidak akan berpindah ke arah koordinat atau kecepatan fisik. Recovery tidak digunakan pada state pass bk/arc/search yang memakai manuver terbatas sendiri.

Telemetry baterai tetap wajib segar bila `require_battery_telemetry` aktif; baterai di bawah `minimum_battery_pct` langsung menghentikan misi. Kecepatan ground-speed tidak dipakai sebagai bukti stall tanpa sensor khusus. Runner misi tidak mengirim PWM reverse.

`check_obstacle` mendeteksi objek non-target ber-confidence cukup, box besar, dan berada di zona tengah. `avoid_obstacle` menggeser target visual ke sisi berlawanan secara terbatas (`obstacle_avoid_fraction`) dengan throttle rendah. Jika obstacle tetap terpusat melewati `obstacle_avoid_s`, sistem masuk SAFE_STOP. Arah dan besaran koreksi tetap harus diuji pada hull sebenarnya.

## 11. Referensi modul dan konfigurasi

Dokumentasi rinci setiap modul dipecah per bagian menjadi file bernomor `01-*.md` … `23-*.md`; mulai dari daftar isi [`docs/README.md`](README.md) (mencakup kelas, fungsi, alur data, tabel konfigurasi lengkap, dan pemetaan ke `PerencanaanProjek.md`). Ringkasan modul:

- `types.py`: enum state, Detection, MissionDecision, dan snapshot VehicleTelemetry.
- `config.py`: baca YAML, gabung overlay `hsv_ranges.yaml`/`failsafe.yaml`, dan validasi channel, PWM, baterai, confidence, zona, timeout, serta rentang HSV.
- `ports.py`: serial discovery lintas OS dan fallback UDP.
- `hardware/devices.py`: pemilihan webcam, LatestFrameCamera (buffer satu frame, timestamp/sequence, reconnect capture), video replay berurutan, MAVLink telemetry heading/speed/baterai/heartbeat, buffer telemetry bertimestamp untuk sinkronisasi frame, background polling, reconnect MAVLink terbatas, serta RC override periodik.
- `hardware/ports.py`: discovery port serial dan kandidat koneksi MAVLink.
- `perception.py`: BGR→RGB/NCHW/normalisasi, inference OpenVINO CPU, decode YOLO 1×9×5376, NMS per kelas.
- `color_perception.py`: pipeline HSV alternatif, CLAHE opsional, penolakan frame overexposed (dilewati tanpa memicu hitung gate; `max_rejected_s` lalu SAFE_STOP), mask morfologi, contour, filter circularity dan persegi.
- `zones.py`: klasifikasi posisi target menurut garis x=230/256/280 px pada frame acuan 511 px.
- `distance.py`: estimasi jarak monokular dari tinggi bounding box, tinggi buoy nyata, dan focal length/FOV kamera.
- `tracking.py`: beberapa filter Kalman per label dengan pencocokan posisi dan coasting terbatas.
- `mission.py`: state/transisi misi, pemilihan pasangan gate terdekat, jalur heading opsional, syarat waktu lewat bk, busur dan SEARCH terbatas, ambang pendekatan dan deteksi `be` keluar frame untuk finish, foto burst + overlay, transition log, timeout. `main.py` tidak mengaktifkan jalur heading.
- `control.py`: PD steering, throttle profile yang memakai `speed_hint`, pengurangan throttle saat error kemudi/jarak objek besar, PWM clamp, slew-rate, dan override reverse untuk pemulihan stall.
- `safety.py`: preflight kamera/baterai, recovery visual berjenjang, obstacle avoidance terbatas, dan respons reverse terbatas.
- `overlay.py`: HUD bersama untuk kamera live/video/Mission Planner — garis tengah, garis error kiri/kanan, target + error piksel, box + jarak, FPS, state, PWM, speed, heading, baterai, dan offset sinkronisasi; `FpsCounter` untuk FPS nyata; tidak memengaruhi kontrol.
- `main.py`: argumen CLI, wiring, sesi operator, sinkronisasi telemetry-frame, main loop, rekam CSV/video ber-HUD (`--save-video`), dan clean shutdown.
- `src/usv/tools/record_video.py`: rekam kamera untuk dataset/replay.
- `src/usv/tools/hsv_calibrator.py`: trackbar HSV untuk video/kamera dan cetak rentang kandidat.
- `src/usv/tools/replay_sim.py`: replay tanpa hardware, menulis CSV/ringkasan metrik, serta video beranotasi lewat `--display`/`--save-video`.
- `src/usv/tools/pid_tuner.py`: membandingkan log gain/mission secara observasional tanpa mengklaim autotuning atau hasil optimal.
- `src/usv/tools/realMission.py`: misi kamera-live; aktuator hanya aktif jika flag eksplisit dan preflight berhasil.
- `src/usv/tools/connectionTest.py`: pemeriksaan read-only kamera, model, dan MAVLink.
- `src/usv/tools/runTestvideoDummy.py`: replay lintasan dengan preview live dan video hasil.
- `src/usv/tools/runTestvideoDummyMP.py`: replay menghasilkan override ke SITL lokal saja; bukan uji kapal fisik.

Parameter utama berada di `config/default.yaml`, `config/hsv_ranges.yaml`, dan `config/failsafe.yaml` agar tidak tersebar dalam logika kode: `camera.*` mengatur resolusi, FPS, reconnect, exposure, dan kalibrasi jarak; `model.*` mengatur ukuran/input, confidence, dan NMS; `control.*` mengatur pusat dan limit PWM steering/throttle, gain PD, slew-rate, dan reverse; `mission.*` mengatur gate, threshold `bk/be/sy`, waypoint kiri, timeout, foto, dan obstacle. Parameter heading di `mission.*` hanya untuk jalur opsional dan tidak digunakan oleh `main.py`; `speed.*` mengatur kecepatan/cruise serta batas PWM per state; `mavlink.*` mengatur port, channel, heartbeat, dan sinkronisasi telemetry; `safety.*` mengatur timeout, baterai, recovery visual, dan fail-safe. Semua PWM wajib disesuaikan dengan firmware dan ESC.

## 12. Batas yang masih ada

Estimasi jarak metrik memakai model pinhole dari tinggi bounding box dan tinggi buoy nyata. Nilainya sensitif terhadap focal length/FOV, pitch kamera, jarak nyata, dan bagian buoy yang terlihat; kalibrasi memakai beberapa jarak ukur sebelum mengaktifkan `mission.use_metric_distance`. Differential thrust tidak diterapkan karena desain kapal adalah Ackermann dengan satu servo kemudi dan satu thruster. Waypoint Guided-mode dan navigasi GPS tidak digunakan. Reverse tersedia sebagai pulsa pemulihan stall yang dibatasi, tetapi default nonaktif sampai ESC dua arah dan arah dorong terbukti. Sinkronisasi video-telemetry mencocokkan snapshot telemetry terdekat dengan timestamp frame di dalam `mavlink.telemetry_sync_tolerance_s`; ini bukan sinkronisasi hardware, sehingga latensi kamera dan autopilot tetap harus diukur. Kontak finish masih ditaksir dari geometri bounding box/jarak monokular; tidak ada sensor kontak. Kamera mencoba reconnect sesuai `camera.reconnect_attempts`, tetapi bila tetap gagal sistem stop aman. MAVLink mencoba reconnect terbatas sekali saat heartbeat hilang; bila gagal, sistem SAFE_STOP dan menyerahkan failsafe ke Pixhawk. Deteksi/persepsi/FSM tetap satu main thread meski kamera dan MAVLink berjalan terpisah. Manual takeover software memerlukan konfigurasi kanal transmitter yang benar. Nilai HSV, obstacle, gain PD, dan kecepatan belum terkalibrasi untuk perahu; pengujian SITL, bench, serta uji air bertahap wajib dilakukan sebelum operasi.