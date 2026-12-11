# Catatan Aktivitas Proyek

Dokumen ini merangkum percakapan dan perubahan penting pada proyek USV sampai
11 Desember 2026. Rincian implementasi tetap tersedia di `docs/` dan riwayat
kode lengkap dapat dilihat melalui Git.

## Ringkasan kebutuhan

Proyek mengendalikan kapal untuk melewati tiga gate `bg`-kiri/`br`-kanan,
memutari buoy hitam (`bk`) dari sisi kanan, memotret objek `sy`, kemudian
mencari dan mencapai buoy finish (`be`). Pengguna meminta model terlatih
OpenVINO benar-benar digunakan, target navigasi diperbaiki, replay dapat
dipreview dan disimpan sebagai video yang kompatibel, output lokal diabaikan
Git, serta dokumentasi penggunaan dan pembagian kerja tim.

## Catatan percakapan dan perubahan

### Model deteksi dan kalibrasi

- Arsip model `.zip` perlu diekstrak terlebih dahulu; backend OpenVINO membaca
  model hasil ekstraksi, yaitu pasangan file `.xml` dan `.bin`, bukan ZIP.
- Backend default menggunakan model OpenVINO terlatih melalui Ultralytics.
  HSV merupakan pilihan backend alternatif, bukan pengganti model default.
- Confidence dan preprocessing OpenVINO diselaraskan dengan cara inferensi
  pembanding. Confidence rendah meningkatkan recall namun dapat menambah
  false positive.
- Kalibrasi HSV dicoba terhadap rekaman dan anotasi yang tersedia. Karena
  false positive dan hasil antarrekaman belum konsisten, nilai percobaan HSV
  tidak diperlakukan sebagai kalibrasi produksi.

### Alur navigasi misi

- FSM misi mencakup preflight, tiga gate, pendekatan dan lintasan kanan `bk`,
  busur kiri/pencarian `be`, pengambilan foto `sy`, pendekatan finish, dan
  berhenti pada kontak finish.
- Pemilihan gate menggunakan pasangan `bg` di kiri dan `br` di kanan. Target
  gate adalah titik tengah pasangan; pasangan aktif dipertahankan sementara
  agar deteksi yang hilang sesaat tidak langsung memindahkan target ke gate
  lain.
- Target `bk` pada pendekatan ditafsirkan sebagai posisi buoy yang diinginkan
  dalam gambar. Titik kemudi diarahkan ke jalur di sebelah kanannya.
- Setelah `bk` terkonfirmasi keluar/hilang, kapal mengikuti waypoint kiri
  (garis target kuning) saat mencari `sy` dan `be`. Ketika `be` terdeteksi,
  target mengikuti `be`. Pencarian memiliki batas waktu dan berakhir aman jika
  target finish tidak ditemukan.
- Foto `sy` menggunakan burst dan memilih frame paling tajam yang memenuhi
  kriteria ukuran/aspek/margin.
- Pengendali memakai PD (tanpa komponen integral), pembatas perubahan PWM,
  heading hold saat tahap yang sesuai, dan penyesuaian kecepatan berdasarkan
  error, objek dekat, confidence, dan state misi.

### Preview, video, dan output lokal

- Replay dapat menampilkan preview secara langsung (`--display`) dan
  menyimpan video beranotasi (`--save-video`) dalam satu proses.
- Jalur video keluaran memakai H.264/AVC MP4 melalui helper bersama.
- Folder `/output/` ditambahkan ke `.gitignore`; log lama yang sebelumnya
  dilacak dikeluarkan dari Git index/repository, sementara hasil replay tetap
  dapat disimpan lokal.
- HUD menampilkan state, target, error posisi, deteksi, dan informasi kontrol
  yang relevan untuk meninjau arah navigasi.

### Dokumentasi dan kerja tim

- Dokumentasi FSM, tools, konfigurasi, HUD/video, dan panduan operasi
  diperbarui seiring perubahan perilaku.
- Dibuat `rancangantugas.md` dengan pembagian tiga area kerja, nama branch
  `team/orang-1-perception`, `team/orang-2-navigation`, dan
  `team/orang-3-integration`, daftar file, perintah tes, serta langkah commit,
  push, dan Pull Request.
- `README.md` ditautkan ke rancangan tugas tersebut.

## Validasi yang tercatat

- Suite tes lengkap terakhir: **97 passed** (`python -m pytest -q`).
- Replay OpenVINO terakhir memakai `video/lintasan.mp4` dan menghasilkan:
  - 1088 frame, 3/3 gate terlewati, foto `sy` diambil.
  - Transisi sampai `S3_CONTACT_STOP`.
  - Video keluaran terverifikasi sebagai H.264/AVC (`h264`, tag `avc1`).
- Replay dan unit test bersifat offline; keduanya tidak membuktikan arah kemudi,
  konfigurasi kanal, respons fisik, atau keselamatan kapal di air. Uji SITL,
  bench, dan uji air tetap diperlukan sebelum aktuator digunakan.

## Commit yang sudah di-push

| Commit | Ringkasan |
|---|---|
| `b323fe7` | Perbaikan navigasi misi, replay, output video, dokumentasi, dan pembersihan log output terlacak. |
| `9ec6fd3` | Penambahan rancangan pembagian tugas tiga orang dan tautannya di README. |

Kedua commit tersebut tercatat atas nama akun Git pengguna `Wannn120`.
Perubahan lokal yang belum di-commit tidak termasuk dalam catatan commit di
atas; periksa `git status` untuk keadaan worktree terbaru.

## Pembaruan 9 Desember 2026

### Kontak finish dan kontrol adaptif

- Tahap `S3_APPROACH_BE` sekarang tidak menganggap kotak `be` yang besar,
  menyentuh tepi frame, atau memenuhi ambang jarak sebagai perintah berhenti.
  Sinyal tersebut hanya menandai bahwa kapal sudah dekat; kapal tetap mengarah
  ke `be` dan terus maju.
- Setelah pendekatan dekat, posisi `be` terakhir dipertahankan selama deteksi
  hilang sementara. Misi selesai dan throttle menjadi netral setelah `be`
  tidak muncul dalam deteksi fresh selama `finish_lost_frames`. Hilangnya `be`
  sebelum tahap dekat tidak dianggap finish.
- Kontrol menggunakan estimasi jarak monokular dari tinggi bounding box.
  Objek makin dekat menurunkan throttle ke batas `speed.minimum_pwm` dan
  meningkatkan gain steering; objek jauh memakai PWM dasar tahap dan steering
  yang lebih lembut. Batas PWM tetap mencegah reverse.
- Nilai `control.adaptive_near_distance_m`, `adaptive_far_distance_m`,
  `near_object_steering_gain`, dan `far_object_steering_gain` dapat diatur;
  konfigurasi memvalidasi urutan jarak dan gain. Estimasi jarak tetap perlu
  kalibrasi tinggi buoy dan FOV/focal kamera, dan belum mewakili kendali
  kecepatan m/s tertutup.
- Dokumentasi FSM, kontrol, konfigurasi, dan panduan operasi diperbarui.
  Verifikasi: **128 tes lulus** melalui `.\usv.cmd test -q` dan
  `git diff --check` bersih.

### Shortcut menjalankan tool

- Ditambahkan dispatcher `scripts/usv_cli.py`, `scripts/usv.sh`, dan pintasan
  Windows root `usv.cmd`. Nama tool singkat: `run`, `replay`, `dummy`,
  `sitl`, `live`, `check`, `record`, `hsv`, `tune`, dan `test`.
- Contoh Windows: `.\usv.cmd sitl --enable-actuators` atau
  `.\usv.cmd replay --video video\lintasan.mp4 --save-video`.
  Contoh Linux: `scripts/usv.sh replay --video video/lintasan.mp4 --save-video`.
- PowerShell script launcher awal terhalang execution policy lokal; diganti
  dengan `.cmd` + dispatcher Python tanpa mengubah policy sistem. Launcher
  mengatur `PYTHONPATH` dan meneruskan opsi ke tool asal; flag
  `--enable-actuators`, preflight, serta prompt operator tetap diperlukan.
  Launcher tidak ARM otomatis dan runner replay aktuator tetap dibatasi ke
  SITL sesuai aturan tool.
- README dan dokumentasi cara menjalankan tools diperbarui agar memakai alias
  singkat tersebut.
- Launcher Windows teruji di PowerShell/CMD, termasuk penerusan help replay
  dan SITL, serta eksekusi seluruh tes. Launcher Linux disediakan; Bash tidak
  tersedia di lingkungan Windows ini sehingga belum diuji di sini.

### Git dan publikasi

- Perubahan refactor paket `src/usv`, tes, konfigurasi, dan dokumentasi
  dipublikasikan sebagai satu keadaan terintegrasi pada branch `main`.
- Commit integrasi tersebut adalah `ab2b665`
  (`refactor: integrate USV package and tool launchers`), berhasil di-push
  fast-forward ke `origin/main`.
- Hanya `main` yang diperbarui untuk integrasi ini. Branch remote
  `feature/*`, `feature/plan-alignment`, `feature/recovery`, dan
  `missionPlanner` tidak ditimpa atau disamakan massal dengan `main`;
  tidak ada force-push.
- Commit menggunakan identitas lokal Git repository yang sudah terkonfigurasi
  untuk akun `Wannn120` (`ridwansuryapamuji@gmail.com`), bukan identitas
  kontributor lain. Cache Python diabaikan Git; model, video sumber, folder
  output, dan folder referensi lokal tidak ikut ditambahkan tanpa kebutuhan
  eksplisit.

### Panduan run dan integrasi branch

- Ditambahkan [how to run.md](<how to run.md>) dengan instruksi setup dan
  alias Windows/Linux untuk semua CLI, termasuk dry-run, replay, diagnostics,
  SITL, dan kamera live. README menautkan ke panduan tersebut.
- Perubahan panduan dipisah ke branch `docs/how-to-run-guide`, berisi scope
  dokumentasi ini saja, lalu diintegrasikan ke `main` dengan fast-forward.
- Branch fitur remote yang diperiksa adalah ancestor dari `main` dan tidak
  memiliki commit unik di depan `main`. Branch tersebut tidak ditimpa,
  dihapus, atau diberi salinan commit `main`; tetap menjadi branch kerja lama.
- Commit dan push dilakukan hanya dengan identitas Git repo milik `Wannn120`.

### Deadline discovery MAVLink otomatis

- Discovery `mavlink.connection: auto` kini memiliki budget total
  `discovery_timeout_s` sebesar 5 detik secara default. Timeout per kandidat
  tetap dibatasi `probe_timeout_s` (0,8 detik), lalu disesuaikan dengan sisa
  waktu total.
- Percobaan TCP otomatis menonaktifkan retry internal pymavlink agar urutan
  serial → TCP SITL → UDP tetap terkendali oleh deadline yang sama. Koneksi
  eksplisit tetap hanya mencoba endpoint yang dikonfigurasi.
- Dokumentasi panduan MAVLink, discovery, hardware, referensi konfigurasi,
  serta tes konfigurasi dan fallback/deadline diperbarui.

### Menjaga waktu video saat SITL replay

- Replay kontrol sebelumnya membaca setiap frame walau inferensi berjalan lebih
  lambat dari FPS video. Pada rekaman 30 FPS, runtime log terukur sekitar 49,6
  detik untuk output video 36,3 detik; ini membuat RC command pada SITL bertahan
  lebih lama daripada waktu sumber dan hasil jalur berubah antar perangkat.
- `VideoFileFrames` sekarang mengikuti clock media dan melewati frame yang
  sudah terlambat, mempertahankan timestamp media untuk sinkronisasi telemetry.
  Tool `replay` tetap menjadi pilihan untuk analisis yang harus memproses semua
  frame tanpa mengejar waktu nyata.
- Ditambahkan tes clock sintetis untuk memastikan frame terlambat dilewati dan
  playback tidak tertunda oleh kecepatan inferensi.

### Menyamakan laju kontrol antar perangkat

- Loop kamera/persepsi/kontrol dibatasi `perception.control_rate_hz` (default
  10 Hz), sehingga PC lebih cepat tidak menghasilkan lebih banyak langkah FSM
  dan PC lebih lambat tidak dapat diam-diam memperpanjang misi dengan kendali
  yang terus berjalan pada tempo rendah.
- Saat aktuator aktif, tiga siklus berturut-turut yang melebihi 1,5 periode
  kontrol memicu `SAFE_STOP`; ambang ini mencegah NUC yang tidak mencapai laju
  minimum melanjutkan jalur yang tidak dapat dibandingkan.
- Panduan menjalankan benchmark dry-run video dan kamera pada Intel NUC sebelum
  aktuator diaktifkan; hasil lintasan fisik identik tetap tidak dijamin.

### Menjelaskan parameter dan bagian kontrol penting

- Parameter operasi baru tetap dideklarasikan di `config/default.yaml`, bukan
  tersebar sebagai tuning magic number di kode. Variabel lokal diinisialisasi
  saat nilainya tersedia agar tidak memakai deklarasi kosong yang menyamarkan
  urutan/kelengkapan inisialisasi Python.
- Ditambahkan docstring dan komentar ringkas pada scheduler kontrol,
  penghitung overrun, replay media-clock, discovery MAVLink, validasi parameter,
  dan tes yang menjelaskan kontrak keselamatan/perilakunya.

### Memperbaiki SITL replay yang berhenti sebelum misi

- Log `run_20261209_151252.csv` berhenti pada baris pertama karena
  `camera frame timeout/read failed`; umur frame 1073 ms melewati batas 300 ms.
- Penyebabnya, playback media-clock sudah berjalan sejak sumber video dibuka,
  termasuk saat warm-up model, preflight MAVLink, dan menunggu operator menekan
  Enter. Pembacaan frame pertama misi menjadi stale/EOF lalu failsafe dengan
  benar menghentikan output.
- Video replay kini di-rewind dan media-clock di-reset tepat setelah preflight
  dan konfirmasi operator, sebelum timer misi mulai. Frame timeout tidak
  dilonggarkan. Ditambahkan tes untuk rewind berhasil dan kegagalan rewind.
- Verifikasi dry-run menemukan decoder kadang tertinggal dari media schedule;
  timestamp frame kini memakai waktu delivery aktual, sehingga failsafe mengukur
  umur frame yang diproses, bukan selisih terhadap deadline media yang lampau.
  Ditambahkan tes untuk keterlambatan decoder.
- Dry-run integrasi setelah reset berhasil memulai misi dan mendeteksi gate;
  kemudian satu inferensi 464 ms melampaui watchdog frame 300 ms. Ini adalah
  kondisi keterlambatan komputasi yang nyata, sehingga SAFE_STOP dipertahankan
  dan bukan disamarkan dengan memperbesar timeout.

## Pembaruan 11 Desember 2026

### Takeover kemudi lewat remote control (transmitter)

Tujuan: pilot dapat mengambil alih kemudi dan throttle dari remote control saat
misi otomatis berjalan. Penyebab takeover sebelumnya tidak berfungsi: kode
deteksi sudah ada, tetapi `mavlink.operator_override_channel` bernilai `null`
sehingga switch tidak pernah dipantau. Stik kemudi/throttle sendiri tidak dapat
dipakai sebagai pemicu karena RC override dari companion computer menggantikan
input kanal 1 dan 3 di autopilot (nilai itu juga yang dilaporkan lewat
`RC_CHANNELS`); pemicunya harus switch pada kanal lain.

File yang diubah:

- `config/default.yaml`
  - `mavlink.operator_override_channel` diubah dari `null` menjadi `7`.
    Nomor kanal ini asumsi awal dan harus disesuaikan dengan switch fisik di
    transmitter. `operator_override_pwm` tetap 1800. Validasi di
    `core/config.py` tidak diubah; kanal takeover tetap tidak boleh sama dengan
    kanal steering/throttle.
- `src/usv/hardware/devices.py` (`MavlinkLink`)
  - `_service_loop`: bila switch takeover terbaca, thread pengirim RC langsung
    menandai `_released`, mengirim `release_rc()`, lalu berhenti. Sebelumnya
    pelepasan menunggu loop utama yang dapat tertahan inferensi/kamera.
  - `_read_messages`: nilai kanal takeover hanya dianggap aktif bila berada di
    rentang PWM valid (800-2200) dan >= `operator_override_pwm`. Nilai 0 atau
    65535 (kanal tidak tersedia) tidak lagi memicu takeover palsu.
  - `_request_rc_stream` (baru) dipanggil dari `_open_connection` setelah
    heartbeat: meminta `RC_CHANNELS` 20 Hz lewat `MAV_CMD_SET_MESSAGE_INTERVAL`.
    Hanya dikirim bila kanal takeover dikonfigurasi dan bersifat best-effort
    (kegagalan tidak membatalkan koneksi).
  - `release_rc`: paket override nol dikirim 3 kali (jeda 20 ms) agar satu paket
    yang hilang di link telemetry tidak menahan override terakhir.
  - `hand_over_control`: tidak lagi return awal bila sudah `_released`; tetap
    menghentikan thread layanan, tetapi tidak mengirim rilis dua kali.
  - `poll_telemetry`: membaca pesan sendiri bila thread layanan tidak ada atau
    sudah berhenti, sehingga telemetry tidak basi setelah takeover.
- `tests/test_mavlink_service.py`: ditambahkan empat tes, yaitu takeover dari
  thread layanan menghentikan override, nilai kanal 0/65535 diabaikan, switch di
  bawah ambang tidak memicu takeover, dan stream `RC_CHANNELS` hanya diminta
  bila kanal takeover dikonfigurasi.

Perilaku yang tidak berubah: takeover melepas kemudi dan throttle sekaligus,
bersifat permanen sampai program dijalankan ulang, dan `main.py` tetap mengubah
misi ke `SAFE_STOP` serta menolak start bila switch sudah aktif saat preflight.

Status verifikasi: tes baru dan suite lengkap **belum dijalankan** setelah
perubahan ini. Jalankan `.\usv.cmd test -q` lebih dulu. Sebelum uji air, cek
nilai `RC input PWM` kanal switch dengan `.\usv.cmd check` (balik switch dan
pastikan nilainya naik >= 1800), lalu uji di SITL atau di darat tanpa propeller.
Unit test memakai koneksi palsu, sehingga tidak membuktikan respons autopilot
atau kapal yang sebenarnya.
