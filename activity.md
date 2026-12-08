# Catatan Aktivitas Proyek

Dokumen ini merangkum percakapan dan perubahan penting pada proyek USV sampai
8 Desember 2026. Rincian implementasi tetap tersedia di `docs/` dan riwayat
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
