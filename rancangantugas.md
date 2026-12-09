# Rancangan Pembagian Tugas Tim USV

Dokumen ini membagi pekerjaan menjadi tiga area dengan kepemilikan file yang
jelas agar perubahan tidak saling menimpa. Semua branch dimulai dari `main`;
tidak ada anggota yang mengerjakan langsung di `main`.

## Aturan kerja bersama

1. Sebelum mulai, pastikan `main` sudah terbaru dan buat branch tugas sendiri.
2. Edit file yang menjadi tanggung jawab saja. Jika butuh mengubah file anggota
   lain, hubungi pemiliknya dan sepakati perubahan sebelum mengedit.
3. Jangan commit model, video sumber, isi `output/`, cache `__pycache__/`, atau
   kredensial. Artefak replay tersimpan lokal dan `output/` diabaikan Git.
4. Jalankan tes area sendiri sebelum push. Jangan abaikan kegagalan tes.
5. Push ke branch tugas dan buat Pull Request ke `main`. Minta anggota lain
   meninjau; jangan force-push ke `main`.
6. Untuk setiap Pull Request, tulis ringkasan, file yang berubah, hasil tes,
   serta risiko atau pekerjaan lanjutan.

## Pembagian tugas

| Anggota | Fokus | Branch | File utama |
|---|---|---|---|
| Orang 1 | Deteksi objek dan tracking | `team/orang-1-perception` | `src/usv/object_detection/` |
| Orang 2 | Navigasi misi dan kendali kapal | `team/orang-2-navigation` | `src/usv/control_boat/`, `src/usv/object_detection/distance.py` |
| Orang 3 | Integrasi perangkat, konfigurasi, HUD/tools, dan dokumentasi | `team/orang-3-integration` | `src/usv/main.py`, `src/usv/hardware/`, `src/usv/core/config.py`, `src/usv/visualization/`, `src/usv/tools/`, `config/`, `docs/`, `README.md` |

Tes mengikuti area kodenya: Orang 1 mengutamakan tes perception/tracking,
Orang 2 tes mission/control/distance, dan Orang 3 tes config/main/MAVLink/
ports/safety/tools serta dokumentasi terkait. File tes boleh ditambahkan atau
diedit sesuai area pemilik; jangan mengubah tes area lain tanpa koordinasi.

### Orang 1 — Persepsi dan tracking

- Validasi kelas `be`, `bg`, `bk`, `br`, dan `sy`, confidence, preprocessing,
  serta fallback HSV.
- Pastikan deteksi beberapa objek dengan label sama tetap tersedia untuk
  pemilihan gate dan navigasi.
- Periksa perilaku tracker saat deteksi hilang sementara dan saat objek baru
  muncul.
- Buat atau perbarui tes di `tests/test_perception.py`,
  `tests/test_color_perception_zones.py`, dan tes tracking yang relevan.
- Laporkan bila usulan perubahan memerlukan perubahan konfigurasi atau FSM;
  jangan mengubah file lintas area tanpa persetujuan pemilik.

### Orang 2 — Navigasi dan kendali

- Rawat FSM tahapan gate, melewati kanan `bk`, waypoint kiri, pencarian `be`,
  foto `sy`, dan finish.
- Pastikan target-x yang tampil di HUD konsisten dengan target yang dikirim ke
  pengendali; uji kasus deteksi hilang, false positive, dan batas waktu.
- Rawat pengendali PD, pembatas perubahan PWM, dan estimasi jarak/geometri.
- Buat atau perbarui tes di `tests/test_mission.py`, `tests/test_control.py`,
  dan `tests/test_distance.py`.
- Minta Orang 3 meninjau perubahan nilai `config/` sebelum menambah atau
  mengubah parameter. Jangan mengaktifkan aktuator untuk pengujian.

### Orang 3 — Safety dan integrasi

- Rawat preflight, watchdog/recovery, geofence, MAVLink, port fallback, dan
  integrasi loop aplikasi. Pertahankan dry-run sebagai perilaku default.
- Rawat validasi konfigurasi, YAML, CLI/replay/recorder, serta dokumentasi cara
  setup, menjalankan, menguji, dan troubleshooting; rawat juga overlay/HUD.
- Pastikan contoh perintah dan dokumentasi sesuai perilaku kode yang benar-benar
  diuji.
- Buat atau perbarui tes `tests/test_config.py`, `tests/test_main.py`,
  `tests/test_mavlink_service.py`, `tests/test_ports.py`,
  `tests/test_tracking_safety.py`, `tests/test_overlay.py`,
  `tests/test_pid_tuner.py`, `tests/test_progress.py`,
  `tests/test_video_output.py`, serta tes tools yang relevan.
- Replay video tidak membuktikan keselamatan kapal fisik. Catat uji SITL,
  bench, atau uji air secara terpisah; jangan mengirim RC override tanpa
  prosedur dan persetujuan operator.

## Pengujian

Jalankan dari root repository. Pada Windows PowerShell:

```powershell
.\usv.cmd test -q
```

Tes terarah sebelum tes lengkap:

```powershell
# Orang 1
.\usv.cmd test -q tests/test_perception.py tests/test_color_perception_zones.py

# Orang 2
.\usv.cmd test -q tests/test_mission.py tests/test_control.py tests/test_distance.py

# Orang 3
.\usv.cmd test -q tests/test_config.py tests/test_main.py tests/test_mavlink_service.py tests/test_ports.py tests/test_tracking_safety.py
```

Setelah unit test lulus, jalankan replay offline (tidak mengontrol aktuator).
Perintah ini menggunakan model OpenVINO yang sudah ada di repository:

```powershell
.\usv.cmd replay --video video\lintasan.mp4 --backend openvino --output output\replay-orang-N --save-video
```

Ganti `N` dengan nomor anggota. Periksa `summary.json`, `transitions.csv`,
`replay.csv`, dan `annotated.mp4`: target harus masuk akal, gate harus
terhitung sesuai rekaman, foto `sy` harus sesuai kondisi, dan misi harus
mencapai state akhir yang diharapkan. Untuk preview interaktif, tambahkan
`--display`. Jangan commit file di `output/`.

Sebelum merge, ketua/integrator menjalankan `.\usv.cmd test -q` pada branch
integrasi. SITL Mission Planner, bench, dan uji air dilakukan terpisah dengan
operator; jangan menganggap replay sebagai pengganti pengujian tersebut.

## Cara membuat branch, commit, dan push

Setiap anggota sebaiknya memakai clone/worktree sendiri agar checkout branch
tidak mengganggu pekerjaan anggota lain. Contoh berikut memakai PowerShell.

### 1. Clone repository (sekali saja)

```powershell
cd D:\Project
git clone https://github.com/Wannn120/Kel-1-Intern-27.git Intern-BUV-orang-N
cd D:\Project\Intern-BUV-orang-N
```

Ganti `N` dengan nomor anggota.

### 2. Atur identitas Git

Gunakan nama dan email GitHub milik anggota yang benar agar commit tercatat
sebagai kontributor yang tepat. Atur hanya untuk repository ini:

```powershell
git config user.name "Nama GitHub anggota"
git config user.email "Email GitHub anggota"
```

Jangan memakai identitas atau token orang lain, dan jangan memasukkan token ke
dalam dokumen, kode, atau URL remote.

### 3. Buat branch dari `origin/main`

Jalankan satu baris yang sesuai:

```powershell
git fetch origin
git switch -c team/orang-1-perception origin/main
```

Orang 2:

```powershell
git fetch origin
git switch -c team/orang-2-navigation origin/main
```

Orang 3:

```powershell
git fetch origin
git switch -c team/orang-3-integration origin/main
```

Jika branch tugas sudah pernah dibuat, lanjutkan dengan:

```powershell
git switch nama-branch-kamu
git pull --ff-only origin nama-branch-kamu
```

### 4. Periksa perubahan, tes, lalu commit

```powershell
.\usv.cmd test -q
git status --short
git diff
```

Pastikan hanya file tugas yang berubah. Tambahkan file secara spesifik, bukan
`git add .`, terutama karena video dan cache lokal dapat berubah saat tes:

```powershell
git add src/usv/file-yang-diubah.py tests/test_file-yang-diubah.py
git commit -m "area: ringkasan perubahan"
```

Contoh subject: `mission: ikuti waypoint kiri setelah bk clear`.

### 5. Push branch dan buat Pull Request

```powershell
git push -u origin nama-branch-kamu
```

Di GitHub buat Pull Request dengan **base `main`** dan **compare branch tugas
kamu**. Cantumkan hasil tes dan replay serta minta review. Setelah disetujui,
integrator melakukan merge lewat GitHub; anggota tidak perlu mendorong langsung
ke `main`.

Jika `main` berubah sebelum Pull Request di-merge, perbarui branch dengan
instruksi tim. Jangan gunakan `git push --force`; jika ada konflik, selesaikan
bersama pemilik file yang konflik, jalankan ulang tes, lalu push normal.

## Urutan integrasi yang disarankan

1. Orang 1 menyelesaikan kontrak output deteksi/tracking dan memberi tahu Orang 2
   bentuk data yang tersedia.
2. Orang 2 menyelesaikan perilaku FSM/kendali menggunakan API tersebut.
3. Orang 3 memeriksa konfigurasi, safety, CLI, dan dokumentasi terhadap kode
   gabungan.
4. Integrator meninjau ketiga Pull Request, menyelesaikan konflik secara
   eksplisit, menjalankan suite penuh dan replay, lalu merge ke `main`.

Urutan ini tidak mengharuskan Orang 2 menunggu semua perubahan Orang 1: API
`Detection` yang sudah ada dapat dipakai. Jika ada perubahan API, koordinasikan
sebelum merge agar semua branch menggunakan kontrak yang sama.
