# 13. FSM misi — `src/usv/control_boat/mission.py`

> Bagian 13 dari 23 · [Daftar isi](README.md)

`MissionController(config)` menyimpan state, counter gate, flag foto, heading
black, posisi, dan daftar transisi.

**Helper**
- `_transition(state, now, reason)` mencatat `MissionTransition` bila berubah.
- `_largest(detections, label)` box terluas per label.
- `_gate_pair(detections)` memilih pasangan bg–br terdekat yang konsisten ukuran
  dan posisi vertikalnya, hanya untuk `bg.center_x < br.center_x`. Pasangan aktif
  dilacak terpisah dari gate berikutnya agar buoy gate lain yang tetap terlihat
  tidak mencegah penghitung bertambah.
- `_square_sharpness` memvalidasi margin, aspek, luas, dan variance of Laplacian.
- `_capture_square_burst` menyimpan burst `photo_burst_frames`, pilih frame
  tertajam, tulis `photo_sy_*.jpg` + `*_overlay.jpg`.
- `_maybe_capture_square` hanya memicu bila `sy` segar (bukan tracked) dan foto
  belum diambil (`photo_taken` latch).
- `_confirm_blue` menghitung konfirmasi `be` segar berturut-turut.
- `_distance_to` / `_metric_near` estimasi jarak + ambang metrik opsional.

**State dan transisi**

| State | Aksi | Transisi |
| --- | --- | --- |
| `PREFLIGHT` | Menunggu hasil pemeriksaan perangkat dari `main.py`; tidak mengeluarkan perintah maju | preflight lulus → `S1_GATES`; gagal → `ABORT` |
| `ABORT` | State terminal untuk preflight gagal | — |
| `S1_GATES` | Pilih pasangan bg-kiri/br-kanan. Beri offset terukur di dalam celah: gate 1 ke kanan, gate 2 ke kiri, gate 3 ke kanan; batas celah menjaga target tidak melewati buoy. Jika hanya satu marker terlihat, jaga bg sekitar x=236 atau br sekitar x=276 lalu terapkan offset yang sama. Pertahankan pasangan aktif saat deteksi sesaat hilang, konfirmasi gate mendekat dari deteksi fresh, lalu hitung saat pasangan aktif hilang beberapa frame. Kapal tidak memakai verifikasi GPS. | `gates_passed ≥ gates_required` → `S2_APPROACH_BK` |
| `S2_APPROACH_BK` | Perlakukan `black_buoy_target_x` (230 px) sebagai posisi `bk` yang diinginkan di gambar, bukan titik kemudi. Arahkan titik jalur aman di kanan `bk` agar buoy bergeser ke sisi kiri gambar; transisi dekat didasarkan pada box/estimasi jarak visual, bukan heading. | bk dekat → `S2_PASS_BK` |
| `S2_PASS_BK` | Pertahankan target visual sehingga `bk` berada di kiri jalur dan kapal melewatinya dari sisi kanan; saat deteksi hilang sementara, gunakan target visual terakhir. Pass hanya dihitung dari beberapa deteksi fresh berturut-turut di kiri garis keluar. Foto sy dimulai setelah pass terkonfirmasi. | bk terkonfirmasi keluar kiri + waktu minimum → `S2_ARC_TO_BE` |
| `S2_ARC_TO_BE` | Setelah melewati `bk`, pertahankan busur kiri visual sambil mencari `be`; begitu `be` terlihat, arahkan target kemudi langsung kepadanya. Foto sy diproses paralel dan heading kompas tidak dipakai runtime kamera. | be terkonfirmasi → `S3_APPROACH_BE`; batas waktu → `SEARCH` |
| `SEARCH` | Terus proses video dan maju lurus dengan throttle rendah selama pencarian terbatas. Bila `be` terdeteksi, arahkan target langsung kepadanya. Pencarian dibatasi `search_timeout_s`. | be terkonfirmasi → `S3_APPROACH_BE`; `search_timeout_s` → SAFE_STOP |
| `S3_APPROACH_BE` | Pusatkan be dan terus maju. Luas box, tepi bawah frame, atau ambang jarak hanya menandai pendekatan dekat; setelah itu target terakhir dipertahankan selama dropout singkat. | be hilang dari deteksi fresh selama `finish_lost_frames` setelah pendekatan dekat → `DONE` dan throttle netral; hilang sebelum dekat tidak menyelesaikan misi |
| `S3_CONTACT_STOP` | State kompatibilitas; throttle selalu netral | → `DONE` pada frame berikutnya |
| `DONE` / `SAFE_STOP` | Berhenti (terminal) | — |

`start()` mereset state run ke `PREFLIGHT`; `mark_preflight()` menetapkan hasil
pemeriksaan dan memindahkan misi yang gagal ke `ABORT`. `step(...)` menangani
timeout misi (`safety.max_mission_s`) → `safe_stop`. Runtime aplikasi
(`main.py`) selalu menghapus heading MAVLink sebelum memanggil FSM; jalur
heading opsional di kelas tidak aktif pada navigasi kamera live atau replay SITL.

---


← [Tracker Kalman — `src/usv/object_detection/tracking.py`](12-tracker-kalman-src-usv-tracking-py.md) · [Kontrol — `src/usv/control_boat/control.py`](14-kontrol-src-usv-control-py.md) →
