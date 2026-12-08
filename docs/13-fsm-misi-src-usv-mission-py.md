# 13. FSM misi — `src/usv/mission.py`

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
- `_gate_moved_enough` verifikasi GPS perpindahan minimum antar-gate.
- `_distance_to` / `_metric_near` estimasi jarak + ambang metrik opsional.

**State dan transisi**

| State | Aksi | Transisi |
| --- | --- | --- |
| `PREFLIGHT` | Menunggu hasil pemeriksaan perangkat dari `main.py`; tidak mengeluarkan perintah maju | preflight lulus → `S1_GATES`; gagal → `ABORT` |
| `ABORT` | State terminal untuk preflight gagal | — |
| `S1_GATES` | Pilih pasangan bg-kiri/br-kanan; arahkan titik tengah pasangan ke tengah frame. Pertahankan target pasangan aktif saat deteksi sesaat hilang dan batasi lompatan target saat berpindah gate. Konfirmasi pasangan aktif mendekat dari deteksi fresh berturut-turut, lalu hitung ketika pasangan aktif hilang beberapa frame, meski gate berikutnya masih terlihat; terapkan lockout dan verifikasi GPS bila tersedia. | `gates_passed ≥ gates_required` → `S2_APPROACH_BK` |
| `S2_APPROACH_BK` | Perlakukan `black_buoy_target_x` (230 px) sebagai posisi `bk` yang diinginkan di gambar, bukan titik kemudi. Arahkan titik jalur aman di kanan `bk` agar buoy bergeser ke sisi kiri gambar; simpan heading setelah box memenuhi ambang dekat pada beberapa frame segar (atau jarak metrik). | bk dekat → `S2_PASS_BK` |
| `S2_PASS_BK` | Maju dengan heading hold saat bk masih terlihat. Setelah bk hilang beberapa frame, ikuti waypoint visual ke kiri sambil menunggu waktu/jarak minimum; ambil burst foto sy dan simpan frame paling tajam bila box penuh, cukup besar, dan tajam. | bk terkonfirmasi keluar kiri/hilang + waktu/jarak minimum → `S2_ARC_TO_BE` |
| `S2_ARC_TO_BE` | Ikuti waypoint kiri dengan garis target kuning sampai be terlihat; konfirmasi be dan ambil foto sy bila valid. | be terkonfirmasi → `S3_APPROACH_BE`; heading melewati `arc_search_heading_deg` → `SEARCH` |
| `SEARCH` | Terus ikuti waypoint kiri sampai be terlihat; setelah terlihat, arahkan target ke be. Pencarian dibatasi `search_timeout_s`. | be terkonfirmasi → `S3_APPROACH_BE`; `search_timeout_s` → SAFE_STOP |
| `S3_APPROACH_BE` | Pusatkan be, turunkan throttle; foto sy paralel | luas box / tepi bawah / jarak metrik → `S3_CONTACT_STOP`; hilang setelah besar → `S3_CONTACT_STOP` |
| `S3_CONTACT_STOP` | Dorong `finish_push_s` | selesai → `DONE` |
| `DONE` / `SAFE_STOP` | Berhenti (terminal) | — |

`start()` mereset state run ke `PREFLIGHT`; `mark_preflight()` menetapkan hasil
pemeriksaan dan memindahkan misi yang gagal ke `ABORT`. `step(...)` menangani
timeout misi (`safety.max_mission_s`) → `safe_stop`.

---


← [Tracker Kalman — `src/usv/tracking.py`](12-tracker-kalman-src-usv-tracking-py.md) · [Kontrol — `src/usv/control.py`](14-kontrol-src-usv-control-py.md) →
