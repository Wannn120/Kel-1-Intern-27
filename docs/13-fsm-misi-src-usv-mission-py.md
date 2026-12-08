# 13. FSM misi — `src/usv/mission.py`

> Bagian 13 dari 23 · [Daftar isi](README.md)

`MissionController(config)` menyimpan state, counter gate, flag foto, heading
black, posisi, dan daftar transisi.

**Helper**
- `_transition(state, now, reason)` mencatat `MissionTransition` bila berubah.
- `_largest(detections, label)` box terluas per label.
- `_gate_pair(detections)` memilih pasangan bg–br dengan skor
  `(area_bg+area_br) · size_similarity · vertical_score` (kedekatan + konsistensi
  tinggi/tepi bawah), hanya untuk `bg.center_x < br.center_x`.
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
| `S1_GATES` | Pilih pasangan gate terdekat; arahkan `x_mid` ke tengah bila mengapit pusat, jika tidak pakai acuan 236/276 px; konfirmasi kondisi dekat dari deteksi fresh berturut-turut, lalu hitung setelah hilang + lockout + verifikasi GPS | `gates_passed ≥ gates_required` → `S2_APPROACH_BK` |
| `S2_APPROACH_BK` | Jaga bk di `black_buoy_target_x` (230 px); simpan heading saat dekat (bbox atau metrik) | bk dekat → `S2_PASS_BK` |
| `S2_PASS_BK` | Maju dengan heading hold; foto sy paralel | bk keluar kiri / hilang + waktu/jarak → `S2_ARC_TO_BE` |
| `S2_ARC_TO_BE` | Busur kiri Ackermann; konfirmasi be; cek batas heading | be konfirmasi → `S3_APPROACH_BE`; heading melewati `arc_search_heading_deg` → `SEARCH` |
| `SEARCH` | Sweep kiri/kanan terbatas; konfirmasi be | be konfirmasi → `S3_APPROACH_BE`; `search_timeout_s` → SAFE_STOP |
| `S3_APPROACH_BE` | Pusatkan be, turunkan throttle; foto sy paralel | luas box / tepi bawah / jarak metrik → `S3_CONTACT_STOP`; hilang setelah besar → `S3_CONTACT_STOP` |
| `S3_CONTACT_STOP` | Dorong `finish_push_s` | selesai → `DONE` |
| `DONE` / `SAFE_STOP` | Berhenti (terminal) | — |

`start()` mereset state run ke `PREFLIGHT`; `mark_preflight()` menetapkan hasil
pemeriksaan dan memindahkan misi yang gagal ke `ABORT`. `step(...)` menangani
timeout misi (`safety.max_mission_s`) → `safe_stop`.

---


← [Tracker Kalman — `src/usv/tracking.py`](12-tracker-kalman-src-usv-tracking-py.md) · [Kontrol — `src/usv/control.py`](14-kontrol-src-usv-control-py.md) →
