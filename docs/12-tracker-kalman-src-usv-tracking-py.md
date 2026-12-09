# 12. Tracker Kalman — `src/usv/object_detection/tracking.py`

> Bagian 12 dari 23 · [Daftar isi](README.md)

`ObjectTracker(max_missing_frames, max_tracks_per_label)` memelihara beberapa
track per label:

- `_create_filter` membangun `cv2.KalmanFilter(8,4)` model constant velocity
  (state: cx, cy, w, h, vx, vy, vw, vh).
- `update(detections)`:
  1. Prediksi semua track.
  2. Hitung cost pencocokan track↔observasi (`_match_gate`, ambang berbasis
     ukuran), urutkan, cocokkan satu-satu (greedy).
  3. Track cocok → `correct`, reset `missing`, keluarkan `tracked=False`.
  4. Track tak cocok → `missing += 1`; selama ≤ `max_missing_frames` keluarkan
     prediksi `tracked=True` dengan confidence menurun; lewat itu dibuang.
  5. Observasi baru → buat track (selama < `max_tracks_per_label`).
- Menjaga dua gate/buoy berwarna sama tetap terpisah.

---


← [Jarak monokular — `src/usv/object_detection/distance.py`](11-jarak-monokular-src-usv-distance-py.md) · [FSM misi — `src/usv/control_boat/mission.py`](13-fsm-misi-src-usv-mission-py.md) →
