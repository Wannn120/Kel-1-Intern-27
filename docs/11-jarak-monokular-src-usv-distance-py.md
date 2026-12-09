# 11. Jarak monokular — `src/usv/object_detection/distance.py`

> Bagian 11 dari 23 · [Daftar isi](README.md)

Model pinhole dari tinggi bounding box:

- `focal_length_px(frame_width_px, horizontal_fov_deg)` →
  `(W/2) / tan(FOV/2)`.
- `estimate_distance_m(pixel_height, real_height_m, focal_px)` →
  `focal·real_height / pixel_height` (None bila input tidak valid).
- `detection_distance_m(detection, frame_width_px, camera, mission)`:
  - tinggi nyata per label dari `mission.buoy_real_height_m` (fallback
    `buoy_default_height_m`);
  - focal dari `camera.focal_length_px` (diskalakan dari `focal_reference_width`)
    atau dari `camera.horizontal_fov_deg`.

Estimasi ini bukan pengukuran sensor langsung. Akurasinya bergantung pada
kalibrasi focal length/FOV, tinggi nyata buoy, pose kamera, dan box yang
terdeteksi. Bounding box tetap menjadi sinyal visual utama.

`detection_distances(...)` menghitung nilai untuk label HUD/log. Keputusan FSM
yang memakai ambang jarak hanya aktif bila `mission.use_metric_distance: true`.
Pengendali memakai estimasi jarak bila tersedia untuk mengurangi throttle dan
menambah gain steering pada objek dekat, terlepas dari flag ambang jarak FSM
tersebut. Adaptasi ini dibatasi PWM minimum/maksimum dan bukan pengendali
kecepatan tertutup. Jangan mengaktifkan ambang jarak FSM sebelum kalibrasi dan
validasi.

---


← [Zona horizontal — `src/usv/object_detection/zones.py`](09-zona-horizontal-src-usv-zones-py.md) · [Tracker Kalman — `src/usv/object_detection/tracking.py`](12-tracker-kalman-src-usv-tracking-py.md) →
