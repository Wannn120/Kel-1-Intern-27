# 11. Jarak monokular — `src/usv/distance.py`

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

Estimasi ini **opsional** (`mission.use_metric_distance`) dan hanya dipakai
sebagai ambang tambahan/penurunan throttle; bounding box tetap acuan utama.

---


← [Geometri dan dead reckoning — `src/usv/geo.py`](10-geometri-dan-dead-reckoning-src-usv-geo-py.md) · [Tracker Kalman — `src/usv/tracking.py`](12-tracker-kalman-src-usv-tracking-py.md) →
