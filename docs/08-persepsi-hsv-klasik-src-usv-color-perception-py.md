# 8. Persepsi HSV klasik — `src/usv/color_perception.py`

> Bagian 8 dari 23 · [Daftar isi](README.md)

`HSVColorDetector(config)`:

- Validasi `morphology_kernel` (ganjil) dan `blur_kernel`.
- CLAHE opsional pada channel V.
- `_prepare(frame)`: crop ROI atas (`roi_top_ratio`), blur opsional, BGR→HSV,
  deteksi **overexposed** (`max_mean_v` atau fraksi piksel ≥ `bright_v` >
  `max_bright_fraction`), lalu CLAHE bila aktif. Mengembalikan `(hsv, y_offset, overexposed)`.
- `detect(frame)`:
  - Set `last_frame_rejected`; bila overexposed → kembalikan `[]`.
  - Untuk tiap label: gabung mask `cv2.inRange` semua rentang, opening+closing,
    `findContours`, filter luas min/maks.
  - `_buoy_quality`: circularity `4πA/P²` ≥ `minimum_circularity`, rasio aspek
    dalam `aspect_min..aspect_max`.
  - `_square_quality` (label `sy`): `approxPolyDP` 4 sudut, error aspek ≤
    `maximum_aspect_error`, solidity ≥ `minimum_solidity`.
  - Confidence = `0.35 + 0.64·quality` (maks 0.99), offset `y` dikembalikan.

---


← [Persepsi OpenVINO — `src/usv/perception.py`](07-persepsi-openvino-src-usv-perception-py.md) · [Zona horizontal — `src/usv/zones.py`](09-zona-horizontal-src-usv-zones-py.md) →
