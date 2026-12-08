# 7. Persepsi OpenVINO — `src/usv/perception.py`

> Bagian 7 dari 23 · [Daftar isi](README.md)

`OpenVinoDetector(model_path, input_size, confidence, nms_iou)`:

- `detect(frame)`:
  1. Resize dengan rasio aspek tetap dan padding abu-abu (letterbox) ke
     `input_size×input_size`; konversi salinan BGR→RGB, HWC→CHW, normalisasi `/255`.
  2. Inferensi CPU (`compiled`).
  3. Decode output: transpose bila perlu, validasi 9 nilai per kandidat
     (4 box + 5 skor). Skor di luar [0,1] dilewatkan sigmoid.
  4. Ambil kelas skor tertinggi; buang di bawah `confidence` (default 0.10,
     sama dengan contoh Ultralytics pengguna).
  5. Konversi box dengan membuang padding dan membalik skala letterbox ke
     frame sumber, lalu clamp ke batas frame.
  6. NMS per kelas (`cv2.dnn.NMSBoxes`, ambang IoU default 0.70, sama dengan
     default Ultralytics) → daftar
     `Detection`.

Urutan kelas tetap `("be","bg","bk","br","sy")`. Bila ekspor model berubah,
verifikasi ulang urutan kelas, dimensi I/O, dan aktivasi skor.
Konversi BGR→RGB hanya diterapkan ke tensor inferensi; frame asli untuk HUD
dan rekaman tidak diubah warnanya.

---


← [Hardware — `src/usv/hardware.py`](06-hardware-src-usv-hardware-py.md) · [Persepsi HSV klasik — `src/usv/color_perception.py`](08-persepsi-hsv-klasik-src-usv-color-perception-py.md) →
