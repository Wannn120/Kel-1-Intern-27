# 7. Persepsi OpenVINO — `src/usv/object_detection/perception.py`

> Bagian 7 dari 23 · [Daftar isi](README.md)

`OpenVinoDetector(model_path, input_size, confidence, nms_iou)` memerlukan
pasangan OpenVINO IR `.xml` dan `.bin`, lalu memuat direktori model lewat
Ultralytics `YOLO(..., task="detect")`:

- `detect(frame)`:
  1. Panggil `YOLO.predict` dengan input frame asli (BGR), `imgsz`, `conf`,
     `iou`, dan `device="cpu"`; Ultralytics mengerjakan preprocessing,
     inferensi OpenVINO, decoding, dan NMS.
  2. Petakan `xyxy`, skor, dan indeks kelas hasil ke tipe internal `Detection`
     dengan urutan kelas `("be","bg","bk","br","sy")`, lalu clamp box ke frame.

Default confidence `0.10` dan IoU `0.70` mengikuti skrip pembanding pengguna.
Frame asli tidak dimodifikasi oleh inferensi dan digunakan kembali untuk HUD
serta rekaman.

Backend gabungan `openvino_hsv` memakai hasil model ini sebagai proposal utama.
Pasangan HSV berlabel sama yang cukup tumpang tindih digunakan untuk
memperhalus koordinat box, sedangkan proposal OpenVINO tanpa pasangan tetap
dipertahankan. Implementasi penggabungan ada di
`src/usv/object_detection/hybrid.py`.

---


← [Hardware — `src/usv/hardware/devices.py`](06-hardware-src-usv-hardware-py.md) · [Persepsi HSV klasik — `src/usv/object_detection/color_perception.py`](08-persepsi-hsv-klasik-src-usv-color-perception-py.md) →
