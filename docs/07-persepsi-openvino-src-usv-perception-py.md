# 7. Persepsi OpenVINO — `src/usv/perception.py`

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

---


← [Hardware — `src/usv/hardware.py`](06-hardware-src-usv-hardware-py.md) · [Persepsi HSV klasik — `src/usv/color_perception.py`](08-persepsi-hsv-klasik-src-usv-color-perception-py.md) →
