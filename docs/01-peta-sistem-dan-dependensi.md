# 1. Peta sistem dan dependensi

> Bagian 1 dari 23 · [Daftar isi](README.md)

```
src/usv/
├── main.py                       (CLI, wiring, preflight, loop)
├── core/                         (config.py, types.py)
├── hardware/                     (devices.py, ports.py)
├── object_detection/
│   │   ├── perception.py       (YOLO/OpenVINO)
│   ├── color_perception.py (HSV)
│   ├── tracking.py, zones.py, distance.py
├── control_boat/
│   ├── mission.py (FSM)
│   ├── control.py (PD, throttle, PWM)
│   └── safety.py (recovery dan SAFE_STOP)
├── visualization/                (overlay.py, video_output.py)
└── runtime/                      (progress.py)

main.py → core + object_detection → control_boat → hardware
       └→ visualization/runtime
```

Diagram di atas menunjukkan modul dan dependensinya. Untuk melihat siklus data
dan keputusan kendali end-to-end, gunakan alur berikut:

```text
Kamera (frame terbaru)
   → detector (OpenVINO, HSV, atau OpenVINO+HSV)
   → Detection[] → Kalman tracker
   → estimasi jarak monokular (opsional untuk keputusan)
   → Mission FSM (state, target visual, speed_hint)
   → Safety/recovery (telemetry, target override, atau SAFE_STOP)
   → PD steering + throttle rules + PWM/slew limits
   → MAVLink/Pixhawk (hanya bila aktuator diaktifkan)
   → steering/throttle kapal → frame kamera berikutnya

Pixhawk → heading/speed/battery/heartbeat → mission dan safety
```

Dalam siklus frame, target visual berasal dari geometri objek pada gambar
(titik tengah pasangan gate, jalur aman `bk`, waypoint kiri, atau pusat `be`).
Pengendali menghitung error horizontal terhadap pusat frame; heading dari
telemetry dipakai pada mode heading hold bila tersedia. HUD menggambar target
untuk operator, tetapi garis target bukan heading kompas kapal.

PWM dasar throttle dipilih per tahap misi lalu disesuaikan dengan jarak dari
bounding box: objek dekat menurunkan throttle dan meningkatkan gain steering.
Adaptasi dibatasi oleh PWM minimum/maksimum dan tidak di bawah netral. Ini belum
merupakan kontrol kecepatan tertutup berbasis setpoint m/s: telemetry speed
belum dipakai untuk mempertahankan target kecepatan. Estimasi bounding box
perlu kalibrasi, dan ambang metrik transisi FSM nonaktif secara default.

Aturan dependensi:

- `core/types.py` dan `core/config.py` adalah lapisan dasar. Tidak mengimpor
  modul persepsi/kontrol/misi/hardware.
- `object_detection/` berisi detektor OpenVINO, detektor HSV, tracking,
  zona gambar, dan estimasi jarak visual; tidak mengakses kamera fisik atau MAVLink.
- `control_boat/mission.py` hanya menerima `Detection`, `MissionDecision`, dan heading;
  tidak mengirim MAVLink.
- `control_boat/control.py` mengubah `MissionDecision` menjadi `ActuatorCommand`.
- `control_boat/safety.py` mengelola recovery, obstacle, baterai, dan heartbeat.
- Hanya `hardware/devices.py` yang menyentuh kamera fisik dan `pymavlink`;
  discovery port serial berada di `hardware/ports.py`.
- `main.py` merangkai semuanya (dependency injection), menangani preflight,
  sesi operator, loop, logging, dan shutdown aman.

`perception.backend: openvino_hsv` memakai OpenVINO sebagai sumber proposal
kelas/objek, lalu HSV untuk memperhalus kotak deteksi yang cocok pada kelas
yang sama. Proposal OpenVINO tetap dipakai saat tidak ada pasangan warna;
deteksi HSV saja tidak ditambahkan sebagai objek baru.

---


[Titik masuk dan alur eksekusi — `src/usv/main.py`](02-titik-masuk-dan-alur-eksekusi-src-usv-main-py.md) →
