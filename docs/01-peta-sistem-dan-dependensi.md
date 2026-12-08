# 1. Peta sistem dan dependensi

> Bagian 1 dari 23 · [Daftar isi](README.md)

```
                      ┌─────────────────────────────────────────────┐
                      │                   main.py                    │
                      │  CLI, wiring, preflight, loop, logging       │
                      └───────────────┬─────────────────────────────┘
                                      │ memanggil
        ┌───────────────┬─────────────┼───────────────┬────────────────┐
        │               │             │               │                │
   hardware.py     perception.py  tracking.py     mission.py       control.py
   (kamera,        color_perception  (Kalman)       (FSM)          (PD, throttle)
    MAVLink)            .py            │              │                │
        │               │             │              │                │
        │           zones.py          │         distance.py       safety.py
        │               │             │         geo.py            geo.py
        └───────────────┴─────────────┴──────────────┴────────────────┘
                                      │
                                   types.py   config.py   ports.py
                                (tipe data dasar bersama)
```

Aturan dependensi (sesuai rencana bagian 5, disesuaikan ke layout datar):

- `types.py`, `config.py`, `ports.py` adalah lapisan dasar. Tidak mengimpor
  modul persepsi/kontrol/misi/hardware.
- `perception.py`, `color_perception.py`, `zones.py`, `tracking.py`,
  `distance.py`, `geo.py` tidak mengakses kamera fisik atau MAVLink.
- `mission.py` hanya menerima `Detection`, `MissionDecision`, dan posisi/heading;
  tidak mengirim MAVLink.
- `control.py` mengubah `MissionDecision` menjadi `ActuatorCommand`.
- `safety.py` mengelola recovery, geofence, stall, obstacle, dan dead reckoning.
- Hanya `hardware.py` yang menyentuh kamera fisik dan `pymavlink`.
- `main.py` merangkai semuanya (dependency injection), menangani preflight,
  sesi operator, loop, logging, dan shutdown aman.

Catatan: rencana menyarankan sub-folder `core/`, `perception/`, `control/`,
`mission/`, `safety/`. Implementasi ini memakai satu paket datar `src/usv/`
agar sederhana, tetapi tanggung jawab tiap file tetap terpisah seperti di atas.

---


[Titik masuk dan alur eksekusi — `src/usv/main.py`](02-titik-masuk-dan-alur-eksekusi-src-usv-main-py.md) →
