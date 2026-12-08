# 10. Geometri dan dead reckoning — `src/usv/geo.py`

> Bagian 10 dari 23 · [Daftar isi](README.md)

- `distance_m(lat1, lon1, lat2, lon2)` — haversine (meter).
- `bearing_deg(...)` — bearing awal (derajat, 0–360).
- `DeadReckoner` — estimasi posisi saat GPS tidak segar:
  - `update(telemetry, now, gps_fresh)`: bila GPS segar → pakai posisi GPS;
    bila tidak → integrasikan `speed·dt` pada `heading`, dengan `dt` dibatasi
    `max_dt_s` (default 2 s) agar lonjakan waktu tidak melempar posisi.
  - `position`, `reset()`, `active`.

---


← [Zona horizontal — `src/usv/zones.py`](09-zona-horizontal-src-usv-zones-py.md) · [Jarak monokular — `src/usv/distance.py`](11-jarak-monokular-src-usv-distance-py.md) →
