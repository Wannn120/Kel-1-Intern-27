# 18. Tes — `tests/`

> Bagian 18 dari 23 · [Daftar isi](README.md)

72 tes `pytest` (tanpa kamera/Pixhawk/inferensi model). Cakupan utama:

| File | Fokus |
| --- | --- |
| `test_types`/`test_control.py` | throttle stop tanpa target, SAFE_STOP melewati slew, finish push, slowdown off-center, cap bk |
| `test_config.py` | profil SITL, endpoint TCP, overlay HSV/failsafe, opsi jarak/sync/reverse, override overlay |
| `test_mavlink_service.py` | abaikan heartbeat GCS, service background, **handover manual override**, reconnect, telemetry history |
| `test_ports.py` | koneksi eksplisit, discovery UDP, urutan TCP sebelum UDP |
| `test_color_perception_zones.py` | batas zona, deteksi lingkaran/kotak HSV, tolak frame silau |
| `test_mission.py` | hitung gate, urutan gate invalid, finish push, busur, tracker tidak memicu kontak, pasangan gate terdekat/koheren, heading hold bk, tepi bawah finish, hilang setelah besar, SEARCH timeout, transition log, foto unik, reset run, multi gate pair, gate off-center, verifikasi GPS |
| `test_distance.py` | pinhole, tinggi per label, ambang gate/bk metrik, `detection_distances` (urutan + entri `None`) |
| `test_overlay.py` | `FpsCounter` jendela geser, HUD tanpa telemetry, HUD tanpa decision/target |
| `test_tracking_safety.py` | coasting tracker, recovery ladder, preflight GPS/baterai/geofence/HDOP, stall + reverse, obstacle, geo helpers, kamera frame baru, foto tertajam, fokus di dalam target, recovery coast/level, GPS return, reconnect kamera, multi objek, sweep, grace GPS, dead reckoning |

Jalankan: `$env:PYTHONPATH="src"; python -m pytest -q` (PowerShell) atau
`PYTHONPATH=src python -m pytest -q` (Linux).

---


← [Scripts dan layanan](17-scripts-dan-layanan.md) · [Alur data end-to-end](19-alur-data-end-to-end.md) →
