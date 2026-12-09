# 18. Tes — `tests/`

> Bagian 18 dari 23 · [Daftar isi](README.md)

Tes `pytest` (tanpa kamera/Pixhawk/inferensi model). Cakupan utama:

| File | Fokus |
| --- | --- |
| `test_main.py` | file transisi untuk preflight gagal |
| `test_control.py` | throttle stop tanpa target, SAFE_STOP melewati slew, PWM dinamis dan gain steering menurut jarak bbox, reset derivative saat ganti state, cap bk |
| `test_config.py` | profil SITL, endpoint TCP, overlay HSV/failsafe, opsi jarak/sync/reverse, jumlah frame konfirmasi gate, override overlay |
| `test_mavlink_service.py` | abaikan heartbeat GCS, service background, **handover manual override**, reconnect, telemetry history |
| `test_ports.py` | koneksi eksplisit, discovery UDP, urutan TCP sebelum UDP |
| `test_color_perception_zones.py` | batas zona, deteksi lingkaran/kotak HSV, tolak frame silau |
| `test_mission.py` | hitung gate setelah konfirmasi dekat berurutan, urutan gate invalid, terus mendekat setelah be dekat dan stop setelah beberapa miss, tak finish bila be hilang sebelum dekat, busur, tracker tidak memicu kontak, pasangan gate terdekat/koheren, heading hold bk, tepi bawah finish, SEARCH timeout, transition log, foto unik, reset run, preflight gagal, multi gate pair, dan gate off-center |
| `test_distance.py` | pinhole, tinggi per label, ambang gate/bk metrik, `detection_distances` (urutan + entri `None`) |
| `test_overlay.py` | `FpsCounter` jendela geser, HUD tanpa telemetry, HUD tanpa decision/target, garis panduan heading hold |
| `test_tracking_safety.py` | coasting tracker, recovery dan konteks antar-stage, label BK ke deteksi, sweep awal BK, timeout target awal, preflight baterai, stall tanpa sensor khusus, obstacle, kamera frame baru, reconnect kamera, multi objek, dan sweep visual |
| `test_frame_processing.py` | normalisasi ke 511x511 dengan aspect ratio tetap, batas konten letterbox |

Jumlah test dapat bertambah; jalankan perintah di bawah untuk memperoleh hasil
terkini. Tes ini tidak membuktikan keselamatan aktuator atau menyelesaikan SITL,
bench test, maupun uji air.

Jalankan `.\usv.cmd test -q` (PowerShell/CMD) atau
`scripts/usv.sh test -q` (Linux).

---


← [Scripts dan layanan](17-scripts-dan-layanan.md) · [Alur data end-to-end](19-alur-data-end-to-end.md) →
