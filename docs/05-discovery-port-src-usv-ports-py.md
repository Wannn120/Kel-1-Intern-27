# 5. Discovery port — `src/usv/hardware/ports.py`

> Bagian 5 dari 23 · [Daftar isi](README.md)

- `PortCandidate(connection, baud, description)` — satu kandidat koneksi.
- `discover_mavlink_candidates(baud_rates, udp_endpoints, configured, tcp_endpoints)`:
  - `configured != "auto"` → satu kandidat eksplisit (baud hanya untuk COM/`/dev`).
  - `auto` → seluruh serial port (`pyserial.list_ports`) × baud, lalu endpoint
    TCP SITL lokal, lalu fallback UDP. Urutan ini membuat SITL ditemukan sebelum
    UDP.
- Pada mode `auto`, `MavlinkLink` memakai satu budget total
  `mavlink.discovery_timeout_s` (default 5 detik), bukan mengulang timeout
  penuh untuk setiap port. Waktu probe dibagi ke kandidat yang tersisa
  (maksimum `probe_timeout_s`, default 0,8 detik) agar seluruh daftar dapat
  dicoba di dalam budget. Koneksi TCP otomatis tidak melakukan retry internal
  sehingga percobaan berikutnya tetap mengikuti deadline.
- Koneksi yang diatur eksplisit (`connection != "auto"`) hanya mencoba endpoint
  tersebut dan tetap memakai `probe_timeout_s` tanpa deadline discovery global.

---


← [Konfigurasi — `src/usv/core/config.py` dan `config/*.yaml`](04-konfigurasi-src-usv-config-py-dan-config-yaml.md) · [Hardware — `src/usv/hardware/devices.py`](06-hardware-src-usv-hardware-py.md) →
