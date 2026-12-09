# 5. Discovery port — `src/usv/hardware/ports.py`

> Bagian 5 dari 23 · [Daftar isi](README.md)

- `PortCandidate(connection, baud, description)` — satu kandidat koneksi.
- `discover_mavlink_candidates(baud_rates, udp_endpoints, configured, tcp_endpoints)`:
  - `configured != "auto"` → satu kandidat eksplisit (baud hanya untuk COM/`/dev`).
  - `auto` → seluruh serial port (`pyserial.list_ports`) × baud, lalu endpoint
    TCP SITL lokal, lalu fallback UDP. Urutan ini membuat SITL ditemukan sebelum
    UDP.

---


← [Konfigurasi — `src/usv/core/config.py` dan `config/*.yaml`](04-konfigurasi-src-usv-config-py-dan-config-yaml.md) · [Hardware — `src/usv/hardware/devices.py`](06-hardware-src-usv-hardware-py.md) →
