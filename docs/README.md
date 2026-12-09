# Dokumentasi Kode — USV Mission Control

Dokumen ini menjelaskan **seluruh kode** yang ada di `src/usv/`, `tests/`,
`config/`, dan `scripts/`, bagian demi bagian. Tujuannya agar setiap modul,
kelas, fungsi, konfigurasi, dan alur data dapat dipahami tanpa harus membaca
kode sumber baris per baris. Rujukan perencanaan ada di
[`PerencanaanProjek.md`](PerencanaanProjek.md); panduan operasional ada di
[`PANDUAN.md`](PANDUAN.md).

Pemetaan singkat antara rencana dan implementasi ada di [bagian 20](20-pemetaan-perencanaan-implementasi.md),
dan penyimpangan yang disengaja dari rencana dijelaskan di [bagian 22](22-penyimpangan-sadar-dari-rencana-dan-batasan.md).

---

## Daftar isi

1. [Peta sistem dan dependensi](01-peta-sistem-dan-dependensi.md)
2. [Titik masuk dan alur eksekusi — `src/usv/main.py`](02-titik-masuk-dan-alur-eksekusi-src-usv-main-py.md)
3. [Tipe data dasar — `src/usv/core/types.py`](03-tipe-data-dasar-src-usv-types-py.md)
4. [Konfigurasi — `src/usv/core/config.py` dan `config/*.yaml`](04-konfigurasi-src-usv-config-py-dan-config-yaml.md)
5. [Discovery port — `src/usv/hardware/ports.py`](05-discovery-port-src-usv-ports-py.md)
6. [Hardware — `src/usv/hardware/devices.py`](06-hardware-src-usv-hardware-py.md)
7. [Persepsi OpenVINO — `src/usv/object_detection/perception.py`](07-persepsi-openvino-src-usv-perception-py.md)
8. [Persepsi HSV klasik — `src/usv/object_detection/color_perception.py`](08-persepsi-hsv-klasik-src-usv-color-perception-py.md)
9. [Zona horizontal — `src/usv/object_detection/zones.py`](09-zona-horizontal-src-usv-zones-py.md)
11. [Jarak monokular — `src/usv/object_detection/distance.py`](11-jarak-monokular-src-usv-distance-py.md)
12. [Tracker Kalman — `src/usv/object_detection/tracking.py`](12-tracker-kalman-src-usv-tracking-py.md)
13. [FSM misi — `src/usv/control_boat/mission.py`](13-fsm-misi-src-usv-mission-py.md)
14. [Kontrol — `src/usv/control_boat/control.py`](14-kontrol-src-usv-control-py.md)
15. [Safety dan recovery — `src/usv/control_boat/safety.py`](15-safety-dan-recovery-src-usv-safety-py.md)
16. [Tools](16-tools.md)
17. [Scripts dan layanan](17-scripts-dan-layanan.md)
18. [Tes — `tests/`](18-tes-tests.md)
19. [Alur data end-to-end](19-alur-data-end-to-end.md)
20. [Pemetaan perencanaan → implementasi](20-pemetaan-perencanaan-implementasi.md)
21. [Referensi konfigurasi lengkap](21-referensi-konfigurasi-lengkap.md)
22. [Penyimpangan sadar dari rencana dan batasan](22-penyimpangan-sadar-dari-rencana-dan-batasan.md)
23. [Overlay HUD dan video uji beranotasi — `src/usv/visualization/overlay.py`](23-overlay-hud-dan-video-uji.md)
