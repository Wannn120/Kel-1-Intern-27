# 22. Penyimpangan sadar dari rencana dan batasan

> Bagian 22 dari 23 · [Daftar isi](README.md)

1. **Layout datar** `src/usv/` alih-alih sub-folder `core/`, `perception/`,
   dst. Tanggung jawab tetap terpisah per file.
2. **Differential thrust tidak dipakai.** Desain kapal adalah Ackermann dengan
   satu servo kemudi dan satu thruster; rencana menyebutnya opsional untuk dua
   thruster.
3. **Waypoint Guided-mode tidak dipakai.** Misi dipandu buoy, bukan rute
   waypoint; tidak ada perintah waypoint ke autopilot.
4. **PREFLIGHT bukan state FSM**, melainkan pemeriksaan di `main.py` sebelum
   `mission.start()`. Perilakunya sama: tidak lanjut bila kamera/heartbeat/GPS/
   baterai/geofence gagal.
5. **Jarak monokular adalah estimasi**, sensitif terhadap FOV/focal, pitch
   kamera, dan bagian buoy yang terlihat; default nonaktif
   (`mission.use_metric_distance: false`) sampai dikalibrasi.
6. **Reverse default nonaktif** (`control.reverse_enabled: false`); hanya pulsa
   pemulihan stall terbatas, setelah ESC dua arah terbukti.
7. **Sinkronisasi video–telemetry** berbasis timestamp buffer, bukan sinkronisasi
   hardware; latensi kamera/autopilot tetap harus diukur.
8. **Dead reckoning** hanya speed/heading terakhir; dapat melenceng karena arus
   atau slip; bukan pengganti GPS.
9. **Kontak finish** ditaksir dari geometri box / jarak metrik, bukan sensor kontak.
10. **Auto-exposure runtime tidak dilakukan**; exposure diatur saat membuka
    kamera, frame silau ditolak, dan `max_rejected_s` memicu SAFE_STOP.
11. **Manual takeover** kini benar-benar melepas RC (`hand_over_control`) sesuai
    rencana; sebelumnya hanya mengirim netral.
12. **Satu main thread** untuk persepsi/FSM/kontrol (kamera dan MAVLink punya
    thread sendiri), sesuai rencana awal.

---

← [Referensi konfigurasi lengkap](21-referensi-konfigurasi-lengkap.md) · [Overlay HUD dan video uji beranotasi](23-overlay-hud-dan-video-uji.md) →
