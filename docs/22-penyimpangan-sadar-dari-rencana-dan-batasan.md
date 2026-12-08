# 22. Penyimpangan sadar dari rencana dan batasan

> Bagian 22 dari 23 · [Daftar isi](README.md)

1. **Layout datar** `src/usv/` alih-alih sub-folder `core/`, `perception/`,
   dst. Tanggung jawab tetap terpisah per file.
2. **Differential thrust tidak dipakai.** Desain kapal adalah Ackermann dengan
   satu servo kemudi dan satu thruster; rencana menyebutnya opsional untuk dua
   thruster.
3. **Waypoint Guided-mode tidak dipakai.** Misi dipandu buoy, bukan rute
   waypoint; tidak ada perintah waypoint ke autopilot.
4. **Preflight direpresentasikan di FSM** sebagai `PREFLIGHT` dan `ABORT`.
   Pemeriksaan perangkat dilakukan di `main.py`; hasil lulus menandai misi
   siap, sedangkan kegagalan menghentikan startup dan dicatat di file transisi
   preflight terpisah karena log run utama dibuka setelah pemeriksaan.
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
13. **Kecepatan adaptif bukan optimizer waktu finish.** Pengendali menurunkan
    throttle menurut error, kedekatan objek, confidence, dan state. Tidak ada
    klaim waktu tercepat tanpa perbandingan run yang aman dan setara.
14. **Validasi hardware belum dilakukan oleh tes unit.** Model referensi Mission
    Planner memakai differential thrust; ia tidak membuktikan dinamika kapal
    Ackermann satu servo dan satu thruster. SITL, bench, serta uji air harus
    dilakukan terpisah dengan pemetaan aktuator terverifikasi.

---

← [Referensi konfigurasi lengkap](21-referensi-konfigurasi-lengkap.md) · [Overlay HUD dan video uji beranotasi](23-overlay-hud-dan-video-uji.md) →
