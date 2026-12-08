# 19. Alur data end-to-end

> Bagian 19 dari 23 · [Daftar isi](README.md)

```
Kamera ──frame──► Detector (OpenVINO/HSV) ──Detection[]──► ObjectTracker
                                                              │
                              ┌───────────────────────────────┘
                              ▼
                    MissionController.step ──MissionDecision──► AdaptiveController
                              ▲                                        │
            heading/GPS/posisi│                                        ▼
                        SafetyMonitor ◄── telemetry ── MavlinkLink   ActuatorCommand
                              │                                        │
                              └── recovery/geofence/stall/obstacle ────┴──► send_rc / cetak
```

Telemetry timestamp dipakai untuk memilih snapshot terdekat dengan `frame_time`,
sehingga keputusan FSM memakai data yang sezaman mungkin dengan gambar.

Setelah `ActuatorCommand` dihitung, jalur **tampilan** (bukan kontrol) memanggil
`overlay.draw_overlay(frame, detections, decision, command, ...)` untuk
menggambar garis tengah/error, target, box + jarak, dan HUD FPS/state/PWM/speed.
Overlay hanya memengaruhi gambar yang ditampilkan/disimpan, tidak mengubah
perintah aktuator. Detail: [bagian 23](23-overlay-hud-dan-video-uji.md).

---


← [Tes — `tests/`](18-tes-tests.md) · [Pemetaan perencanaan → implementasi](20-pemetaan-perencanaan-implementasi.md) →
