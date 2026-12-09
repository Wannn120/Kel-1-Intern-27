# 19. Alur data end-to-end

> Bagian 19 dari 23 · [Daftar isi](README.md)

```text
Kamera ─frame─► Detector (OpenVINO/HSV) ─Detection[]─► ObjectTracker
                                                           │
                       ┌───────────────────────────────────┼──────────────┐
                       ▼                                   ▼              ▼
             Distance estimate (optional)          MissionController   Overlay/log
             bbox + camera calibration             state + target_x
                       │                                   │
                       └──────────────► SafetyMonitor ◄────┘
                           telemetry     recovery/override/stop
                                              │
                                              ▼
                                   AdaptiveController
                             PD steering + throttle rules
                                              │
                                      ActuatorCommand
                                              │
                            MAVLink send_rc / dry-run output

Pixhawk ─telemetry─► MavlinkLink ─► heading, speed, battery, heartbeat
```

Per frame, main mengambil frame terbaru, melakukan deteksi dan tracking, lalu
memasangkan telemetry terdekat dengan `frame_time`. Mission FSM mengeluarkan
state, target visual, `speed_hint`, dan alasan. Safety dapat mengganti target
untuk recovery/obstacle atau menghentikan misi sebelum pengendali mengubahnya
menjadi PWM steering/throttle. Perintah dikirim lewat MAVLink hanya saat link
dan aktuator aktif; pada dry-run nilai perintah hanya dicetak/dilog.

Jarak monokular dihitung dari tinggi bounding box, tinggi fisik objek yang
dikonfigurasi, dan focal length/FOV kamera. Perhitungan dapat ditampilkan di
HUD/log tanpa mengendalikan misi. Ambang jarak untuk keputusan misi hanya
dipakai bila `mission.use_metric_distance` diaktifkan. Estimasi ini perlu
kalibrasi di kamera dan lintasan nyata.

Target-x adalah koordinat horizontal pada citra. Pengendali membandingkannya
dengan pusat frame lalu memakai PD untuk menghasilkan koreksi steering.
Heading telemetry tidak menjadi feedback kendali; jika tersedia, nilainya hanya
untuk diagnostik. Garis target di HUD bukan arah kompas.

Throttle memilih PWM dasar per tahap: `cruise_pwm`, `black_pass_pwm`, `arc_pwm`,
atau `finish_approach_pwm`. Bila estimasi jarak bounding box tersedia, throttle
turun dan gain steering naik saat objek mendekat; batas PWM dan netral tetap
diberlakukan. Recovery juga dapat menurunkan PWM tetapi tidak pernah di bawah
netral. SAFE_STOP memerintah netral. Telemetry speed tidak dipakai sebagai
setpoint regulator tertutup dalam m/s.

Setelah `ActuatorCommand` dihitung, jalur **tampilan** (bukan kontrol) memanggil
`overlay.draw_overlay(frame, detections, decision, command, ...)` untuk
menggambar garis tengah/error, target, box + jarak, dan HUD FPS/state/PWM/speed.
Overlay hanya memengaruhi gambar yang ditampilkan/disimpan, tidak mengubah
perintah aktuator. Detail: [bagian 23](23-overlay-hud-dan-video-uji.md).

---


← [Tes — `tests/`](18-tes-tests.md) · [Pemetaan perencanaan → implementasi](20-pemetaan-perencanaan-implementasi.md) →
