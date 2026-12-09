# 14. Kontrol — `src/usv/control_boat/control.py`

> Bagian 14 dari 23 · [Daftar isi](README.md)

- `ActuatorCommand(steering_pwm, throttle_pwm)`.
- `AdaptiveController.compute(decision, detections, frame_shape, dt)`:
  1. `dt` di-clamp [0.01, 0.25].
  2. Error horizontal: `0` bila stop; `steer_bias` bila tanpa target; selain itu
     `(target_x - center)/center + steer_bias`.
  3. PD: `delta = Kp·e + Kd·de/dt`; derivative direset saat state misi berubah
     agar perpindahan target tidak menghasilkan lonjakan kemudi; opsi `steering_inverted`.
  4. Estimasi jarak dari tinggi bounding box; makin dekat, gain steering
     meningkat dari `far_object_steering_gain` ke `near_object_steering_gain`.
  5. `steer = center + steering_pwm_per_error·delta`, clamp ke min/max.
  6. Pilih PWM dasar per state (`cruise_pwm`, `black_pass_pwm`, `arc_pwm`, atau
     `finish_approach_pwm`), lalu interpolasi ke `speed.minimum_pwm` saat objek
     mendekat.
  7. Skala dorongan di atas netral dengan `decision.speed_hint`; kurangi lagi
     secara proporsional terhadap error visual besar memakai
     `speed.turn_slowdown` dan `control.max_steer_error_for_cruise`.
  8. Tanpa target (di luar state yang diizinkan) atau `stop` → throttle netral.
     PWM maju di-clamp ke `minimum_pwm..maximum_pwm`; `minimum_pwm` tidak boleh
     lebih rendah daripada throttle netral.
  9. Slew-rate `max_pwm_change_per_s` untuk steering & throttle (SAFE_STOP
     melewati slew throttle agar langsung berhenti).

`target_x` adalah posisi target pada gambar, bukan bearing/heading dalam derajat.
PD mengubah error posisi gambar menjadi koreksi PWM steering. Pada tahap tanpa
target visual, `steer_bias` dapat mewakili koreksi tambahan. Runtime aplikasi
selalu menghapus heading MAVLink sebelum mengirim telemetry ke FSM dan recovery,
sehingga koreksi steering berasal dari target/riwayat visual dan bukan kompas.
Replay video-ke-SITL tetap open-loop: video terus berjalan dan target visual
menentukan perintah, tetapi pose SITL bukan hasil dari kamera pada rekaman.

Saat melewati `bk`, FSM mempertahankan target visual offset agar buoy tetap di
sisi kiri garis bidik (kapal lewat di kanan). Target terakhir ditahan selama
deteksi hilang singkat; mode runtime kamera tidak menggunakan heading hold.

PWM tahap adalah batas dasar, kemudian estimasi jarak bounding box mengurangi
throttle saat objek dekat, `speed_hint` membatasi dorongan per fase, dan error
kemudi besar menurunkan throttle agar kapal tidak melaju penuh saat berbelok.
`minimum_pwm` harus dikalibrasi dari keluaran servo/ESC aktual, bukan hanya
perintah RC: pada log SITL yang diperiksa, perintah throttle 1520 menghasilkan
SERVO3=1500 (netral) dan kecepatan turun ke sekitar 0,6 m/s. Default 1540
mempertahankan dorongan minimum yang sebelumnya sudah dipakai fase belok; nilai
ini bukan kalibrasi universal untuk kapal atau ESC lain.
Ini bukan pengendali kecepatan tertutup: telemetry speed tidak dipakai sebagai
setpoint. Recovery aman dapat meminta nilai lebih rendah, tetapi tidak boleh
melewati netral menuju reverse; permintaan reverse dari stall handler
menghasilkan SAFE_STOP.
Nilai jarak/PWM perlu dikalibrasi terhadap kamera, buoy, ESC, propulsi, beban,
dan kondisi air.

---


← [FSM misi — `src/usv/control_boat/mission.py`](13-fsm-misi-src-usv-mission-py.md) · [Safety dan recovery — `src/usv/control_boat/safety.py`](15-safety-dan-recovery-src-usv-safety-py.md) →
