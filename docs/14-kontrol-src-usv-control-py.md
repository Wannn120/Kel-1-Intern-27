# 14. Kontrol — `src/usv/control_boat/control.py`

> Bagian 14 dari 23 · [Daftar isi](README.md)

- `ActuatorCommand(steering_pwm, throttle_pwm)`.
- `AdaptiveController.compute(decision, detections, frame_shape, dt)`:
  1. `dt` di-clamp [0.01, 0.25].
  2. Error horizontal: `0` bila stop; `steer_bias` bila tanpa target (heading
     hold); selain itu `(target_x - center)/center + steer_bias`.
  3. PD: `delta = Kp·e + Kd·de/dt`; derivative direset saat state misi berubah
     agar perpindahan target tidak menghasilkan lonjakan kemudi; opsi `steering_inverted`.
  4. Estimasi jarak dari tinggi bounding box; makin dekat, gain steering
     meningkat dari `far_object_steering_gain` ke `near_object_steering_gain`.
  5. `steer = center + steering_pwm_per_error·delta`, clamp ke min/max.
  6. Pilih PWM dasar per state (`cruise_pwm`, `black_pass_pwm`, `arc_pwm`, atau
     `finish_approach_pwm`), lalu interpolasi ke `speed.minimum_pwm` saat objek
     mendekat. Tanpa estimasi jarak, PWM dasar tahap dipakai.
  7. Tanpa target (di luar state yang diizinkan) atau `stop` → throttle netral.
  8. PWM maju di-clamp ke `minimum_pwm..maximum_pwm`, dengan validasi bahwa
     `minimum_pwm` tidak lebih rendah daripada throttle netral.
  9. Slew-rate `max_pwm_change_per_s` untuk steering & throttle (SAFE_STOP
     melewati slew throttle agar langsung berhenti).

`target_x` adalah posisi target pada gambar, bukan bearing/heading dalam derajat.
PD mengubah error posisi gambar menjadi koreksi PWM steering. Pada tahap tanpa
target visual, `steer_bias` dapat mewakili koreksi heading; bila telemetry heading
tidak tersedia, heading hold tidak dapat menghitung error heading. Pada replay
video-ke-SITL, video terus berjalan dan target visual menentukan kemudi. Heading
SITL hanya membatasi busur; ia bukan pengganti pose kamera pada rekaman.

Saat melewati `bk`, FSM mempertahankan target visual offset agar buoy tetap di
sisi kiri garis bidik (kapal lewat di kanan). Target terakhir ditahan selama
deteksi hilang singkat; heading hold menjadi fallback hanya jika target visual
tidak tersedia.

PWM tahap adalah batas dasar, kemudian estimasi jarak bounding box mengurangi
throttle secara bertahap saat objek dekat dan menambah gain steering. Ini bukan
pengendali kecepatan tertutup: telemetry speed tidak dipakai sebagai setpoint.
Tanpa jarak yang tersedia, kontrol kembali memakai PWM dasar tahap. Recovery
aman dapat meminta nilai lebih rendah, tetapi tidak boleh melewati netral
menuju reverse; permintaan reverse dari stall handler menghasilkan SAFE_STOP.
Nilai jarak/PWM perlu dikalibrasi terhadap kamera, buoy, ESC, propulsi, beban,
dan kondisi air.

---


← [FSM misi — `src/usv/control_boat/mission.py`](13-fsm-misi-src-usv-mission-py.md) · [Safety dan recovery — `src/usv/control_boat/safety.py`](15-safety-dan-recovery-src-usv-safety-py.md) →
