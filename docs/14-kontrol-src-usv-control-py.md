# 14. Kontrol — `src/usv/control.py`

> Bagian 14 dari 23 · [Daftar isi](README.md)

- `ActuatorCommand(steering_pwm, throttle_pwm)`.
- `AdaptiveController.compute(decision, detections, frame_shape, dt)`:
  1. `dt` di-clamp [0.01, 0.25].
  2. Error horizontal: `0` bila stop; `steer_bias` bila tanpa target (heading
     hold); selain itu `(target_x - center)/center + steer_bias`.
  3. PD: `delta = Kp·e + Kd·de/dt`; opsi `steering_inverted`.
  4. `steer = center + 250·delta`, clamp ke min/max.
  5. Throttle mulai `cruise_pwm`; kurangi untuk error kemudi besar, objek dekat,
     confidence rendah, objek tracked, dan jarak metrik (`metric_slowdown_start_m`).
  6. Batas per state: `black_pass_pwm`, `arc_pwm`, `finish_approach_pwm`,
     `finish_push_pwm`.
  7. Tanpa target (di luar state yang diizinkan) atau `stop` → throttle stop.
  8. Skala terhadap `speed_hint` lalu clamp ke envelope `minimum_pwm..maximum_pwm`.
  9. Slew-rate `max_pwm_change_per_s` untuk steering & throttle (SAFE_STOP
     melewati slew throttle agar langsung berhenti).

`target_x` adalah posisi target pada gambar, bukan bearing/heading dalam derajat.
PD mengubah error posisi gambar menjadi koreksi PWM steering. Pada tahap tanpa
target visual, `steer_bias` dapat mewakili koreksi heading; bila telemetry heading
tidak tersedia, heading hold tidak dapat menghitung error heading.

Throttle bersifat **adaptif berbasis aturan**, bukan pengendali kecepatan
tertutup. Nilai cruise dikurangi sesuai error belokan, ukuran objek, confidence,
deteksi tracked, jarak metrik opsional, `speed_hint`, dan batas per-state.
Walaupun telemetry speed dipakai oleh dead reckoning dan pemeriksaan stall,
`AdaptiveController` tidak membandingkannya dengan setpoint m/s untuk
mempertahankan kecepatan aktual. Nilai PWM perlu dikalibrasi terhadap ESC,
propulsi, beban, dan kondisi air.

---


← [FSM misi — `src/usv/mission.py`](13-fsm-misi-src-usv-mission-py.md) · [Safety dan recovery — `src/usv/safety.py`](15-safety-dan-recovery-src-usv-safety-py.md) →
