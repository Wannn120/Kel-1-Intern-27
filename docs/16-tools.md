# 16. Tools

> Bagian 16 dari 23 · [Daftar isi](README.md)

### `tools/record_video.py`
Merekam kamera ke MP4 (`--camera -1` scan 0..9, `--seconds 0` = sampai `q`).
Hanya mengakses kamera; tidak ada aktuator.

### `tools/hsv_calibrator.py`
Trackbar HSV untuk video/kamera per label; tekan `p` mencetak rentang kandidat
YAML, `q` keluar.

### `tools/replay_sim.py`
Memutar video melalui persepsi + tracker + FSM + kontrol **tanpa hardware**.
Menulis `replay.csv` per frame, `transitions.csv`, dan `summary.json`
(frames, FPS, mean inference, gate, suspicious gate, foto, state final,
distribusi state, deteksi per kelas, transisi). Tidak menghubungkan MAVLink.

Opsi tampilan/uji:

- `--display` : tampilkan replay beranotasi (HUD sama dengan kamera live; `q`
  keluar).
- `--save-video` : tulis `<output>/annotated.mp4` berisi HUD (garis tengah,
  garis error kiri/kanan, target + error, box + jarak, FPS, state, PWM).
- `--video-output PATH` : path video beranotasi eksplisit (menyiratkan
  `--save-video`).
- `summary.json` menambah field `annotated_video`.

Detail HUD: [bagian 23](23-overlay-hud-dan-video-uji.md).

### `tools/pid_tuner.py`
Menganalisis satu/lebih CSV log secara komparatif: penyelesaian misi, SAFE_STOP,
waktu finish, error tracking, saturasi steering, throttle, recovery. Bukan
auto-tuner.

---


← [Safety dan recovery — `src/usv/safety.py`](15-safety-dan-recovery-src-usv-safety-py.md) · [Scripts dan layanan](17-scripts-dan-layanan.md) →
