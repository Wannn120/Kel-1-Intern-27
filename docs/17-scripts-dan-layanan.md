# 17. Scripts dan layanan

> Bagian 17 dari 23 · [Daftar isi](README.md)

- `scripts/run_mission.sh` — set `PYTHONPATH=src`, jalankan `python -m usv.main "$@"`.
- `scripts/run_mission.ps1` — versi PowerShell.
- `scripts/usv.sh` / `usv.cmd` — dispatcher singkat untuk mission,
  replay, SITL, kamera live, diagnostics, recorder, kalibrasi HSV, tuning log,
  dan tes. Windows PowerShell/CMD menjalankan `.\usv.cmd`.
- `scripts/usv.service` — contoh unit systemd (default headless tanpa aktuator,
  `--start --no-display`, `Restart=on-failure`, tidak pernah auto-ARM).

Contoh Windows: `.\usv.cmd replay --video video\lintasan.mp4 --save-video`,
`.\usv.cmd sitl --enable-actuators`, atau `.\usv.cmd test -q`.
Contoh Linux: `scripts/usv.sh replay --video video/lintasan.mp4 --save-video`
atau `scripts/usv.sh test -q`. Argumen diteruskan ke tool asal, termasuk
konfirmasi flag aktuator; launcher tidak menyalakan aktuator secara otomatis.

---


← [Tools](16-tools.md) · [Tes — `tests/`](18-tes-tests.md) →
