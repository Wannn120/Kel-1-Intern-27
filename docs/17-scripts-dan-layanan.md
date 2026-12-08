# 17. Scripts dan layanan

> Bagian 17 dari 23 · [Daftar isi](README.md)

- `scripts/run_mission.sh` — set `PYTHONPATH=src`, jalankan `python -m usv.main "$@"`.
- `scripts/run_mission.ps1` — versi PowerShell.
- `scripts/usv.service` — contoh unit systemd (default headless tanpa aktuator,
  `--start --no-display`, `Restart=on-failure`, tidak pernah auto-ARM).

---


← [Tools](16-tools.md) · [Tes — `tests/`](18-tes-tests.md) →
