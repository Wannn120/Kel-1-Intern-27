"""Utilitas pelaporan tahap dan kemajuan untuk antarmuka baris perintah."""

import sys
import time
from typing import TextIO


class ProgressReporter:
    """Tulis tahap singkat dan pembaruan kemajuan terbatas ke aliran CLI."""

    def __init__(self, stream: TextIO | None = None, interval_s: float = 1.0):
        """Inisialisasi aliran output dan jeda minimum antar pembaruan.

        ``stream`` default ke ``sys.stderr``; ``interval_s`` dibatasi minimum nol.
        """
        self.stream = stream or sys.stderr
        self.interval_s = max(0.0, interval_s)
        self._last_update = 0.0
        self._active_line = False

    def stage(self, message: str) -> None:
        """Tutup baris kemajuan aktif lalu cetak sebuah tahap baru."""
        self._end_active_line()
        print(f"[progress] {message}", file=self.stream, flush=True)

    def update(self, label: str, completed: int | float, total: int | float | None = None,
               detail: str = "", force: bool = False) -> None:
        """Tampilkan kemajuan; ``force`` melewati pembatasan interval.

        Jika ``total`` positif, nilai ditampilkan sebagai rasio persentase yang
        dibatasi antara 0 dan 100 persen.
        """
        # Jam monotonik tidak terpengaruh perubahan waktu sistem.
        now = time.monotonic()
        # Hindari spam pembaruan saat proses berjalan cepat.
        if not force and now - self._last_update < self.interval_s:
            return
        self._last_update = now
        if total is not None and total > 0:
            # Batasi rasio agar nilai di luar rentang tetap tampil sebagai 0–100%.
            fraction = min(1.0, max(0.0, completed / total))
            status = f"{label}: {completed:g}/{total:g} ({fraction:.0%})"
        else:
            status = f"{label}: {completed:g} completed"
        if detail:
            status += f" | {detail}"
        print(f"\r[progress] {status}", end="", file=self.stream, flush=True)
        self._active_line = True

    def finish(self, message: str) -> None:
        """Tutup baris kemajuan aktif lalu cetak pesan akhir."""
        self._end_active_line()
        print(f"[progress] {message}", file=self.stream, flush=True)

    def _end_active_line(self) -> None:
        """Pindah ke baris baru jika baris kemajuan sedang aktif."""
        if self._active_line:
            print(file=self.stream, flush=True)
            self._active_line = False
