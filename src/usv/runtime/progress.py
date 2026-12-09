import sys
import time
from typing import TextIO


class ProgressReporter:
    """Write concise stages and throttled progress updates to a CLI stream."""

    def __init__(self, stream: TextIO | None = None, interval_s: float = 1.0):
        self.stream = stream or sys.stderr
        self.interval_s = max(0.0, interval_s)
        self._last_update = 0.0
        self._active_line = False

    def stage(self, message: str) -> None:
        self._end_active_line()
        print(f"[progress] {message}", file=self.stream, flush=True)

    def update(self, label: str, completed: int | float, total: int | float | None = None,
               detail: str = "", force: bool = False) -> None:
        now = time.monotonic()
        if not force and now - self._last_update < self.interval_s:
            return
        self._last_update = now
        if total is not None and total > 0:
            fraction = min(1.0, max(0.0, completed / total))
            status = f"{label}: {completed:g}/{total:g} ({fraction:.0%})"
        else:
            status = f"{label}: {completed:g} completed"
        if detail:
            status += f" | {detail}"
        print(f"\r[progress] {status}", end="", file=self.stream, flush=True)
        self._active_line = True

    def finish(self, message: str) -> None:
        self._end_active_line()
        print(f"[progress] {message}", file=self.stream, flush=True)

    def _end_active_line(self) -> None:
        if self._active_line:
            print(file=self.stream, flush=True)
            self._active_line = False
