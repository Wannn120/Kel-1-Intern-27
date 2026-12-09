"""Gambar HUD bersama untuk kamera langsung, replay, dan video tersimpan.

Modul ini sengaja tidak membaca perangkat keras atau konfigurasi agar kode
gambar dapat dipakai ulang oleh aliran utama dan alat replay. Isi HUD meliputi
garis tengah, zona steering, target, kotak deteksi, telemetry, dan status misi.
"""

from __future__ import annotations

from collections import deque

import cv2

from usv.core.types import Detection, MissionDecision

_FONT = cv2.FONT_HERSHEY_SIMPLEX

# BGR colours.  Labels follow the mission colours (be=blue, bg=green,
# br=red, bk=black, sy=yellow).
_LABEL_COLORS = {
    "be": (255, 128, 0),
    "bg": (60, 200, 60),
    "br": (40, 40, 230),
    "bk": (205, 205, 205),
    "sy": (0, 220, 255),
}
_DEFAULT_COLOR = (60, 220, 200)
_CENTER_COLOR = (255, 255, 0)
_ZONE_COLOR = (140, 140, 140)
_HORIZON_COLOR = (80, 80, 80)
_TARGET_COLOR = (0, 165, 255)
_HUD_TEXT = (240, 240, 240)
_HUD_ACCENT = (0, 220, 255)
_HUD_BG = (20, 20, 20)


class FpsCounter:
    """Hitung FPS dengan jendela waktu geser untuk HUD."""

    def __init__(self, window_s: float = 1.0):
        """Simpan durasi jendela; nilai minimum dibatasi 0.1 detik."""
        self.window_s = max(0.1, float(window_s))
        self._times: deque[float] = deque()

    def update(self, now: float) -> float | None:
        """Tambahkan waktu monotonik baru dan kembalikan estimasi FPS.

        ``None`` dikembalikan sebelum ada dua timestamp atau ketika rentang
        waktu tidak valid.
        """
        self._times.append(now)
        # Simpan hanya timestamp dalam jendela agar FPS mengikuti laju terbaru.
        while self._times and now - self._times[0] > self.window_s:
            self._times.popleft()
        if len(self._times) < 2:
            return None
        span = self._times[-1] - self._times[0]
        if span <= 0:
            return None
        # N selang antar-frame terbentuk dari N+1 timestamp.
        return (len(self._times) - 1) / span


def _text(frame, text: str, x: float, y: float, scale: float = 0.5,
          color=_HUD_TEXT, thickness: int = 1) -> None:
    """Gambar teks OpenCV pada koordinat piksel yang ditentukan."""
    cv2.putText(frame, str(text), (int(round(x)), int(round(y))), _FONT,
                scale, color, thickness, cv2.LINE_AA)


def _panel(frame, x: int, y: int, width: int, height: int,
           alpha: float = 0.55) -> None:
    """Gambar panel latar transparan yang dipotong pada batas frame."""
    height_frame, width_frame = frame.shape[:2]
    x2 = min(width_frame, x + width)
    y2 = min(height_frame, y + height)
    if x2 <= x or y2 <= y:
        return
    overlay = frame.copy()
    cv2.rectangle(overlay, (x, y), (x2, y2), _HUD_BG, -1)
    cv2.addWeighted(overlay, alpha, frame, 1.0 - alpha, 0.0, frame)


def _dashed_vline(frame, x: int, color, thickness: int = 1,
                  dash: int = 12, gap: int = 10) -> None:
    """Gambar garis vertikal putus-putus dari parameter segmen dan jeda."""
    height = frame.shape[0]
    for y in range(0, height, dash + gap):
        cv2.line(frame, (x, y), (x, min(height, y + dash)), color, thickness)


def _clamp_px(value: float | None, limit: int) -> int | None:
    """Konversi koordinat ke piksel bulat lalu batasi ke area frame."""
    if value is None:
        return None
    # Koordinat maksimum adalah indeks piksel terakhir, bukan ukuran frame.
    return max(0, min(limit - 1, int(round(value))))


def draw_overlay(
    frame,
    detections=(),
    decision: MissionDecision | None = None,
    command=None,
    *,
    fps: float | None = None,
    speed_mps: float | None = None,
    heading_deg: float | None = None,
    battery_pct: int | None = None,
    servo_outputs: tuple[int | None, ...] | None = None,
    rc_channels: tuple[int | None, ...] | None = None,
    inference_ms: float | None = None,
    loop_ms: float | None = None,
    zone: int | None = None,
    gates: int = 0,
    sync_offset_ms: float | None = None,
    center_x: float | None = None,
    zone_left_x: float | None = None,
    zone_center_x: float | None = None,
    zone_right_x: float | None = None,
    distances: list[float | None] | None = None,
    reason: str | None = None,
    show_zones: bool = True,
    show_horizon: bool = True,
):
    """Gambar seluruh HUD langsung pada ``frame`` dan kembalikan frame itu.

    Parameter deteksi dan keputusan adalah data misi; parameter telemetry
    bersifat opsional agar replay tanpa MAVLink tetap dapat ditampilkan.
    ``distances`` sejajar dengan ``detections`` dan boleh berisi ``None``.
    """
    height, width = frame.shape[:2]
    # Gunakan tengah frame sebagai referensi steering bila titik pusat tidak diberikan.
    cx = _clamp_px(center_x if center_x is not None else width / 2.0, width) or 0

    if show_horizon:
        mid = height // 2
        cv2.line(frame, (0, mid), (width, mid), _HORIZON_COLOR, 1)

    if show_zones:
        for value, color, thickness in (
            (zone_left_x, _ZONE_COLOR, 1),
            (zone_center_x, (110, 110, 110), 1),
            (zone_right_x, _ZONE_COLOR, 1),
        ):
            x = _clamp_px(value, width)
            if x is not None:
                cv2.line(frame, (x, 0), (x, height), color, thickness)

    _dashed_vline(frame, cx, _CENTER_COLOR, 2)

    # Lewati item yang bukan tipe deteksi; jarak hanya ditampilkan bila indeksnya tersedia.
    for index, item in enumerate(detections):
        if not isinstance(item, Detection):
            continue
        color = _LABEL_COLORS.get(item.label, _DEFAULT_COLOR)
        x1 = _clamp_px(item.x, width)
        y1 = _clamp_px(item.y, height)
        x2 = _clamp_px(item.x + item.width, width)
        y2 = _clamp_px(item.y + item.height, height)
        if x1 is None or y1 is None or x2 is None or y2 is None:
            continue
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        tag = f"{item.label} {item.confidence:.2f}"
        if item.tracked:
            tag += "~"
        if distances and index < len(distances) and distances[index] is not None:
            tag += f" {distances[index]:.1f}m"
        _text(frame, tag, x1, max(14, y1 - 6), 0.45, color)
        cv2.circle(frame, (int(round(item.center_x)), int(round(item.y + item.height / 2))),
                   3, color, -1)

    # Pilih target aktual dari keputusan, atau buat petunjuk lurus berbasis bias steering.
    target_x = None if decision is None else decision.target_x
    target_label = None if decision is None else decision.target_label
    heading_guidance = False
    if (decision is not None and target_x is None
            and decision.state.value not in ("DONE", "SAFE_STOP", "ABORT")):
        # Bias relatif terhadap setengah lebar frame menggeser target dari garis tengah.
        target_x = cx + decision.steer_bias * max(cx, 1)
        target_label = target_label or "straight"
        heading_guidance = True
    error = None
    if target_x is not None:
        target_px = _clamp_px(target_x, width)
        if target_px is not None:
            line_color = (0, 200, 255) if heading_guidance else _TARGET_COLOR
            cv2.line(frame, (target_px, 0), (target_px, height), line_color, 2)
            bar_y = max(10, height - 28)
            cv2.arrowedLine(frame, (cx, bar_y), (target_px, bar_y),
                            line_color, 2, tipLength=0.15)
            error = target_px - cx
            label = (f"{'guide' if heading_guidance else target_label or 'target'} x={target_px} "
                     f"err={error:+d}px")
            _text(frame, label, min(cx, target_px) + 4, bar_y - 6, 0.45,
                  line_color)

    # Gabungkan status misi dan telemetry ke baris HUD yang ringkas.
    state = decision.state.value if decision is not None else "-"
    target_text = "-" if target_x is None else str(int(round(target_x)))
    error_text = "-" if error is None else f"{error:+d}px"
    zone_text = "-" if zone is None else str(zone)

    lines: list[tuple[str, tuple[int, int, int], float]] = [
        (f"FPS {fps:5.1f}" if fps is not None else "FPS  --.-", _HUD_ACCENT, 0.62),
        (f"STATE {state}  gates {gates}", _HUD_ACCENT, 0.55),
        (f"{'guide' if heading_guidance else 'target'} {target_label or '-'}"
         f"  x={target_text}  err={error_text}  zone {zone_text}",
         _HUD_TEXT, 0.50),
    ]
    if command is not None:
        lines.append((f"steer {command.steering_pwm}  throttle {command.throttle_pwm}",
                      _HUD_TEXT, 0.50))
    if rc_channels:
        steering_channel = rc_channels[0] if len(rc_channels) >= 1 else None
        throttle_channel = rc_channels[2] if len(rc_channels) >= 3 else None
        lines.append((
            f"RC IN ch1={steering_channel if steering_channel is not None else '--'}"
            f" ch3={throttle_channel if throttle_channel is not None else '--'}",
            (180, 220, 180), 0.45,
        ))
    lines.append((f"speed {'--' if speed_mps is None else f'{speed_mps:.2f}'} m/s"
                  f"  hdg {'--' if heading_deg is None else f'{heading_deg:.1f}'}",
                  _HUD_TEXT, 0.50))
    lines.append((f"batt {'--' if battery_pct is None else f'{battery_pct}%'}"
                  f"  inf {'--' if inference_ms is None else f'{inference_ms:.1f}ms'}"
                  f"  loop {'--' if loop_ms is None else f'{loop_ms:.0f}ms'}",
                  _HUD_TEXT, 0.50))
    if sync_offset_ms is not None:
        lines.append((f"sync {sync_offset_ms:+.1f} ms  objects {len(detections)}",
                      (200, 200, 200), 0.50))
    else:
        lines.append((f"objects {len(detections)}", (200, 200, 200), 0.50))
    if servo_outputs:
        visible_outputs = [
            f"{channel}={value if value is not None else '--'}"
            for channel, value in enumerate(servo_outputs, start=1)
            if value is not None
        ]
        if visible_outputs:
            lines.append((f"SERVO OUT {' '.join(visible_outputs[:4])}",
                          _HUD_ACCENT, 0.45))

    # Ukur teks awal untuk mengecilkan seluruh HUD secara proporsional bila perlu.
    base_sizes = [cv2.getTextSize(text, _FONT, scale, 1)[0] for text, _, scale in lines]
    max_text_width = max(size[0] for size in base_sizes)
    available = max(60, width - 20)
    fit = min(1.0, available / max_text_width) if max_text_width > 0 else 1.0
    if fit < 1.0:
        # Shrink the whole HUD on narrow frames instead of letting text run off
        # the right edge (e.g. a 320x240 test clip).
        lines = [(text, color, max(0.3, scale * fit)) for text, color, scale in lines]
    sizes = [cv2.getTextSize(text, _FONT, scale, 1)[0] for text, _, scale in lines]
    # Sisakan margin panel dan jarak vertikal agar teks tidak menempel tepi.
    panel_width = min(width - 8, max(size[0] for size in sizes) + 18)
    line_height = max(size[1] for size in sizes) + 6
    panel_height = line_height * len(lines) + 10
    _panel(frame, 6, 6, panel_width, panel_height)

    y = 6 + line_height
    for (text, color, scale), (_, text_height) in zip(lines, sizes):
        _text(frame, text, 14, y, scale, color)
        y += line_height

    if reason:
        _text(frame, reason[:max(16, width // 6)], 8, height - 8, 0.45, (230, 230, 230))
    return frame
