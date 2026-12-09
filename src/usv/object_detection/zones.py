"""Pembagian lintasan horizontal menjadi empat zona berdasarkan koordinat x."""

from enum import IntEnum


class HorizontalZone(IntEnum):
    """Kode zona posisi objek dari kiri ke kanan layar."""

    FAR_LEFT = 1
    LEFT_CENTER = 2
    RIGHT_CENTER = 3
    FAR_RIGHT = 4


def classify_x(x: float, left: float, center: float, right: float) -> HorizontalZone:
    """Klasifikasikan koordinat x memakai tiga batas zona yang terurut."""
    # Urutan batas ini wajib benar agar tiap bagian zona tidak tumpang tindih.
    # Parameter ini menentukan empat rentang zona; semua batas harus berurutan.
    if not left < center < right:
        raise ValueError("zone thresholds must satisfy left < center < right")
    # Titik x yang berada di luar batas kiri/kanan dipetakan ke tepi terluar.
    if x < left:
        return HorizontalZone.FAR_LEFT
    if x < center:
        return HorizontalZone.LEFT_CENTER
    if x <= right:
        return HorizontalZone.RIGHT_CENTER
    return HorizontalZone.FAR_RIGHT
