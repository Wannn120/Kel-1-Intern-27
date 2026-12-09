# 9. Zona horizontal — `src/usv/object_detection/zones.py`

> Bagian 9 dari 23 · [Daftar isi](README.md)

- `HorizontalZone` (IntEnum): `FAR_LEFT=1`, `LEFT_CENTER=2`, `RIGHT_CENTER=3`,
  `FAR_RIGHT=4`.
- `classify_x(x, left, center, right)` memetakan `x` ke zona; memvalidasi
  `left < center < right`. Dipakai `main.py` untuk kolom `target_zone`.

---


← [Persepsi HSV klasik — `src/usv/object_detection/color_perception.py`](08-persepsi-hsv-klasik-src-usv-color-perception-py.md) · [Jarak monokular — `src/usv/object_detection/distance.py`](11-jarak-monokular-src-usv-distance-py.md) →
