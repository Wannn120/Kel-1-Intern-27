"""Monocular distance estimates from known object dimensions.

The camera is the only perception sensor, so distance is inferred from the
apparent bounding-box height using a pinhole-camera model.  The result is an
estimate, not a measurement: focal length, buoy height, camera pitch, and the
object's visible height all need calibration on the real hull.
"""

import math

from usv.core.types import Detection


def focal_length_px(frame_width_px: int, horizontal_fov_deg: float) -> float:
    """Konversi horizontal FOV kamera menjadi panjang fokus dalam pixel."""
    if frame_width_px <= 0 or horizontal_fov_deg <= 0:
        return 0.0
    # FOV dibatasi 179° untuk menghindari nilai tangen yang tidak stabil.
    fov = math.radians(min(179.0, horizontal_fov_deg))
    return (frame_width_px / 2.0) / math.tan(fov / 2.0)


def estimate_distance_m(pixel_height: float, real_height_m: float,
                        focal_px: float) -> float | None:
    """Estimasi pinhole: jarak = panjang-fokus × tinggi-asli / tinggi-pixel."""
    if pixel_height <= 0 or real_height_m <= 0 or focal_px <= 0:
        return None
    # Rumus pinhole: jarak berbanding terbalik dengan tinggi objek pada citra.
    return focal_px * real_height_m / pixel_height


def detection_distance_m(detection: Detection | None, frame_width_px: int,
                         camera: dict | None = None,
                         mission: dict | None = None) -> float | None:
    """Estimasi jarak deteksi memakai tinggi buoy khusus label atau tinggi default."""
    if detection is None:
        return None
    # Salin fallback kosong agar parameter kamera dan misi aman dari perubahan di luar.
    camera = camera or {}
    mission = mission or {}
    heights = mission.get("buoy_real_height_m") or {}
    # Tinggi fisik per label dapat dikalibrasi; label tanpa data memakai nilai default.
    real_height = float(heights.get(
        detection.label, mission.get("buoy_default_height_m", 0.45)))
    focal = camera.get("focal_length_px")
    # Skala focal_length_px jika resolusi frame saat ini berbeda dari referensinya.
    if focal is not None:
        reference = float(camera.get("focal_reference_width")
                          or camera.get("width") or frame_width_px)
        focal = float(focal) * frame_width_px / max(reference, 1.0)
    else:
        focal = focal_length_px(frame_width_px, float(camera.get("horizontal_fov_deg", 60.0)))
    return estimate_distance_m(float(detection.height), real_height, float(focal))


def detection_distances(detections, frame_width_px: int,
                        camera: dict | None = None,
                        mission: dict | None = None) -> list[float | None]:
    """Estimate distance for every detection, preserving list order.

    Used by the HUD to label each box with a metric distance without changing
    mission decisions (which still use ``detection_distance_m`` only when
    ``mission.use_metric_distance`` is enabled).
    """
    return [detection_distance_m(item, frame_width_px, camera, mission)
            for item in detections]
