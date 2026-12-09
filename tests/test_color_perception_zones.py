import cv2
import numpy as np

from usv.object_detection.color_perception import HSVColorDetector
from usv.object_detection.zones import HorizontalZone, classify_x


def detector_config():
    return {
        "hsv": {
            "roi_top_ratio": 0.0,
            "blur_kernel": 1,
            "morphology_kernel": 3,
            "minimum_area": 50,
            "maximum_area_ratio": 0.6,
            "clahe": {"enabled": False, "clip_limit": 2.0, "tile_grid_size": [8, 8]},
            "buoy": {"minimum_circularity": 0.2, "aspect_min": 0.35, "aspect_max": 2.8},
            "square": {"epsilon": 0.03, "maximum_aspect_error": 0.35, "minimum_solidity": 0.75},
            "ranges": {
                "be": [{"lower": [90, 100, 100], "upper": [130, 255, 255]}],
                "bg": [{"lower": [35, 100, 100], "upper": [80, 255, 255]}],
                "bk": [{"lower": [0, 0, 0], "upper": [179, 255, 60]}],
                "br": [{"lower": [0, 100, 100], "upper": [12, 255, 255]},
                       {"lower": [168, 100, 100], "upper": [179, 255, 255]}],
                "sy": [{"lower": [18, 100, 100], "upper": [40, 255, 255]}],
            },
        }
    }


def test_zone_classification_uses_planning_boundaries():
    assert classify_x(229, 230, 256, 280) == HorizontalZone.FAR_LEFT
    assert classify_x(230, 230, 256, 280) == HorizontalZone.LEFT_CENTER
    assert classify_x(256, 230, 256, 280) == HorizontalZone.RIGHT_CENTER
    assert classify_x(281, 230, 256, 280) == HorizontalZone.FAR_RIGHT


def test_hsv_detector_finds_circle_and_square():
    hsv_frame = np.zeros((220, 320, 3), dtype=np.uint8)
    cv2.circle(hsv_frame, (80, 100), 30, (60, 220, 220), -1)
    cv2.rectangle(hsv_frame, (190, 70), (250, 130), (28, 220, 220), -1)
    frame = cv2.cvtColor(hsv_frame, cv2.COLOR_HSV2BGR)
    detected = HSVColorDetector(detector_config()).detect(frame)
    assert any(item.label == "bg" for item in detected)
    assert any(item.label == "sy" for item in detected)


def test_hsv_detector_rejects_overexposed_frame():
    settings = detector_config()
    settings["hsv"]["max_mean_v"] = 200
    hsv_frame = np.full((220, 320, 3), (0, 0, 255), dtype=np.uint8)
    cv2.circle(hsv_frame, (80, 100), 30, (60, 220, 220), -1)
    frame = cv2.cvtColor(hsv_frame, cv2.COLOR_HSV2BGR)
    detector = HSVColorDetector(settings)
    assert detector.detect(frame) == []
    assert detector.last_frame_rejected is True
