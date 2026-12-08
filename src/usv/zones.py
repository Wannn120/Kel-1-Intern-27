from enum import IntEnum


class HorizontalZone(IntEnum):
    FAR_LEFT = 1
    LEFT_CENTER = 2
    RIGHT_CENTER = 3
    FAR_RIGHT = 4


def classify_x(x: float, left: float, center: float, right: float) -> HorizontalZone:
    if not left < center < right:
        raise ValueError("zone thresholds must satisfy left < center < right")
    if x < left:
        return HorizontalZone.FAR_LEFT
    if x < center:
        return HorizontalZone.LEFT_CENTER
    if x <= right:
        return HorizontalZone.RIGHT_CENTER
    return HorizontalZone.FAR_RIGHT
