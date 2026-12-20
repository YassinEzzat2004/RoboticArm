"""Geometry and target-error calculations for ROI tracking."""

import math
from typing import Tuple

Point = Tuple[int, int]

_DIRECTIONS = (
    "RIGHT",
    "DOWN-RIGHT",
    "DOWN",
    "DOWN-LEFT",
    "LEFT",
    "UP-LEFT",
    "UP",
    "UP-RIGHT",
)


def euclidean_distance(p1: Point, p2: Point) -> float:
    """Return Euclidean distance between two (x, y) points."""
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])


def compute_error(roi_center: Point, body_center: Point) -> Tuple[int, int]:
    """Return signed (err_x, err_y) pixel offset from roi_center to body_center."""
    return body_center[0] - roi_center[0], body_center[1] - roi_center[1]


def compute_direction(roi_center: Point, body_center: Point, roi_radius: int) -> Tuple[float, str]:
    """
    Compute the screen-space angle (degrees) and 8-way cardinal label
    from roi_center to body_center. Returns (0.0, 'CENTER') inside roi_radius.
    """
    dx, dy = compute_error(roi_center, body_center)
    if math.hypot(dx, dy) <= roi_radius:
        return 0.0, "CENTER"

    angle_deg = math.degrees(math.atan2(dy, dx)) % 360
    index = int((angle_deg + 22.5) / 45) % 8
    return angle_deg, _DIRECTIONS[index]
