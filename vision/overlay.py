"""OpenCV overlay drawing helpers for bounding boxes, ROI circle, and HUD."""

from typing import Dict, List, Optional, Tuple
import cv2

COLOR_ROI = (255, 220, 0)         # cyan-yellow for ROI circle
COLOR_ROI_LOCKED = (0, 255, 0)    # green when target is inside the ROI zone
COLOR_BBOX = (50, 200, 50)        # green for secondary bounding boxes
COLOR_BEST_BBOX = (50, 50, 255)   # red for the tracked detection
COLOR_LINE = (200, 200, 200)      # white line from ROI to body
COLOR_TEXT = (255, 255, 255)      # white text
COLOR_TEXT_BG = (0, 0, 0)         # black text background


def draw_label(
    frame,
    text: str,
    origin: Tuple[int, int],
    font_scale: float = 0.55,
    thickness: int = 1,
) -> None:
    """Draw text with a solid background rectangle for readability."""
    font = cv2.FONT_HERSHEY_SIMPLEX
    (tw, th), baseline = cv2.getTextSize(text, font, font_scale, thickness)
    x, y = origin
    cv2.rectangle(
        frame,
        (x - 2, y - th - baseline - 2),
        (x + tw + 2, y + baseline),
        COLOR_TEXT_BG,
        cv2.FILLED,
    )
    cv2.putText(
        frame,
        text,
        (x, y - baseline),
        font,
        font_scale,
        COLOR_TEXT,
        thickness,
        cv2.LINE_AA,
    )


def render_overlay(
    frame,
    detections: List[Dict],
    best: Optional[Dict],
    roi_center: Tuple[int, int],
    roi_radius: int,
    target_class: str,
    show_all: bool,
) -> None:
    """Draw detections, tracked target vector, ROI zone, and HUD onto frame."""
    frame_h, frame_w = frame.shape[:2]

    if show_all:
        for det in detections:
            if det is best:
                continue
            x1, y1, x2, y2 = det["bbox"]
            cv2.rectangle(frame, (x1, y1), (x2, y2), COLOR_BBOX, 2)
            draw_label(frame, f"{det['class']} {det['conf']:.0%}", (x1, y2 + 18))

    if best is not None:
        x1, y1, x2, y2 = best["bbox"]
        cx, cy = best["center"]

        cv2.rectangle(frame, (x1, y1), (x2, y2), COLOR_BEST_BBOX, 2)
        cv2.circle(frame, (cx, cy), 5, COLOR_BEST_BBOX, -1)
        cv2.line(frame, roi_center, (cx, cy), COLOR_LINE, 1, cv2.LINE_AA)

        draw_label(frame, f"{best['class']} {best['conf']:.0%}", (x1, y1 - 6))
        draw_label(
            frame,
            f"err=({best['err_x']:+d},{best['err_y']:+d}) "
            f"dist={best['distance']:.1f}px {best['direction']}",
            (x1, y2 + 18),
        )

    locked = best is not None and best["in_zone"]
    roi_color = COLOR_ROI_LOCKED if locked else COLOR_ROI
    cv2.circle(frame, roi_center, roi_radius, roi_color, 2, cv2.LINE_AA)
    cv2.circle(frame, roi_center, 4, roi_color, -1)
    draw_label(
        frame,
        "LOCKED" if locked else "ROI",
        (roi_center[0] - roi_radius, roi_center[1] - roi_radius - 6),
    )

    hud = f"{frame_w}x{frame_h}  |  {len(detections)} {target_class}(s) detected"
    draw_label(frame, hud, (10, frame_h - 10), font_scale=0.45)
