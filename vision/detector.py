"""
detector.py — YOLO Body Detection with Circular ROI Tracking
=============================================================
Detects persons using YOLOv8 (COCO weights) from a webcam feed.
Computes distance & direction from the detected body center to a
configurable circular Region of Interest (ROI) drawn on the frame.

Output is printed to stdout in a structured format ready for Arduino.
"""

import cv2
import math
import numpy as np
from ultralytics import YOLO

# ══════════════════════════════════════════════════════════════════════════════
#  CONFIGURATION  ← Edit these values to customise behaviour
# ══════════════════════════════════════════════════════════════════════════════

# ── ROI (Region of Interest) ──────────────────────────────────────────────────
ROI_CENTER = (320, 240)     # (x, y) pixel position of the circular ROI center
ROI_RADIUS = 60             # radius of the ROI circle in pixels

# ── Detection ─────────────────────────────────────────────────────────────────
CONFIDENCE    = 0.5         # minimum detection confidence (0.0 – 1.0)
TARGET_CLASS  = "person"    # COCO class name to track
CAMERA_INDEX  = 0           # webcam index (0 = default camera)
MODEL_WEIGHTS = "yolov8n.pt"  # YOLOv8 nano — auto-downloaded on first run

# ── Display ───────────────────────────────────────────────────────────────────
WINDOW_NAME   = "YOLO Body Detector"
SHOW_ALL_DETECTIONS = True  # draw all persons, even if not the closest to ROI

# ── Colours (BGR) ─────────────────────────────────────────────────────────────
COLOR_ROI       = (255, 220,   0)   # cyan-yellow for ROI circle
COLOR_BBOX      = ( 50, 200,  50)   # green for bounding boxes
COLOR_BEST_BBOX = ( 50,  50, 255)   # red for the best (closest) detection
COLOR_LINE      = (200, 200, 200)   # white line from ROI to body
COLOR_TEXT      = (255, 255, 255)   # white text
COLOR_TEXT_BG   = (  0,   0,   0)   # black text background

# ══════════════════════════════════════════════════════════════════════════════
#  ARDUINO OUTPUT  (PySerial — uncomment to enable)
# ══════════════════════════════════════════════════════════════════════════════
# import serial
# SERIAL_PORT = "COM3"      # change to your Arduino port (e.g. /dev/ttyUSB0)
# SERIAL_BAUD = 9600
# ser = serial.Serial(SERIAL_PORT, SERIAL_BAUD, timeout=1)

# ══════════════════════════════════════════════════════════════════════════════
#  HELPERS
# ══════════════════════════════════════════════════════════════════════════════

def euclidean_distance(p1, p2):
    """Return Euclidean distance between two (x, y) points."""
    return math.sqrt((p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2)


def compute_direction(roi_center, body_center):
    """
    Compute the angle and a cardinal label from roi_center to body_center.

    Coordinate system (screen-space):
        0   = right   (+x axis)
        90  = down    (+y axis, screen downward)
        180 = left
        270 = up

    Returns:
        angle_deg (float) : angle in [0, 360)
        label     (str)   : one of CENTER / RIGHT / DOWN-RIGHT / DOWN /
                            DOWN-LEFT / LEFT / UP-LEFT / UP / UP-RIGHT
    """
    dx = body_center[0] - roi_center[0]
    dy = body_center[1] - roi_center[1]   # positive = downward on screen

    distance = math.sqrt(dx * dx + dy * dy)

    # If the body center is inside the ROI, call it CENTER
    if distance < ROI_RADIUS:
        return 0.0, "CENTER"

    angle_rad = math.atan2(dy, dx)            # range: -pi to +pi
    angle_deg = math.degrees(angle_rad) % 360  # range: 0 to 360

    # Map angle to 8-direction label (45-degree sectors)
    directions = [
        "RIGHT",        #   0 +/- 22.5
        "DOWN-RIGHT",   #  45 +/- 22.5
        "DOWN",         #  90 +/- 22.5
        "DOWN-LEFT",    # 135 +/- 22.5
        "LEFT",         # 180 +/- 22.5
        "UP-LEFT",      # 225 +/- 22.5
        "UP",           # 270 +/- 22.5
        "UP-RIGHT",     # 315 +/- 22.5
    ]
    index = int((angle_deg + 22.5) / 45) % 8
    return angle_deg, directions[index]


def draw_label(frame, text, origin, font_scale=0.55, thickness=1):
    """Draw text with a solid background rectangle for readability."""
    font = cv2.FONT_HERSHEY_SIMPLEX
    (tw, th), baseline = cv2.getTextSize(text, font, font_scale, thickness)
    x, y = origin
    cv2.rectangle(frame,
                  (x - 2, y - th - baseline - 2),
                  (x + tw + 2, y + baseline),
                  COLOR_TEXT_BG, cv2.FILLED)
    cv2.putText(frame, text, (x, y - baseline),
                font, font_scale, COLOR_TEXT, thickness, cv2.LINE_AA)


def format_arduino_line(class_name, bbox, center, distance, angle, direction):
    """
    Return a single structured line suitable for serial transmission.

    Format:
        DETECT|class=person|bbox=x1,y1,x2,y2|cx=320|cy=240|dist=134.2|angle=315.0|dir=UP-LEFT
    """
    x1, y1, x2, y2 = bbox
    cx, cy = center
    return (
        f"DETECT"
        f"|class={class_name}"
        f"|bbox={x1},{y1},{x2},{y2}"
        f"|cx={cx}|cy={cy}"
        f"|dist={distance:.1f}"
        f"|angle={angle:.1f}"
        f"|dir={direction}"
    )


# ══════════════════════════════════════════════════════════════════════════════
#  MAIN LOOP
# ══════════════════════════════════════════════════════════════════════════════

def main():
    # ── Load model ────────────────────────────────────────────────────────────
    print(f"[INFO] Loading YOLO model: {MODEL_WEIGHTS}")
    model = YOLO(MODEL_WEIGHTS)

    # Resolve the integer class ID for TARGET_CLASS
    class_names = model.names                         # {id: name, ...}
    target_id   = next(
        (cid for cid, name in class_names.items() if name == TARGET_CLASS),
        None
    )
    if target_id is None:
        raise ValueError(
            f"Class '{TARGET_CLASS}' not found in model names: "
            f"{list(class_names.values())}"
        )

    print(f"[INFO] Tracking class: '{TARGET_CLASS}' (id={target_id})")
    print(f"[INFO] ROI center={ROI_CENTER}, radius={ROI_RADIUS}px")
    print(f"[INFO] Press 'q' to quit.\n")

    # ── Open camera ───────────────────────────────────────────────────────────
    cap = cv2.VideoCapture(CAMERA_INDEX)
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open camera at index {CAMERA_INDEX}.")

    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)

    while True:
        ret, frame = cap.read()
        if not ret:
            print("[WARN] Empty frame — retrying...")
            continue

        frame_h, frame_w = frame.shape[:2]

        # ── Run YOLO inference ────────────────────────────────────────────────
        results = model(
            frame,
            conf=CONFIDENCE,
            classes=[target_id],
            verbose=False
        )[0]

        detections = []   # list of dicts, one per person detected

        for box in results.boxes:
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            conf  = float(box.conf[0])
            cx    = (x1 + x2) // 2
            cy    = (y1 + y2) // 2
            dist  = euclidean_distance((cx, cy), ROI_CENTER)
            angle, direction = compute_direction(ROI_CENTER, (cx, cy))

            detections.append({
                "class":     TARGET_CLASS,
                "bbox":      (x1, y1, x2, y2),
                "center":    (cx, cy),
                "conf":      conf,
                "distance":  dist,
                "angle":     angle,
                "direction": direction,
            })

        # ── Choose best detection (closest to ROI center) ─────────────────────
        best = (
            min(detections, key=lambda d: d["distance"])
            if detections else None
        )

        # ── Draw ──────────────────────────────────────────────────────────────

        # Draw all non-best detections (lighter colour)
        if SHOW_ALL_DETECTIONS:
            for det in detections:
                if det is best:
                    continue
                x1, y1, x2, y2 = det["bbox"]
                cv2.rectangle(frame, (x1, y1), (x2, y2), COLOR_BBOX, 2)
                draw_label(frame,
                           f"{det['class']} {det['conf']:.0%}",
                           (x1, y2 + 18))

        # Draw best detection (prominent colour + line to ROI)
        if best:
            x1, y1, x2, y2 = best["bbox"]
            cx, cy          = best["center"]

            # Bounding box
            cv2.rectangle(frame, (x1, y1), (x2, y2), COLOR_BEST_BBOX, 2)

            # Body center dot
            cv2.circle(frame, (cx, cy), 5, COLOR_BEST_BBOX, -1)

            # Line from ROI center to body center
            cv2.line(frame, ROI_CENTER, (cx, cy), COLOR_LINE, 1, cv2.LINE_AA)

            # Labels on the bounding box
            draw_label(frame,
                       f"{best['class']} {best['conf']:.0%}",
                       (x1, y1 - 6))
            draw_label(frame,
                       f"dist={best['distance']:.1f}px  "
                       f"{best['direction']}  "
                       f"{best['angle']:.1f}deg",
                       (x1, y2 + 18))

        # Draw ROI circle (always on top)
        cv2.circle(frame, ROI_CENTER, ROI_RADIUS, COLOR_ROI, 2, cv2.LINE_AA)
        cv2.circle(frame, ROI_CENTER, 4,           COLOR_ROI, -1)
        draw_label(frame, "ROI",
                   (ROI_CENTER[0] - ROI_RADIUS,
                    ROI_CENTER[1] - ROI_RADIUS - 6))

        # HUD — frame dimensions and detection count
        hud = f"{frame_w}x{frame_h}  |  {len(detections)} person(s) detected"
        draw_label(frame, hud, (10, frame_h - 10), font_scale=0.45)

        # ── Print Arduino-ready output ─────────────────────────────────────────
        if best:
            line = format_arduino_line(
                best["class"],
                best["bbox"],
                best["center"],
                best["distance"],
                best["angle"],
                best["direction"],
            )
            print(line)
            # Uncomment to send over serial:
            # ser.write((line + "\n").encode())
        else:
            print("NO_DETECT")

        # ── Show frame ────────────────────────────────────────────────────────
        cv2.imshow(WINDOW_NAME, frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()
    # ser.close()  # uncomment if using PySerial


if __name__ == "__main__":
    main()
