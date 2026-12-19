"""
detector.py — Main YOLO detection and ROI tracking loop.

Run from the repository root with either:
    python vision/detector.py
    python -m vision.detector
"""

from pathlib import Path
import sys
from typing import Dict, List, Tuple

import cv2
from ultralytics import YOLO

# Allow running both as `python vision/detector.py` and `python -m vision.detector`
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from vision.config import AppConfig, load_config, save_roi_center
from vision.geometry import compute_direction, compute_error, euclidean_distance
from vision.overlay import render_overlay
from vision.serial_bridge import SerialBridge, format_center_command, format_serial_command


def resolve_target_class_id(model: YOLO, target_class: str) -> int:
    """Resolve the integer COCO class ID for target_class."""
    target_id = next(
        (cid for cid, name in model.names.items() if name == target_class),
        None,
    )
    if target_id is None:
        raise ValueError(
            f"Class '{target_class}' not found in model names: "
            f"{list(model.names.values())}"
        )
    return target_id


def extract_detections(
    results,
    target_class: str,
    roi_center: Tuple[int, int],
    roi_radius: int,
) -> List[Dict]:
    """Convert YOLO boxes into structured detection dictionaries."""
    detections: List[Dict] = []
    for box in results.boxes:
        x1, y1, x2, y2 = map(int, box.xyxy[0])
        conf = float(box.conf[0])
        cx = (x1 + x2) // 2
        cy = (y1 + y2) // 2
        err_x, err_y = compute_error(roi_center, (cx, cy))
        dist = euclidean_distance((cx, cy), roi_center)
        angle, direction = compute_direction(roi_center, (cx, cy), roi_radius)

        detections.append({
            "class":     target_class,
            "bbox":      (x1, y1, x2, y2),
            "center":    (cx, cy),
            "err_x":     err_x,
            "err_y":     err_y,
            "conf":      conf,
            "distance":  dist,
            "angle":     angle,
            "direction": direction,
            "in_zone":   dist <= roi_radius,
        })
    return detections


def run(cfg: AppConfig) -> None:
    """Run the webcam detection, overlay, and ESP32 serial feed loop."""
    print(f"[INFO] Loading YOLO model: {cfg.detection.model_weights}")
    model = YOLO(cfg.detection.model_weights)
    target_id = resolve_target_class_id(model, cfg.detection.target_class)

    print(f"[INFO] Tracking class: '{cfg.detection.target_class}' (id={target_id})")
    print(f"[INFO] ROI radius={cfg.roi.radius}px")
    print("[INFO] Controls: Left-click = set ROI center | 'r' = reset | 's' = save | 'q' = quit\n")

    cap = cv2.VideoCapture(cfg.detection.camera_index)
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open camera at index {cfg.detection.camera_index}.")

    bridge = SerialBridge(
        cfg.serial.enabled,
        cfg.serial.port,
        cfg.serial.baud,
        cfg.servo.yaw_offset,
        cfg.servo.pitch_offset,
    )
    missed_frames = 0
    cv2.namedWindow(cfg.display.window_name, cv2.WINDOW_NORMAL)

    roi_override = {"center": cfg.roi.center}

    def on_mouse(event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN:
            roi_override["center"] = (x, y)
            print(f"[INFO] ROI center moved to ({x}, {y}) (press 's' to save)")

    cv2.setMouseCallback(cfg.display.window_name, on_mouse)

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                print("[WARN] Empty frame — retrying...")
                continue

            frame_h, frame_w = frame.shape[:2]
            roi_center = (
                roi_override["center"]
                if roi_override["center"] is not None
                else (frame_w // 2, frame_h // 2)
            )

            results = model(
                frame,
                conf=cfg.detection.confidence,
                classes=[target_id],
                verbose=False,
            )[0]

            detections = extract_detections(
                results,
                cfg.detection.target_class,
                roi_center,
                cfg.roi.radius,
            )
            best = min(detections, key=lambda d: d["distance"]) if detections else None

            render_overlay(
                frame,
                detections,
                best,
                roi_center,
                cfg.roi.radius,
                cfg.detection.target_class,
                cfg.display.show_all_detections,
            )

            if best is not None:
                missed_frames = 0
                cmd = format_serial_command(best["err_x"], best["err_y"], best["in_zone"])
                print(
                    f"{cmd} | class={best['class']} | dist={best['distance']:.1f}px "
                    f"| dir={best['direction']}"
                )
            else:
                missed_frames += 1
                if missed_frames <= cfg.tracker.max_missed_frames:
                    cmd = "HOLD"
                    print(f"HOLD ({missed_frames}/{cfg.tracker.max_missed_frames})")
                else:
                    cmd = "NO_DETECT"
                    print(cmd)

            bridge.send(cmd)

            cv2.imshow(cfg.display.window_name, frame)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("r"):
                roi_override["center"] = None
                print("[INFO] ROI center reset to camera frame center")
            elif key == ord("c"):
                bridge.send(
                    format_center_command(cfg.servo.yaw_offset, cfg.servo.pitch_offset)
                )
                print(
                    f"[INFO] Sent CENTER command "
                    f"(90+({cfg.servo.yaw_offset:+.1f},{cfg.servo.pitch_offset:+.1f}))"
                )
            elif key == ord("s"):
                save_roi_center(roi_override["center"])
                print(f"[INFO] Saved roi.center={roi_override['center']} to settings.json")
    finally:
        cap.release()
        cv2.destroyAllWindows()
        bridge.close()


def main() -> None:
    run(load_config())


if __name__ == "__main__":
    main()
