"""
detector.py — Main YOLO detection and ROI tracking loop.

Run from the repository root with either:
    python vision/detector.py
    python -m vision.detector
"""

from pathlib import Path
import sys
import threading
from typing import Dict, List, Optional, Tuple

import cv2
import torch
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


def resolve_y_ratio(target_class: str, person_y_ratio: float) -> float:
    """Use upper-body ratio for 'person' and box center (0.5) for all other classes."""
    return person_y_ratio if target_class == "person" else 0.5


def resolve_aim_y(
    y1: int,
    y2: int,
    target_class: str,
    person_y_ratio: float,
    top_margin_px: int = 25,
) -> int:
    """
    Compute the vertical aim coordinate. For 'person', if the bounding box top
    touches the upper edge of the image (y1 <= top_margin_px), aim at y=0 so
    the pitch servo tilts higher until the top of the box clears the edge.
    """
    if target_class == "person" and y1 <= top_margin_px:
        return 0
    y_ratio = resolve_y_ratio(target_class, person_y_ratio)
    return y1 + int((y2 - y1) * y_ratio)


def extract_detections(
    results,
    target_class: str,
    roi_center: Tuple[int, int],
    roi_radius: int,
    person_y_ratio: float = 0.2,
) -> List[Dict]:
    """Convert YOLO boxes into structured detection dictionaries."""
    detections: List[Dict] = []
    for box in results.boxes:
        x1, y1, x2, y2 = map(int, box.xyxy[0])
        conf = float(box.conf[0])
        cx = (x1 + x2) // 2
        cy = resolve_aim_y(y1, y2, target_class, person_y_ratio)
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


class TargetState:
    """Thread-safe holder for the active YOLO target class."""

    def __init__(self, initial_class: str) -> None:
        self._lock = threading.Lock()
        self._target_class = initial_class

    def get(self) -> str:
        with self._lock:
            return self._target_class

    def set(self, target_class: str) -> bool:
        """Update the active target class. Returns True if it changed."""
        with self._lock:
            if self._target_class == target_class:
                return False
            self._target_class = target_class
            return True


def run(
    cfg: AppConfig,
    stop_event: Optional[threading.Event] = None,
    target_state: Optional[TargetState] = None,
) -> None:
    """Run the webcam detection, overlay, and ESP32 serial feed loop."""
    use_cuda = torch.cuda.is_available()
    print(
        f"[INFO] Loading YOLO model: {cfg.detection.model_weights} "
        f"(device={'cuda' if use_cuda else 'cpu'}, imgsz={cfg.detection.imgsz})"
    )
    model = YOLO(cfg.detection.model_weights)
    current_class = target_state.get() if target_state is not None else cfg.detection.target_class
    target_id = resolve_target_class_id(model, current_class)

    y_ratio = resolve_y_ratio(current_class, cfg.detection.person_y_ratio)
    print(f"[INFO] Tracking class: '{current_class}' (id={target_id}, y_ratio={y_ratio})")
    print(f"[INFO] ROI radius={cfg.roi.radius}px")
    print("[INFO] Controls: Left-click = set ROI center | 'r' = reset | 's' = save | 'q' = quit\n")

    cap = cv2.VideoCapture(cfg.detection.camera_index)
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open camera at index {cfg.detection.camera_index}.")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.detection.frame_width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.detection.frame_height)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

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
        while stop_event is None or not stop_event.is_set():
            if target_state is not None:
                requested_class = target_state.get()
                if requested_class != current_class:
                    target_id = resolve_target_class_id(model, requested_class)
                    current_class = requested_class
                    missed_frames = 0
                    bridge.send("NO_DETECT")
                    print(f"[INFO] Switched tracking target to: '{current_class}' (id={target_id})")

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
                imgsz=cfg.detection.imgsz,
                half=use_cuda,
                max_det=5,
                verbose=False,
            )[0]

            detections = extract_detections(
                results,
                current_class,
                roi_center,
                cfg.roi.radius,
                cfg.detection.person_y_ratio,
            )
            best = min(detections, key=lambda d: d["distance"]) if detections else None

            render_overlay(
                frame,
                detections,
                best,
                roi_center,
                cfg.roi.radius,
                current_class,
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
