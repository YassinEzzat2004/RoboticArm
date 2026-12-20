"""Configuration loader for the vision pipeline."""

from dataclasses import dataclass
import json
from pathlib import Path
from typing import Optional, Tuple

PROJECT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_SETTINGS_PATH = PROJECT_ROOT / "config" / "settings.json"


@dataclass(frozen=True)
class RoiConfig:
    center: Optional[Tuple[int, int]]
    radius: int


@dataclass(frozen=True)
class DetectionConfig:
    confidence: float
    target_class: str
    camera_index: int
    model_weights: str
    imgsz: int
    person_y_ratio: float
    frame_width: int
    frame_height: int


@dataclass(frozen=True)
class DisplayConfig:
    window_name: str
    show_all_detections: bool


@dataclass(frozen=True)
class SerialConfig:
    enabled: bool
    port: str
    baud: int


@dataclass(frozen=True)
class ServoConfig:
    yaw_offset: float
    pitch_offset: float


@dataclass(frozen=True)
class TrackerConfig:
    max_missed_frames: int


@dataclass(frozen=True)
class ServerConfig:
    service_id: str
    host: str
    http_port: int
    discovery_port: int
    supported_objects: Tuple[str, ...]


@dataclass(frozen=True)
class AppConfig:
    roi: RoiConfig
    detection: DetectionConfig
    display: DisplayConfig
    serial: SerialConfig
    servo: ServoConfig
    tracker: TrackerConfig
    server: ServerConfig


def save_roi_center(
    center: Optional[Tuple[int, int]],
    path: Path = DEFAULT_SETTINGS_PATH,
) -> None:
    """Persist roi.center to settings.json while preserving other settings."""
    data = json.loads(path.read_text(encoding="utf-8"))
    data["roi"]["center"] = [center[0], center[1]] if center is not None else None
    path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def load_config(path: Path = DEFAULT_SETTINGS_PATH) -> AppConfig:
    """Load application settings from JSON into structured dataclasses."""
    data = json.loads(path.read_text(encoding="utf-8"))

    raw_center = data["roi"].get("center")
    center = (int(raw_center[0]), int(raw_center[1])) if raw_center is not None else None

    raw_servo = data.get("servo", {})
    raw_tracker = data.get("tracker", {})
    raw_server = data.get("server", {})
    default_objects = (
        "person", "handbag", "bottle", "cup", "spoon", "chair",
        "mouse", "remote", "cell phone", "book", "clock", "scissors",
    )

    return AppConfig(
        roi=RoiConfig(
            center=center,
            radius=int(data["roi"]["radius"]),
        ),
        detection=DetectionConfig(
            confidence=float(data["detection"]["confidence"]),
            target_class=str(data["detection"]["target_class"]),
            camera_index=int(data["detection"]["camera_index"]),
            model_weights=str(data["detection"]["model_weights"]),
            imgsz=int(data["detection"].get("imgsz", 320)),
            person_y_ratio=float(data["detection"].get("person_y_ratio", 0.2)),
            frame_width=int(data["detection"].get("frame_width", 640)),
            frame_height=int(data["detection"].get("frame_height", 480)),
        ),
        display=DisplayConfig(
            window_name=str(data["display"]["window_name"]),
            show_all_detections=bool(data["display"]["show_all_detections"]),
        ),
        serial=SerialConfig(
            enabled=bool(data["serial"]["enabled"]),
            port=str(data["serial"]["port"]),
            baud=int(data["serial"]["baud"]),
        ),
        servo=ServoConfig(
            yaw_offset=float(raw_servo.get("yaw_offset", 0.0)),
            pitch_offset=float(raw_servo.get("pitch_offset", 0.0)),
        ),
        tracker=TrackerConfig(
            max_missed_frames=int(raw_tracker.get("max_missed_frames", 8)),
        ),
        server=ServerConfig(
            service_id=str(raw_server.get("service_id", "robotic_arm")),
            host=str(raw_server.get("host", "0.0.0.0")),
            http_port=int(raw_server.get("http_port", 5000)),
            discovery_port=int(raw_server.get("discovery_port", 37020)),
            supported_objects=tuple(
                str(obj).strip().lower()
                for obj in raw_server.get("supported_objects", default_objects)
            ),
        ),
    )
