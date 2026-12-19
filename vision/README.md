# Vision Pipeline & ESP32 Serial Feed

Real-time target detection using **YOLOv8** + **OpenCV**, with a configurable
circular Region of Interest (ROI) and live error-signal streaming to an ESP32.

---

## Running

```powershell
# Activate virtual environment (if using one)
.\robotic_arm_env\Scripts\activate

# Run the detector
python vision/detector.py
```

### Live Tuning Controls
- **Left-click** anywhere on the video window → moves the ROI center to that pixel (useful for aligning the crosshair with where the laser dot actually hits)
- **`r`** → resets the ROI center back to the camera frame center
- **`s`** → saves the current `roi.center` to `config/settings.json`
- **`q`** → quits

---

## Configuration (`config/settings.json`)

| Key | Default | Description |
|---|---|---|
| `roi.center` | `null` | `null` = auto-center on camera frame, or `[x, y]` |
| `roi.radius` | `60` | Target zone radius in pixels |
| `detection.confidence` | `0.5` | Minimum YOLO confidence |
| `detection.target_class` | `"person"` | COCO class name to track |
| `detection.camera_index` | `0` | Webcam index |
| `detection.model_weights` | `"yolov8n.pt"` | YOLO weights file |
| `serial.enabled` | `true` | Enable serial output to ESP32 |
| `serial.port` | `"COM3"` | ESP32 serial port |
| `serial.baud` | `115200` | Serial baud rate (must match `controller.ino`) |

---

## Serial Protocol (to `controller/controller.ino`)

- **Target detected**:
  `ERR,<err_x>,<err_y>,<in_zone>\n`
  - `err_x`: `object_cx - roi_cx` (pixels)
  - `err_y`: `object_cy - roi_cy` (pixels)
  - `in_zone`: `1` when inside the ROI circle (laser `HIGH`), `0` otherwise (laser `LOW`)
- **No target detected**:
  `NO_DETECT\n` (laser `LOW`)

---

## Tests

```powershell
python -m unittest discover -s tests
```
