# Vision Pipeline & ESP32 Serial Feed

Real-time target detection using **YOLOv8** + **OpenCV**, with a configurable
circular Region of Interest (ROI) and live error-signal streaming to an ESP32.

---

## Running

### Integrated Server + Vision (Recommended)

```powershell
python main.py
```

Starts UDP discovery (`37020`), the Flask HTTP API (`5000`), and the main-thread vision loop:
- `GET /` — Server health & service identity (`"service": "robotic_arm"`)
- `GET /status` — Current mission state (`running`, `object`, `error`)
- `POST /start` — Body `{"object": "<label>"}` (starts tracking, or switches target live if already running)
- `POST /stop` — Stops tracking, releases the camera, and sends `NO_DETECT` (laser OFF)

### Standalone Vision Only

```powershell
python vision/detector.py
```

### Live Tuning Controls (OpenCV Window)
- **Left-click** anywhere on the video window → moves the ROI center to that pixel (useful for aligning the crosshair with where the laser dot lands)
- **`r`** → resets the ROI center back to the camera frame center (`null`)
- **`s`** → saves the current `roi.center` to `config/settings.json`
- **`c`** → re-centers the servos to `90° + (yaw_offset, pitch_offset)`
- **`q`** → quits (turns laser off and closes serial)

---

## Configuration (`config/settings.json`)

| Key | Default | Description |
|---|---|---|
| `roi.center` | `null` | `null` = auto-center on camera frame, or `[x, y]` |
| `roi.radius` | `60` | Target zone radius in pixels |
| `detection.confidence` | `0.5` | Minimum YOLO confidence |
| `detection.target_class` | `"person"` | COCO class name to track |
| `detection.camera_index` | `0` | Webcam index |
| `detection.model_weights` | `"yolov8n.pt"` | YOLO weights file (or exported `.onnx`/OpenVINO) |
| `detection.imgsz` | `320` | YOLO inference size (`320` for speed, `640` for range) |
| `detection.person_y_ratio` | `0.2` | Vertical aim ratio for `"person"` (`0.2` = upper chest; other classes use `0.5`) |
| `detection.frame_width` | `640` | Camera capture width |
| `detection.frame_height` | `480` | Camera capture height |
| `serial.enabled` | `true` | Enable serial output to ESP32 |
| `serial.port` | `"COM15"` | ESP32 serial port |
| `serial.baud` | `115200` | Serial baud rate (must match `controller.ino`) |
| `servo.yaw_offset` | `0.0` | Startup displacement from `90°` for yaw servo |
| `servo.pitch_offset` | `0.0` | Startup displacement from `90°` for pitch servo |
| `tracker.max_missed_frames` | `8` | Frames to `HOLD` before sending `NO_DETECT` (starts search sweep) |
| `server.service_id` | `"robotic_arm"` | Service identifier checked during UDP discovery & `GET /` |
| `server.host` | `"0.0.0.0"` | HTTP server bind address |
| `server.http_port` | `5000` | Flask HTTP API port |
| `server.discovery_port` | `37020` | UDP broadcast discovery port |
| `server.supported_objects` | `[...]` | Allowed target labels accepted by `POST /start` |

---

## Serial Protocol (to `controller/controller.ino`)

- **On connect / press `c`**:
  `CENTER,<yaw_offset>,<pitch_offset>\n`
  - Centers servos to `90° + offset` and turns laser OFF.
- **Target detected**:
  `ERR,<err_x>,<err_y>,<in_zone>\n`
  - `err_x`: `aim_x - roi_cx` (pixels)
  - `err_y`: `aim_y - roi_cy` (pixels; forced to `0` if `"person"` top `y1 <= 25` to tilt higher)
  - `in_zone`: `1` when inside the ROI circle (laser ON), `0` otherwise (laser OFF)
- **Brief missed detection (`<= max_missed_frames`)**:
  `HOLD\n` — pauses servos in place without starting search.
- **Target lost (`> max_missed_frames`)**:
  `NO_DETECT\n` — turns laser OFF and starts the 180° pan-tilt search sweep.
