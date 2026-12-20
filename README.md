# 🎯 AutoAim — AI-Powered Robotic Targeting System

> A multipurpose, AI-driven robotic arm that autonomously detects, searches for,
> tracks, and aims at configurable targets in real time — controlled from a
> mobile app.

---

## Overview

**AutoAim** is an end-to-end intelligent targeting system built around a
2-axis robotic arm mounted with a **camera** and a **laser**. The system uses
computer vision (**YOLOv8**) running on a laptop to detect targets, compute
pixel error signals relative to a configurable circular Region of Interest (ROI),
and stream commands over USB Serial to an **ESP32** controller.

The ESP32 drives two 180° servos (**Yaw** and **Pitch**) using an adaptive PD
controller, sweeps in a 180° search pattern when no target is present, and
activates the laser only when the target is locked inside the ROI zone.

---

## System Architecture

```
┌─────────────────────────────────────────────────────┐
│                  Mobile Application                 │
│              (Flutter — in flutter/)                │
└────────────────────────┬────────────────────────────┘
                         │ Wi-Fi / BT
┌────────────────────────▼────────────────────────────┐
│                Laptop  (PC Side)                    │
│                                                     │
│  ┌─────────────┐    ┌──────────────────────────┐   │
│  │   Camera    │───▶│  YOLOv8 Inference Engine  │   │
│  │   Feed      │    │  Detection · Upper-body   │   │
│  └─────────────┘    │  ROI error · Missed hold  │   │
│                     └────────────┬───────────────┘   │
└──────────────────────────────────│──────────────────┘
                                   │ Serial (115200 baud)
┌──────────────────────────────────▼──────────────────┐
│                    ESP32 (MCU)                      │
│    LEDC PWM servos · Adaptive PD · Search sweep     │
│             PNP-driven Laser control                │
└─────────────────────────────────────────────────────┘
                         │
              ┌──────────▼──────────┐
              │    Robotic Arm      │
              │  Yaw servo   (D18)  │
              │  Pitch servo (D19)  │
              │  Laser       (D23)  │
              │  Camera    (fixed)  │
              └─────────────────────┘
```

---

## Key Features

- **Multi-target detection** using YOLOv8 on the COCO dataset (80 classes
  out of the box — humans, animals, objects…)
- **Upper-body person targeting** — aims at the upper torso (`person_y_ratio`)
  and automatically tilts higher if the person's head clips the top frame edge
- **Closed-loop adaptive PD control** — servo step size scales down near the
  ROI center with derivative damping to avoid overshoot
- **180° searching phase** — automatically pans Yaw (`5° ↔ 175°`) and steps
  Pitch (`70° ↔ 140°`) when no target is detected
- **Missed-frame grace period** — holds position briefly (`HOLD`) on short
  detection drops before entering search mode
- **Safe laser firing** — active only when a target is inside the ROI zone,
  with a 500 ms serial watchdog
- **Live ROI calibration** — click to reposition the ROI center on screen and
  save directly to `config/settings.json`

---

## Operating Modes

| Mode | Description |
|---|---|
| 🎯 **Hunt** | Track and aim at a selected animal or person (gazelle, horse, human, …) |
| 🎣 **Fish** | Fishing-rod simulation — detect and aim at fish / water surface targets |
| 🔍 **Search** | Scan an environment to locate a specific object (e.g. find a book in a library and point to it) |
| *(expandable)* | New modes can be added by defining a target class and a lock-on condition |

---

## Hardware

| Component | Pin / Details | Role |
|---|---|---|
| Robotic arm | 2-axis (180° servos) | Yaw + Pitch platform |
| Yaw servo | ESP32 **D18** (GPIO 18) | Left / right pan (`0°–180°`) |
| Pitch servo | ESP32 **D19** (GPIO 19) | Up / down tilt (`0°–180°`) |
| Laser module | ESP32 **D23** (GPIO 23) | Fixed below camera; PNP transistor (active `LOW`) |
| Camera | USB / webcam | Mounted on arm — live feed to laptop |
| ESP32 | 115200 baud USB Serial | Built-in LEDC PWM servo driver + search + laser |
| Laptop / PC | Python + Ultralytics | Runs YOLOv8 inference and sends error signals |
| Smartphone | Flutter (`flutter/`) | Mobile app for mode & target control |

> **Laser note**: The laser currently simulates a projectile.
> A physical projectile (e.g. bead launcher) is planned as a future extension
> if time permits.

---

## Software Stack

| Layer | Technology |
|---|---|
| Object detection | YOLOv8n (Ultralytics, `imgsz=320`) |
| Dataset | COCO (80 classes) + optional custom-trained weights |
| Vision pipeline | Python · OpenCV · PyTorch |
| API & discovery | Flask (HTTP `:5000`) · UDP discovery (`:37020`) |
| Serial communication | PySerial (`115200` baud) |
| Embedded control | ESP32 Arduino C++ (built-in LEDC PWM, no external servo lib) |
| Mobile app | Flutter (`flutter/`) |

---

## Repository Structure

```
RoboticArm/
│
├── main.py                   # Single entry point (HTTP API, UDP discovery & vision loop)
├── vision/                   # PC-side Python vision, server & serial feed
│   ├── __init__.py
│   ├── config.py             # Loads/saves config/settings.json
│   ├── detector.py           # YOLO detection, ROI, dynamic target & serial loop
│   ├── geometry.py           # Distance, error, and direction math
│   ├── overlay.py            # OpenCV bounding box, ROI & HUD rendering
│   ├── serial_bridge.py      # PySerial connection & command formatting
│   ├── server.py             # Flask HTTP API, UDP discovery & MissionManager
│   └── README.md             # Vision pipeline setup, API & serial protocol
│
├── controller/               # Embedded firmware
│   └── controller.ino        # ESP32 2-axis LEDC servo, search & laser controller
│
├── config/                   # Shared settings
│   └── settings.json         # ROI, detection, serial, servo offset & tracker config
│
├── flutter/                  # Mobile application
├── Docs/                     # Project documentation
├── requirements.txt          # Python dependencies
└── README.md                 # You are here
```

---

## Getting Started

See [`vision/README.md`](vision/README.md) for the full vision setup, live
tuning controls, and serial protocol specification.

```powershell
# Install Python dependencies
pip install -r requirements.txt

# Run the integrated server + vision system
python main.py
```

`main.py` starts UDP discovery (`37020`), the HTTP API (`5000`), and waits for `POST /start` (`{"object": "<label>"}`) from the app. Calling `POST /start` again with a different `object` switches the tracked target live, and `POST /stop` stops tracking and turns the laser off. For standalone local testing without the server, you can still run `python vision/detector.py`.

Flash [`controller/controller.ino`](controller/controller.ino) to the ESP32 via
Arduino IDE (`115200` baud). No external servo library is required.

---

## Roadmap

- [x] YOLO person/object detection with configurable circular ROI
- [x] ESP32 LEDC PWM servo & PNP laser integration (`D18`, `D19`, `D23`)
- [x] Closed-loop adaptive PD angle control
- [x] Configurable `90°` servo home offsets (`yaw_offset`, `pitch_offset`)
- [x] Upper-body person targeting + top-edge auto tilt-up
- [x] Missed-frame grace period (`HOLD`) + 180° pan-tilt searching sweep
- [x] Integrated Flask HTTP API (`GET /`, `GET /status`, `POST /start`, `POST /stop`) & UDP auto-discovery (`37020`)
- [ ] Mobile app integration (`flutter/`)
- [ ] Custom model training for non-COCO targets
- [ ] Projectile / bead launcher extension
