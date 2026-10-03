# 🎯 AutoAim — AI-Powered Robotic Targeting System

> A multipurpose, AI-driven robotic arm that autonomously detects, tracks, and
> aims at configurable targets in real time — controlled from a mobile app.

---

## Overview

**AutoAim** is an end-to-end intelligent targeting system built around a
2-axis robotic arm mounted with a **camera** and a **laser**. The system uses
computer vision (YOLOv8) running on a laptop to detect and track targets,
then drives the arm's motors to continuously aim the laser at the selected
target until it enters the crosshair zone.

The entire pipeline — from target selection to motor actuation — forms a
**closed-loop control system** capable of following moving targets across
multiple operating modes, all configured from a mobile application.

---

## System Architecture

```
┌─────────────────────────────────────────────────────┐
│                  Mobile Application                 │
│   Select mode · Select target class · Start/Stop   │
└────────────────────────┬────────────────────────────┘
                         │ Wi-Fi / BT
┌────────────────────────▼────────────────────────────┐
│                Laptop  (PC Side)                    │
│                                                     │
│  ┌─────────────┐    ┌──────────────────────────┐   │
│  │   Camera    │───▶│  YOLOv8 Inference Engine  │   │
│  │   Feed      │    │  Detection · Tracking     │   │
│  └─────────────┘    │  ROI · Closed-loop aim    │   │
│                     └────────────┬───────────────┘   │
└──────────────────────────────────│──────────────────┘
                                   │ Serial (USB)
┌──────────────────────────────────▼──────────────────┐
│                   Arduino (MCU)                      │
│         Motor driver · Angle control · Laser         │
└──────────────────────────────────────────────────────┘
                         │
              ┌──────────▼──────────┐
              │    Robotic Arm      │
              │  Yaw motor (L/R)    │
              │  Pitch motor (U/D)  │
              │  Camera  (fixed)    │
              │  Laser   (fixed)    │
              └─────────────────────┘
```

---

## Key Features

- **Multi-target detection** using YOLOv8 on the COCO dataset (80 classes
  out of the box — humans, animals, objects…)
- **Custom model training** when a target class is not in COCO
- **Closed-loop tracking** — arm angles are updated every N frames based on
  detected coordinates, continuously correcting until the target is centred
- **Moving target support** — tracking adapts in real time to target motion
- **Laser aiming** — laser is fixed relative to the camera; once the vision
  pipeline centres the target, the laser is on it
- **Mobile app control** — select mode, target class, and fire from your phone
- **Multipurpose modes** — the same hardware supports completely different
  use cases by changing the operating mode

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

| Component | Role |
|---|---|
| Robotic arm | 2-axis platform (yaw + pitch) |
| Motor × 2 | Yaw (left/right) and pitch (up/down) control |
| Camera | Mounted on the arm — live feed to the laptop |
| Laser module | Fixed below the camera; acts as the aiming indicator |
| Arduino (MCU) | Receives angle commands from laptop; drives motors and laser |
| Laptop / PC | Runs YOLO inference and the closed-loop control loop |
| Smartphone | Mobile app for mode selection and system control |

> **Laser note**: The laser currently simulates a projectile.
> A physical projectile (e.g. bead launcher) is planned as a future extension
> if time permits.

---

## Software Stack

| Layer | Technology |
|---|---|
| Object detection | YOLOv8 (Ultralytics) |
| Dataset | COCO (80 classes) + optional custom-trained weights |
| Vision pipeline | Python · OpenCV · NumPy |
| Serial communication | PySerial (laptop → Arduino) |
| Embedded control | Arduino C++ (motor driver + laser) |
| Mobile app | *(TBD — React Native / Flutter)* |

---

## Closed-Loop Control Flow

```
 ┌──────────┐     ┌──────────────┐     ┌─────────────────┐
 │  Camera  │────▶│  YOLO detect │────▶│  Compute error  │
 │  frame   │     │  + track     │     │  (dx, dy to ROI)│
 └──────────┘     └──────────────┘     └────────┬────────┘
                                                │
                                       ┌────────▼────────┐
                                       │  PID / velocity │
                                       │  update         │
                                       └────────┬────────┘
                                                │
                                       ┌────────▼────────┐
                                       │  Send angle     │
                                       │  cmd to Arduino │
                                       └────────┬────────┘
                                                │
                                       ┌────────▼────────┐
                                       │  Arm moves →    │
                                       │  new frame      │◀─── loop
                                       └─────────────────┘
```

The loop runs continuously. When the target's bounding-box center falls
within the circular ROI (the "lock-on zone"), the system holds position
and triggers the laser (or projectile, in the future extension).

---

## Repository Structure

```
robotic_arm/
│
├── vision/                   # PC-side Python code
│   ├── detector.py           # Main detection + ROI tracking loop
│   ├── roi.py                # ROI geometry helpers
│   ├── serial_bridge.py      # Serial sender to Arduino
│   └── utils.py              # Drawing & formatting utilities
│
├── arduino/                  # Embedded code
│   ├── arm_controller/       # Main Arduino sketch
│   └── calibration/          # Servo calibration sketch
│
├── config/                   # Shared settings
│   └── settings.json         # ROI, COM port, confidence, camera index…
│
├── mobile_app/               # Mobile application (TBD)
│
├── tests/                    # Unit tests
├── docs/                     # Wiring diagrams, protocol spec
├── requirements.txt          # Python dependencies
└── README.md                 # you are here
```

---

## Getting Started

See [`vision/README.md`](vision/README.md) for the full setup guide for the
vision pipeline (the part that is already implemented).

```bash
# Install Python dependencies
pip install -r requirements.txt

# Run the detector
python vision/detector.py
```

---

## Roadmap

- [x] YOLO person/object detection with configurable ROI
- [x] Distance & direction output (Arduino-ready serial format)
- [ ] Closed-loop angle control (PID)
- [ ] Arduino motor driver integration
- [ ] Multi-frame target tracking (velocity estimation)
- [ ] Mobile app — mode & target selection
- [ ] Custom model training for non-COCO targets
- [ ] Projectile / bead launcher extension

---

## Project Vision

AutoAim is designed to be a **platform**, not a single-purpose device.
The same arm, camera, and control loop can be repurposed by simply
switching the operating mode and target class from the mobile app —
whether that's spotting wildlife, finding a book on a shelf, or any
tracking task that can be framed as *"detect this class and aim at it"*.
