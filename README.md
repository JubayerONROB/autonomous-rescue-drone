# 🚁 Autonomous Rescue Drone — Locating Survivors

> **Bangladesh University of Engineering and Technology** · Sep 2024 – Dec 2024
>
> An AI-powered, GPS-guided autonomous UAV for Search & Rescue (SAR) operations in disaster zones.

[![ArduPilot](https://img.shields.io/badge/Flight%20Stack-ArduPilot-blue)](https://ardupilot.org/)
[![Python](https://img.shields.io/badge/Python-3.9%2B-yellow)](https://python.org)
[![YOLOv8](https://img.shields.io/badge/Vision-YOLOv8n-green)](https://ultralytics.com)
[![DroneKit](https://img.shields.io/badge/MAVLink-DroneKit-orange)](https://dronekit-python.readthedocs.io/)
[![License](https://img.shields.io/badge/License-MIT-lightgrey)](LICENSE)

---

## 📋 Project Poster

[![View Poster](https://img.shields.io/badge/Project%20Poster-View%20PDF-red?logo=adobe-acrobat-reader)](docs/Drone_poster.pdf)

> A one-page visual summary of the project — system overview, hardware, AI pipeline, and results.

---

## 📌 Motivation

Natural disasters — earthquakes, floods, wildfires — create hazardous, inaccessible zones where every second counts. In 2024, severe floods in Bangladesh affected over **5.8 million people** and displaced more than **500,000**. Traditional rescue operations are bottlenecked by damaged infrastructure, dangerous terrain, and communication delays.

This project builds an **Autonomous Search and Rescue Drone** that:
- Scans disaster zones in real-time using AI-powered computer vision
- Autonomously navigates via GPS waypoints (ArduPilot / Mission Planner)
- Geo-tags survivor locations and transmits them to ground rescue teams instantly

---

## 🎯 Objectives

| Goal | Description |
|------|-------------|
| **Rapid Response** | Reach disaster areas faster than ground teams |
| **Survivor Detection** | Locate stranded individuals via RGB camera + YOLOv8 |
| **Safety** | Minimise risk to human rescuers in hazardous areas |
| **Geo-Tagging** | Transmit GPS-stamped survivor coordinates in real-time |

---

## 🏗️ System Architecture

```
┌─────────────────────────────────────────────────────────┐
│                   GROUND CONTROL                        │
│   Mission Planner / QGroundControl  ◄──── Telemetry    │
└─────────────────────┬───────────────────────────────────┘
                      │ 915 MHz Telemetry / 4G
┌─────────────────────▼───────────────────────────────────┐
│                  DRONE (Airframe)                       │
│                                                         │
│  ┌─────────────┐    ┌──────────────┐    ┌───────────┐  │
│  │  Pixhawk    │◄───│ Raspberry Pi │───►│  Camera   │  │
│  │  2.4.8      │    │    4B        │    │  Module   │  │
│  │ (ArduPilot) │    │  (AI / Comms)│    │ (RGB/V4L2)│  │
│  └──────┬──────┘    └──────┬───────┘    └───────────┘  │
│         │                  │                            │
│  ┌──────▼──────┐    ┌──────▼───────┐                   │
│  │  GPS SE 100 │    │  WiFi / 4G   │                   │
│  │  Module     │    │  Telemetry   │                   │
│  └─────────────┘    └──────────────┘                   │
│                                                         │
│  BLDC Motors x4 · ESC x4 · PDB · LiPo Battery          │
└─────────────────────────────────────────────────────────┘
```

### Data Flow
1. **Sensing** — Camera streams frames; GPS module tracks position
2. **Processing** — Raspberry Pi runs YOLOv8n, detects survivors at ~5 FPS
3. **Acting** — Pixhawk executes autonomous GPS waypoints (ArduPilot)
4. **Transmitting** — Geo-tagged detections sent to ground via telemetry

---

## 🔧 Hardware Components

| Component | Model / Spec |
|-----------|--------------|
| Airframe | Quadcopter frame |
| Flight Controller | Pixhawk 2.4.8 |
| Onboard Computer | Raspberry Pi 4B (4 GB RAM) |
| Camera | Raspberry Pi Camera Module 2 (IMX219) |
| GPS | GPS SE 100 |
| Motors | Brushless DC (BLDC) × 4 |
| ESCs | Electronic Speed Controllers × 4 |
| Telemetry | 915 MHz radio pair |
| RC Transmitter | FlySky (FS-i6) |
| Power | LiPo Battery + Power Distribution Board |

---

## 💻 Software Stack

| Layer | Technology |
|-------|------------|
| OS (onboard) | Raspberry Pi OS (Bookworm 64-bit) |
| Flight firmware | ArduPilot (ArduCopter 4.x) |
| Flight planning | Mission Planner / QGroundControl |
| Computer vision | OpenCV 4.x + Ultralytics YOLOv8n |
| MAVLink bridge | DroneKit-Python |
| Deep learning | PyTorch (ARM) |
| Data logging | CSV / JSON via Pandas |
| Comms | Socket (TCP/UDP), 4G/5G, 915 MHz telemetry |

---

## 🤖 AI Model Performance

- **Model:** YOLOv8n — trained for **50 epochs** on SAR dataset (Roboflow)
- **Train images:** 3,000 · **Test images:** 1,000

| Metric | Value |
|--------|-------|
| Precision | 0.717 |
| Recall | 0.647 |
| mAP@50 | 0.689 |
| mAP@50-95 | 0.401 |
| Inference FPS (RPi 4B) | ~5 FPS |

---

## 📁 Repository Structure

```
autonomous-rescue-drone/
├── src/
│   ├── vision/
│   │   ├── detector.py          # YOLOv8 human detection core
│   │   ├── tracker.py           # Centroid-based multi-person tracking
│   │   └── pipeline.py          # Full detection + tracking pipeline (entry point)
│   ├── navigation/
│   │   ├── gps_reader.py        # DroneKit GPS telemetry reader
│   │   ├── mission_uploader.py  # Autonomous waypoint mission builder
│   │   └── flight_modes.py      # Safe arming, takeoff, RTL helpers
│   └── comms/
│       ├── data_logger.py       # CSV/JSON geo-tagged detection logger
│       ├── telemetry_sender.py  # UDP/TCP data push to ground station
│       └── stream_server.py     # MJPEG live video stream server
├── config/
│   ├── drone_params.yaml        # Runtime config (ports, thresholds, etc.)
│   └── ardupilot_params.md      # ArduPilot parameter tuning guide
├── docs/
│   ├── Drone_poster.pdf         # Project poster (system overview & results)
│   ├── wiring_guide.md          # Hardware wiring reference
│   ├── setup_guide.md           # Full installation walkthrough
│   └── troubleshooting.md       # Common issues and fixes
├── models/
│   └── .gitkeep                 # Place yolov8n.pt or custom SAR model here
├── tests/
│   ├── test_detector.py
│   └── test_gps_reader.py
├── scripts/
│   ├── install.sh               # One-shot dependency installer
│   └── run_mission.sh           # Launch full system
├── requirements.txt
└── README.md
```

---

## ⚡ Quick Start

### 1. Clone the repository
```bash
git clone https://github.com/<your-username>/autonomous-rescue-drone.git
cd autonomous-rescue-drone
```

### 2. Run the installer
```bash
chmod +x scripts/install.sh
./scripts/install.sh
```

### 3. Place your model weights
```bash
# Copy your YOLOv8n weights (or custom SAR model) into models/
cp ~/yolov8n.pt models/
```

### 4. Configure
```bash
# Edit config/drone_params.yaml with your serial port, camera index, etc.
nano config/drone_params.yaml
```

### 5. Launch
```bash
./scripts/run_mission.sh
# Or run individual modules:
python3 src/vision/pipeline.py
```

---

## 📡 Operation Flow

```
[Initialize] → [Search Pattern / GPS Waypoints]
      ↓
[Capture Frame] → [YOLOv8 Detection]
      ↓
[Survivor Found?]
   YES → [Geo-Tag Location] → [Transmit to Ground] → [Hover / Drop Aid]
   NO  → [Continue Search] → [Low Battery?]
              ↓ YES
         [Return to Launch (RTL)]
```

---

## 👥 Team

| Name | Student ID |
|------|-----------|
| A.J.A. Jubayer Talukder | 2006081 |
| Sudipto Sarkar Joy | 2006082 |
| Rafatul Islam Tamim | 2006083 |
| Iffat Islam Pinky | 2006084 |
| Azwad Jahin Ifat | 2006085 |
| Tabassum Shikder Promy | 2006085 |

---

## 🚀 Future Work

- [ ] Power efficiency optimisation (solar-assist charging)
- [ ] Enhanced AI model (thermal imaging, night-vision)
- [ ] Real-time data speed improvement (5G integration)
- [ ] Advanced flight stability (wind compensation)
- [ ] Obstacle avoidance (LiDAR / ultrasonic)
- [ ] Extended field testing in diverse disaster environments
- [ ] Cost optimisation for large-scale deployment

---

## 📄 License

MIT License — see [LICENSE](LICENSE) for details.

---

## 🎬 Demo

📺 [Watch Project Demo on YouTube](https://youtu.be/r3i4aEx2VTE?si=_tawkESymoVIhkC5)
