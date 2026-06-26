# Hardware Wiring Guide
## Autonomous Rescue Drone — Pixhawk 2.4.8 + Raspberry Pi 4B

---

## Wiring Overview

```
Battery (LiPo 3S/4S)
    │
    ▼
  PDB (Power Distribution Board)
    ├─── BLDC Motor 1 (Front-Left)  ←→ ESC 1
    ├─── BLDC Motor 2 (Front-Right) ←→ ESC 2
    ├─── BLDC Motor 3 (Rear-Right)  ←→ ESC 3
    ├─── BLDC Motor 4 (Rear-Left)   ←→ ESC 4
    └─── 5V BEC → Pixhawk 2.4.8 Power Port
                  Raspberry Pi 4B (via USB-C or GPIO 5V)

ESC Signal wires → Pixhawk MAIN OUT ports 1–4

Pixhawk 2.4.8
    ├─── GPS Port        → GPS SE 100 (6-pin JST-GH)
    ├─── TELEM1 Port     → 915 MHz Telemetry Radio (to GCS)
    ├─── TELEM2 Port     → Raspberry Pi 4B GPIO (UART)  ─── see table below
    ├─── RC IN           → FlySky FS-iA6B receiver (PPM/IBUS)
    ├─── USB             → Raspberry Pi 4B USB-A (alternative to UART)
    └─── BUZZER/SAFETY   → Safety switch + buzzer module

Raspberry Pi 4B
    ├─── GPIO 14 (TXD)   → Pixhawk TELEM2 RX  (cross-wired)
    ├─── GPIO 15 (RXD)   → Pixhawk TELEM2 TX
    ├─── GPIO GND        → Pixhawk GND (common ground)
    ├─── CSI Port        → Pi Camera Module 2 (flat ribbon)
    └─── USB-A           → Webcam (optional, for V4L2 mode)
```

---

## Pixhawk 2.4.8 Port Pinout

### GPS Port (6-pin JST-GH)
| Pin | Signal   | GPS Wire Colour |
|-----|----------|-----------------|
| 1   | VCC (5V) | Red             |
| 2   | TX (GPS RX) | White        |
| 3   | RX (GPS TX) | Green        |
| 4   | SCL      | Yellow          |
| 5   | SDA      | Blue            |
| 6   | GND      | Black           |

### TELEM2 Port (6-pin JST-GH) → Raspberry Pi GPIO
| TELEM2 Pin | Signal | RPi GPIO |
|-----------|--------|----------|
| 1 | VCC (5V) | *do NOT connect — RPi has its own 5V* |
| 2 | TX       | GPIO 15 (RXD, pin 10) |
| 3 | RX       | GPIO 14 (TXD, pin 8)  |
| 4 | CTS      | *leave unconnected* |
| 5 | RTS      | *leave unconnected* |
| 6 | GND      | GND (pin 6 or 14)     |

> ⚠️ **Logic level**: Pixhawk TELEM2 operates at 3.3 V. Raspberry Pi GPIO is
> also 3.3 V — direct connection is safe. Do NOT use a 5 V Arduino level.

---

## Raspberry Pi 4B GPIO Reference

```
                    3V3  (1) (2)  5V
                  GPIO2  (3) (4)  5V
                  GPIO3  (5) (6)  GND  ← connect to Pixhawk GND
                  GPIO4  (7) (8)  GPIO14 (TXD) ← → Pixhawk TELEM2 RX
                    GND  (9)(10)  GPIO15 (RXD) ← ← Pixhawk TELEM2 TX
                 GPIO17 (11)(12)  GPIO18
                 GPIO27 (13)(14)  GND
                 ...
```

---

## ESC to Pixhawk Main Out

| Motor Position | Pixhawk MAIN OUT | ArduCopter Motor Map (X-frame) |
|---------------|-----------------|-------------------------------|
| Front-Left    | OUT 1           | Motor 1 (CCW) |
| Front-Right   | OUT 2           | Motor 2 (CW)  |
| Rear-Right    | OUT 3           | Motor 3 (CCW) |
| Rear-Left     | OUT 4           | Motor 4 (CW)  |

Connect ESC signal (white) + GND (black) to Pixhawk output rail.
**Do NOT connect ESC red 5 V rail to Pixhawk if PDB has a BEC connected.**

---

## 915 MHz Telemetry Radio

| Radio Pin | Pixhawk TELEM1 Pin |
|-----------|-------------------|
| VCC       | 1 (5V)            |
| TX        | 2 (Pixhawk RX)    |
| RX        | 3 (Pixhawk TX)    |
| GND       | 6 (GND)           |

Pair the air-side radio to the ground-side radio before first use
(both ship pre-paired; use Mission Planner → **Optional Hardware → SiK Radio**
if you need to re-pair or change the net ID).

---

## Power Budget (Approx.)

| Component | Current Draw |
|-----------|-------------|
| Raspberry Pi 4B | 600–1500 mA @ 5V |
| Pi Camera Module 2 | 250 mA @ 5V |
| Pixhawk 2.4.8 | 250 mA @ 5V |
| GPS SE 100 | 100 mA @ 5V |
| Telemetry Radio | 100 mA @ 5V |
| 4× ESC + Motors (hover) | ~10–15 A @ battery V |

Use a **5 V / 3 A** BEC or UBEC for powering the companion electronics rail.
Do **not** power the Raspberry Pi from the Pixhawk USB output (only 500 mA).

---

## Common Wiring Mistakes

| Symptom | Likely Cause |
|---------|-------------|
| Pixhawk beeps on boot, no GPS lock | GPS connector reversed or GPS not powered |
| RPi can't talk to Pixhawk over UART | TX/RX swapped, or `SERIAL2_PROTOCOL` not set to 2 |
| Motors spin up on arm in wrong direction | Motor or ESC wires phase-swapped (swap any 2 of 3 motor wires) |
| ESC calibration fails | BEC 5V on ESC red wire shorting Pixhawk rail |
| Raspberry Pi reboots when motors spin | Insufficient 5V supply; add capacitor or use separate BEC |
