# ArduPilot Parameter Reference
## Autonomous Rescue Drone — Pixhawk 2.4.8 + ArduCopter 4.x

> Open Mission Planner → **Config/Tuning → Full Parameter List** and search
> for each parameter name below to read or write its value.

---

## 1. GPS & Pre-Arm Checks

| Parameter | Recommended Value | Notes |
|-----------|-------------------|-------|
| `GPS_TYPE`    | 1 | Auto (covers ublox M8N, M10) |
| `GPS_HDOP_GOOD` | 140 | Max HDOP before GPS is considered "good" (1.4) |
| `ARMING_CHECK` | 1 | All checks enabled (set to 0 only for bench testing) |
| `FS_GPS_ENABLE` | 2 | GPS failsafe → RTL on signal loss |

---

## 2. Flight Modes (Switch Positions on FlySky FS-i6)

| CH5 Switch | Mode | Use |
|-----------|------|-----|
| Position 1 | STABILIZE | Manual RC — bench/maiden flight |
| Position 2 | LOITER    | GPS hover for survivor inspection |
| Position 3 | AUTO      | Execute uploaded mission |

Mission Planner path: **Config → Flight Modes**

---

## 3. RTL (Return-to-Launch)

| Parameter | Recommended Value | Notes |
|-----------|-------------------|-------|
| `RTL_ALT`     | 2000 (cm = 20 m) | Climb to this altitude before returning |
| `RTL_SPEED`   | 500  (cm/s = 5 m/s) | Return speed |
| `RTL_LOIT_TIME` | 0 | No loiter at home before landing |
| `RTL_CONE_SLOPE` | 3 | Gradual descent cone |

---

## 4. Battery Failsafe

| Parameter | Recommended Value | Notes |
|-----------|-------------------|-------|
| `FS_BATT_ENABLE`  | 2 | Enable battery failsafe → RTL |
| `FS_BATT_VOLTAGE` | 11.1 | Low voltage threshold (3S LiPo ~15 %) |
| `FS_BATT_MAH`     | 0 | Disable mAh failsafe (optional) |
| `BATT_MONITOR`    | 4 | Analog voltage + current |

---

## 5. Loiter Mode Tuning

| Parameter | Recommended Value | Notes |
|-----------|-------------------|-------|
| `LOIT_SPEED`  | 500 (cm/s = 5 m/s) | Max horizontal speed in Loiter |
| `LOIT_ACC_MAX`| 250 (cm/s²) | Max acceleration |
| `LOIT_ANG_MAX`| 0 (auto from ANGLE_MAX) | Max lean angle |
| `ANGLE_MAX`   | 3000 (= 30°) | Global max lean angle |

---

## 6. Telemetry Port (TELEM2 for Raspberry Pi UART)

| Parameter | Value | Notes |
|-----------|-------|-------|
| `SERIAL2_PROTOCOL` | 2 | MAVLink 2 |
| `SERIAL2_BAUD`     | 57 | 57600 baud (match `/dev/ttyAMA0` config) |

For USB connection (`/dev/ttyACM0`) use `SERIAL0_*` — usually pre-configured.

---

## 7. Compass Calibration (do this outdoors, away from metal)

Mission Planner → **Initial Setup → Mandatory Hardware → Compass**

- Click **Start** and rotate the drone through all axes
- Ensure offsets are all below 300 (ideally < 150)

---

## 8. Accelerometer Calibration

Mission Planner → **Initial Setup → Mandatory Hardware → Accel Calibration**

- Follow the 6-position calibration procedure (flat, nose-up, etc.)

---

## 9. PID Quick-Start (F450-class quad, ~1.2 kg AUW)

| Axis  | P     | I     | D      |
|-------|-------|-------|--------|
| Roll  | 0.120 | 0.100 | 0.0030 |
| Pitch | 0.120 | 0.100 | 0.0030 |
| Yaw   | 0.200 | 0.020 | 0.0000 |

> Tune with Autotune mode for best results:
> 1. Set `AUTOTUNE_AXES` = 7 (all axes)
> 2. Fly in ALTHOLD, flip switch to AUTOTUNE, let the drone oscillate
> 3. Land; parameters auto-save

---

## 10. Companion Computer (Raspberry Pi) Integration Checklist

- [ ] `SERIAL2_PROTOCOL = 2` (MAVLink 2)
- [ ] `SERIAL2_BAUD = 57` (for UART) or USB auto-configured
- [ ] `SR2_POSITION = 2` Hz position stream to companion
- [ ] `SR2_EXTRA1 = 4` Hz attitude stream
- [ ] Disable `BRD_SER2_RTSCTS` if using UART without flow control

---

## Resources

- [ArduCopter Parameter List](https://ardupilot.org/copter/docs/parameters.html)
- [Mission Planner docs](https://ardupilot.org/planner/)
- [DroneKit Python](https://dronekit-python.readthedocs.io/)
