# Troubleshooting Guide
## Autonomous Rescue Drone

---

## GPS Issues

### `GPS Fix Type: 1 — Satellites: 0`
**Cause:** GPS module has no satellite view.

**Fix:**
1. Move the drone outdoors with a clear sky view.
2. Wait 2–5 minutes on first cold boot; up to 10 minutes if the module is new.
3. Ensure the GPS antenna faces **upward** and is at least 10 cm from motors.
4. Check GPS cable is seated firmly in Pixhawk GPS port.
5. In Mission Planner, set `GPS_TYPE = 1` (Auto).

**Debug script:**
```bash
python3 src/navigation/gps_reader.py --port /dev/ttyACM0
```

---

### `Is Armable: False`
**Cause:** Pre-arm checks failing. Common reasons:
- No GPS 3D fix
- Compass calibration needed
- RC not calibrated
- EKF not converged

**Fix:**
1. Check Mission Planner HUD for the specific pre-arm warning (shown in red).
2. Run Compass Calibration: **Initial Setup → Mandatory Hardware → Compass**.
3. Run Accelerometer Calibration.
4. Ensure RC transmitter is on and bound to receiver.

---

## Camera Issues

### `Camera not found` / `Picamera2 init error`
**Fix:**
```bash
# Check camera is enabled
sudo raspi-config  # Interface Options → Camera → Enable

# Check camera is detected
libcamera-hello --list-cameras

# Try V4L2 fallback
python3 src/vision/pipeline.py --no-drone --use-v4l2 --camera-device 0
```

### `expected input to have 3 channels, got 4`
**Cause:** Picamera2 defaults to XRGB (4-channel) output.

**Fix:** Already handled in `pipeline.py` via `cv2.COLOR_RGB2BGR` conversion.
If you see this error in custom code, add:
```python
frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
```

---

## YOLOv8 Issues

### `FileNotFoundError: models/yolov8n.pt`
**Fix:**
```bash
wget -O models/yolov8n.pt \
    https://github.com/ultralytics/assets/releases/download/v8.2.0/yolov8n.pt
```

### `AttributeError: 'Results' object has no attribute 'pandas'`
**Cause:** YOLOv8 removed the `.pandas()` API.

**Fix:** Use `.boxes.data` instead (already implemented in `detector.py`):
```python
raw = results[0].boxes.data.cpu().numpy()  # [x1,y1,x2,y2,conf,cls]
```

### Slow FPS (~0.7 FPS)
**Cause:** YOLOv8 is CPU-heavy on Raspberry Pi.

**Fixes:**
1. Use `frame_skip: 4` in `config/drone_params.yaml` (already default).
2. Reduce input resolution to 320×240.
3. Use `yolov8n.pt` (nano) — it's the fastest variant.
4. Export the model to ONNX or TFLite for RPi-optimised inference:
   ```bash
   yolo export model=models/yolov8n.pt format=onnx
   ```

---

## DroneKit / MAVLink Issues

### `Connection timed out`
**Fix:**
```bash
# Confirm port
ls /dev/tty{ACM,USB}*

# Confirm baud rate matches Pixhawk SERIAL0/SERIAL2 config
# USB → 115200, UART TELEM2 → 57600

# Grant permission
sudo usermod -a -G dialout $USER && sudo reboot
```

### `dronekit.APIException: Mode not supported`
**Fix:** Use the exact ArduCopter mode string:
```python
vehicle.mode = VehicleMode("LOITER")   # not "Loiter" or "loiter"
```

### `pymavlink not found`
```bash
pip install pymavlink dronekit
```

---

## Serial / UART Issues

### Raspberry Pi UART (`/dev/ttyAMA0`) not working
**Fix:**
```bash
sudo raspi-config
# Interface Options → Serial Port
# "Login shell over serial?" → No
# "Serial port hardware enabled?" → Yes
sudo reboot

# Then in /boot/config.txt, add:
echo "enable_uart=1" | sudo tee -a /boot/config.txt
```

### Permission denied on `/dev/ttyAMA0`
```bash
sudo usermod -a -G tty,dialout $USER
```

---

## Virtual Environment Issues

### `ModuleNotFoundError` when running scripts
**Fix:** Activate the virtual environment first:
```bash
source ~/.venvs/drone_env/bin/activate
python3 src/vision/pipeline.py --no-drone
```

### PyTorch not installing on ARM
```bash
# Use the specific ARM wheel index
pip install torch torchvision torchaudio \
    --extra-index-url https://download.pytorch.org/whl/arm
```

---

## Video Recording Issues

### Video saved but only a few seconds
**Cause:** The output `.avi` file closes when the program crashes.

**Fix:**
1. Wrap your loop in `try/finally` and call `out.release()` in `finally`.
2. Already handled in `pipeline.py` — use that instead of custom code.

### Can't open `detected_human.avi` on PC
**Fix:** Install the Xvid codec on your PC, or convert:
```bash
# On the Raspberry Pi, convert to MP4 (H.264) for universal compatibility
ffmpeg -i detected_human.avi -vcodec libx264 detected_human.mp4
```

---

## Network / Telemetry Issues

### GCS not receiving UDP packets
**Fix:**
1. Confirm both devices are on the same network.
2. Check firewall: `sudo ufw allow 5005/udp` on the GCS.
3. Verify the GCS IP in `config/drone_params.yaml`.
4. Test with the built-in listener:
   ```bash
   python3 -c "from src.comms.telemetry_sender import run_gcs_listener; run_gcs_listener()"
   ```

---

## Getting More Debug Output

```bash
# Set log level to DEBUG in config/drone_params.yaml:
# logging:
#   log_level: DEBUG

# Or set the env var before running:
PYTHONPATH=. LOG_LEVEL=DEBUG python3 src/vision/pipeline.py --no-drone
```
