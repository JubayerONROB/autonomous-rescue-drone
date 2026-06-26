# Setup Guide
## Autonomous Rescue Drone — Full Installation Walkthrough

---

## 1. Raspberry Pi OS Setup

Flash **Raspberry Pi OS Bookworm (64-bit)** to a 32 GB+ SD card using the
[Raspberry Pi Imager](https://www.raspberrypi.com/software/).

Enable SSH and configure WiFi in Imager's *Advanced Settings* before flashing.

Boot the Pi, then enable the camera:
```bash
sudo raspi-config
# → Interface Options → Camera → Enable
# → Interface Options → Serial Port
#   "Login shell over serial?" → No
#   "Serial port hardware?" → Yes
sudo reboot
```

---

## 2. System Dependencies

```bash
sudo apt-get update && sudo apt-get upgrade -y
sudo apt-get install -y \
    python3-pip python3-venv git \
    python3-opencv python3-numpy \
    python3-picamera2 libopenblas-dev \
    libatlas-base-dev libjasper-dev
```

---

## 3. Clone the Repository

```bash
cd ~
git clone https://github.com/<your-username>/autonomous-rescue-drone.git
cd autonomous-rescue-drone
```

---

## 4. Run the Installer

```bash
chmod +x scripts/install.sh
./scripts/install.sh
```

The installer will:
- Create a Python virtual environment (`~/.venvs/drone_env`)
- Install PyTorch (ARM build), Ultralytics YOLOv8, DroneKit, and all other deps
- Verify the installation

---

## 5. Manual Installation (if the script fails)

```bash
python3 -m venv --system-site-packages ~/.venvs/drone_env
source ~/.venvs/drone_env/bin/activate

# PyTorch for ARM (Raspberry Pi)
pip install --upgrade pip
pip install torch torchvision torchaudio

# Everything else
pip install -r requirements.txt

# Verify
python3 -c "import cv2, torch, ultralytics; print('OK')"
```

---

## 6. Model Weights

Download YOLOv8n weights (or your custom SAR model):

```bash
# Stock YOLOv8n (general detection — includes 'person' class)
wget -O models/yolov8n.pt \
    https://github.com/ultralytics/assets/releases/download/v8.2.0/yolov8n.pt

# OR copy your custom SAR model
cp ~/path/to/sar_model.pt models/sar_model.pt
# Then update config/drone_params.yaml: vision.model_path = models/sar_model.pt
```

---

## 7. Configure

Edit `config/drone_params.yaml`:

```yaml
drone:
  connection_string: /dev/ttyACM0   # ← match your Pixhawk port
gcs:
  ip: 192.168.1.100                  # ← your laptop's IP
```

Check which port the Pixhawk is on:
```bash
ls /dev/tty{ACM,USB}*
# USB → usually /dev/ttyACM0
# UART → /dev/ttyAMA0 or /dev/ttyS0
```

Grant serial port permission (one-time):
```bash
sudo usermod -a -G dialout $USER
# Log out and back in for this to take effect
```

---

## 8. Test Camera

```bash
source ~/.venvs/drone_env/bin/activate
python3 -c "
from picamera2 import Picamera2
import cv2
cam = Picamera2()
cam.start()
frame = cam.capture_array()
print('Camera OK — frame shape:', frame.shape)
cam.stop()
"
```

---

## 9. Test GPS Connection

```bash
python3 src/navigation/gps_reader.py --port /dev/ttyACM0 --baud 115200
```

Expected output:
```
Connecting to Pixhawk at /dev/ttyACM0 (baud=115200) …
Pixhawk connected. Firmware: ArduCopter V4.x.x
Waiting for 3D GPS fix (min 6 satellites) …
GPS[fix=1] Sats=0 — no valid fix        ← move outdoors
GPS[3D] Lat=23.726371 Lon=90.389270 Alt=12.3m Sats=8   ← ✅
```

---

## 10. Test Vision (No Drone Required)

```bash
python3 src/vision/pipeline.py --no-drone
# Press 'q' to quit
```

---

## 11. Full System Launch

```bash
./scripts/run_mission.sh
```

Or manually:
```bash
source ~/.venvs/drone_env/bin/activate
python3 src/vision/pipeline.py \
    --port /dev/ttyACM0 \
    --baud 115200 \
    --model models/yolov8n.pt
```

---

## 12. Thonny IDE Integration

1. Open Thonny on the Raspberry Pi.
2. Go to **Tools → Options → Interpreter**.
3. Select **Custom Python 3 interpreter**.
4. Browse to: `/home/pi/.venvs/drone_env/bin/python3`
5. Click OK.

Now Thonny uses the drone virtual environment — all packages available.

---

## Transferring Files to PC

```bash
# From your PC (SSH must be enabled on the Pi)
scp pi@<PI_IP>:~/autonomous-rescue-drone/detections.csv ~/Downloads/
scp pi@<PI_IP>:~/autonomous-rescue-drone/detected_human.avi ~/Downloads/
```

Or use FileZilla: `sftp://<PI_IP>` port 22, username `pi`.
