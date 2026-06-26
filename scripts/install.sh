#!/usr/bin/env bash
# scripts/install.sh
# ==================
# One-shot installer for the Autonomous Rescue Drone project.
# Run on Raspberry Pi 4B running Raspberry Pi OS Bookworm (64-bit).
#
# Usage:
#   chmod +x scripts/install.sh
#   ./scripts/install.sh

set -euo pipefail

VENV_DIR="${HOME}/.venvs/drone_env"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo ""
echo "╔══════════════════════════════════════════════════════╗"
echo "║   Autonomous Rescue Drone — Dependency Installer     ║"
echo "╚══════════════════════════════════════════════════════╝"
echo ""

# ── 1. System packages ────────────────────────────────────────────────────────
echo "▶ [1/6] Installing system packages …"
sudo apt-get update -qq
sudo apt-get install -y -qq \
    python3-pip python3-venv git \
    python3-opencv python3-numpy \
    python3-picamera2 \
    libopenblas-dev libatlas-base-dev \
    ffmpeg v4l-utils

# ── 2. Virtual environment ────────────────────────────────────────────────────
echo "▶ [2/6] Creating virtual environment at ${VENV_DIR} …"
python3 -m venv --system-site-packages "${VENV_DIR}"
# shellcheck disable=SC1091
source "${VENV_DIR}/bin/activate"
pip install --upgrade pip --quiet

# ── 3. PyTorch (ARM) ─────────────────────────────────────────────────────────
echo "▶ [3/6] Installing PyTorch for ARM …"
pip install torch torchvision torchaudio --quiet \
    || echo "⚠  PyTorch ARM wheel not found; trying standard index …" \
    && pip install torch torchvision torchaudio --quiet

# ── 4. Project requirements ───────────────────────────────────────────────────
echo "▶ [4/6] Installing project requirements …"
pip install --quiet -r "${REPO_ROOT}/requirements.txt"

# ── 5. Default model weights ──────────────────────────────────────────────────
MODEL_PATH="${REPO_ROOT}/models/yolov8n.pt"
if [[ ! -f "${MODEL_PATH}" ]]; then
    echo "▶ [5/6] Downloading YOLOv8n weights …"
    wget -q --show-progress \
        -O "${MODEL_PATH}" \
        "https://github.com/ultralytics/assets/releases/download/v8.2.0/yolov8n.pt" \
        || echo "⚠  Download failed. Manually copy yolov8n.pt to models/"
else
    echo "▶ [5/6] Model weights already present — skipping download."
fi

# ── 6. Verification ───────────────────────────────────────────────────────────
echo "▶ [6/6] Verifying installation …"
python3 - <<'PYEOF'
import sys
failures = []

for pkg in ["cv2", "numpy", "torch", "ultralytics"]:
    try:
        __import__(pkg)
        print(f"  ✅  {pkg}")
    except ImportError:
        print(f"  ❌  {pkg} — MISSING")
        failures.append(pkg)

# Picamera2 may not be importable outside RPi
try:
    import picamera2
    print("  ✅  picamera2")
except ImportError:
    print("  ⚠   picamera2 (not importable in this environment — OK on RPi)")

# DroneKit optional (may require drone hardware)
try:
    import dronekit
    print("  ✅  dronekit")
except ImportError:
    print("  ⚠   dronekit — install with: pip install dronekit")

if failures:
    print(f"\n❌ {len(failures)} package(s) missing. Re-run installer or install manually.")
    sys.exit(1)
else:
    print("\n🎉 All core packages verified.")
PYEOF

# ── Done ──────────────────────────────────────────────────────────────────────
echo ""
echo "╔══════════════════════════════════════════════════════╗"
echo "║  Installation complete!                              ║"
echo "║                                                      ║"
echo "║  Activate the environment:                           ║"
echo "║    source ${VENV_DIR}/bin/activate"
echo "║                                                      ║"
echo "║  Test (no drone):                                    ║"
echo "║    python3 src/vision/pipeline.py --no-drone         ║"
echo "║                                                      ║"
echo "║  Full launch:                                        ║"
echo "║    ./scripts/run_mission.sh                          ║"
echo "╚══════════════════════════════════════════════════════╝"
