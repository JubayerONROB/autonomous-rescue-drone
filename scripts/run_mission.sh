#!/usr/bin/env bash
# scripts/run_mission.sh
# ======================
# Launch the full Autonomous Rescue Drone system.
# Activates the virtual environment and starts the vision pipeline.
#
# Usage:
#   ./scripts/run_mission.sh [--no-drone] [--no-stream] [--debug]
#
# Options:
#   --no-drone    Run without drone GPS connection (camera test mode)
#   --no-stream   Disable MJPEG stream server
#   --debug       Set log level to DEBUG

set -euo pipefail

VENV_DIR="${HOME}/.venvs/drone_env"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG="${REPO_ROOT}/config/drone_params.yaml"

# ── Parse args ────────────────────────────────────────────────────────────────
NO_DRONE=""
NO_STREAM=""
DEBUG=""

for arg in "$@"; do
    case $arg in
        --no-drone)  NO_DRONE="--no-drone"  ;;
        --no-stream) NO_STREAM="--no-stream" ;;
        --debug)     DEBUG="--debug"          ;;
    esac
done

# ── Activate venv ─────────────────────────────────────────────────────────────
if [[ -f "${VENV_DIR}/bin/activate" ]]; then
    # shellcheck disable=SC1091
    source "${VENV_DIR}/bin/activate"
else
    echo "⚠  Virtual environment not found at ${VENV_DIR}."
    echo "   Run: ./scripts/install.sh"
    exit 1
fi

# ── Read config ───────────────────────────────────────────────────────────────
# Use python to parse the YAML config for port/baud defaults
PORT=$(python3 -c "
import yaml, sys
try:
    cfg = yaml.safe_load(open('${CONFIG}'))
    print(cfg['drone']['connection_string'])
except Exception:
    print('/dev/ttyACM0')
")
BAUD=$(python3 -c "
import yaml, sys
try:
    cfg = yaml.safe_load(open('${CONFIG}'))
    print(cfg['drone']['baud_rate'])
except Exception:
    print('115200')
")
MODEL=$(python3 -c "
import yaml, sys
try:
    cfg = yaml.safe_load(open('${CONFIG}'))
    print(cfg['vision']['model_path'])
except Exception:
    print('models/yolov8n.pt')
")

# ── Pre-flight checks ─────────────────────────────────────────────────────────
echo ""
echo "🚁  Autonomous Rescue Drone — System Launch"
echo "─────────────────────────────────────────────"
echo "  Repo root  : ${REPO_ROOT}"
echo "  Config     : ${CONFIG}"
echo "  Drone port : ${PORT} @ ${BAUD} baud"
echo "  Model      : ${MODEL}"
echo "  No-drone   : ${NO_DRONE:-false}"
echo "─────────────────────────────────────────────"
echo ""

if [[ ! -f "${REPO_ROOT}/${MODEL}" && ! -f "${MODEL}" ]]; then
    echo "⚠  Model file not found: ${MODEL}"
    echo "   Run: wget -O models/yolov8n.pt https://github.com/ultralytics/assets/releases/download/v8.2.0/yolov8n.pt"
    [[ -z "${NO_DRONE}" ]] && exit 1 || echo "   Continuing anyway (--no-drone mode) …"
fi

# ── Launch ────────────────────────────────────────────────────────────────────
cd "${REPO_ROOT}"

PYTHONPATH="${REPO_ROOT}" python3 src/vision/pipeline.py \
    --model  "${MODEL}"  \
    --port   "${PORT}"   \
    --baud   "${BAUD}"   \
    ${NO_DRONE}          \
    ${DEBUG}

echo ""
echo "✅  Pipeline exited cleanly."
