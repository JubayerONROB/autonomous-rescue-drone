"""
src/vision/pipeline.py
======================
Full Detection + Tracking Pipeline  (main entry point for onboard vision)
--------------------------------------------------------------------------
Orchestrates:
  - Raspberry Pi Camera 2 capture (via Picamera2, with fallback to OpenCV/V4L2)
  - YOLOv8n human detection  (detector.py)
  - Centroid-based tracking   (tracker.py)
  - GPS overlay               (reads from navigation.gps_reader via a shared queue)
  - CSV logging               (comms.data_logger)
  - Optional video recording  (saves detected_human.avi)
  - Optional MJPEG stream     (comms.stream_server)

Usage
-----
Standalone (camera only, no drone connection required):
    python3 src/vision/pipeline.py --no-drone

With drone GPS:
    python3 src/vision/pipeline.py --port /dev/ttyACM0 --baud 115200

Press 'q' in the OpenCV window to stop.
"""

from __future__ import annotations

import argparse
import logging
import queue
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

# ---------------------------------------------------------------------------
# Local imports (allow running from repo root or src/)
# ---------------------------------------------------------------------------
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from src.vision.detector import HumanDetector
from src.vision.tracker import CentroidTracker

logger = logging.getLogger(__name__)
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s — %(message)s",
    datefmt="%H:%M:%S",
)

# ---------------------------------------------------------------------------
# Config defaults (also overridable via config/drone_params.yaml)
# ---------------------------------------------------------------------------
DEFAULT_MODEL      = ROOT / "models" / "yolov8n.pt"
DEFAULT_PORT       = "/dev/ttyACM0"
DEFAULT_BAUD       = 115200
FRAME_SKIP         = 4          # run YOLO every Nth frame (speed optimisation)
INPUT_SIZE         = (640, 480)
CONF_THRESHOLD     = 0.30
SAVE_VIDEO         = True
OUTPUT_VIDEO_PATH  = "detected_human.avi"
LOG_CSV_PATH       = "detections.csv"


# ---------------------------------------------------------------------------
# Camera helpers
# ---------------------------------------------------------------------------

def open_picamera2(size: tuple = INPUT_SIZE):
    """Try to open Picamera2. Returns picam2 instance or raises."""
    from picamera2 import Picamera2  # type: ignore
    picam = Picamera2()
    cfg = picam.create_video_configuration(main={"size": size})
    picam.configure(cfg)
    picam.start()
    logger.info("Picamera2 opened at %s", size)
    return picam


def open_v4l2(device: int = 0, size: tuple = INPUT_SIZE):
    """Fallback: open via OpenCV V4L2 backend."""
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,  size[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
    cap.set(cv2.CAP_PROP_FPS, 30)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open camera device {device} via V4L2.")
    logger.info("V4L2 camera opened (device %d) at %s", device, size)
    return cap


# ---------------------------------------------------------------------------
# GPS thread
# ---------------------------------------------------------------------------

_gps_queue: queue.Queue = queue.Queue(maxsize=1)

def gps_worker(port: str, baud: int, stop_event: threading.Event) -> None:
    """Background thread: continuously poll GPS from Pixhawk via DroneKit."""
    try:
        from dronekit import connect  # type: ignore
        logger.info("Connecting to drone on %s @ %d baud …", port, baud)
        vehicle = connect(port, wait_ready=True, baud=baud)
        logger.info("Drone connected. GPS type: %s", vehicle.gps_0.fix_type)

        while not stop_event.is_set():
            loc = vehicle.location.global_frame
            gps_data = {
                "latitude":  loc.lat,
                "longitude": loc.lon,
                "altitude":  loc.alt,
                "fix_type":  vehicle.gps_0.fix_type,
                "satellites": vehicle.gps_0.satellites_visible,
            }
            # Non-blocking put — drop stale data if consumer is slow
            try:
                _gps_queue.get_nowait()
            except queue.Empty:
                pass
            _gps_queue.put(gps_data)
            time.sleep(0.5)

        vehicle.close()
    except Exception as exc:
        logger.warning("GPS worker error: %s — continuing without GPS.", exc)


def get_latest_gps() -> dict:
    """Return the most recent GPS reading, or a null dict if unavailable."""
    try:
        return _gps_queue.get_nowait()
    except queue.Empty:
        return {"latitude": None, "longitude": None, "altitude": None}


# ---------------------------------------------------------------------------
# Overlay helpers
# ---------------------------------------------------------------------------

def draw_hud(frame: np.ndarray, gps: dict, count: int, fps: float) -> None:
    """Draw telemetry HUD on the frame in-place."""
    lat = gps.get("latitude")
    lon = gps.get("longitude")
    alt = gps.get("altitude")

    hud_lines = [
        f"People: {count}",
        f"FPS: {fps:.1f}",
        f"Lat: {lat:.6f}" if lat is not None else "Lat: --",
        f"Lon: {lon:.6f}" if lon is not None else "Lon: --",
        f"Alt: {alt:.1f} m" if alt is not None else "Alt: --",
    ]

    # Semi-transparent background strip
    overlay = frame.copy()
    cv2.rectangle(overlay, (0, 0), (250, 20 + 22 * len(hud_lines)), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.4, frame, 0.6, 0, frame)

    colors = [(0, 255, 0), (255, 255, 0), (0, 255, 255), (0, 255, 255), (0, 255, 255)]
    for i, (line, color) in enumerate(zip(hud_lines, colors)):
        cv2.putText(frame, line, (8, 20 + 22 * i),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)


def draw_tracks(frame: np.ndarray, tracker: CentroidTracker) -> None:
    """Draw centroid IDs for all active tracks."""
    for tid, person in tracker.tracked.items():
        cx, cy = person.centroid
        cv2.circle(frame, (cx, cy), 4, (255, 0, 0), -1)
        cv2.putText(frame, f"ID {tid}", (cx - 12, cy - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 0), 1)


# ---------------------------------------------------------------------------
# Main pipeline
# ---------------------------------------------------------------------------

def run_pipeline(args: argparse.Namespace) -> None:
    # ---- Initialise detector & tracker ----
    detector = HumanDetector(
        model_path=args.model,
        confidence_threshold=CONF_THRESHOLD,
        input_size=INPUT_SIZE,
    )
    tracker = CentroidTracker(max_disappeared=50, max_distance=80)

    # ---- Initialise camera ----
    use_picamera2 = not args.use_v4l2
    picam = cap = None
    try:
        if use_picamera2:
            picam = open_picamera2(INPUT_SIZE)
        else:
            cap = open_v4l2(args.camera_device, INPUT_SIZE)
    except Exception as exc:
        logger.warning("Primary camera open failed (%s). Trying fallback …", exc)
        if use_picamera2:
            cap = open_v4l2(args.camera_device, INPUT_SIZE)
        else:
            raise

    # ---- GPS thread ----
    stop_event = threading.Event()
    if not args.no_drone:
        gps_thread = threading.Thread(
            target=gps_worker,
            args=(args.port, args.baud, stop_event),
            daemon=True,
        )
        gps_thread.start()
    else:
        logger.info("Running in --no-drone mode: GPS disabled.")

    # ---- Optional video writer ----
    writer = None
    if SAVE_VIDEO:
        fourcc = cv2.VideoWriter_fourcc(*"XVID")
        writer = cv2.VideoWriter(OUTPUT_VIDEO_PATH, fourcc, 20.0, INPUT_SIZE)
        logger.info("Saving video to %s", OUTPUT_VIDEO_PATH)

    # ---- Optional CSV logger ----
    csv_log = None
    if not args.no_log:
        from src.comms.data_logger import DetectionLogger
        csv_log = DetectionLogger(LOG_CSV_PATH)

    # ---- Main loop ----
    cv2.namedWindow("Autonomous Rescue Drone", cv2.WINDOW_NORMAL)
    frame_idx   = 0
    fps_counter = 0
    fps_timer   = time.perf_counter()
    fps         = 0.0
    last_detections = []

    logger.info("Pipeline running — press 'q' to stop.")

    try:
        while True:
            # --- Capture ---
            if picam is not None:
                raw = picam.capture_array()                       # XRGB or RGB depending on config
                frame = cv2.cvtColor(raw, cv2.COLOR_RGB2BGR)
            else:
                ret, frame = cap.read()
                if not ret:
                    logger.error("Camera read failed — stopping.")
                    break

            frame = cv2.resize(frame, INPUT_SIZE)
            frame_idx += 1

            # --- Detect every FRAME_SKIP frames (speed optimisation) ---
            if frame_idx % FRAME_SKIP == 0:
                _, last_detections = detector.detect_and_draw(frame)
            else:
                # Still draw boxes from last detection pass
                for det in last_detections:
                    det.draw(frame)

            # --- Track ---
            tracks = tracker.update(last_detections)
            draw_tracks(frame, tracker)

            # --- GPS ---
            gps = get_latest_gps()

            # --- Log detections ---
            if csv_log and last_detections:
                import datetime
                for det in last_detections:
                    csv_log.log(
                        count=len(last_detections),
                        latitude=gps.get("latitude"),
                        longitude=gps.get("longitude"),
                        altitude=gps.get("altitude"),
                        timestamp=datetime.datetime.now().isoformat(),
                        confidence=det.confidence,
                    )

            # --- FPS ---
            fps_counter += 1
            elapsed = time.perf_counter() - fps_timer
            if elapsed >= 1.0:
                fps = fps_counter / elapsed
                fps_counter = 0
                fps_timer   = time.perf_counter()

            # --- HUD overlay ---
            draw_hud(frame, gps, tracker.count, fps)

            # --- Write / display ---
            if writer:
                writer.write(frame)
            cv2.imshow("Autonomous Rescue Drone", frame)

            if cv2.waitKey(1) & 0xFF == ord("q"):
                logger.info("Quit signal received.")
                break

    finally:
        stop_event.set()
        if picam:
            picam.stop()
        if cap:
            cap.release()
        if writer:
            writer.release()
        if csv_log:
            csv_log.close()
        cv2.destroyAllWindows()
        logger.info("Pipeline stopped cleanly.")


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Autonomous Rescue Drone — Vision Pipeline")
    p.add_argument("--model",         default=str(DEFAULT_MODEL), help="Path to YOLOv8 weights")
    p.add_argument("--port",          default=DEFAULT_PORT,        help="Pixhawk serial port")
    p.add_argument("--baud",          default=DEFAULT_BAUD, type=int, help="Serial baud rate")
    p.add_argument("--no-drone",      action="store_true",         help="Disable drone/GPS connection")
    p.add_argument("--no-log",        action="store_true",         help="Disable CSV detection logging")
    p.add_argument("--use-v4l2",      action="store_true",         help="Use V4L2 webcam instead of Picamera2")
    p.add_argument("--camera-device", default=0, type=int,         help="V4L2 camera device index")
    return p


if __name__ == "__main__":
    run_pipeline(build_parser().parse_args())
