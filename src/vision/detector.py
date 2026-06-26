"""
src/vision/detector.py
======================
YOLOv8n Human Detection Core
------------------------------
Wraps Ultralytics YOLOv8 for real-time survivor detection on Raspberry Pi 4B.
Processes frames from the Pi Camera 2 (via Picamera2 or OpenCV/V4L2) and
returns structured Detection objects (bounding box + confidence + centroid).

Hardware target : Raspberry Pi 4B — expect ~5 FPS at 640×480 with yolov8n.pt
Tested with     : Ultralytics 8.x, OpenCV 4.x, Python 3.9+
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional

import cv2
import numpy as np

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Data model
# ---------------------------------------------------------------------------

@dataclass
class Detection:
    """A single person detection result from one frame."""
    x1: int
    y1: int
    x2: int
    y2: int
    confidence: float
    centroid: tuple = field(init=False)

    def __post_init__(self) -> None:
        self.centroid = ((self.x1 + self.x2) // 2, (self.y1 + self.y2) // 2)

    @property
    def bbox(self) -> tuple:
        """Return (x, y, w, h) format for OpenCV tracker init."""
        return (self.x1, self.y1, self.x2 - self.x1, self.y2 - self.y1)

    def draw(self, frame: np.ndarray, label: Optional[str] = None) -> None:
        """Render bounding box and label onto *frame* in-place."""
        text = label or f"Person {self.confidence:.2f}"
        cv2.rectangle(frame, (self.x1, self.y1), (self.x2, self.y2), (0, 255, 0), 2)
        cv2.putText(
            frame, text,
            (self.x1, max(self.y1 - 10, 0)),
            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2,
        )


# ---------------------------------------------------------------------------
# Detector
# ---------------------------------------------------------------------------

class HumanDetector:
    """
    Real-time human detector using YOLOv8n.

    Parameters
    ----------
    model_path : str | Path
        Path to YOLOv8 weights file (e.g. 'models/yolov8n.pt').
    confidence_threshold : float
        Minimum detection confidence to accept (0–1). Default 0.30.
    input_size : tuple[int, int]
        (width, height) to resize each frame before inference.
    device : str
        Inference device — 'cpu' (default for RPi) or 'cuda'.
    """

    def __init__(
        self,
        model_path: str | Path = "models/yolov8n.pt",
        confidence_threshold: float = 0.30,
        input_size: tuple = (640, 480),
        device: str = "cpu",
    ) -> None:
        self.model_path = Path(model_path)
        self.conf_threshold = confidence_threshold
        self.input_size = input_size
        self.device = device
        self._model = None

        self._load_model()

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _load_model(self) -> None:
        """Load YOLOv8 model from disk. Raises FileNotFoundError if missing."""
        if not self.model_path.exists():
            raise FileNotFoundError(
                f"Model weights not found at '{self.model_path}'. "
                "Download yolov8n.pt from https://github.com/ultralytics/assets "
                "or place your custom SAR weights in models/."
            )
        try:
            from ultralytics import YOLO  # lazy import — keeps startup fast if vision isn't used
            self._model = YOLO(str(self.model_path))
            logger.info("YOLOv8 model loaded from %s (device=%s)", self.model_path, self.device)
        except ImportError as exc:
            raise RuntimeError(
                "Ultralytics package not found. Run: pip install ultralytics"
            ) from exc

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def detect(self, frame: np.ndarray) -> List[Detection]:
        """
        Run inference on a single BGR frame (as returned by OpenCV / Picamera2).

        Parameters
        ----------
        frame : np.ndarray
            BGR image array of any resolution; will be resized internally.

        Returns
        -------
        list[Detection]
            All person detections above the confidence threshold.
        """
        if self._model is None:
            raise RuntimeError("Model not loaded. Call _load_model() first.")

        # Resize for consistent inference speed
        frame_resized = cv2.resize(frame, self.input_size)

        # YOLOv8 expects RGB; convert from BGR
        frame_rgb = cv2.cvtColor(frame_resized, cv2.COLOR_BGR2RGB)

        t0 = time.perf_counter()
        results = self._model(frame_rgb, verbose=False)
        inference_ms = (time.perf_counter() - t0) * 1000

        logger.debug("Inference %.1f ms", inference_ms)

        detections: List[Detection] = []
        raw_boxes = results[0].boxes.data.cpu().numpy()  # [x1,y1,x2,y2,conf,cls]

        for box in raw_boxes:
            x1, y1, x2, y2, conf, cls_id = box
            class_name = results[0].names[int(cls_id)]

            if class_name != "person":
                continue
            if conf < self.conf_threshold:
                continue

            detections.append(
                Detection(
                    x1=int(x1), y1=int(y1),
                    x2=int(x2), y2=int(y2),
                    confidence=float(conf),
                )
            )

        return detections

    def detect_and_draw(self, frame: np.ndarray) -> tuple[np.ndarray, List[Detection]]:
        """Convenience wrapper: detect + draw boxes, return (annotated_frame, detections)."""
        detections = self.detect(frame)
        annotated = cv2.resize(frame.copy(), self.input_size)
        for det in detections:
            det.draw(annotated)
        return annotated, detections
