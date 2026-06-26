"""
tests/test_detector.py
======================
Unit tests for HumanDetector and Detection data model.
Run with: pytest tests/test_detector.py -v
"""

import sys
from pathlib import Path
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from src.vision.detector import Detection


# ---------------------------------------------------------------------------
# Detection data model tests (no model weights required)
# ---------------------------------------------------------------------------

class TestDetection:

    def test_centroid_calculation(self):
        det = Detection(x1=100, y1=50, x2=200, y2=150, confidence=0.8)
        assert det.centroid == (150, 100)

    def test_centroid_odd_dimensions(self):
        det = Detection(x1=0, y1=0, x2=101, y2=201, confidence=0.9)
        # Integer division
        assert det.centroid == (50, 100)

    def test_bbox_property(self):
        det = Detection(x1=10, y1=20, x2=60, y2=120, confidence=0.7)
        assert det.bbox == (10, 20, 50, 100)   # (x, y, w, h)

    def test_draw_does_not_raise(self):
        """draw() should not raise even on a trivially small frame."""
        import cv2
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        det = Detection(x1=50, y1=50, x2=200, y2=200, confidence=0.65)
        det.draw(frame)   # should not raise
        # Check that pixels were modified (bounding box drawn)
        assert frame.max() > 0


# ---------------------------------------------------------------------------
# HumanDetector smoke test (skip if no model weights)
# ---------------------------------------------------------------------------

MODEL_PATH = ROOT / "models" / "yolov8n.pt"

@pytest.mark.skipif(not MODEL_PATH.exists(), reason="yolov8n.pt not found in models/")
class TestHumanDetector:

    @pytest.fixture(scope="class")
    def detector(self):
        from src.vision.detector import HumanDetector
        return HumanDetector(model_path=MODEL_PATH, confidence_threshold=0.30)

    def test_detect_empty_frame(self, detector):
        """Detecting on a blank frame should return no detections (no crash)."""
        blank = np.zeros((480, 640, 3), dtype=np.uint8)
        detections = detector.detect(blank)
        assert isinstance(detections, list)

    def test_detect_returns_detections(self, detector):
        """Detect on a white frame — should not crash."""
        white = np.ones((480, 640, 3), dtype=np.uint8) * 255
        detections = detector.detect(white)
        assert isinstance(detections, list)

    def test_model_missing_raises(self):
        from src.vision.detector import HumanDetector
        with pytest.raises(FileNotFoundError):
            HumanDetector(model_path="nonexistent_model.pt")
