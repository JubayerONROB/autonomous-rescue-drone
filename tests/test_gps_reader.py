"""
tests/test_gps_reader.py
========================
Unit tests for CentroidTracker and GPSFix data models.
Run with: pytest tests/test_gps_reader.py -v
"""

import sys
from pathlib import Path
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))


# ---------------------------------------------------------------------------
# GPSFix model tests
# ---------------------------------------------------------------------------

class TestGPSFix:

    def test_no_fix(self):
        from src.navigation.gps_reader import GPSFix
        fix = GPSFix(fix_type=1, satellites=0)
        assert not fix.is_valid

    def test_3d_fix(self):
        from src.navigation.gps_reader import GPSFix
        fix = GPSFix(
            latitude=23.726371, longitude=90.389270,
            altitude=20.1, fix_type=3, satellites=8
        )
        assert fix.is_valid
        assert "Lat=23.726371" in str(fix)

    def test_2d_fix_not_valid(self):
        from src.navigation.gps_reader import GPSFix
        fix = GPSFix(fix_type=2, satellites=4)
        assert not fix.is_valid   # 2D is insufficient for autonomous flight


# ---------------------------------------------------------------------------
# CentroidTracker tests
# ---------------------------------------------------------------------------

class TestCentroidTracker:

    def setup_method(self):
        from src.vision.tracker import CentroidTracker
        self.tracker = CentroidTracker(max_disappeared=3, max_distance=80)

    def _make_detection(self, x1, y1, x2, y2, conf=0.8):
        from src.vision.detector import Detection
        return Detection(x1=x1, y1=y1, x2=x2, y2=y2, confidence=conf)

    def test_register_single_detection(self):
        dets = [self._make_detection(100, 100, 200, 200)]
        tracks = self.tracker.update(dets)
        assert len(tracks) == 1

    def test_register_multiple_detections(self):
        dets = [
            self._make_detection(100, 100, 150, 150),
            self._make_detection(400, 100, 450, 150),
        ]
        tracks = self.tracker.update(dets)
        assert len(tracks) == 2

    def test_id_preserved_across_frames(self):
        det1 = [self._make_detection(100, 100, 200, 200)]
        tracks1 = self.tracker.update(det1)
        id1 = list(tracks1.keys())[0]

        # Move the person slightly
        det2 = [self._make_detection(110, 105, 210, 205)]
        tracks2 = self.tracker.update(det2)
        id2 = list(tracks2.keys())[0]

        assert id1 == id2   # same ID persisted

    def test_new_id_for_distant_detection(self):
        det1 = [self._make_detection(100, 100, 150, 150)]
        tracks1 = self.tracker.update(det1)

        # New person appears far away (> max_distance)
        det2 = [
            self._make_detection(100, 100, 150, 150),   # original position
            self._make_detection(500, 400, 550, 450),   # far away
        ]
        tracks2 = self.tracker.update(det2)
        assert len(tracks2) == 2
        assert self.tracker._next_id == 2   # two IDs have been assigned total

    def test_deregistration_after_disappearance(self):
        det = [self._make_detection(100, 100, 200, 200)]
        self.tracker.update(det)

        # Person disappears for max_disappeared + 1 frames
        for _ in range(4):   # max_disappeared = 3 → deregistered on 4th empty frame
            self.tracker.update([])

        assert len(self.tracker.tracked) == 0

    def test_empty_update_does_not_crash(self):
        tracks = self.tracker.update([])
        assert tracks == {}

    def test_count_property(self):
        dets = [self._make_detection(i * 100, 100, i * 100 + 50, 150) for i in range(3)]
        self.tracker.update(dets)
        assert self.tracker.count == 3
