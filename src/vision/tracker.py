"""
src/vision/tracker.py
=====================
Centroid-Based Multi-Person Tracker
-------------------------------------
Assigns stable numeric IDs to detected people across video frames using
Euclidean-distance centroid matching.  Works fully offline — no deep-sort
dependency required — keeping the Raspberry Pi 4B CPU budget manageable.

Algorithm
---------
1. Each new detection centroid is compared against all currently-tracked
   centroids using Euclidean distance.
2. If the nearest existing centroid is within *max_distance* pixels, the
   detection is matched to that tracked object (ID preserved).
3. Unmatched detections register as new objects (new unique ID assigned).
4. Tracked objects not matched for *max_disappeared* consecutive frames are
   deregistered (removed from the active set).

This is a lightweight re-implementation of the SORT / IoU centroid approach
tuned for low-power hardware.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

from .detector import Detection

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Tracked-person state
# ---------------------------------------------------------------------------

@dataclass
class TrackedPerson:
    """Represents one person being tracked across frames."""
    track_id: int
    centroid: Tuple[int, int]
    disappeared: int = 0
    history: List[Tuple[int, int]] = field(default_factory=list)

    def update(self, centroid: Tuple[int, int]) -> None:
        self.centroid = centroid
        self.disappeared = 0
        self.history.append(centroid)
        # Keep only the last 30 positions to save memory
        if len(self.history) > 30:
            self.history.pop(0)


# ---------------------------------------------------------------------------
# Tracker
# ---------------------------------------------------------------------------

class CentroidTracker:
    """
    Tracks multiple people frame-to-frame by matching centroids.

    Parameters
    ----------
    max_disappeared : int
        Frames an object may be absent before deregistration. Default 50.
    max_distance : int
        Maximum pixel distance for a centroid match. Default 80 px.
    """

    def __init__(self, max_disappeared: int = 50, max_distance: int = 80) -> None:
        self.max_disappeared = max_disappeared
        self.max_distance = max_distance

        self._next_id: int = 0
        self.tracked: Dict[int, TrackedPerson] = {}   # track_id → TrackedPerson

    # ------------------------------------------------------------------
    # Properties
    # ------------------------------------------------------------------

    @property
    def count(self) -> int:
        """Number of currently active tracked objects."""
        return len(self.tracked)

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def update(self, detections: List[Detection]) -> Dict[int, TrackedPerson]:
        """
        Consume a list of detections from the current frame and update
        internal state.

        Parameters
        ----------
        detections : list[Detection]
            Detections from the current frame (may be empty).

        Returns
        -------
        dict[int, TrackedPerson]
            All currently tracked persons keyed by track ID.
        """
        # --- Case 1: no detections this frame ---
        if not detections:
            for person in self.tracked.values():
                person.disappeared += 1

            # Deregister long-absent objects
            to_remove = [
                tid for tid, p in self.tracked.items()
                if p.disappeared > self.max_disappeared
            ]
            for tid in to_remove:
                self._deregister(tid)

            return self.tracked

        # Build list of new centroids
        new_centroids: List[Tuple[int, int]] = [d.centroid for d in detections]

        # --- Case 2: no objects tracked yet — register everything ---
        if not self.tracked:
            for c in new_centroids:
                self._register(c)
            return self.tracked

        # --- Case 3: match new centroids to existing tracks ---
        existing_ids = list(self.tracked.keys())
        existing_centroids = [self.tracked[tid].centroid for tid in existing_ids]

        # Build distance matrix: rows = existing, cols = new
        dist_matrix = np.zeros((len(existing_centroids), len(new_centroids)), dtype=float)
        for r, ec in enumerate(existing_centroids):
            for c, nc in enumerate(new_centroids):
                dist_matrix[r, c] = self._euclidean(ec, nc)

        # Greedy assignment: smallest distances first
        used_rows: set = set()
        used_cols: set = set()

        # Sort all (row, col) pairs by distance
        flat_indices = np.dstack(
            np.unravel_index(np.argsort(dist_matrix.ravel()), dist_matrix.shape)
        )[0]

        for row, col in flat_indices:
            if row in used_rows or col in used_cols:
                continue
            if dist_matrix[row, col] > self.max_distance:
                break  # remaining distances are larger — stop early

            track_id = existing_ids[row]
            self.tracked[track_id].update(new_centroids[col])
            used_rows.add(row)
            used_cols.add(col)

        # Increment disappeared for unmatched existing tracks
        unmatched_rows = set(range(len(existing_ids))) - used_rows
        for row in unmatched_rows:
            track_id = existing_ids[row]
            self.tracked[track_id].disappeared += 1
            if self.tracked[track_id].disappeared > self.max_disappeared:
                self._deregister(track_id)

        # Register brand-new detections (unmatched new centroids)
        unmatched_cols = set(range(len(new_centroids))) - used_cols
        for col in unmatched_cols:
            self._register(new_centroids[col])

        return self.tracked

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _register(self, centroid: Tuple[int, int]) -> None:
        person = TrackedPerson(track_id=self._next_id, centroid=centroid)
        self.tracked[self._next_id] = person
        logger.debug("Registered track ID %d at centroid %s", self._next_id, centroid)
        self._next_id += 1

    def _deregister(self, track_id: int) -> None:
        logger.debug("Deregistered track ID %d", track_id)
        del self.tracked[track_id]

    @staticmethod
    def _euclidean(pt1: Tuple[int, int], pt2: Tuple[int, int]) -> float:
        return float(np.sqrt((pt1[0] - pt2[0]) ** 2 + (pt1[1] - pt2[1]) ** 2))
