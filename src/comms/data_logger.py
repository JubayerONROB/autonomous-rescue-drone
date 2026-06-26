"""
src/comms/data_logger.py
=========================
Geo-Tagged Detection Logger
-----------------------------
Writes survivor detection events to a CSV file (and optionally JSON) with:
  - Timestamp (ISO 8601)
  - GPS coordinates (lat / lon / alt)
  - Confidence score
  - People count in frame
  - Track ID(s)

The CSV can be imported directly into Mission Planner, QGIS, or Google Maps
to visualise survivor locations overlaid on the disaster zone.

Log format (CSV columns)
------------------------
timestamp, latitude, longitude, altitude_m, people_count, track_ids, confidence_max, note
"""

from __future__ import annotations

import csv
import json
import logging
import os
import threading
from datetime import datetime
from pathlib import Path
from typing import List, Optional

logger = logging.getLogger(__name__)

CSV_COLUMNS = [
    "timestamp",
    "latitude",
    "longitude",
    "altitude_m",
    "people_count",
    "track_ids",
    "confidence_max",
    "note",
]


class DetectionLogger:
    """
    Thread-safe logger for survivor detection events.

    Parameters
    ----------
    csv_path : str | Path
        Output CSV file path. File is created if it does not exist;
        existing files are appended to (so runs accumulate).
    also_json : bool
        If True, also writes a newline-delimited JSON (.jsonl) file.
    """

    def __init__(
        self,
        csv_path: str | Path = "detections.csv",
        also_json: bool = False,
    ) -> None:
        self.csv_path  = Path(csv_path)
        self.json_path = self.csv_path.with_suffix(".jsonl") if also_json else None

        self._lock = threading.Lock()
        self._csv_file  = None
        self._csv_writer = None
        self._json_file  = None

        self._open()

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def _open(self) -> None:
        write_header = not self.csv_path.exists() or self.csv_path.stat().st_size == 0
        self._csv_file  = open(self.csv_path,  "a", newline="", buffering=1)  # line-buffered
        self._csv_writer = csv.DictWriter(self._csv_file, fieldnames=CSV_COLUMNS)
        if write_header:
            self._csv_writer.writeheader()

        if self.json_path:
            self._json_file = open(self.json_path, "a", buffering=1)

        logger.info("DetectionLogger writing to %s", self.csv_path)

    def close(self) -> None:
        """Flush and close all open file handles."""
        with self._lock:
            if self._csv_file:
                self._csv_file.flush()
                self._csv_file.close()
            if self._json_file:
                self._json_file.flush()
                self._json_file.close()
        logger.info("DetectionLogger closed.")

    def __enter__(self) -> "DetectionLogger":
        return self

    def __exit__(self, *_) -> None:
        self.close()

    # ------------------------------------------------------------------
    # Logging API
    # ------------------------------------------------------------------

    def log(
        self,
        count: int,
        latitude:  Optional[float] = None,
        longitude: Optional[float] = None,
        altitude:  Optional[float] = None,
        timestamp: Optional[str]   = None,
        confidence: float = 0.0,
        track_ids: Optional[List[int]] = None,
        note: str = "",
    ) -> None:
        """
        Write one detection event row.

        Parameters
        ----------
        count       : Number of people detected in this frame.
        latitude    : GPS latitude (None if no fix).
        longitude   : GPS longitude (None if no fix).
        altitude    : GPS altitude in metres (None if no fix).
        timestamp   : ISO 8601 string; auto-generated if None.
        confidence  : Highest detection confidence in this frame.
        track_ids   : Active tracker IDs in this frame.
        note        : Optional freeform annotation.
        """
        ts = timestamp or datetime.utcnow().isoformat()
        row = {
            "timestamp":      ts,
            "latitude":       f"{latitude:.6f}"  if latitude  is not None else "",
            "longitude":      f"{longitude:.6f}" if longitude is not None else "",
            "altitude_m":     f"{altitude:.2f}"  if altitude  is not None else "",
            "people_count":   count,
            "track_ids":      ";".join(str(tid) for tid in (track_ids or [])),
            "confidence_max": f"{confidence:.3f}",
            "note":           note,
        }

        with self._lock:
            self._csv_writer.writerow(row)
            if self._json_file:
                self._json_file.write(json.dumps(row) + "\n")

        logger.debug("Logged detection: count=%d lat=%s lon=%s", count, latitude, longitude)

    def log_event(self, message: str) -> None:
        """Log a plain text annotation row (e.g. 'Mission started')."""
        self.log(count=0, note=message)


# ---------------------------------------------------------------------------
# Quick test
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    import tempfile

    with tempfile.NamedTemporaryFile(suffix=".csv", delete=False, mode="w") as f:
        path = f.name

    with DetectionLogger(path, also_json=True) as dl:
        dl.log_event("Test run started")
        dl.log(
            count=2,
            latitude=23.726371,
            longitude=90.389270,
            altitude=19.8,
            confidence=0.74,
            track_ids=[0, 1],
        )
        dl.log(count=1, latitude=23.726390, longitude=90.389310, altitude=20.1, confidence=0.61)

    print(f"\nCSV output ({path}):")
    print(open(path).read())
