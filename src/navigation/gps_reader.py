"""
src/navigation/gps_reader.py
============================
DroneKit GPS Telemetry Reader
------------------------------
Connects to a Pixhawk flight controller (running ArduPilot) over a serial
link (USB or UART) and provides a clean, thread-safe interface for reading:
  - 3D GPS position (lat / lon / alt)
  - GPS fix quality and satellite count
  - Battery voltage / level
  - Vehicle arm state and flight mode
  - Heartbeat staleness

Designed to run as a background thread feeding the vision pipeline.

Wiring reference
----------------
USB  : Pixhawk USB → Raspberry Pi USB  → /dev/ttyACM0
UART : Pixhawk TELEM2 TX/RX → RPi GPIO 14/15 → /dev/ttyAMA0

See docs/wiring_guide.md for full pinout.
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass, field
from typing import Optional

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Data models
# ---------------------------------------------------------------------------

@dataclass
class GPSFix:
    """Snapshot of the vehicle's GPS state at one point in time."""
    latitude:   Optional[float] = None
    longitude:  Optional[float] = None
    altitude:   Optional[float] = None   # metres AMSL
    fix_type:   int = 0                  # 0=no GPS, 1=no fix, 2=2D, 3=3D
    satellites: int = 0
    timestamp:  float = field(default_factory=time.time)

    @property
    def is_valid(self) -> bool:
        """True when a 3D GPS fix has been achieved."""
        return self.fix_type >= 3

    def __str__(self) -> str:
        if self.is_valid:
            return (
                f"GPS[3D] Lat={self.latitude:.6f} Lon={self.longitude:.6f} "
                f"Alt={self.altitude:.1f}m Sats={self.satellites}"
            )
        return f"GPS[fix={self.fix_type}] Sats={self.satellites} — no valid fix"


@dataclass
class VehicleStatus:
    """Snapshot of broad vehicle health."""
    is_armable:    bool  = False
    is_armed:      bool  = False
    flight_mode:   str   = "UNKNOWN"
    battery_v:     float = 0.0
    battery_pct:   Optional[int] = None
    sys_status:    str   = "UNKNOWN"
    last_heartbeat: float = 0.0


# ---------------------------------------------------------------------------
# Reader
# ---------------------------------------------------------------------------

class GPSReader:
    """
    Thread-safe wrapper around a DroneKit vehicle connection.

    Parameters
    ----------
    connection_string : str
        Serial port path, e.g. '/dev/ttyACM0' (USB) or '/dev/ttyAMA0' (UART).
    baud : int
        Baud rate. 115200 for USB, 57600 for TELEM2 UART by default.
    poll_hz : float
        How often to poll vehicle attributes (default 2 Hz — adequate for GPS).
    """

    def __init__(
        self,
        connection_string: str = "/dev/ttyACM0",
        baud: int = 115200,
        poll_hz: float = 2.0,
    ) -> None:
        self.connection_string = connection_string
        self.baud = baud
        self.poll_interval = 1.0 / poll_hz

        self._vehicle = None
        self._lock = threading.Lock()
        self._gps    = GPSFix()
        self._status = VehicleStatus()

        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

    # ------------------------------------------------------------------
    # Context manager support
    # ------------------------------------------------------------------

    def __enter__(self) -> "GPSReader":
        self.connect()
        self.start()
        return self

    def __exit__(self, *_) -> None:
        self.stop()

    # ------------------------------------------------------------------
    # Connection lifecycle
    # ------------------------------------------------------------------

    def connect(self) -> None:
        """Open the DroneKit connection (blocking until ready)."""
        try:
            from dronekit import connect as dk_connect  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "dronekit not installed. Run: pip install dronekit"
            ) from exc

        logger.info(
            "Connecting to Pixhawk at %s (baud=%d) …",
            self.connection_string, self.baud,
        )
        self._vehicle = dk_connect(
            self.connection_string,
            wait_ready=True,
            baud=self.baud,
            timeout=30,
        )
        logger.info("Pixhawk connected. Firmware: %s", self._vehicle.version)
        self._log_initial_status()

    def _log_initial_status(self) -> None:
        v = self._vehicle
        logger.info("System status : %s", v.system_status.state)
        logger.info("Is armable    : %s", v.is_armable)
        logger.info("GPS fix type  : %d  Satellites: %d",
                    v.gps_0.fix_type, v.gps_0.satellites_visible)
        if not v.gps_0.fix_type >= 3:
            logger.warning(
                "No 3D GPS fix yet. Move the antenna outdoors and wait "
                "60–120 s for satellite acquisition."
            )

    # ------------------------------------------------------------------
    # Background polling thread
    # ------------------------------------------------------------------

    def start(self) -> None:
        """Start background polling thread."""
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._poll_loop, daemon=True, name="gps-reader")
        self._thread.start()
        logger.info("GPS polling thread started (%.1f Hz).", 1.0 / self.poll_interval)

    def stop(self) -> None:
        """Stop polling and close vehicle connection."""
        self._stop_event.set()
        if self._thread:
            self._thread.join(timeout=5)
        if self._vehicle:
            self._vehicle.close()
            logger.info("Pixhawk connection closed.")

    def _poll_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                self._refresh()
            except Exception as exc:
                logger.warning("GPS poll error: %s", exc)
            time.sleep(self.poll_interval)

    def _refresh(self) -> None:
        v = self._vehicle
        loc = v.location.global_frame

        gps = GPSFix(
            latitude=loc.lat,
            longitude=loc.lon,
            altitude=loc.alt,
            fix_type=v.gps_0.fix_type,
            satellites=v.gps_0.satellites_visible,
        )
        bat = v.battery
        status = VehicleStatus(
            is_armable=v.is_armable,
            is_armed=v.armed,
            flight_mode=str(v.mode.name),
            battery_v=bat.voltage if bat else 0.0,
            battery_pct=bat.level if bat else None,
            sys_status=v.system_status.state,
            last_heartbeat=v.last_heartbeat,
        )

        with self._lock:
            self._gps    = gps
            self._status = status

    # ------------------------------------------------------------------
    # Thread-safe getters
    # ------------------------------------------------------------------

    @property
    def gps(self) -> GPSFix:
        with self._lock:
            return self._gps

    @property
    def status(self) -> VehicleStatus:
        with self._lock:
            return self._status

    def wait_for_fix(self, timeout: float = 300.0, min_satellites: int = 6) -> bool:
        """
        Block until a 3D GPS fix with enough satellites is acquired.

        Parameters
        ----------
        timeout : float  Maximum seconds to wait (default 5 min).
        min_satellites : int  Satellite threshold (default 6 for 3D fix).

        Returns
        -------
        bool  True if fix acquired, False if timed out.
        """
        deadline = time.time() + timeout
        logger.info("Waiting for 3D GPS fix (min %d satellites) …", min_satellites)
        while time.time() < deadline:
            fix = self.gps
            logger.info("%s", fix)
            if fix.is_valid and fix.satellites >= min_satellites:
                logger.info("3D GPS fix acquired: %s", fix)
                return True
            time.sleep(5)
        logger.error("GPS fix timed out after %.0f s.", timeout)
        return False


# ---------------------------------------------------------------------------
# Quick standalone test
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    import argparse

    logging.basicConfig(level=logging.INFO)
    p = argparse.ArgumentParser()
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--baud", default=115200, type=int)
    args = p.parse_args()

    with GPSReader(args.port, args.baud) as reader:
        reader.wait_for_fix()
        for _ in range(10):
            print(reader.gps)
            print(reader.status)
            time.sleep(2)
