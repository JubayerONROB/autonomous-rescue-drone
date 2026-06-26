"""
src/navigation/flight_modes.py
================================
Safe Flight-Mode Helpers
--------------------------
Thin wrappers around DroneKit flight-mode transitions with safety checks,
logging, and fallback logic.

Modes used in this project
---------------------------
GUIDED   — RPi sends individual position/velocity commands
LOITER   — Drone hovers in GPS-hold (pilot can still nudge manually)
AUTO     — Executes uploaded waypoint mission
RTL      — Return-to-Launch; auto-lands at home position
STABILIZE — Manual attitude control (no auto-level beyond gyro)
"""

from __future__ import annotations

import logging
import time
from typing import Optional

logger = logging.getLogger(__name__)

SAFE_MODES = {"GUIDED", "LOITER", "AUTO", "RTL", "STABILIZE", "LAND", "ALTHOLD"}


# ---------------------------------------------------------------------------
# Generic mode setter
# ---------------------------------------------------------------------------

def set_mode(vehicle, mode_name: str, timeout: float = 10.0) -> bool:
    """
    Switch the vehicle to *mode_name* and confirm within *timeout* seconds.

    Returns True if the mode was confirmed, False on timeout.
    """
    from dronekit import VehicleMode  # type: ignore

    if mode_name not in SAFE_MODES:
        logger.warning("Mode '%s' is not in the known-safe list — proceeding anyway.", mode_name)

    logger.info("Setting flight mode → %s", mode_name)
    vehicle.mode = VehicleMode(mode_name)

    deadline = time.time() + timeout
    while time.time() < deadline:
        if vehicle.mode.name == mode_name:
            logger.info("Mode confirmed: %s", mode_name)
            return True
        time.sleep(0.2)

    logger.error("Mode change to '%s' timed out after %.1f s.", mode_name, timeout)
    return False


# ---------------------------------------------------------------------------
# Specific mode shortcuts
# ---------------------------------------------------------------------------

def loiter(vehicle) -> bool:
    """
    Switch to LOITER — drone holds GPS position and altitude.
    Useful when a survivor is detected and the operator wants to hover for
    visual confirmation before transmitting coordinates.
    """
    return set_mode(vehicle, "LOITER")


def guided(vehicle) -> bool:
    """Switch to GUIDED for RPi-commanded navigation."""
    return set_mode(vehicle, "GUIDED")


def auto_mission(vehicle) -> bool:
    """Execute the pre-uploaded waypoint mission."""
    return set_mode(vehicle, "AUTO")


def rtl(vehicle) -> bool:
    """
    Return-to-Launch — drone climbs to RTL_ALT (default 15–30 m in ArduPilot)
    then flies to the home position and lands.
    """
    return set_mode(vehicle, "RTL")


def land(vehicle) -> bool:
    """Command immediate landing at the current position."""
    return set_mode(vehicle, "LAND")


# ---------------------------------------------------------------------------
# Battery failsafe monitor
# ---------------------------------------------------------------------------

def monitor_battery(
    vehicle,
    low_voltage: float = 11.1,    # ~15 % for 3S LiPo
    critical_voltage: float = 10.5,
    check_interval: float = 10.0,
    on_low=None,
    on_critical=None,
) -> None:
    """
    Blocking battery monitor — call this in a daemon thread.

    Parameters
    ----------
    on_low : callable | None
        Called when battery drops below *low_voltage*. Default: switch to RTL.
    on_critical : callable | None
        Called when battery drops below *critical_voltage*. Default: LAND.
    """
    if on_low      is None: on_low      = lambda v: rtl(v)
    if on_critical is None: on_critical = lambda v: land(v)

    low_triggered      = False
    critical_triggered = False

    while True:
        try:
            bat = vehicle.battery
            if bat and bat.voltage:
                v = bat.voltage
                logger.debug("Battery %.2f V  (%s %%)", v, bat.level)

                if not critical_triggered and v <= critical_voltage:
                    logger.critical("CRITICAL battery (%.2f V) — landing now!", v)
                    on_critical(vehicle)
                    critical_triggered = True

                elif not low_triggered and v <= low_voltage:
                    logger.warning("Low battery (%.2f V) — triggering RTL.", v)
                    on_low(vehicle)
                    low_triggered = True

        except Exception as exc:
            logger.warning("Battery monitor error: %s", exc)

        time.sleep(check_interval)
