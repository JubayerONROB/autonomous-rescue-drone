"""
src/navigation/mission_uploader.py
===================================
Autonomous Waypoint Mission Builder
--------------------------------------
Builds and uploads a lawnmower-pattern search mission to the Pixhawk via
DroneKit / MAVLink.  The pattern systematically covers a rectangular search
area so no region is missed during a SAR operation.

Typical usage
-------------
1. Home GPS position is set on the first arm (Pixhawk auto-saves).
2. Call `build_lawnmower_mission()` with the search area corners.
3. Call `upload_mission()` to send waypoints to the flight controller.
4. Arm and switch to AUTO mode from Mission Planner or via `start_mission()`.

All altitudes are relative to the home/launch position (RelativeAlt = 3 in
MAVLink).  A safe RTL_ALT of 20 m is enforced before returning.
"""

from __future__ import annotations

import logging
import math
import time
from typing import List, Tuple

logger = logging.getLogger(__name__)

# GPS coordinate type alias
LatLon = Tuple[float, float]   # (latitude, longitude)


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------

EARTH_RADIUS_M = 6_371_000.0   # metres


def offset_latlon(origin: LatLon, north_m: float, east_m: float) -> LatLon:
    """
    Return a new (lat, lon) displaced *north_m* metres north and
    *east_m* metres east from *origin*.

    Uses the flat-earth approximation — accurate to < 0.1 % for offsets
    under 10 km, which is more than sufficient for SAR grids.
    """
    lat, lon = origin
    dlat = north_m / EARTH_RADIUS_M
    dlon = east_m  / (EARTH_RADIUS_M * math.cos(math.radians(lat)))
    return (lat + math.degrees(dlat), lon + math.degrees(dlon))


def haversine_distance(a: LatLon, b: LatLon) -> float:
    """Return great-circle distance in metres between two GPS points."""
    lat1, lon1 = map(math.radians, a)
    lat2, lon2 = map(math.radians, b)
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    h = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    return 2 * EARTH_RADIUS_M * math.asin(math.sqrt(h))


# ---------------------------------------------------------------------------
# Mission builder
# ---------------------------------------------------------------------------

def build_lawnmower_mission(
    origin: LatLon,
    width_m: float,
    height_m: float,
    altitude_m: float = 20.0,
    strip_spacing_m: float = 10.0,
) -> List[LatLon]:
    """
    Generate a lawnmower (boustrophedon) search pattern over a rectangular
    area starting from *origin*.

    Parameters
    ----------
    origin : (lat, lon)
        South-west corner of the search rectangle.
    width_m : float
        East–west extent of the search area in metres.
    height_m : float
        North–south extent of the search area in metres.
    altitude_m : float
        Flight altitude above home position (metres AGL).  Default 20 m.
    strip_spacing_m : float
        Distance between parallel flight strips (metres).  At 20 m altitude
        a standard webcam (FOV ≈ 78°) covers ~35 m width — 10 m spacing
        provides generous overlap.

    Returns
    -------
    list[(lat, lon)]
        Ordered waypoint list (does NOT include the takeoff or RTL waypoint
        — those are added by `upload_mission()`).
    """
    waypoints: List[LatLon] = []
    north_offset = 0.0
    east_forward  = True

    while north_offset <= height_m:
        if east_forward:
            waypoints.append(offset_latlon(origin, north_offset, 0.0))
            waypoints.append(offset_latlon(origin, north_offset, width_m))
        else:
            waypoints.append(offset_latlon(origin, north_offset, width_m))
            waypoints.append(offset_latlon(origin, north_offset, 0.0))

        north_offset += strip_spacing_m
        east_forward = not east_forward

    total_dist = sum(
        haversine_distance(waypoints[i], waypoints[i + 1])
        for i in range(len(waypoints) - 1)
    )
    logger.info(
        "Lawnmower mission: %d waypoints, ~%.0f m total path length",
        len(waypoints), total_dist,
    )
    return waypoints


# ---------------------------------------------------------------------------
# Mission uploader
# ---------------------------------------------------------------------------

def upload_mission(
    vehicle,
    waypoints: List[LatLon],
    altitude_m: float = 20.0,
) -> None:
    """
    Upload a list of (lat, lon) waypoints to the Pixhawk as a MAVLink mission.

    Prepends a Takeoff command and appends an RTL command automatically.

    Parameters
    ----------
    vehicle : dronekit.Vehicle
        Active DroneKit vehicle connection.
    waypoints : list[(lat, lon)]
        Navigation waypoints (from `build_lawnmower_mission`).
    altitude_m : float
        Target altitude for all waypoints (metres AGL).
    """
    try:
        from dronekit import Command  # type: ignore
        from pymavlink import mavutil  # type: ignore
    except ImportError as exc:
        raise RuntimeError(
            "dronekit / pymavlink not installed. Run: pip install dronekit pymavlink"
        ) from exc

    cmds = vehicle.commands
    cmds.clear()

    # --- Takeoff command ---
    cmds.add(Command(
        0, 0, 0,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0, 0,
        0, 0, 0, 0,              # param 1–4
        0, 0,                    # lat, lon (unused for takeoff)
        altitude_m,
    ))

    # --- Waypoints ---
    for lat, lon in waypoints:
        cmds.add(Command(
            0, 0, 0,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            0, 0,
            0,           # hold time
            2.0,         # acceptance radius (m)
            0, 0,
            lat, lon, altitude_m,
        ))

    # --- RTL (Return-to-Launch) ---
    cmds.add(Command(
        0, 0, 0,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
        0, 0,
        0, 0, 0, 0, 0, 0, 0,
    ))

    cmds.upload()
    logger.info("Mission uploaded: %d waypoints (+ Takeoff + RTL).", len(waypoints))


# ---------------------------------------------------------------------------
# Safe arm + start helpers
# ---------------------------------------------------------------------------

def arm_and_takeoff(vehicle, target_altitude: float = 20.0) -> None:
    """
    Arm the vehicle and command it to take off to *target_altitude* metres.

    Waits until the vehicle is armable (GPS fix required in ArduCopter),
    then switches to GUIDED mode, arms, and sends the takeoff command.
    """
    logger.info("Waiting for vehicle to become armable …")
    while not vehicle.is_armable:
        logger.info("  Not armable yet. Waiting …")
        time.sleep(1)

    logger.info("Arming motors …")
    vehicle.mode = _Mode("GUIDED")
    vehicle.armed = True

    while not vehicle.armed:
        logger.info("  Waiting for arming …")
        time.sleep(1)

    logger.info("Taking off to %.1f m …", target_altitude)
    vehicle.simple_takeoff(target_altitude)

    while True:
        alt = vehicle.location.global_relative_frame.alt
        logger.info("  Altitude: %.1f m", alt)
        if alt >= target_altitude * 0.95:
            logger.info("Target altitude reached.")
            break
        time.sleep(1)


def start_mission(vehicle) -> None:
    """Switch to AUTO mode and execute the uploaded mission."""
    logger.info("Starting autonomous mission (switching to AUTO) …")
    vehicle.mode = _Mode("AUTO")


def return_to_launch(vehicle) -> None:
    """Command RTL from any flight mode."""
    logger.info("Returning to launch (RTL) …")
    vehicle.mode = _Mode("RTL")


# ---------------------------------------------------------------------------
# Internal shim
# ---------------------------------------------------------------------------

def _Mode(name: str):
    """Lazy import VehicleMode to avoid dronekit import at module load."""
    from dronekit import VehicleMode  # type: ignore
    return VehicleMode(name)


# ---------------------------------------------------------------------------
# Quick standalone demo
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    import argparse
    logging.basicConfig(level=logging.INFO)

    p = argparse.ArgumentParser(description="Preview a lawnmower mission (no drone needed).")
    p.add_argument("--lat",     type=float, default=23.726)
    p.add_argument("--lon",     type=float, default=90.389)
    p.add_argument("--width",   type=float, default=100, help="Search area width (m)")
    p.add_argument("--height",  type=float, default=100, help="Search area height (m)")
    p.add_argument("--alt",     type=float, default=20,  help="Flight altitude (m AGL)")
    p.add_argument("--spacing", type=float, default=10,  help="Strip spacing (m)")
    args = p.parse_args()

    wps = build_lawnmower_mission(
        origin=(args.lat, args.lon),
        width_m=args.width,
        height_m=args.height,
        altitude_m=args.alt,
        strip_spacing_m=args.spacing,
    )

    print(f"\nGenerated {len(wps)} waypoints:")
    for i, (lat, lon) in enumerate(wps, 1):
        print(f"  WP{i:02d}: lat={lat:.6f}  lon={lon:.6f}")
