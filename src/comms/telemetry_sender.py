"""
src/comms/telemetry_sender.py
==============================
Ground-Station Telemetry Sender
---------------------------------
Pushes geo-tagged detection payloads to the ground control station (GCS)
over UDP (default) or TCP.

Protocol
--------
Each message is a newline-terminated JSON object:
  {
    "ts":        "2024-12-01T10:30:00.123456",
    "lat":       23.726371,
    "lon":       90.389270,
    "alt":       20.1,
    "count":     2,
    "track_ids": [0, 1],
    "conf":      0.74,
    "event":     "detection"   // or "heartbeat" / "mission_start" etc.
  }

The GCS can be a laptop running a simple UDP listener or a full
Mission Planner companion application.

Usage example
-------------
    sender = TelemetrySender(gcs_ip="192.168.1.100", port=5005)
    sender.start()
    sender.send_detection(lat=23.7, lon=90.4, alt=20.0, count=2, conf=0.72)
    sender.stop()
"""

from __future__ import annotations

import json
import logging
import queue
import socket
import threading
import time
from datetime import datetime
from typing import List, Optional

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Sender
# ---------------------------------------------------------------------------

class TelemetrySender:
    """
    Non-blocking telemetry sender with an internal send queue.

    Frames are enqueued by the main (vision) thread and dispatched
    by a background thread so the camera loop is never stalled by
    network latency.

    Parameters
    ----------
    gcs_ip : str
        IP address of the ground control station.
    port : int
        UDP port on the GCS.  Default 5005.
    protocol : str
        'udp' (default) or 'tcp'.
    drone_id : str
        Identifier string included in every message (useful when flying
        multiple drones simultaneously).
    heartbeat_interval : float
        Seconds between periodic heartbeat messages. 0 to disable.
    """

    def __init__(
        self,
        gcs_ip: str = "192.168.1.100",
        port: int = 5005,
        protocol: str = "udp",
        drone_id: str = "DRONE-01",
        heartbeat_interval: float = 5.0,
    ) -> None:
        self.gcs_ip   = gcs_ip
        self.port     = port
        self.protocol = protocol.lower()
        self.drone_id = drone_id
        self.heartbeat_interval = heartbeat_interval

        self._queue: queue.Queue = queue.Queue(maxsize=200)
        self._stop  = threading.Event()
        self._sock  = None

        self._sender_thread: Optional[threading.Thread] = None
        self._hb_thread:     Optional[threading.Thread] = None

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def start(self) -> None:
        self._open_socket()
        self._stop.clear()

        self._sender_thread = threading.Thread(
            target=self._send_loop, daemon=True, name="telemetry-sender"
        )
        self._sender_thread.start()

        if self.heartbeat_interval > 0:
            self._hb_thread = threading.Thread(
                target=self._heartbeat_loop, daemon=True, name="telemetry-hb"
            )
            self._hb_thread.start()

        logger.info(
            "TelemetrySender started → %s:%d (%s)", self.gcs_ip, self.port, self.protocol
        )

    def stop(self) -> None:
        self._stop.set()
        if self._sender_thread:
            self._sender_thread.join(timeout=3)
        if self._sock:
            self._sock.close()
        logger.info("TelemetrySender stopped.")

    def __enter__(self) -> "TelemetrySender":
        self.start()
        return self

    def __exit__(self, *_) -> None:
        self.stop()

    # ------------------------------------------------------------------
    # Socket
    # ------------------------------------------------------------------

    def _open_socket(self) -> None:
        if self.protocol == "udp":
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.settimeout(2.0)
        elif self.protocol == "tcp":
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self._sock.settimeout(5.0)
            self._sock.connect((self.gcs_ip, self.port))
        else:
            raise ValueError(f"Unknown protocol '{self.protocol}'. Use 'udp' or 'tcp'.")

    def _raw_send(self, payload: bytes) -> None:
        try:
            if self.protocol == "udp":
                self._sock.sendto(payload, (self.gcs_ip, self.port))
            else:
                self._sock.sendall(payload)
        except OSError as exc:
            logger.warning("Send error: %s", exc)

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def send_detection(
        self,
        lat: Optional[float],
        lon: Optional[float],
        alt: Optional[float],
        count: int,
        conf: float = 0.0,
        track_ids: Optional[List[int]] = None,
    ) -> None:
        """Enqueue a survivor detection event for transmission."""
        msg = {
            "drone_id":  self.drone_id,
            "ts":        datetime.utcnow().isoformat(),
            "event":     "detection",
            "lat":       round(lat,  6) if lat  is not None else None,
            "lon":       round(lon,  6) if lon  is not None else None,
            "alt":       round(alt,  2) if alt  is not None else None,
            "count":     count,
            "track_ids": track_ids or [],
            "conf":      round(conf, 3),
        }
        self._enqueue(msg)

    def send_event(self, event: str, **extra) -> None:
        """Enqueue a generic named event (e.g. 'mission_start', 'low_battery')."""
        msg = {
            "drone_id": self.drone_id,
            "ts":       datetime.utcnow().isoformat(),
            "event":    event,
            **extra,
        }
        self._enqueue(msg)

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _enqueue(self, msg: dict) -> None:
        try:
            self._queue.put_nowait(msg)
        except queue.Full:
            logger.warning("Telemetry queue full — dropping message.")

    def _send_loop(self) -> None:
        while not self._stop.is_set():
            try:
                msg = self._queue.get(timeout=0.5)
                payload = (json.dumps(msg) + "\n").encode()
                self._raw_send(payload)
                logger.debug("Sent: %s", msg.get("event"))
            except queue.Empty:
                pass
            except Exception as exc:
                logger.warning("Send loop error: %s", exc)

    def _heartbeat_loop(self) -> None:
        while not self._stop.is_set():
            self.send_event("heartbeat")
            time.sleep(self.heartbeat_interval)


# ---------------------------------------------------------------------------
# Minimal GCS listener (run on laptop to receive messages)
# ---------------------------------------------------------------------------

def run_gcs_listener(host: str = "0.0.0.0", port: int = 5005) -> None:
    """
    Simple UDP listener to print incoming telemetry on the GCS laptop.

    Run with:
        python3 -c "from src.comms.telemetry_sender import run_gcs_listener; run_gcs_listener()"
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((host, port))
    print(f"GCS listener on UDP {host}:{port} — waiting …")
    while True:
        data, addr = sock.recvfrom(4096)
        try:
            msg = json.loads(data.decode())
            print(f"[{addr[0]}] {json.dumps(msg, indent=2)}")
        except json.JSONDecodeError:
            print(f"[{addr[0]}] RAW: {data!r}")


# ---------------------------------------------------------------------------
# Quick test
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    # Test without a real GCS — send to localhost and listen locally
    import threading

    listener_thread = threading.Thread(
        target=lambda: run_gcs_listener("127.0.0.1", 5005), daemon=True
    )
    listener_thread.start()
    time.sleep(0.3)

    with TelemetrySender(gcs_ip="127.0.0.1", port=5005, heartbeat_interval=2.0) as sender:
        sender.send_event("mission_start")
        sender.send_detection(lat=23.726371, lon=90.389270, alt=20.0, count=2,
                              conf=0.74, track_ids=[0, 1])
        time.sleep(5)
