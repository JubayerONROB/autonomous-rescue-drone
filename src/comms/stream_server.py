"""
src/comms/stream_server.py
==========================
MJPEG Live Video Stream Server
--------------------------------
Serves the annotated camera feed as an MJPEG HTTP stream so ground-control
operators can watch the drone's eye view in a web browser or VLC on the GCS
laptop — no special software required.

URL : http://<drone-ip>:8080/stream

Usage
-----
Standalone:
    python3 src/comms/stream_server.py

As a library (integrate with pipeline.py):
    server = MJPEGStreamServer(port=8080)
    server.start()
    # … in the capture loop:
    server.push_frame(annotated_bgr_frame)
    # … on shutdown:
    server.stop()
"""

from __future__ import annotations

import io
import logging
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from typing import Optional

import cv2
import numpy as np

logger = logging.getLogger(__name__)

BOUNDARY = b"--frameboundary"


# ---------------------------------------------------------------------------
# Shared frame buffer (producer → consumers)
# ---------------------------------------------------------------------------

class _FrameBuffer:
    """One-slot buffer: always serves the most recently pushed frame."""

    def __init__(self) -> None:
        self._frame: Optional[bytes] = None
        self._lock  = threading.Lock()
        self._event = threading.Event()

    def put(self, jpeg_bytes: bytes) -> None:
        with self._lock:
            self._frame = jpeg_bytes
        self._event.set()

    def get(self, timeout: float = 1.0) -> Optional[bytes]:
        self._event.wait(timeout=timeout)
        with self._lock:
            frame = self._frame
        return frame


_buffer = _FrameBuffer()


# ---------------------------------------------------------------------------
# HTTP handler
# ---------------------------------------------------------------------------

class _MJPEGHandler(BaseHTTPRequestHandler):
    """Serve MJPEG stream at /stream; simple status page at /."""

    def log_message(self, fmt, *args):
        # Suppress default access log spam
        pass

    def do_GET(self):
        if self.path == "/stream":
            self._serve_stream()
        else:
            self._serve_index()

    def _serve_index(self):
        body = b"""<html><body>
<h2>Autonomous Rescue Drone — Live Feed</h2>
<img src="/stream" width="640" height="480"><br>
<p>MJPEG stream at <a href="/stream">/stream</a></p>
</body></html>"""
        self.send_response(200)
        self.send_header("Content-Type", "text/html")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _serve_stream(self):
        self.send_response(200)
        self.send_header(
            "Content-Type",
            f"multipart/x-mixed-replace; boundary={BOUNDARY.decode()[2:]}",
        )
        self.end_headers()

        try:
            while True:
                jpeg = _buffer.get(timeout=2.0)
                if jpeg is None:
                    continue

                header = (
                    BOUNDARY + b"\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    b"Content-Length: " + str(len(jpeg)).encode() + b"\r\n\r\n"
                )
                self.wfile.write(header + jpeg + b"\r\n")
                self.wfile.flush()

        except (BrokenPipeError, ConnectionResetError):
            pass   # client disconnected
        except Exception as exc:
            logger.debug("Stream error: %s", exc)


# ---------------------------------------------------------------------------
# Server
# ---------------------------------------------------------------------------

class MJPEGStreamServer:
    """
    MJPEG HTTP server that runs in a background thread.

    Parameters
    ----------
    host : str  Bind address (default '0.0.0.0' — all interfaces).
    port : int  TCP port (default 8080).
    jpeg_quality : int  JPEG encode quality 1–100 (default 70).
    """

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 8080,
        jpeg_quality: int = 70,
    ) -> None:
        self.host          = host
        self.port          = port
        self.jpeg_quality  = jpeg_quality
        self._server: Optional[HTTPServer] = None
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._server = HTTPServer((self.host, self.port), _MJPEGHandler)
        self._thread = threading.Thread(
            target=self._server.serve_forever, daemon=True, name="mjpeg-server"
        )
        self._thread.start()
        logger.info("MJPEG stream available at http://%s:%d/stream", self.host, self.port)

    def stop(self) -> None:
        if self._server:
            self._server.shutdown()
        logger.info("MJPEG server stopped.")

    def push_frame(self, bgr_frame: np.ndarray) -> None:
        """
        Encode *bgr_frame* as JPEG and push it to all connected clients.

        Call this from your capture loop with the latest annotated frame.
        """
        encode_params = [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality]
        ok, jpeg_buf = cv2.imencode(".jpg", bgr_frame, encode_params)
        if ok:
            _buffer.put(bytes(jpeg_buf))

    def __enter__(self) -> "MJPEGStreamServer":
        self.start()
        return self

    def __exit__(self, *_) -> None:
        self.stop()


# ---------------------------------------------------------------------------
# Standalone demo
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    import argparse
    logging.basicConfig(level=logging.INFO)

    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--camera", type=int, default=0)
    args = ap.parse_args()

    cap = cv2.VideoCapture(args.camera)
    server = MJPEGStreamServer(port=args.port)
    server.start()

    logger.info("Open http://localhost:%d in your browser.", args.port)
    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                break
            server.push_frame(frame)
            time.sleep(0.033)   # ~30 FPS cap
    finally:
        server.stop()
        cap.release()
