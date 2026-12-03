"""Lightweight MJPEG-over-HTTP streamer.

Pushes annotated frames from the tracker loop to any browser or VLC on the LAN.

Usage
-----
    from tracker_app.streamer import MjpegStreamer
    streamer = MjpegStreamer(port=8080)
    streamer.start()           # background thread
    streamer.push(frame)       # call every loop iteration
    streamer.stop()

Then open  http://<PI_IP>:8080  in a browser on the laptop.
"""

from __future__ import annotations

import io
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from typing import Optional

import cv2


class MjpegStreamer:
    """Thread-safe MJPEG streamer over HTTP."""

    def __init__(self, port: int = 8080, quality: int = 70) -> None:
        self.port = port
        self.quality = quality
        self._frame_bytes: bytes = b""
        self._lock = threading.Lock()
        self._server: Optional[HTTPServer] = None
        self._thread: Optional[threading.Thread] = None

    # ---------------------------------------------------------------- public
    def start(self) -> None:
        streamer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass  # suppress access logs

            def do_GET(self):
                if self.path == "/":
                    self._serve_index()
                elif self.path == "/stream":
                    self._serve_stream()
                else:
                    self.send_response(404)
                    self.end_headers()

            def _serve_index(self):
                html = (
                    "<!doctype html><html><head>"
                    "<title>Drone Tracker</title>"
                    "<style>body{margin:0;background:#111}"
                    "img{width:100%;max-width:900px;display:block;margin:auto}</style>"
                    "</head><body>"
                    "<img src='/stream'>"
                    "</body></html>"
                ).encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html")
                self.send_header("Content-Length", str(len(html)))
                self.end_headers()
                self.wfile.write(html)

            def _serve_stream(self):
                self.send_response(200)
                self.send_header(
                    "Content-Type",
                    "multipart/x-mixed-replace; boundary=--frame",
                )
                self.end_headers()
                try:
                    while True:
                        with streamer._lock:
                            data = streamer._frame_bytes
                        if data:
                            self.wfile.write(
                                b"--frame\r\n"
                                b"Content-Type: image/jpeg\r\n\r\n"
                                + data
                                + b"\r\n"
                            )
                            self.wfile.flush()
                        time.sleep(0.03)  # ~30 fps max to client
                except (BrokenPipeError, ConnectionResetError):
                    pass

        self._server = HTTPServer(("0.0.0.0", self.port), Handler)
        self._thread = threading.Thread(
            target=self._server.serve_forever, daemon=True
        )
        self._thread.start()
        print(f"stream: http://<PI_IP>:{self.port}  (open in browser on laptop)")

    def push(self, frame) -> None:
        """Encode frame to JPEG and store for streaming clients."""
        ok, buf = cv2.imencode(
            ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality]
        )
        if ok:
            with self._lock:
                self._frame_bytes = buf.tobytes()

    def stop(self) -> None:
        if self._server:
            self._server.shutdown()
