"""MJPEG-over-HTTP streamer with remote click and reset control.

Pi side
-------
    streamer = MjpegStreamer(port=8080)
    streamer.start()
    # each frame loop:
    streamer.push(annotated_frame)
    streamer.set_status("BROWSE", fps=12.5)
    click = streamer.get_click()      # (x_norm, y_norm) or None
    if streamer.check_reset(): ...

Laptop side
-----------
    Open  http://<PI_IP>:8080  in any browser.
    Click a person → tracker starts following.
    Press Reset button → tracker goes back to browse.
"""

from __future__ import annotations

import json
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
from typing import Optional, Tuple

import cv2


_HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Drone Tracker</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #111; color: #eee; font-family: sans-serif;
         display: flex; flex-direction: column; align-items: center;
         min-height: 100vh; padding: 8px; gap: 8px; }
  #stream-wrap { position: relative; width: 100%; max-width: 900px; cursor: crosshair; }
  #stream { width: 100%; display: block; border: 2px solid #333; border-radius: 4px; }
  #overlay { position: absolute; top: 0; left: 0; width: 100%; height: 100%;
             pointer-events: none; }
  #ripple { position: absolute; border: 3px solid #0f0; border-radius: 50%;
            width: 30px; height: 30px; transform: translate(-50%,-50%);
            animation: ripple-anim 0.5s ease-out forwards; display: none; }
  @keyframes ripple-anim {
    from { opacity: 1; transform: translate(-50%,-50%) scale(0.3); }
    to   { opacity: 0; transform: translate(-50%,-50%) scale(1.5); }
  }
  #bar { width: 100%; max-width: 900px; display: flex; align-items: center;
         gap: 10px; padding: 4px 0; }
  #status { flex: 1; padding: 6px 12px; border-radius: 4px; font-size: 0.9em;
            background: #222; border: 1px solid #444; }
  #status.TRACKING  { border-color: #0a0; color: #0d0; }
  #status.BROWSE    { border-color: #07a; color: #0ad; }
  #status.LOST      { border-color: #a30; color: #f50; }
  #status.UNCERTAIN { border-color: #a60; color: #fa0; }
  button { padding: 7px 18px; border-radius: 4px; border: 1px solid #555;
           background: #333; color: #eee; cursor: pointer; font-size: 0.9em; }
  button:hover { background: #444; }
  #hint { font-size: 0.75em; color: #666; }
</style>
</head>
<body>
<div id="stream-wrap">
  <img id="stream" src="/stream" alt="live feed">
  <div id="overlay"><div id="ripple"></div></div>
</div>
<div id="bar">
  <div id="status" class="BROWSE">BROWSE — 0.0 fps</div>
  <button onclick="doReset()">Reset</button>
</div>
<div id="hint">Click on a person to track &nbsp;|&nbsp; Reset to go back to browse</div>

<script>
const img    = document.getElementById('stream');
const ripple = document.getElementById('ripple');
const statusEl = document.getElementById('status');

img.addEventListener('click', function(e) {
  const rect = img.getBoundingClientRect();
  const xn = (e.clientX - rect.left)  / rect.width;
  const yn = (e.clientY - rect.top)   / rect.height;
  // show ripple
  ripple.style.left = (xn * 100) + '%';
  ripple.style.top  = (yn * 100) + '%';
  ripple.style.display = 'block';
  ripple.style.animation = 'none';
  void ripple.offsetWidth;
  ripple.style.animation = '';
  setTimeout(() => { ripple.style.display = 'none'; }, 600);
  // send click
  fetch('/click', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({x: xn, y: yn})
  });
});

function doReset() {
  fetch('/reset', {method: 'POST'});
}

function pollStatus() {
  fetch('/status')
    .then(r => r.json())
    .then(d => {
      const s = d.state || 'BROWSE';
      statusEl.textContent = s + ' — ' + (d.fps || 0).toFixed(1) + ' fps';
      statusEl.className = s;
    })
    .catch(() => {});
}
setInterval(pollStatus, 500);
</script>
</body>
</html>
"""


class MjpegStreamer:
    """Thread-safe MJPEG streamer with click/reset/status endpoints."""

    def __init__(self, port: int = 8080, quality: int = 70) -> None:
        self.port    = port
        self.quality = quality

        self._frame_bytes: bytes = b""
        self._frame_lock  = threading.Lock()

        self._click_q: queue.Queue = queue.Queue(maxsize=5)
        self._reset_flag            = threading.Event()

        self._status      = {"state": "BROWSE", "fps": 0.0}
        self._status_lock = threading.Lock()

        self._server: Optional[HTTPServer] = None
        self._thread: Optional[threading.Thread] = None

    # ---------------------------------------------------------------- public
    def start(self) -> None:
        streamer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass

            def do_GET(self):
                if self.path == "/":
                    self._html()
                elif self.path == "/stream":
                    self._mjpeg()
                elif self.path == "/status":
                    self._status_json()
                else:
                    self.send_response(404); self.end_headers()

            def do_POST(self):
                length = int(self.headers.get("Content-Length", 0))
                body   = self.rfile.read(length)
                if self.path == "/click":
                    try:
                        data = json.loads(body)
                        xn = float(data["x"])
                        yn = float(data["y"])
                        try:
                            streamer._click_q.put_nowait((xn, yn))
                        except queue.Full:
                            pass
                    except Exception:
                        pass
                    self.send_response(204); self.end_headers()
                elif self.path == "/reset":
                    streamer._reset_flag.set()
                    self.send_response(204); self.end_headers()
                else:
                    self.send_response(404); self.end_headers()

            def _html(self):
                body = _HTML.encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def _mjpeg(self):
                self.send_response(200)
                self.send_header("Content-Type",
                                 "multipart/x-mixed-replace; boundary=--frame")
                self.end_headers()
                try:
                    while True:
                        with streamer._frame_lock:
                            data = streamer._frame_bytes
                        if data:
                            self.wfile.write(
                                b"--frame\r\n"
                                b"Content-Type: image/jpeg\r\n\r\n"
                                + data + b"\r\n"
                            )
                            self.wfile.flush()
                        time.sleep(0.033)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def _status_json(self):
                with streamer._status_lock:
                    body = json.dumps(streamer._status).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        class ThreadedHTTPServer(ThreadingMixIn, HTTPServer):
            daemon_threads = True

        self._server = ThreadedHTTPServer(("0.0.0.0", self.port), Handler)
        self._thread = threading.Thread(
            target=self._server.serve_forever, daemon=True
        )
        self._thread.start()
        print(f"stream: http://<PI_IP>:{self.port}  (open in browser — click to track)")

    def push(self, frame) -> None:
        ok, buf = cv2.imencode(
            ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality]
        )
        if ok:
            with self._frame_lock:
                self._frame_bytes = buf.tobytes()

    def set_status(self, state: str, fps: float) -> None:
        with self._status_lock:
            self._status = {"state": state, "fps": round(fps, 1)}

    def get_click(self) -> Optional[Tuple[float, float]]:
        """Return (x_norm, y_norm) in [0,1] or None — non-blocking."""
        try:
            return self._click_q.get_nowait()
        except queue.Empty:
            return None

    def check_reset(self) -> bool:
        """Return True once if a reset was requested."""
        if self._reset_flag.is_set():
            self._reset_flag.clear()
            return True
        return False

    def stop(self) -> None:
        if self._server:
            self._server.shutdown()
