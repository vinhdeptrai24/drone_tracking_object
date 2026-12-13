"""Low-latency H.264 RTP/UDP video with HTTP click/reset/status control.

Video path (Pi -> operator laptop)
----------------------------------
Annotated BGR frames are pushed into a GStreamer ``appsrc`` pipeline:

    appsrc ! videoconvert ! v4l2h264enc|x264enc ! h264parse
           ! rtph264pay ! udpsink

Hardware encoding (``v4l2h264enc``, e.g. the Pi's bcm2835 codec) is tried
first.  If the element or its device is unavailable the pipeline falls back to
low-latency software encoding::

    x264enc tune=zerolatency speed-preset=ultrafast bitrate=1500 key-int-max=30

Frames are handed to a two-slot queue and converted/encoded on a worker thread,
so :meth:`VideoStreamer.push` never blocks the tracking loop.  When the encoder
falls behind, the oldest frame is dropped — for live video, freshness beats
completeness.

Control path (still HTTP, same port as before)
----------------------------------------------
The operator browser opens ``http://<PI_IP>:8080`` for the click-to-track
targeting pad plus ``POST /click``, ``POST /reset`` and ``GET /status``.  Video
is no longer served over HTTP; the targeting pad keeps the camera aspect ratio,
so normalised click coordinates map exactly onto the RTP video frame.
"""

from __future__ import annotations

import hmac
import json
import logging
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
from urllib.parse import parse_qs, urlsplit

import numpy as np

logger = logging.getLogger(__name__)

_HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Drone Tracker — Control</title>
<style>
  :root { color-scheme: dark; }
  * { box-sizing: border-box; }
  body { margin: 0; min-height: 100vh; background: #0d0f12; color: #e6e6e6;
         font-family: system-ui, -apple-system, sans-serif; display: flex;
         flex-direction: column; align-items: center; gap: 12px; padding: 16px; }
  h1 { font-size: 1rem; font-weight: 600; letter-spacing: .05em; margin: 0; }
  #wrap { width: 100%; max-width: 960px; }
  #pad { position: relative; width: 100%; aspect-ratio: 16 / 9; cursor: crosshair;
         border: 2px solid #2b3138; border-radius: 8px; overflow: hidden;
         background-color: #11151a;
         background-image:
           repeating-linear-gradient(0deg, #161a1f 0 24px, #11151a 24px 25px),
           repeating-linear-gradient(90deg, #161a1f 0 24px, #11151a 24px 25px); }
  #pad::after { content: ""; position: absolute; inset: 0; opacity: .28;
         pointer-events: none;
         background:
           radial-gradient(circle at 50% 50%, #22ff66 0 1px, transparent 2px),
           linear-gradient(#2a3038, #2a3038) center / 1px 100% no-repeat,
           linear-gradient(90deg, #2a3038, #2a3038) center / 100% 1px no-repeat; }
  #pad-label { position: absolute; inset: 0; z-index: 2; display: flex;
         flex-direction: column; align-items: center; justify-content: center;
         gap: 6px; padding: 16px; text-align: center; color: #8b96a3;
         font-size: .85rem; pointer-events: none; }
  #pad-label strong { color: #cfd8e3; font-size: 1rem; }
  #ripple { position: absolute; z-index: 3; border: 3px solid #22ff66;
         border-radius: 50%; width: 30px; height: 30px;
         transform: translate(-50%, -50%);
         animation: ripple .5s ease-out forwards; display: none; }
  @keyframes ripple {
    from { opacity: 1; transform: translate(-50%, -50%) scale(.3); }
    to   { opacity: 0; transform: translate(-50%, -50%) scale(1.6); }
  }
  #bar { display: flex; flex-wrap: wrap; gap: 10px; align-items: center;
         margin-top: 10px; }
  #status { flex: 1 1 260px; padding: 8px 12px; border-radius: 6px;
         background: #161a1f; border: 1px solid #2b3138; font-size: .9rem;
         font-variant-numeric: tabular-nums; }
  #status.TRACKING  { border-color: #0a0; color: #5f5; }
  #status.BROWSE    { border-color: #07a; color: #5cf; }
  #status.LOST      { border-color: #a30; color: #f85; }
  #status.UNCERTAIN { border-color: #a60; color: #fb5; }
  button { padding: 8px 16px; border-radius: 6px; border: 1px solid #3a424c;
         background: #1c2127; color: #e6e6e6; cursor: pointer; font-size: .9rem; }
  button:hover { background: #252c34; }
  #meta { width: 100%; max-width: 960px; display: flex; flex-wrap: wrap;
         gap: 8px 18px; color: #8b96a3; font-size: .78rem; }
  #meta code { color: #cfd8e3; }
  details { width: 100%; max-width: 960px; background: #12161b;
         border: 1px solid #232a31; border-radius: 8px; padding: 10px 14px;
         font-size: .82rem; }
  summary { cursor: pointer; color: #cfd8e3; }
  pre { margin: 10px 0 0; padding: 10px; overflow: auto; background: #0a0d10;
         border-radius: 6px; color: #9fe6b0; font-size: .78rem; }
  p { color: #8b96a3; margin: 8px 0 0; }
</style>
</head>
<body>
<h1>DRONE TRACKER — CONTROL</h1>
<div id="wrap">
  <div id="pad" title="Click where the person is in the video">
    <div id="ripple"></div>
    <div id="pad-label">
      <strong>H.264 / RTP video is on UDP</strong>
      <span>Run the receiver on this laptop, watch it, then click here.</span>
      <span>The pad keeps the camera aspect ratio, so clicks map 1:1 to the frame.</span>
    </div>
  </div>
  <div id="bar">
    <div id="status" class="BROWSE">BROWSE — 0.0 fps</div>
    <button onclick="doReset()">Reset</button>
  </div>
</div>
<div id="meta">
  <span>video <code id="m-udp">—</code></span>
  <span>encoder <code id="m-enc">—</code></span>
  <span>frame <code id="m-size">—</code></span>
</div>
<details>
  <summary>Receive the video on this laptop</summary>
  <pre id="rx">gst-launch-1.0 ...</pre>
  <p>Click the targeting pad where the person is. If the receiver window and
     this pad differ in size they still share the same aspect ratio, so the
     normalised click coordinates stay accurate.</p>
</details>

<script>
const TOKEN = new URLSearchParams(location.search).get('token') || '';
let authFail = false;
function post(path, body) {
  const h = {'X-Token': TOKEN};
  if (body !== undefined) h['Content-Type'] = 'application/json';
  fetch(path, {method: 'POST', headers: h,
               body: body === undefined ? undefined : JSON.stringify(body)})
    .then(r => { authFail = (r.status === 403); });
}
const pad      = document.getElementById('pad');
const ripple   = document.getElementById('ripple');
const statusEl = document.getElementById('status');
const udpEl    = document.getElementById('m-udp');
const encEl    = document.getElementById('m-enc');
const sizeEl   = document.getElementById('m-size');
const rxEl     = document.getElementById('rx');

pad.addEventListener('click', function (e) {
  const rect = pad.getBoundingClientRect();
  const xn = (e.clientX - rect.left) / rect.width;
  const yn = (e.clientY - rect.top)  / rect.height;
  if (xn < 0 || xn > 1 || yn < 0 || yn > 1) return;

  ripple.style.left = (xn * 100) + '%';
  ripple.style.top  = (yn * 100) + '%';
  ripple.style.display = 'block';
  ripple.style.animation = 'none';
  void ripple.offsetWidth;
  ripple.style.animation = '';
  setTimeout(() => { ripple.style.display = 'none'; }, 600);

  post('/click', {x: xn, y: yn});
});

function doReset() {
  post('/reset');
}

function pollStatus() {
  fetch('/status')
    .then(r => r.json())
    .then(d => {
      const s = d.state || 'BROWSE';
      statusEl.textContent = s + ' — ' + (d.fps || 0).toFixed(1) + ' fps' +
        (authFail ? ' — wrong or missing ?token= in the URL' : '');
      statusEl.className = s;

      const w = d.width || 0, h = d.height || 0;
      if (w && h) pad.style.aspectRatio = w + ' / ' + h;
      sizeEl.textContent = (w && h) ? (w + '×' + h) : '—';
      udpEl.textContent  = d.udp || '—';
      encEl.textContent  = d.video || '—';

      const port = d.udp_port || 0;
      if (port) {
        rxEl.textContent =
          'gst-launch-1.0 udpsrc port=' + port +
          ' caps="application/x-rtp,media=video,clock-rate=90000,' +
          'encoding-name=H264,payload=96"' +
          ' ! rtpjitterbuffer latency=100 drop-on-latency=true' +
          ' ! rtph264depay ! h264parse ! avdec_h264' +
          ' ! videoconvert ! autovideosink sync=false';
      } else {
        rxEl.textContent = 'video disabled (--udp-port 0)';
      }
    })
    .catch(() => {});
}
setInterval(pollStatus, 500);
pollStatus();
</script>
</body>
</html>
"""


_HTML_MJPEG = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Drone Tracker</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #0d0f12; color: #e6e6e6; font-family: system-ui, sans-serif;
         display: flex; flex-direction: column; align-items: center;
         min-height: 100vh; padding: 12px; gap: 10px; }
  h1 { font-size: .9rem; font-weight: 600; letter-spacing: .05em; }
  #stream-wrap { position: relative; width: 100%; max-width: 960px; cursor: crosshair; }
  #stream { width: 100%; display: block; border: 2px solid #2b3138; border-radius: 6px; }
  #ripple { position: absolute; border: 3px solid #22ff66; border-radius: 50%;
            width: 30px; height: 30px; transform: translate(-50%,-50%);
            animation: ripple .5s ease-out forwards; display: none; }
  @keyframes ripple {
    from { opacity:1; transform:translate(-50%,-50%) scale(.3); }
    to   { opacity:0; transform:translate(-50%,-50%) scale(1.6); }
  }
  #bar { width:100%; max-width:960px; display:flex; align-items:center; gap:10px; }
  #status { flex:1; padding:7px 12px; border-radius:6px; font-size:.9rem;
            background:#161a1f; border:1px solid #2b3138; }
  #status.TRACKING  { border-color:#0a0; color:#5f5; }
  #status.BROWSE    { border-color:#07a; color:#5cf; }
  #status.LOST      { border-color:#a30; color:#f85; }
  #status.UNCERTAIN { border-color:#a60; color:#fb5; }
  button { padding:8px 16px; border-radius:6px; border:1px solid #3a424c;
           background:#1c2127; color:#e6e6e6; cursor:pointer; font-size:.9rem; }
  button:hover { background:#252c34; }
  #hint { font-size:.75rem; color:#8b96a3; }
</style>
</head>
<body>
<h1>DRONE TRACKER</h1>
<div id="stream-wrap">
  <img id="stream" src="/stream" alt="live feed">
  <div id="ripple"></div>
</div>
<div id="bar">
  <div id="status" class="BROWSE">BROWSE — 0.0 fps</div>
  <button onclick="doReset()">Reset</button>
</div>
<div id="hint">Click on a person to track &nbsp;|&nbsp; Reset to go back to browse</div>
<script>
const TOKEN = new URLSearchParams(location.search).get('token') || '';
let authFail = false;
function post(path, body) {
  const h = {'X-Token': TOKEN};
  if (body !== undefined) h['Content-Type'] = 'application/json';
  fetch(path, {method: 'POST', headers: h,
               body: body === undefined ? undefined : JSON.stringify(body)})
    .then(r => { authFail = (r.status === 403); });
}
const img = document.getElementById('stream');
const ripple = document.getElementById('ripple');
const statusEl = document.getElementById('status');

img.addEventListener('click', function(e) {
  const rect = img.getBoundingClientRect();
  const xn = (e.clientX - rect.left) / rect.width;
  const yn = (e.clientY - rect.top)  / rect.height;
  ripple.style.left = (xn*100)+'%'; ripple.style.top = (yn*100)+'%';
  ripple.style.display = 'block';
  ripple.style.animation = 'none'; void ripple.offsetWidth; ripple.style.animation = '';
  setTimeout(()=>{ ripple.style.display='none'; }, 600);
  post('/click', {x:xn, y:yn});
});

function doReset() { post('/reset'); }

function pollStatus() {
  fetch('/status').then(r=>r.json()).then(d=>{
    const s = d.state||'BROWSE';
    statusEl.textContent = s+' — '+(d.fps||0).toFixed(1)+' fps' +
      (authFail ? ' — wrong or missing ?token= in the URL' : '');
    statusEl.className = s;
  }).catch(()=>{});
}
setInterval(pollStatus, 500);
</script>
</body>
</html>
"""


class VideoStreamer:
    """H.264 RTP/UDP video sender plus lightweight HTTP control server.

    Parameters
    ----------
    http_port:
        Port for the control UI / click / reset / status endpoints. ``0``
        disables HTTP.
    udp_host, udp_port:
        Destination for the RTP stream (the operator laptop). ``udp_port=0``
        disables the video stream.
    bitrate_kbps:
        Target H.264 bitrate in kbit/s (passed to x264enc / v4l2h264enc).
    fps:
        Expected frame rate, used for the appsrc caps.
    encoder:
        ``auto`` (try ``v4l2h264enc`` then ``x264enc``), ``v4l2`` (try hardware
        first), or ``x264`` (software only).
    key_int_max:
        Maximum distance between IDR frames (lower = faster join/recovery).
    token:
        When set, ``POST /click`` and ``POST /reset`` must carry it in the
        ``X-Token`` header (the page reads it from ``?token=`` in its URL);
        other requests get 403.  Viewing (``/``, ``/status``, ``/stream``)
        stays open.
    """

    def __init__(
        self,
        http_port: int = 0,
        udp_host: str = "127.0.0.1",
        udp_port: int = 5600,
        bitrate_kbps: int = 1500,
        fps: int = 30,
        encoder: str = "auto",
        key_int_max: int = 30,
        token: str = "",
    ) -> None:
        self.token = token or ""
        self.http_port = int(http_port or 0)
        self.udp_host = udp_host
        self.udp_port = int(udp_port or 0)
        self.bitrate_kbps = int(bitrate_kbps)
        self.fps = max(1, int(fps))
        self.encoder = encoder
        self.key_int_max = int(key_int_max)

        self._click_q: queue.Queue = queue.Queue(maxsize=5)
        self._reset_flag = threading.Event()

        self._status = {
            "state": "BROWSE",
            "fps": 0.0,
            "width": 0,
            "height": 0,
            "video": "off" if self.udp_port == 0 else "starting",
            "udp": "" if self.udp_port == 0 else f"udp://{self.udp_host}:{self.udp_port}",
            "udp_port": self.udp_port,
        }
        self._status_lock = threading.Lock()

        self._server: HTTPServer | None = None
        self._http_thread: threading.Thread | None = None

        # Video state.  The GStreamer pipeline is built lazily on the first
        # frame so the caps can use the real frame dimensions.
        self._Gst = None
        self._pipeline = None
        self._appsrc = None
        self._bus = None
        self._encoder_name = ""
        self._video_failed = self.udp_port == 0
        self._frame_q: queue.Queue = queue.Queue(maxsize=2)
        self._video_running = threading.Event()
        self._sender_thread: threading.Thread | None = None

        # MJPEG fallback: used when GStreamer is unavailable
        self._mjpeg_bytes: bytes = b""
        self._mjpeg_lock = threading.Lock()
        self._mjpeg_active = False

    # ---------------------------------------------------------------- public
    def start(self) -> None:
        if self.http_port:
            self._start_http()
        if self.udp_port:
            self._start_video()
        elif self.http_port:
            self._mjpeg_active = True
            self._set_video_status("mjpeg-fallback")
            logger.info("video: UDP disabled — MJPEG over HTTP only")

    def push(self, frame) -> None:
        """Queue an annotated BGR frame for encoding.  Never blocks.

        The frame is referenced, not copied, so the caller must not mutate it
        after this call.  When the encoder cannot keep up, the oldest queued
        frame is discarded.
        """
        if frame is None:
            return
        # MJPEG fallback path (no GStreamer)
        if self._mjpeg_active:
            try:
                import cv2

                ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    with self._mjpeg_lock:
                        self._mjpeg_bytes = buf.tobytes()
            except Exception:  # noqa: BLE001
                pass
            return
        if self._video_failed or not self._video_running.is_set():
            return
        h, w = frame.shape[:2]
        with self._status_lock:
            if self._status["width"] != w or self._status["height"] != h:
                self._status["width"] = int(w)
                self._status["height"] = int(h)
        try:
            self._frame_q.put_nowait(frame)
        except queue.Full:
            try:
                self._frame_q.get_nowait()
            except queue.Empty:
                pass
            try:
                self._frame_q.put_nowait(frame)
            except queue.Full:
                pass

    def set_status(self, state: str, fps: float) -> None:
        with self._status_lock:
            self._status["state"] = state
            self._status["fps"] = round(float(fps), 1)

    def get_click(self) -> tuple[float, float] | None:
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
        # Stop the video worker first so it cannot push during teardown.
        self._video_running.clear()
        try:
            self._frame_q.put_nowait(None)
        except queue.Full:
            try:
                self._frame_q.get_nowait()
                self._frame_q.put_nowait(None)
            except (queue.Empty, queue.Full):
                pass
        if self._sender_thread is not None:
            # The startup probe can take up to ~3 s (hardware + software).
            self._sender_thread.join(timeout=4.0)
            self._sender_thread = None
        self._teardown_pipeline()

        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._http_thread is not None:
            self._http_thread.join(timeout=2.0)
            self._http_thread = None

    # ----------------------------------------------------------------- video
    def _start_video(self) -> None:
        Gst = _import_gst()
        if Gst is None:
            self._video_failed = True
            self._mjpeg_active = True
            self._set_video_status("mjpeg-fallback")
            logger.info("video: GStreamer unavailable — falling back to MJPEG over HTTP")
            return
        self._Gst = Gst
        self._video_running.set()
        self._sender_thread = threading.Thread(
            target=self._sender_loop, name="rtp-video", daemon=True
        )
        self._sender_thread.start()
        logger.info("video: H.264 RTP/UDP -> %s  (encoder=%s)", self._status["udp"], self.encoder)

    def _sender_loop(self) -> None:
        while self._video_running.is_set():
            try:
                frame = self._frame_q.get(timeout=0.2)
            except queue.Empty:
                continue
            if frame is None:
                break

            if self._pipeline is None and not self._video_failed:
                h, w = frame.shape[:2]
                self._start_pipeline(w, h)
            if not self._video_running.is_set():
                break
            if self._pipeline is None:
                continue

            try:
                self._push_buffer(frame)
            except Exception as exc:  # noqa: BLE001 - runtime GStreamer failure
                failed = self._encoder_name
                self._teardown_pipeline()
                # A hardware encoder may reach PLAYING but fail on its first
                # buffer (e.g. the V4L2 device disappeared).  Fall back once to
                # software instead of killing the stream.
                if failed == "v4l2h264enc" and self.encoder != "x264":
                    logger.warning(
                        "video: %s failed at runtime (%s) — falling back to x264enc",
                        failed,
                        exc,
                    )
                    self.encoder = "x264"
                    self._encoder_name = ""
                    self._set_video_status("fallback")
                    continue
                logger.error("video: send failed (%s) — disabling RTP stream", exc)
                self._set_video_status("error")
                self._video_failed = True
                break

    def _start_pipeline(self, width: int, height: int) -> bool:
        Gst = self._Gst
        assert Gst is not None

        if self.encoder == "x264":
            candidates = ["x264enc"]
        elif self.encoder == "v4l2":
            candidates = ["v4l2h264enc", "x264enc"]
        else:  # auto
            candidates = ["v4l2h264enc", "x264enc"]

        for name in candidates:
            if not self._video_running.is_set():
                return False
            if Gst.ElementFactory.find(name) is None:
                logger.info("video: %s is not installed — skipping", name)
                continue
            desc = self._pipeline_description(name, width, height)
            try:
                pipeline = Gst.parse_launch(desc)
            except Exception as exc:  # noqa: BLE001 - bad pipeline/plugin
                logger.warning("video: cannot build %s pipeline: %s", name, exc)
                continue

            appsrc = pipeline.get_by_name("src")
            pipeline.set_state(Gst.State.PLAYING)
            ok, detail = self._wait_playing(pipeline)
            if ok and not self._video_running.is_set():
                # stop() was called while the startup probe was running.
                pipeline.set_state(Gst.State.NULL)
                del pipeline
                return False
            if ok:
                self._pipeline = pipeline
                self._appsrc = appsrc
                self._bus = pipeline.get_bus()
                self._encoder_name = name
                self._set_video_status(name)
                logger.info(
                    "video: encoder=%s  %dx%d@%d -> %s",
                    name,
                    width,
                    height,
                    self.fps,
                    self._status["udp"],
                )
                return True

            logger.warning("video: %s failed (%s) — trying fallback", name, detail)
            pipeline.set_state(Gst.State.NULL)
            del pipeline

        self._video_failed = True
        self._set_video_status("unavailable")
        logger.error(
            "video: no working H.264 encoder. Install on the Pi:\n"
            "  sudo apt install gstreamer1.0-plugins-good "
            "gstreamer1.0-plugins-ugly gstreamer1.0-plugins-bad gstreamer1.0-libav "
            "gir1.2-gstreamer-1.0 python3-gi"
        )
        return False

    def _pipeline_description(self, name: str, width: int, height: int) -> str:
        if name == "v4l2h264enc":
            encoder = (
                f'v4l2h264enc extra-controls="controls,video_bitrate={self.bitrate_kbps * 1000}"'
            )
        else:
            encoder = (
                "x264enc tune=zerolatency speed-preset=ultrafast "
                f"bitrate={self.bitrate_kbps} key-int-max={self.key_int_max}"
            )

        return (
            "appsrc name=src is-live=true format=time do-timestamp=true "
            "block=false max-buffers=2 leaky-type=upstream "
            f"caps=video/x-raw,format=BGR,width={width},height={height},"
            f"framerate={self.fps}/1 "
            "! videoconvert ! video/x-raw,format=I420 "
            f"! {encoder} "
            "! h264parse "
            "! rtph264pay config-interval=1 pt=96 "
            f"! udpsink host={self.udp_host} port={self.udp_port} "
            "sync=false async=false"
        )

    def _wait_playing(self, pipeline) -> tuple[bool, str]:
        """Wait briefly for PLAYING or a pipeline error (startup probe)."""
        Gst = self._Gst
        assert Gst is not None
        bus = pipeline.get_bus()
        deadline = time.time() + 1.5
        while time.time() < deadline:
            msg = bus.timed_pop_filtered(
                Gst.SECOND // 10,
                Gst.MessageType.ERROR | Gst.MessageType.STATE_CHANGED,
            )
            if msg is None:
                continue
            if msg.type == Gst.MessageType.ERROR:
                err, _debug = msg.parse_error()
                return False, err.message
            if msg.type == Gst.MessageType.STATE_CHANGED:
                _old, new, _pending = msg.parse_state_changed()
                if new == Gst.State.PLAYING:
                    return True, ""

        _ret, state, _pending = pipeline.get_state(0)
        if state == Gst.State.PLAYING:
            return True, ""
        return False, f"state={state.value_nick}"

    def _push_buffer(self, frame) -> None:
        Gst = self._Gst
        assert Gst is not None and self._appsrc is not None

        data = np.ascontiguousarray(frame).tobytes()
        buf = Gst.Buffer.new_allocate(None, len(data), None)
        buf.fill(0, data)
        ret = self._appsrc.emit("push-buffer", buf)
        if ret != Gst.FlowReturn.OK:
            raise RuntimeError(f"push-buffer returned {ret}")

        # Non-blocking late-error check; a failed udpsink/encoder shows up here.
        if self._bus is not None:
            err_msg = self._bus.pop_filtered(Gst.MessageType.ERROR)
            if err_msg is not None:
                err, _debug = err_msg.parse_error()
                raise RuntimeError(err.message)

    def _teardown_pipeline(self) -> None:
        if self._pipeline is None:
            return
        try:
            if self._appsrc is not None:
                self._appsrc.emit("end-of-stream")
            self._pipeline.set_state(self._Gst.State.NULL)
        except Exception:  # noqa: BLE001 - best-effort teardown
            pass
        self._pipeline = None
        self._appsrc = None
        self._bus = None

    def _set_video_status(self, value: str) -> None:
        with self._status_lock:
            self._status["video"] = value

    # ------------------------------------------------------------------ http
    def _start_http(self) -> None:
        streamer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass

            def do_GET(self):
                path = urlsplit(self.path).path
                if path == "/":
                    self._html()
                elif path == "/status":
                    self._status_json()
                elif path == "/stream":
                    if streamer._mjpeg_active:
                        self._mjpeg()
                    else:
                        body = b"Video is H.264 over RTP/UDP; use the GStreamer receiver."
                        self.send_response(410)
                        self.send_header("Content-Type", "text/plain; charset=utf-8")
                        self.send_header("Content-Length", str(len(body)))
                        self.end_headers()
                        self.wfile.write(body)
                else:
                    self.send_response(404)
                    self.end_headers()

            def _authorized(self) -> bool:
                if not streamer.token:
                    return True
                given = self.headers.get("X-Token", "")
                if not given:
                    given = parse_qs(urlsplit(self.path).query).get("token", [""])[0]
                return hmac.compare_digest(given.encode(), streamer.token.encode())

            def do_POST(self):
                length = int(self.headers.get("Content-Length", 0) or 0)
                body = self.rfile.read(length) if length else b""
                path = urlsplit(self.path).path
                if path in ("/click", "/reset") and not self._authorized():
                    self.send_response(403)
                    self.end_headers()
                    return
                if path == "/click":
                    try:
                        data = json.loads(body)
                        xn = float(data["x"])
                        yn = float(data["y"])
                        if 0.0 <= xn <= 1.0 and 0.0 <= yn <= 1.0:
                            try:
                                streamer._click_q.put_nowait((xn, yn))
                            except queue.Full:
                                pass
                    except Exception:  # noqa: BLE001 - malformed client input
                        pass
                    self.send_response(204)
                    self.end_headers()
                elif path == "/reset":
                    streamer._reset_flag.set()
                    self.send_response(204)
                    self.end_headers()
                else:
                    self.send_response(404)
                    self.end_headers()

            def _html(self):
                html = _HTML_MJPEG if streamer._mjpeg_active else _HTML
                body = html.encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def _mjpeg(self):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=--frame")
                self.end_headers()
                try:
                    while True:
                        with streamer._mjpeg_lock:
                            data = streamer._mjpeg_bytes
                        if data:
                            self.wfile.write(
                                b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + data + b"\r\n"
                            )
                            self.wfile.flush()
                        time.sleep(0.033)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass

            def _status_json(self):
                with streamer._status_lock:
                    body = json.dumps(streamer._status).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        class ThreadedHTTPServer(ThreadingMixIn, HTTPServer):
            daemon_threads = True
            allow_reuse_address = True

        self._server = ThreadedHTTPServer(("0.0.0.0", self.http_port), Handler)
        self._http_thread = threading.Thread(
            target=self._server.serve_forever, name="http-control", daemon=True
        )
        self._http_thread.start()
        logger.info("control: http://<PI_IP>:%d  (click / reset / status)", self.http_port)
        if self.token:
            logger.info(
                "         click/reset need the token: open http://<PI_IP>:%d/?token=...",
                self.http_port,
            )
        else:
            logger.warning(
                "         web control has no token: anyone on the network can click/reset"
            )
        if self.udp_port:
            logger.info("         video is separate: %s (H.264/RTP)", self._status["udp"])


def _import_gst():
    """Import PyGObject + GStreamer lazily; return the ``Gst`` module or None."""
    try:
        import gi  # type: ignore

        gi.require_version("Gst", "1.0")
        from gi.repository import Gst  # type: ignore

        Gst.init(None)
        return Gst
    except Exception as exc:  # noqa: BLE001 - optional runtime dependency
        logger.warning(
            "video: GStreamer/PyGObject unavailable (%s); RTP stream disabled.\n"
            "       Install python3-gi + gstreamer1.0-* (see README/PI_SETUP).",
            exc,
        )
        return None
