# Object Tracking — Raspberry Pi Companion Computer

Single-target person tracker for the drone. It reads a camera, detects and
tracks one person, estimates the image-space error, and sends high-level
yaw-rate / forward-velocity setpoints to ArduCopter over MAVLink.

Runs on a **Raspberry Pi 4** (headless) and on a **laptop** (preview window).
The flight controller remains responsible for stabilization, altitude hold, and
failsafes; this application never sends attitude or motor commands and never
arms the vehicle.

System-level context (hardware, communication contract, operational flow):
[`../SYSTEM_OVERVIEW.md`](../SYSTEM_OVERVIEW.md).

---

## 1. Architecture

```
run.py                      Main loop, browse/tracking state machine, HUD, keys
tracker_app/
  camera.py                 Video source: UVC webcam, file, RTSP, Picamera2
  objecttracker.py          CSRT/KCF/MIL tracker + YOLOv8n (async thread)
  kalman_tracker.py         Kalman filter [cx, cy, vx, vy]
  identity_guard.py         Hungarian assignment + HSV appearance re-ID
  guidance.py               Pixel error -> yaw-rate / forward (P controller)
  mavlink_out.py            MAVLink 2 output, dry-run default, GUIDED/armed gate
  streamer.py               H.264 RTP/UDP sender + HTTP control; MJPEG fallback
  recorder.py               Per-frame CSV + annotated MP4
tests/
  test_tracker_suite.py     pytest: guidance, failsafe, MAVLink, Kalman, guard
  test_mavlink_sim_integration.py  e2e: safety gates + wire contract vs mavlink_sim.py
tools/
  selftest.py               Offline tracker/guidance self-test
  preflight.py              READY/NOT READY check before arming
  switch_check.py           Verify CH6 -> flight-mode mapping
  mavlink_sim.py            TCP MAVLink simulator (no FC needed, validates §4.3 contract)
  diag_log.py               Download and analyse ArduPilot dataflash logs
  make_test_video.py        Synthetic moving-target clip (optional frame count)
  flash_sd.sh               Provision the Pi SD card (Linux: OS image + config + repo)
  flash_sd.bat/.ps1         Same from Windows (bat entry point + PowerShell helper)
deploy/
  drone-tracker.service     Versioned systemd unit for headless operation
runs/                       Historical logs (see runs/README.md)
```

### Data flow

```
camera -> (YOLO browse / re-acquire) -> CSRT/KCF/MIL -> identity guard
       -> Kalman smooth/predict -> P guidance -> MAVLink (<=10 Hz) -> FC
```

The tracker/guidance output is deliberately simple: a proportional controller
with a dead-band and rate limits. It is easy to validate and defend; it is not
an attempt at an optimal controller.

---

## 2. Requirements

- Python 3.10+
- OpenCV **contrib** build (CSRT tracker): `opencv-contrib-python`
- `numpy`, `scipy` (Hungarian assignment)
- `ultralytics` (YOLOv8n; downloads `yolov8n.pt` on first use if absent)
- `pymavlink` (FC link and operator tools)
- **GStreamer** for the Pi video out: `python3-gi`, `gir1.2-gstreamer-1.0`,
  `gstreamer1.0-plugins-{good,ugly,bad}`, `gstreamer1.0-libav` (provides
  `v4l2h264enc`/`x264enc`, `rtph264pay`, `udpsink`; libav adds `avdec_h264`
  for local testing). These are system packages, not `pip` packages.

`requirements.txt` lists the runtime packages. On the Raspberry Pi, OpenCV is
better installed as the Debian package (see `PI_SETUP.md`); the venv then uses
`--system-site-packages` so the contrib trackers are available.

---

## 3. Install

### Laptop (Windows / Linux)

```bash
cd drone/object_tracking
python -m venv .venv
# Windows: .venv\Scripts\pip install -r requirements.txt
# Linux:   .venv/bin/pip install -r requirements.txt

# ultralytics pulls non-contrib opencv-python, which removes CSRT/KCF:
# Windows: .venv\Scripts\pip uninstall -y opencv-python opencv-python-headless
# Linux:   .venv/bin/pip uninstall -y opencv-python opencv-python-headless
# Windows: .venv\Scripts\pip install opencv-contrib-python
# Linux:   .venv/bin/pip install opencv-contrib-python
```

> **Use the venv interpreter for everything.** `python run.py` in a normal
> shell uses the system Python and will fail with
> `ModuleNotFoundError: No module named 'ultralytics'`. Run
> `.venv/bin/python run.py ...` or activate the venv first:
> `source .venv/bin/activate` (Linux) / `.venv\Scripts\activate` (Windows).

Check the tracker build:

```bash
.venv/bin/python -c "import cv2; print(cv2.__version__, hasattr(cv2,'TrackerCSRT_create'))"
# must print: <version> True
```

For the **laptop video receiver** (not needed on the Pi), install GStreamer:

```bash
# Debian/Ubuntu
sudo apt install gstreamer1.0-tools gstreamer1.0-plugins-base \
    gstreamer1.0-plugins-good gstreamer1.0-libav
# Windows/macOS: install the GStreamer runtime, or use ffplay (FFmpeg)
```

### Raspberry Pi

Follow [`PI_SETUP.md`](PI_SETUP.md). Summary:

```bash
sudo apt install -y python3-opencv python3-numpy python3-venv \
    python3-gi gir1.2-gstreamer-1.0 gstreamer1.0-tools \
    gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-ugly gstreamer1.0-plugins-bad gstreamer1.0-libav
python3 -m venv --system-site-packages .venv
.venv/bin/pip install pymavlink scipy ultralytics

# Replace the non-contrib OpenCV that ultralytics pulls in:
.venv/bin/pip uninstall -y opencv-python opencv-python-headless
.venv/bin/pip install opencv-contrib-python-headless
```

---

## 4. Run

### Laptop, click a person to follow

```bash
python run.py --source 0 --detector yolo --identity-guard --tracker kcf
```

YOLO draws boxes around people; click one to start tracking. Press `r` to return
to browse mode.

### Headless Raspberry Pi (the deployed mode)

```bash
python run.py \
    --source 0 \
    --detector yolo --imgsz 160 --detect-every 5 \
    --identity-guard --tracker kcf --track-scale 0.5 \
    --headless --stream-port 8080 --udp-port 0 \
    --mavlink /dev/ttyACM0 --web-token <SECRET>
```

The operator opens `http://<PI_IP>:8080/?token=<SECRET>` and clicks the person
to follow. When the target is lost the drone hovers and waits for a new click;
it never switches to another person by itself. `--web-token` (or the
`TRACKER_WEB_TOKEN` environment variable) protects `POST /click` and
`POST /reset`; it is mandatory together with `--enable-control`.

`--auto-acquire` instead starts on the largest detection and re-acquires after
a loss (preferring the person whose colours match the lost target). Keep it off
for the first flights.

Add `--enable-control` to actually transmit MAVLink setpoints. Without it the
link runs in **dry-run** mode: commands are logged but never sent.

The control UI is at `http://<PI_IP>:8080` (targeting pad + Reset). Video is
**not** served over HTTP: it is H.264 over RTP/UDP to `<LAPTOP_IP>:5600`.
See [Live video](#live-video-h264-rtpudp) below.

### Fixed initial box

```bash
python run.py --source /dev/video0 --headless --roi 210,120,160,320
```

### Record a run

```bash
python run.py --source 0 --detector yolo --identity-guard --tracker kcf \
    --record runs/
```

Writes `runs/track-YYYYMMDD-HHMMSS.csv` (one row per frame) and, unless
`--no-video` is passed, a matching `.mp4`.

### Keys (preview window)

| Key / action | Function |
|---|---|
| Click a person | Select and track that target |
| `r` | Reset to browse mode |
| `s` | Draw a box manually |
| `d` | Re-acquire with YOLO |
| `p` | Pause / resume |
| `q` / `Esc` | Quit |

### Live video (H.264 RTP/UDP)

The Pi encodes the annotated frame to H.264 and sends it over UDP. It tries the
hardware encoder first and falls back automatically:

| Stage | Element | Notes |
|---|---|---|
| Hardware (auto/v4l2) | `v4l2h264enc` | Pi bcm2835 codec; bitrate via `extra-controls` |
| Software fallback | `x264enc` | `tune=zerolatency speed-preset=ultrafast bitrate=1500 key-int-max=30` |
| Packetizer | `rtph264pay` | `config-interval=1 pt=96` |
| Sink | `udpsink` | `host=<--udp-host> port=<--udp-port> sync=false async=false` |

If GStreamer cannot be loaded at all (e.g. a Windows laptop or a Pi without
the GStreamer packages), the streamer degrades to **MJPEG over HTTP**: the
control page on `--stream-port` serves a multipart JPEG feed instead of the
RTP stream, so click-to-track, Reset and status still work. The log line
`video: GStreamer unavailable — falling back to MJPEG over HTTP` marks the
switch.

Relevant flags:

| Flag | Default | Meaning |
|---|---|---|
| `--udp-host` | `127.0.0.1` | Operator laptop IP that receives the RTP stream |
| `--udp-port` | `5600` | RTP/UDP destination port (`0` disables video) |
| `--stream-port` | `0` | HTTP control UI port, normally `8080` (`0` disables HTTP) |
| `--stream-bitrate` | `1500` | Target H.264 bitrate in kbit/s |
| `--stream-encoder` | `auto` | `auto`, `v4l2` (hardware) or `x264` (software) |

**On the operator laptop**, receive and display the stream:

```bash
# GStreamer (recommended)
gst-launch-1.0 udpsrc port=5600 \
  caps="application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96" \
  ! rtpjitterbuffer latency=100 drop-on-latency=true \
  ! rtph264depay ! h264parse ! avdec_h264 \
  ! videoconvert ! autovideosink sync=false
```

`avdec_h264` is in `gstreamer1.0-libav`; if your laptop does not have it, use
`decodebin` in its place.

```bash
# ffplay using the included SDP file
cd drone/object_tracking/tools
ffplay -fflags nobuffer -flags low_delay -framedrop \
  -protocol_whitelist file,udp,rtp stream.sdp
```

The SDP (`tools/stream.sdp`) is:

```
v=0
o=- 0 0 IN IP4 0.0.0.0
s=Drone Tracker H.264
c=IN IP4 0.0.0.0
t=0 0
m=video 5600 RTP/AVP 96
a=rtpmap:96 H264/90000
a=fmtp:96 packetization-mode=1
```

If your player only binds a specific interface, replace `0.0.0.0` with the
laptop IP. Make sure the Pi was started with `--udp-host <LAPTOP_IP>` and that
UDP 5600 is open in the laptop firewall.

Then open `http://<PI_IP>:8080` and click the targeting pad where the person
is. The pad adopts the camera aspect ratio reported by `GET /status`, so its
normalised click coordinates map exactly onto the RTP frame even when the
receiver window is a different size. `GET /status` also reports encoder, frame
resolution and FPS.

Latency/quality notes:

- `x264enc tune=zerolatency` + `sync=false` keeps the glass-to-glass delay low.
- Choppy or smeared video → lower `--stream-bitrate 800`, or reduce capture
  resolution with `--width 640 --height 480`.
- `config-interval=1` repeats SPS/PPS every second so a receiver can join at
  any time.
- To run without video at all, pass `--udp-port 0`.

---

## 5. Guidance parameters

| Parameter | Default | Meaning |
|---|---|---|
| `--desired-size` | 0.30 | Target bbox height / frame height to hold |
| `--yaw-gain` | 45 | Yaw-rate per unit normalized horizontal error |
| `--deadband` | 0.06 | Ignore errors below 6 % |
| `--max-yaw-rate` | 30 | deg/s hard limit |
| `--forward-gain` | 0.8 | Forward speed per unit size error |
| `--max-forward` | 0.3 | m/s hard limit (kept low for the first flights) |
| `--invert-yaw` | off | Flip yaw sign if camera/airframe requires it |

Altitude is not controlled here: the Pi sends `vz = 0` and ArduCopter GUIDED
holds altitude.

---

## 6. FC link

- Transport: USB CDC `/dev/ttyACM0`, MAVLink 2. `--mavlink` also accepts
  `udp:HOST:PORT` and `tcp:HOST:PORT` (used by `tools/mavlink_sim.py`).
- Pi → FC: `HEARTBEAT` (1 Hz) and `SET_POSITION_TARGET_LOCAL_NED` at ≤10 Hz,
  body frame (`MAV_FRAME_BODY_NED`), velocity + yaw-rate only,
  `type_mask = 1479` (velocity and yaw-rate used, position/accel/yaw/force
  ignored).
- FC → Pi: `HEARTBEAT` only (`custom_mode`, armed). It is read by a background
  thread and cached, so the vision loop never blocks on the serial port. The
  cache expires after 3 s without a heartbeat.
- Commands are dropped unless the vehicle is **armed** and in **GUIDED**
  (`custom_mode == 4`).
- Serial errors are caught, the link is closed and reopened every 2 s, so a USB
  replug does not require a service restart.
- The application never arms or changes mode. The pilot selects GUIDED on CH6.

### Target-loss and shutdown behaviour

| Event | What the companion sends |
|---|---|
| Brief tracker miss | Kalman prediction for up to `--kalman-occlusion` frames (default 5) |
| Target lost / guard lost / reset / pause / browse | immediate `vx=vy=vz=0`, `yaw_rate=0` |
| Ctrl-C, `SIGTERM` (systemd stop), end of stream | final zero-velocity setpoint, then the port is closed |

Going from a non-zero setpoint to zero **bypasses** the 10 Hz rate limit, so
the non-zero → zero transition is never dropped (further zero refreshes flow
at ≤ 10 Hz). `tools/mavlink_sim.py` prints `* hover` when it receives
that command, which makes the failsafe easy to demonstrate.

Full message/type-mask documentation and link-loss behaviour:
[`../SYSTEM_OVERVIEW.md#4-system-communication`](../SYSTEM_OVERVIEW.md#4-system-communication).

---

## 7. Verification

Offline (no camera, no FC):

```bash
python tools/selftest.py
# RESULT: PASS

python -m pytest -q            # 13 unit + 13 integration tests
ruff check . && ruff format --check .
```

The pytest suite covers guidance output (centered / off-center / out-of-range
boxes), the target-lost zero-velocity failsafe, the MAVLink type-mask and
armed/GUIDED/heartbeat gates, and the Kalman/identity-guard edge cases — all
without hardware. The `integration`-marked tests additionally start
`tools/mavlink_sim.py` on a localhost TCP port and verify the safety gates,
the immediate-stop rate-limit bypass, the final hover command on
SIGINT/SIGTERM, and the yaw/forward signs and clamps on the wire
(~26 s; skip with `pytest -m "not integration"`).

MAVLink without a flight controller (TCP simulator):

```bash
# terminal 1
python tools/mavlink_sim.py                 # heartbeat: armed + GUIDED
# terminal 2
python run.py --source /tmp/opencode/synthetic.mp4 --headless \
    --roi 268,188,52,52 --mavlink tcp:127.0.0.1:14550 --enable-control
```

The simulator prints every accepted setpoint at 10 Hz and marks zero-velocity
commands with `* hover`. Add `--disarmed` to the simulator to confirm that the
safety gate blocks transmission. It also validates every setpoint against the
SYSTEM_OVERVIEW §4.3 wire contract (`type_mask` 1479, `MAV_FRAME_BODY_NED`)
and prints a `WARNING` on violation. It listens on 127.0.0.1 by default; pass
`--bind 0.0.0.0` to accept a tracker running on another machine.

Synthetic video smoke test:

```bash
python tools/make_test_video.py /tmp/opencode/synthetic.mp4
python run.py --source /tmp/opencode/synthetic.mp4 --headless --max-seconds 10
```

Before flight (FC connected):

```bash
python tools/preflight.py
python tools/switch_check.py --scan 30
```

Syntax check:

```bash
python -m py_compile run.py tracker_app/*.py tools/*.py
```

---

## 8. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| Camera not found | Wrong device index / not connected | `v4l2-ctl --list-devices` |
| `permission denied` on camera | User not in `video` group | `sudo usermod -aG video $USER`, re-login |
| `permission denied` on `/dev/ttyACM0` | User not in `dialout` group | `sudo usermod -aG dialout $USER`, re-login |
| Low FPS | Camera using YUYV instead of MJPG | Keep `--fourcc MJPG`; use `--tracker kcf` |
| Headless mode never tracks | Nobody selected a target | Click a person on `http://<PI_IP>:8080/?token=...` |
| Clicks on the web page do nothing | Missing or wrong `?token=` | Open the page with the token given to `--web-token` |
| `Unable to configure stream` | Camera busy | `pgrep -af python`, stop the other process |
| `pymavlink is not installed` | Wrong interpreter | Use `.venv/bin/python` |
| `ModuleNotFoundError: No module named 'ultralytics'` | Running the system Python, not the venv | `.venv/bin/python run.py ...` or `source .venv/bin/activate` |
| `OpenCV build has no csrt tracker` | `opencv-python` (non-contrib) owns `cv2` | Uninstall it; install `opencv-contrib-python` (see Install) |
| Qt `Cannot find font directory` warnings | The OpenCV wheel ships no fonts | Cosmetic; install `fonts-dejavu` or set `QT_QPA_FONTDIR` |
| No commands despite target lock | Dry-run, disarmed, or not GUIDED | Add `--enable-control`; check mode/arming |
| `GStreamer/PyGObject unavailable` | `gi` missing from the venv | Recreate with `--system-site-packages`; install `python3-gi gir1.2-gstreamer-1.0` |
| `video: ... is not installed` | Missing GStreamer plugin | Install `gstreamer1.0-plugins-good`/`-ugly`/`-bad` |
| `video: no working H.264 encoder` | No hardware encoder and no `x264enc` | Install `gstreamer1.0-plugins-ugly`; verify `gst-inspect-1.0 x264enc` |
| No video on laptop | Wrong `--udp-host`, firewall, port mismatch | Use laptop LAN IP, open UDP 5600, match `--udp-port` |
| Low fps (~8) and lost targets in dim light | Webcam lowers its frame rate to expose longer (`exposure_dynamic_framerate`) | `v4l2-ctl -d /dev/video0 -c exposure_dynamic_framerate=0` (the service template does this on start) |
| Tracking fps collapses when the person is close | KCF cost grows with the box and spikes for awkward sizes (Pi 4: 181x234 box 212 ms) | `--track-max-side 128` (default) shrinks the tracker frame and rounds the box; 0 turns it off |
| Video lags or smears | CPU-bound encoder at high resolution/bitrate | Lower `--stream-bitrate` or capture resolution; prefer `v4l2h264enc` |

---

## 9. Known limitations

- One target at a time.
- No depth sensor: distance is inferred from bbox height; no camera intrinsics.
- Altitude is held by the FC, not commanded by the tracker.
- P controller only; no integral term or feed-forward.
- No ACK/telemetry and no link-quality monitoring: the Pi cannot prove a
  setpoint was accepted. The heartbeat cache only proves the FC is alive.
- `--detect-every` throttles YOLO in browse/tracking mode, but a target-loss
  re-acquire (`--auto-acquire` only) always submits a frame immediately.
- Video is best-effort UDP: frames are dropped when the encoder falls behind
  (two-slot queue) and there is no RTP retransmission; keyframes repeat every
  second so a receiver can recover.
- `--kalman-occlusion N` keeps the last predicted motion for N frames after the
  tracker starts missing; keep it small (≤5) so an occlusion never becomes
  sustained flight on a predicted box.

See [`../SYSTEM_OVERVIEW.md#8-known-limitations-and-tbds`](../SYSTEM_OVERVIEW.md#8-known-limitations-and-tbds).

---

## 10. Performance (measured in the project notes)

| Configuration | Laptop | Pi 4 |
|---|---|---|
| CSRT 640×480 | ~14 fps | ~10–15 fps |
| **KCF 640×480** | **~30 fps** | **~25 fps** |
| YOLO async | ~16 fps | model/format dependent |
| KCF + YOLO async | ~30 fps | ~25 fps |

Use `--tracker kcf` on the Pi 4; the identity guard compensates for KCF's lower
accuracy.

---

## 11. Related documentation

- System overview: [`../SYSTEM_OVERVIEW.md`](../SYSTEM_OVERVIEW.md)
- Pi deployment / systemd: [`PI_SETUP.md`](PI_SETUP.md)
- FC firmware and parameters: [`../fc-backup/README.md`](../fc-backup/README.md)
