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
  streamer.py               MJPEG HTTP server for the operator laptop
  recorder.py               Per-frame CSV + annotated MP4
tools/
  selftest.py               Offline tracker/guidance self-test
  preflight.py              READY/NOT READY check before arming
  switch_check.py           Verify CH6 -> flight-mode mapping
  diag_log.py               Download and analyse ArduPilot dataflash logs
  make_test_video.py        Synthetic moving-target clip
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

### Raspberry Pi

Follow [`PI_SETUP.md`](PI_SETUP.md). Summary:

```bash
sudo apt install -y python3-opencv python3-numpy python3-venv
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
    --source /dev/video0 \
    --detector yolo --identity-guard --tracker kcf \
    --headless --auto-acquire \
    --stream-port 8080 \
    --mavlink /dev/ttyACM0
```

`--auto-acquire` is required in headless mode: there is no mouse, so without it
the application waits forever in browse mode. It starts on the largest
detection and re-acquires automatically after a loss.

Add `--enable-control` to actually transmit MAVLink setpoints. Without it the
link runs in **dry-run** mode: commands are logged but never sent.

Watch the live stream at `http://<PI_IP>:8080`.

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

---

## 5. Guidance parameters

| Parameter | Default | Meaning |
|---|---|---|
| `--desired-size` | 0.30 | Target bbox height / frame height to hold |
| `--yaw-gain` | 45 | Yaw-rate per unit normalized horizontal error |
| `--deadband` | 0.06 | Ignore errors below 6 % |
| `--max-yaw-rate` | 30 | deg/s hard limit |
| `--forward-gain` | 0.8 | Forward speed per unit size error |
| `--max-forward` | 0.6 | m/s hard limit |
| `--invert-yaw` | off | Flip yaw sign if camera/airframe requires it |

Altitude is not controlled here: the Pi sends `vz = 0` and ArduCopter GUIDED
holds altitude.

---

## 6. FC link

- Transport: USB CDC `/dev/ttyACM0`, MAVLink 2.
- Pi → FC: `HEARTBEAT` (1 Hz) and `SET_POSITION_TARGET_LOCAL_NED` at ≤10 Hz,
  body frame (`MAV_FRAME_BODY_NED`), velocity + yaw-rate only.
- FC → Pi: `HEARTBEAT` only (`custom_mode`, armed).
- Commands are dropped unless the vehicle is **armed** and in **GUIDED**
  (`custom_mode == 4`).
- The application never arms or changes mode. The pilot selects GUIDED on CH6.

Full message/type-mask documentation and link-loss behaviour:
[`../SYSTEM_OVERVIEW.md#4-system-communication`](../SYSTEM_OVERVIEW.md#4-system-communication).

---

## 7. Verification

Offline (no camera, no FC):

```bash
python tools/selftest.py
# RESULT: PASS
```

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
| Headless mode never tracks | No `--auto-acquire` and no `--roi` | Add `--auto-acquire` |
| `Unable to configure stream` | Camera busy | `pgrep -af python`, stop the other process |
| `pymavlink is not installed` | Wrong interpreter | Use `.venv/bin/python` |
| `ModuleNotFoundError: No module named 'ultralytics'` | Running the system Python, not the venv | `.venv/bin/python run.py ...` or `source .venv/bin/activate` |
| `OpenCV build has no csrt tracker` | `opencv-python` (non-contrib) owns `cv2` | Uninstall it; install `opencv-contrib-python` (see Install) |
| Qt `Cannot find font directory` warnings | The OpenCV wheel ships no fonts | Cosmetic; install `fonts-dejavu` or set `QT_QPA_FONTDIR` |
| No commands despite target lock | Dry-run, disarmed, or not GUIDED | Add `--enable-control`; check mode/arming |

---

## 9. Known limitations

- One target at a time.
- No depth sensor: distance is inferred from bbox height; no camera intrinsics.
- Altitude is held by the FC, not commanded by the tracker.
- P controller only; no integral term or feed-forward.
- `vehicle_state()` in `mavlink_out.py` performs a blocking heartbeat wait in
  the send path (can stall the loop up to 2 s if the FC is silent).
- No ACK/telemetry, link-quality monitoring, or automatic reconnect.
- `--detect-every` is accepted but not implemented.
- The MJPEG server is single-threaded and encodes every frame regardless of
  clients.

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
