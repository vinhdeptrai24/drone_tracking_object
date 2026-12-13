# Raspberry Pi Setup and Deployment

Target: Raspberry Pi 4 (4 GB), headless, streaming annotated video to a laptop
as H.264 over RTP/UDP (with a small HTTP control UI) and sending MAVLink
setpoints to the F405 V3 flight controller.

Repository paths in this guide assume the Pi receives the module at
`~/drone/object_tracking` and that the unit is installed from
`deploy/drone-tracker.service`.

---

## 0. Flash the SD card (headless, from the repo)

`tools/flash_sd.sh` provisions a clean card in one step: it downloads the
current Raspberry Pi OS Lite (arm64) image (sha256-verified) — or uses a
local one passed with `--image` — writes it, configures a headless first
boot (SSH user, ssh enabled, hostname `dronepi`), copies this repository to
`/home/pi/drone`, and drops a `FIRST_BOOT.md` runbook next to it. Re-run it
any time to start again from a clean card.

```bash
sudo tools/flash_sd.sh --card /dev/sdb                  # download + verify
sudo tools/flash_sd.sh --card /dev/sdb \
    --image ~/Downloads/raspios-trixie-arm64-lite.img.xz \
    --laptop-ip 192.168.1.23                           # local image, baked IP
```

Safety: the target must be a removable 4-64 GiB whole-disk device with no
mounted partitions; internal NVMe/eMMC are refused; the exact device path
must be typed at the prompt; the script refuses to run unprivileged. After
first boot: `ssh pi@dronepi.local` (password `raspberry` — change it), then
follow `~/drone/FIRST_BOOT.md`. With this path, §1 below is already done
(the module is on the card) and §2 can be pasted as-is.

### Windows

`tools\flash_sd.bat` is the Windows equivalent. Run it from an elevated
Command Prompt (`cd` to the module root first). It lists removable USB/SD
disks, downloads and sha256-verifies the same image (or takes `--image`),
writes it with PowerShell, then stages this repo as a tarball on the FAT32
boot partition. On first boot a generated `firstrun.sh` creates the user,
enables SSH, unpacks the payload into `/home/<user>/drone`, copies
`FIRST_BOOT.md` there and reboots — Windows cannot write the ext4 root
partition directly, so the unpack is deferred to the Pi.

```bat
tools\flash_sd.bat                                  :: list disks, then ask
tools\flash_sd.bat --disk 3 --laptop-ip 192.168.1.23 --yes
tools\flash_sd.bat --disk 3 --image %USERPROFILE%\Downloads\raspios-trixie-arm64-lite.img.xz
```

Safety is the same: system/boot disks and non-USB/SD buses are refused, the
card must be 4-64 GiB, and the disk number must be typed to confirm. Needs
Windows 10 1803+ (`curl.exe`, `tar.exe`, PowerShell) and an `.xz`
decompressor for the downloaded image — `xz.exe`, 7-Zip, or Python. With no
decompressor, pass a pre-decompressed `.img` via `--image`. Allow ~3 GB free
in `%TEMP%` for the decompressed image. `tools\flash_sd.ps1` is the helper
the batch calls — keep the two files together.

---

## 1. Copy the module to the Pi

From the repository root on the development machine:

```bash
rsync -av \
  --exclude '.venv' --exclude '__pycache__' --exclude 'runs' \
  drone/object_tracking/ \
  pi@<PI_IP>:~/drone/object_tracking/
```

`runs/` is excluded because it contains historical logs (about 100 MB); copy it
separately only if you need the archive on the Pi.

---

## 2. System packages

```bash
sudo apt update
sudo apt install -y python3-opencv python3-numpy python3-venv

# H.264 RTP/UDP video out (GStreamer + PyGObject)
sudo apt install -y python3-gi gir1.2-gstreamer-1.0 gstreamer1.0-tools \
    gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-ugly gstreamer1.0-plugins-bad gstreamer1.0-libav

# Only for a CSI camera module (ribbon cable):
sudo apt install -y python3-picamera2
```

`v4l2h264enc` (hardware H.264) lives in `gstreamer1.0-plugins-good`; `x264enc`
in `gstreamer1.0-plugins-ugly`; `rtph264pay`/`udpsink` in
`gstreamer1.0-plugins-good`; `h264parse`/`avdec_h264` come from `-bad`/`-libav`.
The venv is created with `--system-site-packages`, so the Debian `python3-gi`
is visible to it.

The Debian `python3-opencv` package includes the CSRT/KCF contrib trackers, so
you do not need `opencv-contrib-python` inside the venv.

---

## 3. Python environment

```bash
cd ~/drone/object_tracking
python3 -m venv --system-site-packages .venv
.venv/bin/pip install pymavlink scipy ultralytics

# ultralytics pulls non-contrib opencv-python, which shadows Debian's contrib
# OpenCV and removes the CSRT/KCF trackers. Replace it with a contrib build:
.venv/bin/pip uninstall -y opencv-python opencv-python-headless
.venv/bin/pip install opencv-contrib-python-headless
```

Verify:

```bash
.venv/bin/python -c "import cv2; print(cv2.__version__, hasattr(cv2,'TrackerCSRT_create'))"
# -> e.g. 4.13.0 True
.venv/bin/python -c "from scipy.optimize import linear_sum_assignment; print('scipy OK')"
.venv/bin/python -c "import pymavlink; print('pymavlink OK')"
.venv/bin/python -c "from ultralytics import YOLO; print('ultralytics OK')"

# GStreamer video path
.venv/bin/python -c "import gi; gi.require_version('Gst','1.0'); from gi.repository import Gst; Gst.init(None); print('GStreamer OK')"
for e in v4l2h264enc x264enc rtph264pay udpsink h264parse; do
    gst-inspect-1.0 "$e" >/dev/null 2>&1 && echo "$e OK" || echo "$e MISSING"
done
```

At least one of `v4l2h264enc` / `x264enc` must be present. The app probes
hardware first and falls back to software automatically.

`TrackerCSRT_create` must print `True`. If it prints `False`, a non-contrib
OpenCV package is still winning; run:

```bash
.venv/bin/pip uninstall -y opencv-python opencv-python-headless
.venv/bin/pip install --force-reinstall opencv-contrib-python-headless
```

YOLOv8n downloads `yolov8n.pt` on first use. For better Pi performance, export
to NCNN/ONNX and pass `--model <file>`:

```bash
.venv/bin/yolo export model=yolov8n.pt format=ncnn imgsz=416
```

---

## 4. Camera and serial permissions

```bash
# USB webcam
v4l2-ctl --list-devices

# CSI camera
libcamera-hello --timeout 2000
```

Add the service user to the required groups:

```bash
sudo usermod -aG video,dialout $USER
```

Log out and back in (or reboot) for the groups to apply.

The FC appears as `/dev/ttyACM0`. For a stable path across reboots, use the
by-id symlink:

```bash
ls /dev/serial/by-id/
# pass e.g. --mavlink /dev/serial/by-id/usb-ArduPilot_...-if00
```

---

## 5. Verify before enabling the service

```bash
.venv/bin/python -m pytest -q            # 13 unit + 13 integration tests, no hardware needed
.venv/bin/ruff check . && .venv/bin/ruff format --check .
.venv/bin/python tools/selftest.py
```

Expected:

```
tracker      : PASS
accuracy     : mean centroid error ... (PASS)
yaw signs    : right=+30.0 deg/s  left=-30.0 deg/s  (PASS)
approach     : small target -> forward=+0.17 m/s (PASS)
RESULT: PASS
```

Short headless smoke test with recording and video:

```bash
.venv/bin/python run.py --source /dev/video0 --headless \
    --max-seconds 20 --record runs/ \
    --stream-port 8080 --udp-host <LAPTOP_IP> --udp-port 5600
```

**No camera connected?** A synthetic-clip smoke test works with the system
`python3` right after §2 (no venv, no YOLO, no MAVLink):

```bash
python3 tools/make_test_video.py /tmp/ball.mp4
python3 run.py --source /tmp/ball.mp4 --headless --tracker kcf \
    --roi 294,214,52,52 --detector none \
    --stream-port 8080 --udp-host <LAPTOP_IP> --udp-port 5600
```

Bench-verified on the Pi 4 / Trixie card (2026-12-08): KCF tracked the clip
at a 35 fps loop rate with 100 % tracked frames and a clean end-of-stream
exit, streaming H.264/RTP to the laptop with the HTTP control UI up.

With the FC connected (dry-run by default):

```bash
.venv/bin/python run.py --source /dev/video0 --headless \
    --max-seconds 20 --mavlink /dev/ttyACM0 \
    --stream-port 8080 --udp-host <LAPTOP_IP> --udp-port 5600
```

Startup should print the chosen encoder and destination, e.g.
`video: encoder=v4l2h264enc  640x480@30 -> udp://192.168.1.50:5600`. If it
prints `no working H.264 encoder`, install the GStreamer packages from §2.

---

## 6. Install the systemd service

The unit is versioned at `deploy/drone-tracker.service`. If your paths or user
differ, edit it first.

```bash
sudo install -m 644 deploy/drone-tracker.service /etc/systemd/system/drone-tracker.service
sudo systemctl daemon-reload
sudo systemctl enable drone-tracker
sudo systemctl start drone-tracker
```

Useful commands:

```bash
sudo systemctl status drone-tracker
sudo systemctl stop drone-tracker
sudo systemctl restart drone-tracker
journalctl -u drone-tracker -f
```

The unit runs:

```bash
run.py --source 0 --headless --detector yolo --model yolov8n.pt --conf 0.35 \
    --imgsz 160 --tracker kcf --track-scale 0.5 --detect-every 5 \
    --identity-guard --stream-port 8080 --udp-port 0
```

This is the bench configuration deployed on the Pi: no MAVLink yet. The
operator selects the target by clicking on `http://<PI_IP>:8080`. To fly, add
`--mavlink /dev/ttyACM0 --enable-control` and a token (`--web-token` or
`Environment=TRACKER_WEB_TOKEN=...` in the unit), then open
`http://<PI_IP>:8080/?token=<SECRET>`; `run.py` refuses `--enable-control`
with the web page enabled but no token.

Do not add `--auto-acquire`: it locks onto the largest person without asking.

A live camera that stops delivering frames makes `run.py` exit with code 1, so
`Restart=on-failure` restarts the service after `RestartSec=5`.

`--enable-control` only allows transmission; the FC still drops every command
unless it is armed and in GUIDED.

The unit runs with `Type=simple` and no `KillSignal` override, so
`systemctl stop` / `restart` delivers `SIGTERM`. The application catches it,
sends a final zero-velocity setpoint, closes the MAVLink port, releases the
camera and stops the GStreamer pipeline. If the process is killed with
`SIGKILL` (or the Pi loses power) that final command is not sent and the FC's
`GUID_TIMEOUT` policy applies instead.

---

## 7. Watch the stream

Video and control are now separate paths:

- **Video** — H.264 over RTP/UDP from the Pi to `<LAPTOP_IP>:5600`.
- **Control UI** — HTTP on `http://<PI_IP>:8080` for click-to-track, Reset and
  status. It no longer carries video.

On the laptop, receive the stream with GStreamer:

```bash
gst-launch-1.0 udpsrc port=5600 \
  caps="application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96" \
  ! rtpjitterbuffer latency=100 drop-on-latency=true \
  ! rtph264depay ! h264parse ! avdec_h264 \
  ! videoconvert ! autovideosink sync=false
```

`avdec_h264` comes from `gstreamer1.0-libav`; replace it with `decodebin` if
your laptop lacks that plugin.

Or with ffplay and the included `tools/stream.sdp`:

```bash
ffplay -fflags nobuffer -flags low_delay -framedrop \
  -protocol_whitelist file,udp,rtp tools/stream.sdp
```

Then open `http://<PI_IP>:8080`. The targeting pad matches the camera aspect
ratio, so clicking where the person is sends the correct normalised
coordinates; the page also shows encoder, resolution and FPS from `/status`.

Tuning:

- `--stream-encoder auto` (default) tries `v4l2h264enc`, then `x264enc`.
- `--stream-encoder x264` forces software encoding; `v4l2` prefers hardware.
- `--stream-bitrate 1500` is a good LAN default; drop to `800` on a weak link.
- `--udp-port 0` disables video but keeps the HTTP control UI.
- UDP 5600 must be allowed through the laptop firewall.

---

## 8. Flight procedure

```
Pi powers on
    -> drone-tracker starts (~10 s)
    -> start the RTP receiver and open the HTTP control UI
    -> power the RC transmitter, arm, take off manually in Stabilize
    -> flip CH6 to GUIDED
    -> the tracker acquires the target and follows it
    -> flip CH6 to Stabilize/Loiter to retake control at any time
```

Safety:

- MAVLink commands only take effect when the vehicle is armed and in GUIDED.
- The Pi cannot arm or change mode.
- Tracking is not a failsafe. The pilot must be ready to switch CH6 back.
- First GUIDED test: low altitude (~2 m), props clear, observer ready.
- `FS_GCS_ENABLE=0` in the current FC configuration; loss of the Pi link is
  **not** handled by a dedicated GCS failsafe. Verify the FC's GUIDED timeout
  behaviour before relying on it (see `../SYSTEM_OVERVIEW.md` §4.6).

---

## 9. Performance on the Pi

| Configuration | Pi 4 | Pi 5 |
|---|---|---|
| CSRT 640×480 | ~10–15 fps | ~25–30 fps |
| **KCF 640×480** | **~25 fps** | ~30 fps |
| CSRT `--track-scale 0.5` | ~20–25 fps | ~30 fps |

Use `--tracker kcf` on the Pi 4.

Measured on the 2026-12-08 bench card (Pi 4, Trixie Lite, x264enc software
encode after the hardware-encoder fallback): the synthetic-clip loop ran at
**35 fps** (KCF, 640×480), comfortably above the estimates above.

---

## 10. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| Camera not found | Not connected / wrong device | `v4l2-ctl --list-devices` |
| `permission denied` on camera | Missing `video` group | `sudo usermod -aG video $USER`, re-login |
| `permission denied` on `/dev/ttyACM0` | Missing `dialout` group | `sudo usermod -aG dialout $USER`, re-login |
| Low FPS | YUYV instead of MJPG | Keep `--fourcc MJPG`; use KCF |
| Headless never tracks | Nobody selected a target | Click a person on `http://<PI_IP>:8080/?token=...` |
| `Unable to configure stream` | Camera busy | `pgrep -af python`, stop the other process |
| Service restarts in a loop | Missing venv or wrong `WorkingDirectory` | `journalctl -u drone-tracker -n 50` |
| No commands sent | Dry-run, disarmed, or not GUIDED | Check `--enable-control`, arm state, CH6 |
| `GStreamer/PyGObject unavailable` | `gi` not visible in the venv | Recreate venv with `--system-site-packages`; `sudo apt install python3-gi gir1.2-gstreamer-1.0` |
| `video: ... is not installed` | Missing GStreamer plugin | Install `gstreamer1.0-plugins-good` / `-ugly` / `-bad` (§2) |
| `video: no working H.264 encoder` | No hardware encoder and no `x264enc` | Install `gstreamer1.0-plugins-ugly`; check `gst-inspect-1.0 x264enc` |
| `v4l2h264enc failed at runtime — falling back to x264enc` | Pi 4 bcm2835 codec fails on Trixie (bench-verified 2026-12) | Safe: software fallback sustains 35 fps at 640×480; for hardware encode investigate `/dev/video11` + firmware |
| `pip install` on the Pi: PyPI retries / `Errno 28 No space left` | Flaky international route; RAM-backed `/tmp` too small for torch-sized wheels (bench-verified 2026-12) | Use `--no-cache-dir --timeout 60 --retries 8`; install the lean set (`pymavlink pytest ruff`) first and add `ultralytics` separately (~1 GB) |
| Receiver shows nothing | Wrong `--udp-host`, firewall, or port mismatch | Use laptop LAN IP, open UDP 5600, match `--udp-port` |
| Video very laggy | CPU encoding at high resolution/bitrate | Lower `--stream-bitrate`, use `--tracker kcf`, 640×480 |

---

## 11. Diagnostics

Download and analyse the newest ArduPilot dataflash log:

```bash
.venv/bin/python tools/diag_log.py --download --csv
```

Pre-flight readiness:

```bash
.venv/bin/python tools/preflight.py
```

Mode-switch verification:

```bash
.venv/bin/python tools/switch_check.py --scan 30
```

---

## 12. Related documentation

- System overview: [`../SYSTEM_OVERVIEW.md`](../SYSTEM_OVERVIEW.md)
- Module overview: [`README.md`](README.md)
- FC firmware/params: [`../fc-backup/README.md`](../fc-backup/README.md)
