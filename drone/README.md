# Drone Object-Tracking Project

A quadcopter that detects, tracks, and follows a person using a camera on a
Raspberry Pi companion computer, with an STM32F405 flight controller running
ArduCopter.

The repository is split into two independent modules with one interface
between them (MAVLink over USB):

| Module | Hardware | Responsibility |
|---|---|---|
| [`fc-backup/`](fc-backup/) | F405 V3 (STM32F405) | Flight control, stabilization, motors/ESC, modes, failsafes |
| [`object_tracking/`](object_tracking/) | Raspberry Pi 4 | Camera, detection, tracking, guidance, MAVLink output |

Start with [`SYSTEM_OVERVIEW.md`](SYSTEM_OVERVIEW.md) for the hardware
architecture, software boundaries, communication contract, and the complete
object-following workflow.

---

## Quick start

### Flight controller

```bash
cd fc-backup
python3 tools/verify_artifacts.py       # RESULT: PASS
```

Flash `firmware/arducopter-4.7.3-omnibusf4pro.apj`, then load
`params/params-final-4.7.3.param`. Full procedure: [`fc-backup/README.md`](fc-backup/README.md).

### Raspberry Pi

Provision a fresh SD card straight from this repo (downloads and
sha256-verifies the OS image, enables headless SSH, copies the project):
`sudo object_tracking/tools/flash_sd.sh --card /dev/sdb`, then boot and
`ssh pi@dronepi.local`, and follow `~/drone/FIRST_BOOT.md`.

Follow [`object_tracking/PI_SETUP.md`](object_tracking/PI_SETUP.md): install
OpenCV and GStreamer from Debian, create the venv with
`--system-site-packages`, then install `pymavlink scipy ultralytics`.
`ultralytics` pulls **non-contrib** `opencv-python`, which removes CSRT/KCF, so
replace it with a contrib build:

```bash
cd object_tracking
sudo apt install -y python3-gi gir1.2-gstreamer-1.0 gstreamer1.0-tools \
    gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-ugly gstreamer1.0-plugins-bad gstreamer1.0-libav
python3 -m venv --system-site-packages .venv
.venv/bin/pip install pymavlink scipy ultralytics
.venv/bin/pip uninstall -y opencv-python opencv-python-headless
.venv/bin/pip install opencv-contrib-python-headless

# Offline check (no camera, no FC)
.venv/bin/python tools/selftest.py      # RESULT: PASS

# Headless tracking, dry-run MAVLink, H.264 video to the laptop;
# pick the target by clicking on http://<PI_IP>:8080/?token=<SECRET>
.venv/bin/python run.py --source 0 --detector yolo \
    --identity-guard --tracker kcf --headless \
    --stream-port 8080 --web-token <SECRET> \
    --udp-host <LAPTOP_IP> --udp-port 5600 \
    --mavlink /dev/ttyACM0
```

The operator laptop receives H.264 over RTP/UDP on port 5600 and opens
`http://<PI_IP>:8080` for click-to-track / Reset; receiver commands are in
[`object_tracking/README.md`](object_tracking/README.md#live-video-h264-rtpudp).

Add `--enable-control` to transmit setpoints (armed + GUIDED only). The tracker
sends an immediate zero-velocity hover command whenever the target is lost, the
operator resets, or the process stops.

Offline verification (no camera, no FC):

```bash
.venv/bin/python -m pytest -q          # 13 unit + 13 integration tests
.venv/bin/ruff check . && .venv/bin/ruff format --check .
```

The integration tests start `tools/mavlink_sim.py` on a localhost TCP port
(~26 s, no hardware) and verify the safety gates, immediate-stop bypass,
shutdown failsafe, and setpoint signs/clamps on the wire. Skip them with
`pytest -m "not integration"`.

Full procedure: [`object_tracking/README.md`](object_tracking/README.md) and
[`object_tracking/PI_SETUP.md`](object_tracking/PI_SETUP.md).

---

## Safety

- The companion computer never arms the vehicle and never changes flight mode.
- The pilot selects GUIDED on CH6 and can retake control at any time.
- `--enable-control` is off by default; commands are dry-run until explicitly enabled.
- The FC drops all setpoints unless armed and in GUIDED.
- Target lost, operator reset, pause, browse mode, and process shutdown all send
  `vx = vy = vz = 0`, `yaw_rate = 0`; the *first* stop after non-zero motion
  bypasses the 10 Hz rate limit, so the non-zero → zero transition is never
  dropped (further zero refreshes flow at ≤ 10 Hz).
- On the FC side `FS_GCS_ENABLE = 0`, so the companion link is not a failsafe.
  Tracking is not a failsafe. Read the safety sections of the system overview
  before flying.

---

## Repository layout

```
drone/
├── README.md                 # this file
├── SYSTEM_OVERVIEW.md        # system-level architecture and interface
├── fc-backup/
│   ├── README.md
│   ├── firmware/             # APJ images + flash dump
│   ├── params/               # parameter snapshots (final is authoritative)
│   └── tools/verify_artifacts.py
└── object_tracking/
    ├── README.md
    ├── PI_SETUP.md
    ├── requirements.txt
    ├── pyproject.toml        # ruff + pytest configuration
    ├── run.py
    ├── tracker_app/          # vision, guidance, MAVLink, recording
    ├── tests/                # pytest suite (no hardware required)
    ├── tools/                # selftest, preflight, mavlink sim, diagnostics
    ├── deploy/               # systemd unit
    └── runs/                 # historical logs and recordings
```
