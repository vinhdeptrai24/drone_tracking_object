# Drone Object-Tracking Project

A quadcopter that detects, tracks and follows one person. Two independent
modules share exactly one interface — MAVLink 2 over USB:

| Module | Hardware | Responsibility |
|---|---|---|
| [`drone/fc-backup/`](drone/fc-backup/) | F405 V3 (STM32F405) | ArduCopter flight control, stabilization, motors/ESC, modes, failsafes — ships prebuilt firmware + parameters, no source |
| [`drone/object_tracking/`](drone/object_tracking/) | Raspberry Pi 4 (4 GB) | Camera capture, YOLOv8n detection, CSRT/KCF tracking, guidance, MAVLink setpoints, H.264 streaming |

Nothing else is shared: the flight controller owns stabilization and failsafes,
the companion computer only produces body-frame velocity / yaw-rate setpoints.

## Start here

- [`drone/SYSTEM_OVERVIEW.md`](drone/SYSTEM_OVERVIEW.md) — hardware, software
  boundaries, MAVLink contract, workflow, safety analysis and known TBDs.
- [`drone/README.md`](drone/README.md) — quick start for both modules.
- [`drone/fc-backup/README.md`](drone/fc-backup/README.md) — flash, parameter
  restore, motor mapping, rollback.
- [`drone/object_tracking/PI_SETUP.md`](drone/object_tracking/PI_SETUP.md) —
  Raspberry Pi installation and systemd deployment.

## Verify without hardware

```bash
# FC artifacts: APJ integrity, vector table, rollback image
python3 drone/fc-backup/tools/verify_artifacts.py        # RESULT: PASS

# Companion app: unit tests, integration tests, lint, formatter
cd drone/object_tracking
.venv/bin/python -m pytest -q                            # 26 passed (13 unit + 13 integration)
.venv/bin/ruff check . && .venv/bin/ruff format --check .
.venv/bin/python tools/selftest.py                       # RESULT: PASS

# The integration tests drive tools/mavlink_sim.py over localhost TCP
# (~26 s, no hardware): safety gates, immediate-stop bypass, shutdown
# failsafe, setpoint signs and clamps — verified on the wire.

# MAVLink end-to-end without a flight controller
.venv/bin/python tools/mavlink_sim.py                    # terminal 1
.venv/bin/python run.py --source clip.mp4 --headless \
    --roi 268,188,52,52 --mavlink tcp:127.0.0.1:14550 --enable-control
```

## Safety in one paragraph

The companion computer never arms the vehicle and never changes flight mode.
Setpoints are only transmitted when `--enable-control` is passed, the vehicle is
armed, in GUIDED, and heartbeating. When the target is lost, the operator
resets, or the process stops, the tracker immediately commands zero velocity;
the first stop after non-zero motion bypasses the send-rate limit. The flight
controller keeps `FS_GCS_ENABLE = 0`,
so link loss is **not** a dedicated failsafe: the pilot must be ready to flip
CH6 back to Stabilize/Loiter. Always bench-test with the props off.

## Repository layout

```
.
├── README.md                    # this file
└── drone/
    ├── README.md
    ├── SYSTEM_OVERVIEW.md
    ├── fc-backup/               # FC firmware, parameters, verifier
    └── object_tracking/         # Pi companion application
```
