# Drone Object-Tracking System — System Overview

This document is the single source of truth for how the two subsystems fit
together: the **flight controller (FC)** and the **Raspberry Pi companion
computer**. It describes the hardware, the software boundaries, the MAVLink
interface, and the closed-loop object-following workflow.

Everything below was derived from the artifacts and source in this repository.
Anything that could not be verified from the repository or a real flight is
marked **TBD** rather than guessed.

---

## 1. Repository map

| Path | Role |
|---|---|
| `drone/fc-backup/` | FC deployment bundle: prebuilt ArduCopter images, parameter sets, recovery artifacts, and a host-side artifact verifier. **There is no FC source code in this repository.** |
| `drone/object_tracking/` | Raspberry Pi / laptop companion application: camera, detection, tracking, guidance, MAVLink output, streaming, recording, operator tools. |
| `drone/SYSTEM_OVERVIEW.md` | This document. |
| `drone/README.md` | Short orientation and quick start. |

The two modules are independent: the only contract between them is the MAVLink
wire protocol described in §4. There is deliberately no shared code package.

---

## 2. Hardware architecture

### 2.1 Components

| Subsystem | Component | Notes |
|---|---|---|
| Airframe | F450 quadcopter kit + PDB | 4 arms, integrated power distribution |
| Motors | XXD A2212 1400 KV ×4 | CW/CCW pairs |
| Propellers | 1045 (10×4.5") | 2 CW + 2 CCW |
| ESC | BLS 4-in-1 60 A (2–6S) | Integrated in the F405 V3 stack; DShot150 |
| Flight controller | **F405 V3** (label), ArduPilot target `omnibusf4pro`, board_id 131 | STM32F405, 960 KiB flash |
| FC firmware | **ArduCopter 4.7.3** (git `d9c5097c`) | See `fc-backup/README.md` |
| IMU / barometer | On-board (exact models not documented) | **TBD** |
| Compass | QMC5883P (on-board) | Calibrated |
| GPS | M8N 8M | SERIAL1 (UART1), 57 600 baud, protocol 5 |
| RC receiver | FlySky FS-A8S | iBUS on pad `S` → SERIAL3 (USART6 RX), protocol 23 |
| RC transmitter | FlySky i6 | 6 channels; CH6 = flight-mode switch |
| Companion computer | **Raspberry Pi 4 Model B, 4 GB** | Raspberry Pi OS (version TBD) |
| Camera | Logitech C270 (720p, 55° FOV) | USB UVC; CSI camera also supported by code |
| Flight battery | LiPo 3S 2200 mAh 45C, XT60 | 9.9–12.6 V operating range |
| Pi power (flight) | 5 V 3 A BEC on the F405 V3 stack | Bench setup uses a 5 V 3 A Type-C supply |
| Operator display | Laptop browser | MJPEG over the Pi's network (`:8080`) |

### 2.2 Interfaces

| From | To | Physical | Protocol / configuration |
|---|---|---|---|
| FS-A8S receiver | FC | pad `S` → USART6 RX | iBUS, SERIAL3, 115 200 baud, protocol 23 |
| M8N GPS | FC | UART1 | GPS, SERIAL1, 57 600 baud, protocol 5 |
| FC | 4-in-1 ESC | S1–S4 | DShot150 (`MOT_PWM_TYPE=5`) |
| FC | Raspberry Pi | USB (FC USB port) | CDC ACM `/dev/ttyACM0`, MAVLink 2 |
| Raspberry Pi | Camera | USB | UVC, MJPG 640×480 @ 30 fps requested |
| Raspberry Pi | Laptop | Wi-Fi/Ethernet | HTTP MJPEG stream on port 8080 |

> **Constraint discovered from the hardware:** the pad `S` is wired to USART6
> RX, so SERIAL3 is reserved for the RC receiver. The companion computer
> **must** use the USB port; there is no spare UART wired for it.

### 2.3 Power

- Flight battery → PDB → 4-in-1 ESC → motors.
- The stack's 5 V 3 A BEC powers the Raspberry Pi in flight.
- The Pi's USB port powers the FC's USB interface for MAVLink; the FC itself is
  powered by the flight battery.
- Battery monitoring: `BATT_MONITOR=4`, divider `BATT_VOLT_MULT=11.0`,
  current `BATT_AMP_PERVLT=18.2`, low threshold 10.5 V, critical 10.0 V.

### 2.4 Hardware diagram

```mermaid
flowchart LR
    subgraph AIR["F450 airframe"]
        BAT["LiPo 3S 2200 mAh"]
        PDB["PDB"]
        ESC["BLS 4-in-1 60 A ESC"]
        MOT["XXD A2212 1400KV x4"]
        BEC["5 V 3 A BEC"]
        BAT --> PDB
        PDB --> ESC
        ESC --> MOT
        PDB --> BEC
    end

    subgraph FCS["Flight controller - F405 V3 / STM32F405"]
        AP["ArduCopter 4.7.3"]
    end

    RC["FlySky i6 + FS-A8S"] -- "iBUS / SERIAL3" --> AP
    GPS["M8N GPS"] -- "UART / SERIAL1" --> AP
    AP -- "DShot150 S1-S4" --> ESC
    BEC -- "5 V" --> PI

    PI["Raspberry Pi 4B 4GB"] -- "USB CDC / MAVLink 2" --> AP
    CAM["Logitech C270"] -- "USB video" --> PI
    LAPTOP["Operator laptop"] -. "HTTP MJPEG :8080" .-> PI
```

---

## 3. Software architecture

### 3.1 Flight controller (low-level, hard real time)

The FC runs **ArduCopter 4.7.3**, an upstream ArduPilot build. Its
responsibilities are:

- sensor acquisition and calibration (IMU, compass, barometer, GPS, battery);
- attitude and position estimation (EKF3);
- attitude/rate stabilization and motor mixing;
- DShot150 ESC output;
- flight modes: Stabilize, Loiter, GUIDED;
- RC input, arming checks, and failsafe handling;
- MAVLink GCS interface and dataflash logging.

This repository does **not** contain the FC source or a build system for it.
The maintained FC artifacts are the flashed image and the parameter set. See
`validated artifacts` in `fc-backup/README.md`.

### 3.2 Companion computer (high-level, soft real time)

| Component | File | Responsibility |
|---|---|---|
| Orchestration | `run.py` | Main loop, mode/state machine, HUD, keyboard/mouse, argument parsing |
| Camera | `tracker_app/camera.py` | UVC / file / RTSP / picamera2 → BGR frames |
| Detection | `tracker_app/objecttracker.py` | YOLOv8n person detection, asynchronous background thread |
| Tracking | `tracker_app/objecttracker.py` | CSRT / KCF / MIL short-term tracker |
| Smoothing | `tracker_app/kalman_tracker.py` | Constant-velocity Kalman filter, occlusion prediction |
| Identity guard | `tracker_app/identity_guard.py` | Hungarian assignment + HSV histogram re-identification |
| Guidance | `tracker_app/guidance.py` | Pixel error → yaw-rate / forward velocity (P controller) |
| FC link | `tracker_app/mavlink_out.py` | MAVLink 2 output, dry-run default, GUIDED/armed gate |
| Streaming | `tracker_app/streamer.py` | MJPEG HTTP server for the operator laptop |
| Recording | `tracker_app/recorder.py` | Per-frame CSV + annotated MP4 |
| Operator tools | `tools/*.py` | Self-test, preflight, mode-switch check, dataflash diagnostics |

### 3.3 Responsibility boundary

| Concern | Owner | Notes |
|---|---|---|
| Where the target is in the image | Pi | Pixels only |
| Whether the target is still the same person | Pi | Identity guard |
| Desired yaw rate / forward speed | Pi | P controller, rate-limited |
| Altitude hold | FC | Pi sends `vz = 0`; GUIDED holds altitude |
| Attitude/rate stabilization | FC | Pi never sends attitude or motor commands |
| Motor output / ESC protocol | FC | DShot150 |
| Arming, mode selection, RC override | FC + pilot | Pi cannot arm or change mode |
| Failsafe policy | FC + pilot | See §4.6 |

### 3.4 Software component diagram

```mermaid
flowchart TB
    subgraph PI["Raspberry Pi - drone/object_tracking"]
        CAM["camera.py"]
        RUN["run.py orchestration"]
        YOLO["objecttracker.py<br/>YOLOv8n (async)"]
        TRK["objecttracker.py<br/>CSRT / KCF / MIL"]
        GUARD["identity_guard.py"]
        KF["kalman_tracker.py"]
        GUID["guidance.py<br/>P controller"]
        MAV["mavlink_out.py"]
        STR["streamer.py"]
        REC["recorder.py"]
        CAM --> RUN
        YOLO --> RUN
        TRK --> RUN
        GUARD --> RUN
        KF --> RUN
        RUN --> GUID
        GUID --> MAV
        RUN --> STR
        RUN --> REC
    end

    subgraph FCS["Flight controller - ArduCopter 4.7.3"]
        EKF["EKF3 / sensors"]
        ATT["attitude + rate controllers"]
        MIX["motor mixer"]
        DSH["DShot150"]
        EKF --> ATT --> MIX --> DSH
    end

    MAV -- "MAVLink 2 / USB" --> ATT
    RC["Pilot RC (CH6)"] --> FCS
```

---

## 4. System communication

### 4.1 Transport

| Property | Value |
|---|---|
| Physical link | USB CDC ACM |
| Device (Pi side) | `/dev/ttyACM0` (a stable `/dev/serial/by-id/...` path is recommended) |
| Protocol | MAVLink 2 (`SERIAL0_PROTOCOL=2`, `SERIAL0_BAUD=115`) |
| Pi MAVLink identity | `source_system=250`, `source_component=190` |
| FC MAVLink identity | `MAV_SYSID=1` (component 1) |
| FC telemetry requested by `run.py` | none; only heartbeats are consumed |

The USB CDC link ignores the configured baud rate on the FC side, but the
parameter is retained for completeness.

### 4.2 Messages used at runtime

| Direction | Message | MAVLink ID | Rate | Purpose |
|---|---|---|---|---|
| Pi → FC | `HEARTBEAT` | 0 | 1 Hz (and before each send burst) | Announce GCS presence |
| Pi → FC | `SET_POSITION_TARGET_LOCAL_NED` | 84 | ≤ 10 Hz (`send_hz=10.0`) | Body-frame velocity + yaw-rate setpoint |
| FC → Pi | `HEARTBEAT` | 0 | ~1 Hz | `custom_mode` and armed bit for the safety gate |

The pins/tools under `object_tracking/tools/` additionally use
`COMMAND_LONG` (76), `PARAM_REQUEST_READ` (20), `REQUEST_DATA_STREAM` (66),
`LOG_REQUEST_LIST` (117), and `LOG_REQUEST_DATA` (119). These are operator
diagnostics, not part of the tracking control loop.

### 4.3 Command encoding

`mavlink_out.py` sends:

- frame: `MAV_FRAME_BODY_NED` (8) — body-relative, +x forward, +y right, +z down;
- `type_mask = 1599` (`0b11000111111`):
  - bits 0–2 position: **ignored** (7),
  - bits 3–5 velocity: **used** (0),
  - bits 6–8 acceleration: **ignored** (56),
  - bit 9 force: **ignored** (512),
  - bit 10 yaw: **ignored** (1024),
  - bit 11 yaw-rate: **used** (0);
- `vx = forward` (m/s, body +x), `vy = 0`, `vz = vertical` (always 0 today);
- `yaw_rate` converted from deg/s to rad/s;
- `time_boot_ms = 0`.

> **TBD:** ArduCopter 4.7 acceptance of `MAV_FRAME_BODY_NED` for velocity
> setpoints must be confirmed in SITL or a props-off bench test before the
> first outdoor flight. The code is the authority for what is currently sent.

### 4.4 Safety gating

A command is transmitted only when **all** of the following are true:

1. `--enable-control` was passed (otherwise `dry_run=True` and nothing is sent);
2. a heartbeat has been received and the vehicle reports **armed**;
3. the vehicle reports `custom_mode == 4` (**GUIDED**);
4. the 10 Hz rate limit has elapsed.

The Pi never arms the vehicle and never changes the flight mode. The pilot
selects GUIDED with CH6 and retains instant override by switching back to
Stabilize or Loiter.

### 4.5 Error handling

- `MavlinkLink.connect()` tries `wait_heartbeat(timeout=3)` but continues if
  the FC is silent; early commands are then dropped by the armed/mode gate.
- Commands are fire-and-forget: there is no ACK, sequence number, or timestamp
  correlation, so the Pi cannot prove that a setpoint was accepted.
- `MavlinkLink.history` keeps every attempt (including drop reason) in RAM; it
  is unbounded for the life of the process.
- **Known issue (not changed in this restructure):** `vehicle_state()` calls
  `wait_heartbeat(timeout=2)` inside `send()`, which can stall the vision loop
  for up to 2 s when the FC is silent. A non-blocking heartbeat cache is
  recommended (§8).
- There is **no automatic reconnect**. If the USB link drops, the tracker keeps
  running but commands are dropped; restarting the service reconnects.

### 4.6 Communication-loss behaviour

| Failure | Observed/configured behaviour | Status |
|---|---|---|
| Pi → FC link lost while GUIDED | FC stops receiving setpoints. `GUID_TIMEOUT=3` s applies. | Exact post-timeout behaviour **TBD** — verify in SITL/flight |
| FC → Pi link lost | No new heartbeats; `vehicle_state()` returns `(-1, False)` or blocks; commands are dropped. | Known |
| FC GCS failsafe | `FS_GCS_ENABLE=0` — **disabled** | Known, must be a conscious decision |
| RC link lost | `FS_THR_ENABLE=3`, threshold 975 µs | ArduPilot-defined |
| Battery low / critical | 10.5 V / 10.0 V, action 1 (RTL) | Configured |
| EKF / crash checks | `FS_EKF_ACTION=1`, `FS_CRASH_CHECK=1` | Configured |

> Pilot procedure: the RC pilot must be ready to flip CH6 back to Stabilize or
> Loiter. Tracking is **not** a failsafe and must never be relied on as one.

### 4.7 Communication sequence

```mermaid
sequenceDiagram
    participant CAM as Camera
    participant APP as Pi tracker
    participant MAV as mavlink_out
    participant FC as ArduCopter

    CAM->>APP: BGR frame (~30 fps)
    APP->>APP: detect / track / guard / Kalman / guidance
    APP->>MAV: yaw_rate, forward
    MAV->>FC: HEARTBEAT (1 Hz)
    MAV->>FC: SET_POSITION_TARGET_LOCAL_NED (<=10 Hz)
    FC-->>MAV: HEARTBEAT (custom_mode, armed)
    Note over MAV,FC: dropped unless --enable-control, armed, GUIDED
    FC->>FC: velocity controller -> attitude -> mixer -> DShot
```

---

## 5. Object-following workflow

1. **Capture** — `VideoSource.read()` returns a 640×480 BGR frame (MJPG,
   requested 30 fps).
2. **Detect** — in browse mode, YOLOv8n finds person boxes in a background
   thread; the main loop consumes the latest completed result without blocking.
3. **Select / acquire** — operator click (GUI), `--roi`, or `--auto-acquire`
   (largest detection; required for headless).
4. **Track** — CSRT (default) or KCF/MIL updates the box every frame.
5. **Verify identity** — every 5 frames the identity guard compares the track
   with YOLO detections using IoU + HSV appearance and the Hungarian
   assignment. Outcomes: `CONFIRMED`, `CORRECTED`, `UNCERTAIN`, `LOST`.
6. **Smooth / predict** — the Kalman filter smooths the centroid and predicts
   through brief occlusion (up to 5 frames by default).
7. **Guidance** — normalized pixel error → yaw rate (P, ±30 °/s limit,
   6 % dead-band); apparent bbox height → forward speed (P, ±0.6 m/s) to hold
   the target at 30 % of frame height. Altitude is not controlled by the Pi.
8. **Transmit** — `SET_POSITION_TARGET_LOCAL_NED` at ≤10 Hz, body frame,
   velocity + yaw-rate only, gated by armed + GUIDED.
9. **Fly** — ArduCopter's GUIDED velocity controller produces attitude/rate
   setpoints; the mixer drives the four ESCs over DShot150.
10. **Repeat** — the loop runs continuously until the operator stops it,
    the target is lost, or the flight mode changes.

### 5.1 State machine

```
BROWSE --(click / --roi / auto-acquire)--> TRACKING
TRACKING --(tracker misses >= lost_after)--> LOST
TRACKING --(identity guard LOST)-----------> BROWSE
LOST --(detector finds a target)-----------> TRACKING
LOST --(no detection)----------------------> BROWSE
TRACKING/BROWSE --(r key)------------------> BROWSE / idle
```

### 5.2 Operational flowchart

```mermaid
flowchart TD
    A["Camera frame"] --> B{"Target selected?"}
    B -- "no" --> C["YOLO browse mode"]
    C --> D{"Detection available<br/>and --auto-acquire?"}
    D -- "yes" --> E["Init CSRT/KCF + Kalman"]
    D -- "no" --> A
    B -- "yes" --> F["Tracker update"]
    F --> G{"Track OK?"}
    G -- "no" --> H["Kalman predict<br/>LOST after N frames"]
    H --> I{"Re-detect?"}
    I -- "yes" --> E
    I -- "no" --> C
    G -- "yes" --> J["Identity guard<br/>every 5 frames"]
    J --> K["Kalman smoothing"]
    K --> L["P guidance:<br/>yaw-rate + forward"]
    L --> M["MAVLink setpoint<br/>&lt;= 10 Hz"]
    M --> N["ArduCopter GUIDED:<br/>velocity -> attitude -> mixer -> DShot"]
    N --> A
```

### 5.3 Timing budget (as configured)

| Stage | Nominal rate / latency | Source |
|---|---|---|
| Camera | 30 fps requested (KCF on Pi 4 ≈ 25 fps measured in project docs) | `--fps`, README |
| YOLOv8n inference | ~70 ms, asynchronous; results may be 1+ frames old | `objecttracker.py` docstring |
| CSRT/KCF update | every frame | `run.py` |
| Identity guard | every 5 frames | `--guard-check-every` |
| Kalman | every frame | `run.py` |
| MAVLink setpoints | ≤ 10 Hz | `send_hz=10.0` |
| MAVLink heartbeat | 1 Hz | `mavlink_out.py` |
| FC control loop | ArduPilot-defined (not in this repository) | TBD |

---

## 6. Flight modes and operator control

CH6 selects the ArduPilot flight-mode slot:

| CH6 position | FLTMODE slot | Mode | Role |
|---|---|---|---|
| Down (≈1000 µs) | FLTMODE1 = 0 | Stabilize | Manual; tracking commands ignored |
| Middle (≈1500 µs) | FLTMODE3 = 5 | Loiter | GPS position hold; manual |
| Up (≈2000 µs) | FLTMODE6 = 4 | GUIDED | Accepts Pi velocity/yaw-rate setpoints |

A 3-position switch only reaches slots 1, 4, and 6. The parameters were
verified with `tools/switch_check.py`.

---

## 7. Build, deploy, and verification

| Task | Where |
|---|---|
| Flash / restore FC firmware | `fc-backup/README.md` |
| Restore parameters | `fc-backup/params/params-final-4.7.3.param` |
| Install the Pi application | `object_tracking/PI_SETUP.md` |
| Run headless with tracking | `object_tracking/README.md` (`--auto-acquire`) |
| Offline self-test | `object_tracking/tools/selftest.py` |
| Pre-flight checks | `object_tracking/tools/preflight.py` |
| FC artifact integrity | `python3 fc-backup/tools/verify_artifacts.py` |

Paths in this table are relative to `drone/`.

---

## 8. Known limitations and TBDs

**Verified in this repository**

- FC artifacts are structurally valid (zlib payload sizes, STM32 vector
  tables, restore APJ equals the flash dump).
- Offline tracker self-test passes (tracker, accuracy, yaw signs, approach).
- All Python files compile.
- Headless operation requires `--auto-acquire`; without it, browse mode waits
  for a mouse click that can never arrive.

**Not verifiable without hardware**

- MAVLink round-trip against the real FC; `MAV_FRAME_BODY_NED` acceptance.
- ArduPilot behaviour after `GUID_TIMEOUT` expires with `FS_GCS_ENABLE=0`.
- YOLOv8n accuracy/FPS on the Pi 4 with the actual camera and lighting.
- Actual camera intrinsics (not used; distance is estimated from bbox height).
- BEC margin under Pi 4 + camera + Wi-Fi load.
- Raspberry Pi OS, OpenCV, and ultralytics versions on the deployed image.

**Known code limitations**

- `vehicle_state()` performs a blocking heartbeat wait in the send path.
- `MavlinkLink.history` grows without bound.
- No telemetry/ACK, no link-quality monitoring, no reconnect.
- `--detect-every` is parsed but not implemented.
- Single target only; no depth sensor; altitude not commanded; P controller
  only (no integral term).
- The MJPEG server is single-threaded and encodes every frame even with no
  client connected.

---

## 9. Safety notes

1. **Props off** for every bench test of MAVLink output.
2. Keep `--enable-control` off until the FC link and mode gating are verified.
3. Fly the first GUIDED test at low altitude (~2 m) with a pilot ready to flip
   CH6 back to Stabilize/Loiter.
4. Never treat the companion computer as a failsafe. The FC's RC, battery, EKF,
   and crash failsafes are the safety layer.
5. The Pi is powered from the flight battery; a Pi reboot or BEC brownout
   removes all tracking commands. Verify the resulting FC behaviour before
   flight.
6. Do not change `FS_GCS_ENABLE`, `GUID_TIMEOUT`, motor remapping, or DShot
   settings without a documented flight-test plan.

---

## 10. Recommended next steps

1. Validate the MAVLink interface in SITL, including link-loss and
   `GUID_TIMEOUT` behaviour; decide and document a GCS failsafe policy.
2. Make the heartbeat read non-blocking and add reconnect/backoff.
3. Add a small pytest suite around `guidance`, `kalman_tracker`, and the
   navigation state machine (the existing `selftest.py` is a good start).
4. Optionally split `run.py` into `app.py` + `ui.py` once tests exist.
5. Export YOLOv8n to NCNN/ONNX for the Pi and measure real FPS.
6. Pin the deployed Python/OpenCV versions in `requirements.txt` or a
   constraints file.
