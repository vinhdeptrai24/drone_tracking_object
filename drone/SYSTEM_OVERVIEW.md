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
| Companion computer | **Raspberry Pi 4 Model B, 4 GB** | Raspberry Pi OS **Trixie Lite** (Debian 13, 2026-12-05, arm64), Python 3.13 |
| Camera | Logitech C270 (720p, 55° FOV) | USB UVC; CSI camera also supported by code |
| Flight battery | LiPo 3S 2200 mAh 45C, XT60 | 9.9–12.6 V operating range |
| Pi power (flight) | 5 V 3 A BEC on the F405 V3 stack | Bench setup uses a 5 V 3 A Type-C supply |
| Operator display | Laptop | H.264 over RTP/UDP (`:5600`) plus HTTP control UI (`:8080`) |

### 2.2 Interfaces

| From | To | Physical | Protocol / configuration |
|---|---|---|---|
| FS-A8S receiver | FC | pad `S` → USART6 RX | iBUS, SERIAL3, 115 200 baud, protocol 23 |
| M8N GPS | FC | UART1 | GPS, SERIAL1, 57 600 baud, protocol 5 |
| FC | 4-in-1 ESC | S1–S4 | DShot150 (`MOT_PWM_TYPE=5`) |
| FC | Raspberry Pi | USB (FC USB port) | CDC ACM `/dev/ttyACM0`, MAVLink 2 |
| Raspberry Pi | Camera | USB | UVC, MJPG 640×480 @ 30 fps requested |
| Raspberry Pi | Laptop | Wi-Fi/Ethernet | H.264/RTP video on UDP 5600; HTTP control on 8080 |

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
    LAPTOP["Operator laptop"] -. "H.264 RTP/UDP :5600" .-> PI
    LAPTOP -. "HTTP control :8080" .-> PI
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
| FC link | `tracker_app/mavlink_out.py` | MAVLink 2 output, dry-run default, GUIDED/armed gate, heartbeat monitor + reconnect |
| Streaming | `tracker_app/streamer.py` | H.264 RTP/UDP sender + HTTP click/reset/status server; MJPEG-over-HTTP fallback when GStreamer is unavailable |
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
- `type_mask = 1479` (`0b10111000111`):

  | Bits | Field | Mask bit | Effect |
  |---|---|---|---|
  | 0–2 | position x, y, z | 7 | **ignored** |
  | 3–5 | velocity vx, vy, vz | 0 | **used** |
  | 6–8 | acceleration ax, ay, az | 448 | **ignored** |
  | 9 | `FORCE_SET` | 0 | **not** force control (must stay 0) |
  | 10 | yaw | 1024 | **ignored** |
  | 11 | yaw-rate | 0 | **used** |

- `vx = forward` (m/s, body +x), `vy = 0`, `vz = vertical` (always 0 today);
- `yaw_rate` converted from deg/s to rad/s;
- `time_boot_ms` = milliseconds since the link was opened (monotonic).

> **Regression fixed in the 2026-12 audit:** the previous mask was `1599`
> (`0b11000111111`). It set bit 9 (`FORCE_SET`) — which makes ArduCopter treat
> the message as a force setpoint and reject/ignore it — and it ignored the
> *velocity* bits 3–5 while enabling the *acceleration* bits. The corrected
> mask is `1479`. `tests/test_tracker_suite.py` now asserts every bit.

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
- The heartbeat is read by a **background thread** and cached, so the vision
  loop never blocks on the serial port. The cache expires after
  `hb_timeout = 3 s`: if no FC heartbeat arrives, `vehicle_state()` returns
  `(-1, False)` and every command is dropped with reason `heartbeat timeout`.
- Serial read/write errors are caught, the connection is closed, and the
  background thread retries `mavlink_connection()` every 2 s. A USB replug or
  a transient `EIO` therefore recovers without restarting the service.
- `MavlinkLink.history` is a bounded `deque` (1000 entries), so memory does not
  grow without limit on a long flight.
- Heartbeats from other GCS components and from the Pi's own system ID are
  ignored, so a second ground station cannot spoof the armed/mode gate.

### 4.5.1 Target-loss and shutdown behaviour (companion side)

| Event | Companion action |
|---|---|
| Tracker misses but the Kalman filter is still predicting | predicted setpoint for at most `--kalman-occlusion` frames (default 5: ≈0.2 s at 30 FPS, ≈1 s at 5 FPS) |
| `TrackState.LOST`, identity guard `LOST`, manual reset, pause, browse mode | **immediate** `vx=vy=vz=0`, `yaw_rate=0` setpoint |
| Process exit (`SIGINT`/`SIGTERM`, end of stream, ctrl-c) | final zero-velocity setpoint, then the MAVLink port is closed |
| Live camera stops delivering frames | same shutdown as above, but `run.py` exits with code 1 so systemd's `Restart=on-failure` restarts the service (a video file that ends exits 0) |
| Setpoint goes from non-zero to zero | the 10 Hz rate limit is bypassed so the stop is not dropped |

The zero-velocity command is sent at 10 Hz for as long as the vehicle is
**armed and in GUIDED**; if either gate fails the command is not transmitted
and the FC applies its own `GUID_TIMEOUT` policy.


### 4.6 Communication-loss behaviour

| Failure | Observed/configured behaviour | Status |
|---|---|---|
| Pi → FC link lost while GUIDED | FC stops receiving setpoints. `GUID_TIMEOUT=3` s applies. | Exact post-timeout behaviour **TBD** — verify in SITL/flight |
| Tracker loses the target | Pi immediately sends `vx=vy=vz=0`, `yaw_rate=0` (§4.5.1) | Implemented |
| FC → Pi link lost | Heartbeat cache expires after 3 s; `vehicle_state()` returns `(-1, False)`; commands are dropped and the serial link is reopened every 2 s | Implemented |
| FC GCS failsafe | `FS_GCS_ENABLE=0` — **disabled** | Known, must be a conscious decision |
| RC link lost | `FS_THR_ENABLE=3`, threshold 975 µs (`RC3_MIN=995`, so valid low throttle does not trip it) | ArduPilot-defined — verify the FS-A8S failsafe mode on the bench |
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
3. **Select / acquire** — operator click (OpenCV window or the web page, which
   needs `?token=` when `--web-token` is set), `--roi`, or `--auto-acquire`
   (largest detection; off by default).
4. **Track** — CSRT (default) or KCF/MIL updates the box every frame.
5. **Verify identity** — each new YOLO result is checked once by the identity
   guard, against the tracker box *of the frame YOLO looked at* (YOLO results
   arrive a few frames late; comparing them with the current box made a fast
   person look like a drift). IoU + HSV appearance + Hungarian assignment.
   Outcomes: `CONFIRMED`, `CORRECTED` (the target is then located again with
   YOLO on the current frame before the tracker is re-initialised),
   `UNCERTAIN`, `LOST` (after ~20 frames of uncertainty).
6. **Smooth / predict** — the Kalman filter smooths the centroid and predicts
   through brief occlusion (up to 5 frames by default).
7. **Guidance** — normalized pixel error → yaw rate (P, ±30 °/s limit,
   6 % dead-band); apparent bbox height → forward speed (P, ±0.3 m/s) to hold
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
LOST --(default: manual selection)---------> BROWSE (hover, wait for a click)
LOST --(--auto-acquire, detection found)---> TRACKING (same colours preferred)
LOST --(--auto-acquire, no detection)------> BROWSE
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
    H --> I{"--auto-acquire and<br/>a detection?"}
    I -- "yes" --> E
    I -- "no" --> C
    G -- "yes" --> J["Identity guard<br/>each new YOLO result"]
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
| Identity guard | each new YOLO result, against the tracker box of that frame; LOST after `--guard-patience` × `--guard-check-every` frames (20) | `run.py` |
| Kalman | every frame | `run.py` |
| MAVLink setpoints | ≤ 10 Hz | `send_hz=10.0` |
| MAVLink heartbeat | 1 Hz | `mavlink_out.py` |
| FC control loop | ArduPilot-defined (not in this repository) | TBD |

---

## 6. Flight modes and operator control

CH6 selects the ArduPilot flight-mode slot:

| CH6 position | Measured PWM | FLTMODE slot | Mode | Role |
|---|---|---|---|---|
| Down | ≈970 µs | FLTMODE1 = 0 | Stabilize | Manual; tracking commands ignored |
| Middle | ≈1485 µs | FLTMODE3 = 5 (or FLTMODE4 if ≥1491 µs) | Loiter / **RTL** | GPS position hold; manual |
| Up | ≈1999 µs | FLTMODE6 = 4 | GUIDED | Accepts Pi velocity/yaw-rate setpoints |

> **Safety finding (2026-12 audit).** `RC6_MIN=970` / `RC6_MAX=1999` puts the
> middle position at ≈1485 µs, which is only **6 µs below** the 1491 µs
> FLTMODE3/FLTMODE4 boundary. The authoritative parameter file sets
> `FLTMODE4 = 6` (**RTL**), so a slightly high middle endpoint selects RTL
> instead of Loiter. Mitigation (choose one, then verify with
> `tools/switch_check.py --scan 30`):
>
> - set `FLTMODE4 = 5` as well, so both middle bands mean Loiter; or
> - narrow `RC6_MIN`/`RC6_MAX` so the middle value is unambiguous.
>
> This is a **hardware/configuration decision** and was deliberately *not*
> changed by the code audit.


---

## 7. Build, deploy, and verification

| Task | Where |
|---|---|
| Flash / restore FC firmware | `fc-backup/README.md` |
| Provision the Pi SD card (headless flash + repo payload) | `object_tracking/tools/flash_sd.sh` |
| Restore parameters | `fc-backup/params/params-final-4.7.3.param` |
| Install the Pi application | `object_tracking/PI_SETUP.md` |
| Run headless with tracking | `object_tracking/README.md` (web click + `--web-token`) |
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
- `pytest` suite (26 tests) passes: guidance/proportional output, target-lost
  zero-velocity failsafe, MAVLink bitmask/gating/heartbeat handling, Kalman and
  identity-guard edge cases, plus 13 integration tests
  (`tests/test_mavlink_sim_integration.py`, marked `integration`) that run
  `tools/mavlink_sim.py` over localhost TCP and verify on the wire: the §4.4
  gates (dry-run, disarmed, non-GUIDED, heartbeat timeout), the ~10 Hz rate
  limit, the §4.5.1 immediate-stop bypass on target loss / operator reset, the
  final zero-velocity setpoint on `run.py` SIGINT/SIGTERM, the §4.3/§5.7
  yaw/forward signs and hard clamps (±30 °/s, ±0.3 m/s), and that the
  simulator's §4.3 contract validation stays silent for well-formed traffic.
- `ruff check` and `ruff format --check` are clean.
- All Python files compile.
- Headless operation selects the target through the web page
  (`http://<PI_IP>:8080/?token=...`); `--auto-acquire` is optional and off by
  default, so a lost target means hover and wait for a new click.
- End-to-end smoke test against `tools/mavlink_sim.py` over TCP showed
  10 Hz setpoints, proportional yaw/forward output, and a final zero-velocity
  command on shutdown; this scenario is now automated as the
  `integration`-marked tests in `tests/test_mavlink_sim_integration.py`.
- **Pi 4 bench verification (2026-12-08/09, no camera, synthetic clip):**
  Trixie Lite card flashed and booted headless (SSH, user `pi`); offline
  selftest PASS on the Pi (0.68 px mean error, Debian OpenCV 4.10 contrib);
  the `PI_SETUP.md` §3 deployment venv drives the app end-to-end: KCF
  tracked a 6000-frame clip at **35.7 fps loop rate, 99–100 % tracked,
  0 lost events**, clean end-of-stream exit; H.264/RTP/UDP video + HTTP
  control verified Pi → laptop (ffplay + `/status`); and the **full
  26-test suite passes on the Pi itself** (ARM, venv, ~50 s), including
  the `mavlink_sim.py` wire gates and the SIGINT/SIGTERM shutdown
  failsafe. The laptop side was verified symmetrically from the project
  `.venv` (1200-frame clip, 196.6 fps, 100 % tracked, clean exit).
  **Finding:** the Pi 4 hardware encoder `v4l2h264enc` probes OK but fails
  at runtime on Trixie ("Failed to process frame"); the designed fallback
  to software `x264enc` engages and sustains 35 fps at 640×480.

**Not verifiable without hardware**

- MAVLink round-trip against the real FC; `MAV_FRAME_BODY_NED` acceptance.
- ArduPilot behaviour after `GUID_TIMEOUT` expires with `FS_GCS_ENABLE=0`.
- Which FLTMODE slot the CH6 middle position lands in (§6).
- YOLOv8n accuracy/FPS on the Pi 4 with the actual camera and lighting.
- Actual camera intrinsics (not used; distance is estimated from bbox height).
- BEC margin under Pi 4 + camera + Wi-Fi load.
- Raspberry Pi OS and OpenCV are now pinned and verified on the deployed
  card (Trixie Lite 2026-12-05, Python 3.13, Debian `python3-opencv` 4.10
  with contrib trackers); **ultralytics version and YOLO FPS remain TBD**
  until the full stack (`PI_SETUP.md` §3) is installed and a real camera is used.

**Known code limitations**

- No telemetry/ACK and no link-quality monitoring: a transmitted setpoint is
  never confirmed by the FC.
- Single target only; no depth sensor; altitude not commanded; P controller
  only (no integral term).
- Distance is inferred from bbox height, so a crouching or partially occluded
  target changes the commanded forward speed.
- With the default `desired_height_frac=0.30` the unclamped forward command
  can reach 0.8 × 0.70 = 0.56 m/s, so the ±0.3 m/s clamp (lowered from
  0.6 m/s for the first flights) binds whenever the size error exceeds 0.375:
  a distant target is approached at no more than 0.3 m/s.
- Video is best-effort UDP: frames are dropped when the encoder falls behind
  (a two-slot queue keeps latency bounded) and there is no RTP retransmission.
  A receiver must tolerate loss; keyframes repeat every second.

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
2. Resolve the CH6 middle-position ambiguity described in §6 (FLTMODE3 vs
   FLTMODE4) and re-run `tools/switch_check.py --scan 30`.
3. Run `--enable-control` against `tools/mavlink_sim.py` (props off) and then a
   real FC bench test to confirm `MAV_FRAME_BODY_NED` velocity setpoints and
   the target-loss hover command.
4. Optionally split `run.py` into `app.py` + `ui.py`; the pytest suite now
   guards the state machine.
5. Export YOLOv8n to NCNN/ONNX for the Pi and measure real FPS.
6. Pin the deployed Python/OpenCV versions in `requirements.txt` or a
   constraints file.
7. Investigate the `v4l2h264enc` runtime failure on the Pi 4 / Trixie bench
   card (`/dev/video11` bcm2835 codec, firmware); hardware encode would free
   CPU headroom for YOLO in flight. The `x264enc` fallback is verified.
8. Run the **live-camera stream test** on the Pi (Logitech C270 — not
   connected during the 2026-12-08 bench session, which used the synthetic
   clip), then the full §3 stack: ultralytics YOLO + click-to-track +
   identity guard, and a MAVLink bench pass (FC or `tools/mavlink_sim.py`).
