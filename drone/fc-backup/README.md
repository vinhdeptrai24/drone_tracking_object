# Flight Controller Module — F405 V3 (ArduCopter 4.7.3)

This directory is the **deployment and recovery bundle** for the flight
controller. It is not a firmware source tree.

- **Hardware:** F405 V3 Flytower stack (STM32F405), ArduPilot target
  `omnibusf4pro` (board_id 131)
- **Firmware:** ArduCopter **4.7.3** (git identity `d9c5097c`)
- **Role:** low-level flight control, sensor fusion, stabilization, motor/ESC
  output, flight modes, and failsafes
- **Companion link:** Raspberry Pi 4 over USB, MAVLink 2 (`/dev/ttyACM0`)

The FC source code lives upstream in
[ArduPilot](https://github.com/ArduPilot/ardupilot); it is intentionally not
vendored here. This module keeps the exact image and configuration that are
flown, so the aircraft can be rebuilt or restored reproducibly.

### FC software architecture (upstream ArduCopter)

ArduCopter's control stack, from the outside in:

```
RC input / MAVLink GUIDED setpoints
        |
        v
flight-mode layer (Stabilize / Loiter / GUIDED)  +  failsafe checks
        |
        v
position / velocity controller  ->  attitude controller  ->  rate controller
        |
        v
motor mixer  ->  DShot150 output  ->  4-in-1 ESC  ->  motors
        ^
        |
EKF3 state estimate  <-  IMU + compass + barometer + GPS + battery
```

The companion computer only feeds the GUIDED velocity/yaw-rate input. It never
touches the attitude/rate loops, the mixer, or the ESC output. This is the
fundamental safety boundary between the two modules.

---

## 1. Hardware

| Item | Detail |
|---|---|
| Board | F405 V3 (label on board) — flash target `omnibusf4pro` |
| MCU | STM32F405, 960 KiB flash |
| ESC | BLS 4-in-1 60 A (2–6S), DShot150 (`MOT_PWM_TYPE=5`) |
| Motors | XXD A2212 1400 KV ×4 |
| Props | 1045 (10×4.5"), CW + CCW |
| Frame | F450 with PDB |
| GPS | M8N 8M — SERIAL1 (UART1), 57 600, protocol 5 |
| Compass | QMC5883P (on-board) |
| RC receiver | FlySky FS-A8S — iBUS on pad `S` → SERIAL3 (USART6 RX), protocol 23 |
| RC transmitter | FlySky i6, 6 channels; CH6 = flight-mode switch |
| Companion | Raspberry Pi 4B 4 GB — USB CDC, MAVLink 2 |
| Battery | LiPo 3S 2200 mAh 45C (9.9–12.6 V) |
| Pi power in flight | 5 V 3 A BEC on the stack |

### Wiring

```
FlySky FS-A8S (iBUS)  ->  pad S   ->  SERIAL3 (USART6 RX)
GPS M8N               ->  TX1/RX1 ->  SERIAL1
Raspberry Pi 4        ->  USB     ->  /dev/ttyACM0 (MAVLink 2)
BLS 4-in-1 ESC        ->  S1-S4   ->  DShot150
```

> Pad `S` is hard-wired to USART6 RX. SERIAL3 is therefore reserved for the RC
> receiver, and the Raspberry Pi **must** use USB. Do not attempt to share
> USART6 with the companion computer.

---

## 2. Artifacts

| File | SHA-256 | Content |
|---|---|---|
| `firmware/arducopter-4.7.3-omnibusf4pro.apj` | `b82ca794…e06432` | Flashed ArduCopter 4.7.3 image |
| `firmware/old-custom-firmware-4.7.2-flashdump.bin` | `090a77e7…7777f9` | Raw 4.7.2 flash dump taken before the upgrade |
| `firmware/old-custom-4.7.2-restore.apj` | `0b253481…445fc7` | 4.7.2 dump packaged as a flashable APJ |
| `firmware/old-custom-4.7.2-trimmed.apj` | `62e3c0a7…30f8b` | Restore image minus the last 16 KiB (param storage page), for uploaders that refuse to overwrite storage |
| `params/params-final-4.7.3.param` | `574c4fb1…1ce5150` | **Authoritative** calibrated configuration |
| `params/params-before-flash-4.7.3.param` | — | Parameters before the 4.7.3 flash |
| `params/params-after-flash-4.7.3.param` | — | Parameters immediately after the flash |
| `params/params-before-rollback-4.7.3.param` | — | Parameters captured before a rollback attempt |

The APJ images are zlib-compressed by the ArduPilot packer. The verifier
inflates them and checks the declared size and the STM32 vector table.

### Verify the artifacts

```bash
cd drone/fc-backup
python3 tools/verify_artifacts.py
```

Expected output ends with `RESULT: PASS`. The check confirms:

- every APJ payload inflates to its declared `image_size`;
- initial SP is `0x20000600` and reset handler is `0x080112a9` (valid
  STM32F405 vector table);
- `old-custom-4.7.2-restore.apj` is byte-identical to the flash dump;
- the trimmed rollback image is exactly 16 384 B smaller.

> The APJ `version` field of the 4.7.3 file is the APJ format version (`0.1`),
> not the firmware version. The filename and `git_identity = d9c5097c` identify
> the ArduCopter release.

---

## 3. Flash the firmware

### Mission Planner

1. Connect the FC over USB.
2. **Setup → Install Firmware → Load custom firmware**.
3. Select `firmware/arducopter-4.7.3-omnibusf4pro.apj`.
4. Wait for the reboot, then load the parameters (below).

### ArduPilot uploader

The uploader ships with the ArduPilot source tree, not with this repository:

```bash
python3 /path/to/ardupilot/Tools/scripts/uploader.py \
    --port /dev/ttyACM0 \
    firmware/arducopter-4.7.3-omnibusf4pro.apj
```

> Do not flash while the Raspberry Pi service is running; stop
> `drone-tracker` first so nothing else owns `/dev/ttyACM0`.

### Restore parameters

MAVProxy:

```bash
param load params/params-final-4.7.3.param
```

Mission Planner:

```
Full Parameter List -> Load from file -> params/params-final-4.7.3.param
```

Then reboot the FC and compare the loaded values against the file. The
authoritative configuration is `params/params-final-4.7.3.param`; the other
three files are historical snapshots, not flight configurations.

---

## 4. Build the firmware from upstream (optional)

The flown image is the authoritative artifact. To reproduce it from source:

```bash
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
git checkout Copter-4.7.3
./waf configure --board omnibusf4pro
./waf copter
```

The resulting `build/omnibusf4pro/bin/arducopter.apj` should match the deployed
firmware behaviour. **TBD:** the exact host toolchain and submodule revisions
used for the original build are not recorded; use ArduPilot's official build
instructions for the matching release.

---

## 5. Output remapping

The board's S1–S4 pads are wired clockwise, which is not ArduPilot's quad-X
order. This is corrected with `SERVOn_FUNCTION`:

| Pad | Motor position | `SERVO_FUNCTION` | ArduPilot motor |
|---|---|---|---|
| S1 | Front-left | 35 (Motor3) | M3 |
| S2 | Front-right | 33 (Motor1) | M1 |
| S3 | Rear-right | 36 (Motor4) | M4 |
| S4 | Rear-left | 34 (Motor2) | M2 |

Result: **M1 = front-right (CCW), M2 = rear-left (CCW), M3 = front-left (CW),
M4 = rear-right (CW)** — verified with a props-off motor test.

> Changing this mapping is a hardware-impacting decision. Re-verify motor order
> and direction with props removed before flight.

---

## 6. Flight modes

CH6 is the mode switch (`FLTMODE_CH=6`). Measured endpoints from the
authoritative parameter file are `RC6_MIN=970`, `RC6_MAX=1999`, so a
three-position switch produces roughly 970 / 1485 / 1999 µs:

| CH6 | Measured PWM | `FLTMODE` slot | Mode | Behaviour |
|---|---|---|---|---|
| Down | ≈970 µs | FLTMODE1 = 0 | **Stabilize** | Fully manual; tracking commands ignored |
| Middle | ≈1485 µs | FLTMODE3 = 5 (FLTMODE4 if ≥1491 µs) | **Loiter** (or **RTL**) | GPS position hold; manual |
| Up | ≈1999 µs | FLTMODE6 = 4 | **GUIDED** | Accepts yaw-rate / forward commands from the Pi |

> **Safety finding (2026-12 audit).** ArduPilot's slot boundaries are 1231 /
> 1361 / 1491 / 1621 / 1750 µs. The middle position lands at ≈1485 µs, only
> **6 µs below the 1491 µs FLTMODE3/FLTMODE4 boundary**, and this parameter
> file sets `FLTMODE4 = 6` (**RTL**). A switch that trims slightly high — or
> any endpoint recalibration — silently turns the "Loiter" position into RTL.
> Mitigation: set `FLTMODE4 = 5` as well (both middle bands then mean Loiter),
> or narrow `RC6_MIN`/`RC6_MAX` so the middle value is unambiguous. Verify with
> `switch_check.py --scan 30` before every flight after touching RC6_* or
> FLTMODE*.
>
> This is a hardware/configuration change and was **not** applied by the code
> audit; it needs a bench test and a logged decision.

A 3-position switch only reaches slots 1, 4 and 6; settings in FLTMODE2/3/5
only apply if the middle band happens to fall inside them. Verify with:

```bash
# from drone/fc-backup
python3 ../object_tracking/tools/switch_check.py --scan 30
```

---

## 7. Calibration and power configuration

| Item | Status |
|---|---|
| Accelerometer | Calibrated (`INS_ACCSCAL` ≈ 0.999 / 1.000 / 0.992) |
| Compass | Calibrated (offsets ≈ -71.5, 29.5, -75.4) |
| RC (iBUS) | Calibrated: 1000 / 1500 / 2000 µs |
| Pre-arm checks | Passing |
| Battery | 3S, voltage + current monitoring, low warning 10.5 V |
| Dataflash | FAT32 SD card required for onboard logs |

Battery parameters:

| Parameter | Value | Meaning |
|---|---|---|
| `BATT_MONITOR` | 4 | Voltage + current |
| `BATT_VOLT_MULT` | 11.0 | Voltage divider |
| `BATT_AMP_PERVLT` | 18.2 | Current scale |
| `MOT_BAT_VOLT_MIN` | 9.9 V | 3S empty under load |
| `MOT_BAT_VOLT_MAX` | 12.6 V | 3S full |
| `BATT_LOW_VOLT` | 10.5 V | Low warning |
| `BATT_CRT_VOLT` | 10.0 V | Critical |
| `BATT_FS_LOW_ACT` / `BATT_FS_CRT_ACT` | 1 / 1 | RTL |

Failsafe-related parameters currently in the authoritative file:

| Parameter | Value | Note |
|---|---|---|
| `FS_GCS_ENABLE` | 0 | **GCS failsafe disabled** |
| `GUID_TIMEOUT` | 3 | GUIDED velocity setpoint timeout (s) |
| `FS_THR_ENABLE` | 3 | RC throttle failsafe enabled |
| `FS_THR_VALUE` | 975 | Throttle PWM threshold (`RC3_MIN=995`, so valid low throttle does not trip it) |
| `RC_FS_TIMEOUT` | 1 | RC failsafe timeout (s) after signal loss |
| `FS_EKF_ACTION` | 1 | EKF failsafe action |
| `FS_CRASH_CHECK` | 1 | Crash check enabled |

### Cross-check with the companion computer

| Situation | FC setting | Companion behaviour |
|---|---|---|
| Target lost / reset / pause / shutdown | `GUID_TIMEOUT=3` would eventually stop motion | Pi sends `vx=vy=vz=0, yaw_rate=0` immediately, bypassing the 10 Hz rate limit |
| USB link lost while GUIDED | `FS_GCS_ENABLE=0` → no GCS failsafe | Pi cannot act; **only** `GUID_TIMEOUT` (TBD behaviour) and the pilot remain |
| FC heartbeat lost (FC→Pi) | — | Pi drops all setpoints after a 3 s cache expiry and retries the port every 2 s |
| RC link lost | `FS_THR_ENABLE=3`, threshold 975 µs | none — FC/pilot responsibility |
| Battery low / critical | 10.5 V / 10.0 V → RTL | none — FC responsibility |

> Because `FS_GCS_ENABLE=0`, losing the *companion* link is not handled by a
> dedicated failsafe. Either keep it disabled deliberately (pilot recovers) or
> enable a GCS failsafe with a documented flight-test plan. The RC receiver's
> own failsafe mode (hold vs. no-pulses) must also be verified on the bench:
> `FS_THR_ENABLE` only triggers if the receiver stops sending pulses.

The exact aircraft behaviour when the Pi stops sending in GUIDED is **TBD** and
must be verified in SITL or a controlled test. Do not assume that disabling the
tracker is a failsafe.

---

## 8. Rollback to 4.7.2

The original custom 4.7.2 image was dumped before the 4.7.3 upgrade:

```bash
python3 /path/to/ardupilot/Tools/scripts/uploader.py \
    --port /dev/ttyACM0 \
    firmware/old-custom-4.7.2-trimmed.apj
```

`old-custom-4.7.2-trimmed.apj` is the dump with the final 16 KiB storage page
removed. The uploader refuses to overwrite the parameter storage region, so the
trimmed image is required.

- For 4.7.2, the closest matching snapshot is
  `params/params-before-flash-4.7.3.param` (captured before the 4.7.3 flash).
  `params/params-before-rollback-4.7.3.param` is a 4.7.3 snapshot taken before a
  rollback attempt; diff it before loading it onto 4.7.2.
- To return to 4.7.3, flash
  `firmware/arducopter-4.7.3-omnibusf4pro.apj` and reload
  `params/params-final-4.7.3.param`.

---

## 9. Verification checklist

Before arming:

1. `python3 tools/verify_artifacts.py` → `RESULT: PASS`.
2. Parameter diff after restore is empty (or understood).
3. Accelerometer/compass calibration still valid for the assembled airframe.
4. Props off: motor test confirms order and direction.
5. `../object_tracking/tools/switch_check.py --scan 30` confirms CH6 → Stabilize / Loiter / GUIDED.
6. `../object_tracking/tools/preflight.py` reports `READY` (RC, GPS 3D fix, EKF, compass, battery,
   pre-arm).
7. SD card inserted for dataflash logging.
8. Raspberry Pi USB link visible as `/dev/ttyACM0`; Pi service stopped during
   flashing.

Symptoms of a failed verification: no heartbeat on the Pi, wrong mode for a CH6
position, motor order/direction mismatch, `PreArm` messages, or a parameter file
that does not match after a reboot.

---

## 10. Safety

- Keep the aircraft restrained and props removed for all bench tests.
- GUIDED is selected only by the pilot on CH6; the Pi cannot arm or change mode.
- Be ready to switch back to Stabilize/Loiter immediately.
- Do not change `FS_GCS_ENABLE`, `GUID_TIMEOUT`, motor mapping, DShot settings,
  or battery thresholds without a documented flight-test plan.
- Flight dataflash logs are the primary evidence for post-flight analysis; see
  `../object_tracking/tools/diag_log.py`.

---

## 11. Related documentation

- System architecture, communication contract, and workflow:
  [`../SYSTEM_OVERVIEW.md`](../SYSTEM_OVERVIEW.md)
- Companion application setup and operation:
  [`../object_tracking/README.md`](../object_tracking/README.md)
- Pi deployment and systemd service:
  [`../object_tracking/PI_SETUP.md`](../object_tracking/PI_SETUP.md)
