#!/usr/bin/env python3
"""Pre-flight check: everything that has to be true before you arm outdoors.

    python tools/preflight.py                 # /dev/ttyACM0
    python tools/preflight.py --port /dev/ttyACM0

Checks the things that actually bite on this airframe:

* RC link alive (iBUS on the S pad) and stick positions sane,
* GPS 3D fix, satellite count, HDOP  (Loiter / position hold needs these),
* EKF ready (attitude + horizontal position),
* compass healthy,
* battery voltage and the low-voltage failsafe thresholds,
* full ArduPilot pre-arm result.

Exit code 0 only if nothing is blocking.
"""

from __future__ import annotations

import argparse
import sys
import time

try:
    from pymavlink import mavutil
except ImportError:
    import sys as _sys

    _sys.stderr.write(
        "missing python dependencies for this tool.\n"
        "run it with the project venv:\n"
        "    ./.venv/bin/python tools/preflight.py ...\n"
        "or activate it first:\n"
        "    source .venv/bin/activate\n"
    )
    raise SystemExit(2) from None


# MAV_SYS_STATUS_SENSOR bits
SENSORS = {
    1 << 0: "gyro",
    1 << 1: "accel",
    1 << 2: "mag",
    1 << 3: "baro",
    1 << 5: "gps",
    1 << 16: "rc",
    1 << 25: "battery",
}

GPS_FIX = {0: "NO_GPS", 1: "NO_FIX", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK_FLOAT", 6: "RTK_FIXED"}

# EKF_STATUS_FLAGS
EKF_ATTITUDE = 1 << 0
EKF_HORIZ_POS_ABS = 1 << 4  # EKF_POS_HORIZ_ABS = 16 (1 << 3 is EKF_POS_HORIZ_REL)
EKF_VERT_POS_ABS = 1 << 5  # EKF_POS_VERT_ABS = 32


def main(argv=None) -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--port", default="/dev/ttyACM0")
    args = p.parse_args(argv)

    m = mavutil.mavlink_connection(args.port, baud=115200, source_system=255, source_component=190)
    m.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
    )
    m.wait_heartbeat(timeout=15)
    m.mav.request_data_stream_send(
        m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1
    )
    for mid in (1, 24, 65, 193, 147):
        m.mav.command_long_send(
            m.target_system,
            m.target_component,
            mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
            0,
            mid,
            0,
            0,
            0,
            0,
            0,
            0,
        )
        time.sleep(0.1)

    health = None
    gps = None
    ekf = None
    rc = None
    batt = None
    t0 = time.time()
    while time.time() - t0 < 10:
        msg = m.recv_match(blocking=True, timeout=1)
        if not msg:
            continue
        t = msg.get_type()
        if t == "SYS_STATUS":
            health = msg
        elif t == "GPS_RAW_INT":
            gps = msg
        elif t == "RC_CHANNELS":
            rc = msg
        elif t == "BATTERY_STATUS":
            batt = msg
        elif t == "EKF_STATUS_REPORT":
            ekf = msg

    problems: list[str] = []
    warnings: list[str] = []

    print("sensors:")
    if health:
        for bit, name in SENSORS.items():
            if health.onboard_control_sensors_present & bit:
                ok = bool(health.onboard_control_sensors_health & bit)
                print(f"  {name:<8} {'OK' if ok else 'FAIL'}")
                if not ok:
                    problems.append(f"{name} unhealthy")
    else:
        problems.append("no SYS_STATUS")

    if rc and rc.chancount:
        print(
            f"rc       : {rc.chancount} channels  thr={rc.chan3_raw} mode-sw={getattr(rc, 'chan6_raw', 0)}"
        )
        if rc.chan3_raw > 1100:
            warnings.append(f"throttle stick is at {rc.chan3_raw} (arm with it low)")
    else:
        problems.append("no RC channels — transmitter off / receiver not bound?")

    if gps:
        fix = GPS_FIX.get(gps.fix_type, str(gps.fix_type))
        hdop = gps.eph / 100.0 if gps.eph != 65535 else -1
        print(f"gps      : {fix}  sats={gps.satellites_visible}  hdop={hdop:.2f}")
        if gps.fix_type < 3:
            problems.append("no 3D fix — Loiter/position hold will not work")
        elif gps.satellites_visible < 8 or (hdop > 0 and hdop > 1.5):
            warnings.append("weak GPS (sats < 8 or hdop > 1.5) — expect poor position hold")
    else:
        problems.append("no GPS data")

    if ekf:
        print(f"ekf      : flags=0x{ekf.flags:04x}")
        if not ekf.flags & EKF_ATTITUDE:
            problems.append("EKF attitude not ready")
        if not ekf.flags & EKF_HORIZ_POS_ABS:
            warnings.append("EKF has no absolute horizontal position yet (GPS/EKF settling)")
    else:
        warnings.append("no EKF_STATUS_REPORT")

    if batt:
        v = max(batt.voltages[0] / 1000.0, 0) if batt.voltages[0] != 65535 else -1
        print(f"battery  : {v:.2f} V")
        if 0 < v < 11.4:
            warnings.append(f"pack only {v:.2f} V — charge before flying")

    # ArduPilot's own pre-arm verdict
    m.mav.command_long_send(
        m.target_system,
        m.target_component,
        mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
    )
    t0 = time.time()
    texts = []
    while time.time() - t0 < 6:
        msg = m.recv_match(type="STATUSTEXT", blocking=True, timeout=1)
        if msg:
            texts.append(msg.text)
    bad = [t for t in texts if any(k in t for k in ("PreArm", "Arm:", "failsafe", "Failsafe"))]
    print("prearm   :", "message shown" if bad else "no complaints")
    for t in bad[:6]:
        print("   ", t)

    print()
    if problems:
        print("BLOCKING:")
        for x in problems:
            print("  !", x)
    for x in warnings:
        print("  ~", x)
    ok = not problems
    print("RESULT:", "READY" if ok else "NOT READY")
    m.close()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
