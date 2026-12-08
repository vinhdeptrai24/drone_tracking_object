#!/usr/bin/env python3
"""Drone MAVLink simulator over TCP — receives tracker setpoints and prints them.

Run this first in terminal 1::

    python tools/mavlink_sim.py

Then run the tracker in terminal 2::

    python run.py --source 1 --detector yolo --tracker kcf \\
        --mavlink tcp:127.0.0.1:14550 --enable-control

The simulator answers with a 1 Hz ``HEARTBEAT`` that reports **armed** and
**GUIDED** (override with ``--disarmed`` / ``--mode``), so the tracker's safety
gate can be exercised end-to-end without a flight controller and without
``--bypass-arm-check``.

Every received ``SET_POSITION_TARGET_LOCAL_NED`` is checked against the
SYSTEM_OVERVIEW §4.3 wire contract (``type_mask`` 1479, ``MAV_FRAME_BODY_NED``);
violations print a ``WARNING`` line.  The listener binds 127.0.0.1 by default —
pass ``--bind 0.0.0.0`` to accept a tracker running on another machine.
"""

from __future__ import annotations

import argparse
import math
import socket
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from pymavlink.dialects.v20 import ardupilotmega as mavlink2

DEFAULT_PORT = 14550
GUIDED_MODE = 4
HEARTBEAT_HZ = 1.0
# Wire contract for tracker setpoints (SYSTEM_OVERVIEW §4.3): body-frame
# velocity + yaw-rate only, FORCE_SET clear.  Deliberately hardcoded here so
# the simulator is an independent verifier of mavlink_out.py, which must not
# regress to the pre-2026-12-audit mask 1599 (FORCE_SET set, velocity ignored).
EXPECTED_TYPE_MASK = 1479
MAV_FRAME_BODY_NED = 8


def _heartbeat_loop(conn: socket.socket, armed: bool, mode: int, stop: threading.Event) -> None:
    """Send a flight-controller heartbeat so the tracker's safety gate passes."""
    mav = mavlink2.MAVLink(None)
    base_mode = mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
    if armed:
        base_mode |= mavlink2.MAV_MODE_FLAG_SAFETY_ARMED
    msg = mavlink2.MAVLink_heartbeat_message(
        type=mavlink2.MAV_TYPE_QUADROTOR,
        autopilot=mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA,
        base_mode=base_mode,
        custom_mode=mode,
        system_status=mavlink2.MAV_STATE_ACTIVE,
        mavlink_version=3,
    )
    payload = msg.pack(mav)
    while not stop.is_set():
        try:
            conn.sendall(payload)
        except OSError:
            break
        stop.wait(1.0 / HEARTBEAT_HZ)


def handle_client(conn: socket.socket, addr, armed: bool, mode: int) -> None:
    """Parse tracker setpoints until the client disconnects."""
    mav = mavlink2.MAVLink(None)
    mav.robust_parsing = True
    t0 = time.time()
    print(f"Tracker connected from {addr}", flush=True)
    print(f"{'Time':>6}  {'yaw_rate':>10}  {'forward':>9}  note")
    print("-" * 50, flush=True)

    stop = threading.Event()
    hb_thread = threading.Thread(
        target=_heartbeat_loop, args=(conn, armed, mode, stop), daemon=True
    )
    hb_thread.start()

    conn.settimeout(1.0)
    try:
        while True:
            try:
                data = conn.recv(1024)
            except TimeoutError:
                continue
            if not data:
                break
            try:
                msgs = mav.parse_buffer(data)
            except Exception:  # noqa: BLE001 - garbage on the wire is not fatal
                continue
            if not msgs:
                continue
            for msg in msgs:
                if msg is None:
                    continue
                if msg.get_type() == "SET_POSITION_TARGET_LOCAL_NED":
                    if (
                        msg.type_mask != EXPECTED_TYPE_MASK
                        or msg.coordinate_frame != MAV_FRAME_BODY_NED
                    ):
                        print(
                            f"WARNING: contract violation (SYSTEM_OVERVIEW §4.3): "
                            f"type_mask={msg.type_mask} (expected {EXPECTED_TYPE_MASK}), "
                            f"frame={msg.coordinate_frame} (expected {MAV_FRAME_BODY_NED})",
                            flush=True,
                        )
                    yaw_deg = msg.yaw_rate * 180.0 / math.pi
                    fwd = msg.vx
                    elapsed = time.time() - t0
                    note = ""
                    if abs(yaw_deg) < 1.0 and abs(fwd) < 0.01:
                        note = "← hover"
                    elif abs(yaw_deg) > 25:
                        note = "← hard yaw"
                    print(
                        f"{elapsed:6.1f}s  {yaw_deg:>+8.1f} °/s  {fwd:>+7.2f} m/s  {note}",
                        flush=True,
                    )
    except Exception as exc:  # noqa: BLE001 - report and close
        print(f"Connection closed: {exc}", flush=True)
    finally:
        stop.set()
        conn.close()
        print("Tracker disconnected.", flush=True)


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description="MAVLink tracker simulator")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument(
        "--mode",
        type=int,
        default=GUIDED_MODE,
        help="custom_mode reported in HEARTBEAT (4 = GUIDED)",
    )
    parser.add_argument(
        "--disarmed",
        action="store_true",
        help="report the vehicle as disarmed (tests the safety gate)",
    )
    parser.add_argument(
        "--bind",
        default="127.0.0.1",
        help="interface to listen on (use 0.0.0.0 to accept a tracker on another machine)",
    )
    args = parser.parse_args(argv)

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.bind, args.port))
    srv.listen(1)

    print("=== MAVLink drone simulator (TCP) ===")
    print(
        f"Waiting for tracker on TCP port {args.port} at {args.bind} "
        f"(armed={not args.disarmed}, mode={args.mode}) ...",
        flush=True,
    )

    while True:
        conn, addr = srv.accept()
        handle_client(conn, addr, armed=not args.disarmed, mode=args.mode)
        print("\nWaiting for next connection ...", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nSimulator stopped.")
