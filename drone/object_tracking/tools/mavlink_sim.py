#!/usr/bin/env python3
"""Drone MAVLink simulator (TCP) — nhận lệnh từ tracker và in ra terminal.

Chạy script này trước trong terminal 1:
    python tools/mavlink_sim.py

Sau đó chạy tracker trong terminal 2:
    python run.py --source 1 --detector yolo --tracker kcf \
        --mavlink tcp:127.0.0.1:14550 --enable-control --bypass-arm-check
"""

from __future__ import annotations

import math
import socket
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from pymavlink.dialects.v20 import ardupilotmega as mavlink2

PORT = 14550


def handle_client(conn: socket.socket, addr) -> None:
    mav = mavlink2.MAVLink(None)
    mav.robust_parsing = True
    t0 = time.time()
    print(f"Tracker connected from {addr}", flush=True)
    print(f"{'Time':>6}  {'yaw_rate':>10}  {'forward':>9}  note")
    print("-" * 50, flush=True)

    conn.settimeout(1.0)
    try:
        while True:
            try:
                data = conn.recv(1024)
            except socket.timeout:
                continue
            if not data:
                break
            try:
                msgs = mav.parse_buffer(data)
            except Exception:
                continue
            if not msgs:
                continue
            for msg in msgs:
                if msg is None:
                    continue
                if msg.get_type() == "SET_POSITION_TARGET_LOCAL_NED":
                    yaw_deg = msg.yaw_rate * 180.0 / math.pi
                    fwd = msg.vx
                    elapsed = time.time() - t0
                    note = ""
                    if abs(yaw_deg) < 1.0 and abs(fwd) < 0.01:
                        note = "← hover"
                    elif abs(yaw_deg) > 25:
                        note = "← hard yaw"
                    print(f"{elapsed:6.1f}s  {yaw_deg:>+8.1f} °/s  {fwd:>+7.2f} m/s  {note}",
                          flush=True)
    except Exception as e:
        print(f"Connection closed: {e}", flush=True)
    finally:
        conn.close()
        print("Tracker disconnected.", flush=True)


def main() -> None:
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", PORT))
    srv.listen(1)

    print("=== MAVLink drone simulator (TCP) ===")
    print(f"Waiting for tracker on TCP port {PORT} ...", flush=True)

    while True:
        conn, addr = srv.accept()
        handle_client(conn, addr)
        print(f"\nWaiting for next connection ...", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nSimulator stopped.")
