#!/usr/bin/env python3
"""Download and diagnose an ArduPilot dataflash log.

Usage
-----
    # pull the newest log off the FC, then analyse it
    python tools/diag_log.py --download

    # analyse an existing file
    python tools/diag_log.py runs/logs/00000001.bin

    # also write a CSV of the armed window (time series for plotting)
    python tools/diag_log.py --download --csv

The summary answers the questions that matter for a takeoff that goes wrong:

* what the attitude was while disarmed (a tilted rest pose makes the FC fight
  an 8 deg error with no throttle authority),
* how wide the motor mix was at low throttle (a healthy quad is within ~50 us),
* how far the pack sagged, and at what throttle,
* whether a failsafe / EKF reset / mode change happened in flight,
* what the maximum attitude excursion was while still low to the ground.
"""

from __future__ import annotations

import argparse
import os
import sys
import time

try:
    from pymavlink import mavutil
    from pymavlink.DFReader import DFReader_binary
except ImportError:
    import sys as _sys

    _sys.stderr.write(
        "missing python dependencies for this tool.\n"
        "run it with the project venv:\n"
        "    ./.venv/bin/python tools/diag_log.py ...\n"
        "or activate it first:\n"
        "    source .venv/bin/activate\n"
    )
    raise SystemExit(2) from None


EV_ARMED = 10
EV_DISARMED = 11

FS_EVENTS = {
    15: "failsafe_battery",
    16: "failsafe_gcs",
    17: "failsafe_radio",
    18: "failsafe_gps",
    19: "failsafe_ekf",
    20: "failsafe_ekf_alt",
}


def download_newest(port: str, out_dir: str, chunk: int = 200) -> str:
    os.makedirs(out_dir, exist_ok=True)
    m = mavutil.mavlink_connection(port, baud=115200, source_system=255, source_component=190)
    m.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
    )
    m.wait_heartbeat(timeout=20)

    m.mav.log_request_list_send(m.target_system, m.target_component, 0, 0xFFFF)
    entries = {}
    t0 = time.time()
    while time.time() - t0 < 8:
        msg = m.recv_match(type="LOG_ENTRY", blocking=True, timeout=1)
        if msg:
            entries[msg.id] = msg
    if not entries:
        raise SystemExit("no logs on the flight controller")

    newest = max(entries.values(), key=lambda e: e.id)
    size = newest.size
    path = os.path.join(out_dir, f"log-{newest.id:08d}.bin")

    # resume a partial download if one exists
    off = os.path.getsize(path) if os.path.exists(path) else 0
    if off > size:
        off = 0
    print(f"log {newest.id}: {size / 1024:.0f} KB, starting at {off / 1024:.0f} KB")

    with open(path, "r+b" if off else "wb") as fh:
        fh.seek(off)
        t_start = time.time()
        while off < size:
            if time.time() - t_start > 3600:
                print("timeout, keeping partial log")
                break
            m.mav.log_request_data_send(m.target_system, m.target_component, newest.id, off, chunk)
            got = False
            t1 = time.time()
            while time.time() - t1 < 2:
                msg = m.recv_match(type="LOG_DATA", blocking=True, timeout=0.5)
                if msg and msg.id == newest.id and msg.ofs == off:
                    data = bytes(msg.data[: msg.count])
                    fh.write(data)
                    fh.flush()
                    off += len(data)
                    got = True
                    break
            if not got:
                print(f"stalled at {off}/{size}")
                break
            if off % (512 * 1024) < chunk:
                print(f"  {off / 1024:.0f} KB ({100.0 * off / size:.0f}%)", flush=True)
        fh.truncate(off)
    m.close()
    print(f"saved {path} ({off / 1024:.0f} KB)")
    return path


def analyse(path: str, want_csv: bool = False) -> int:
    df = DFReader_binary(path)
    rows = []
    modes, events, msgs = [], [], []
    armed_windows = []
    armed = False
    arm_start = None
    first_us = None
    last_us = None

    while True:
        m = df.recv_msg()
        if m is None:
            break
        t = m.get_type()
        us = getattr(m, "TimeUS", None)
        if us:
            first_us = first_us or us
            last_us = us
        if t == "ATT":
            rows.append({"us": us, "type": t, "roll": m.Roll, "pitch": m.Pitch, "yaw": m.Yaw})
        elif t == "RCOU":
            rows.append(
                {
                    "us": us,
                    "type": t,
                    "c1": getattr(m, "C1", 0),
                    "c2": getattr(m, "C2", 0),
                    "c3": getattr(m, "C3", 0),
                    "c4": getattr(m, "C4", 0),
                }
            )
        elif t == "CTUN":
            thr = getattr(m, "ThO", None)
            if thr is None:
                thr = getattr(m, "ThOut", None)
            rows.append({"us": us, "type": t, "thr": thr, "alt": getattr(m, "Alt", None)})
        elif t == "BAT":
            rows.append(
                {
                    "us": us,
                    "type": t,
                    "volt": getattr(m, "Volt", None),
                    "curr": getattr(m, "Curr", None),
                }
            )
        elif t == "MODE":
            modes.append((us, getattr(m, "Mode", "?")))
        elif t == "EV":
            ident = getattr(m, "Id", -1)
            events.append((us, ident))
            if ident == EV_ARMED:
                armed = True
                arm_start = us
            elif ident == EV_DISARMED and armed:
                armed = False
                armed_windows.append((arm_start, us))
        elif t == "MSG":
            msgs.append((us, getattr(m, "Message", "")))

    if armed and arm_start:
        armed_windows.append((arm_start, last_us))

    dur = (last_us - first_us) / 1e6 if first_us and last_us else 0.0
    print(f"\nfile      : {path}")
    print(f"duration  : {dur:.1f} s   messages: {len(rows) + len(modes) + len(events)}")
    print(f"armed     : {len(armed_windows)} window(s)")

    def in_window(us, w):
        return w[0] <= us <= w[1]

    # ---------- rest pose (while disarmed) ----------
    pre = [
        r
        for r in rows
        if r["type"] == "ATT" and not any(in_window(r["us"], w) for w in armed_windows)
    ]
    if pre:
        n = len(pre)
        r_mean = sum(x["roll"] for x in pre) / n
        p_mean = sum(x["pitch"] for x in pre) / n
        print(f"rest pose : roll {r_mean:+.1f}  pitch {p_mean:+.1f} deg  (n={n})")
        if abs(r_mean) > 5 or abs(p_mean) > 5:
            print("  ! airframe is not level on the ground — the FC will fight this from the")
            print("    first throttle click. Level the pad / re-do the accel calibration.")

    # ---------- per armed window ----------
    for i, w in enumerate(armed_windows, 1):
        seg = [r for r in rows if in_window(r["us"], w)]
        att = [r for r in seg if r["type"] == "ATT"]
        rco = [r for r in seg if r["type"] == "RCOU"]
        ctu = [r for r in seg if r["type"] == "CTUN"]
        bat = [r for r in seg if r["type"] == "BAT"]
        print(f"\n--- armed window {i}: {(w[1] - w[0]) / 1e6:.1f} s ---")
        if att:
            roll_lo, roll_hi = min(x["roll"] for x in att), max(x["roll"] for x in att)
            pitch_lo = min(x["pitch"] for x in att)
            pitch_hi = max(x["pitch"] for x in att)
            print(
                f"  attitude : roll {roll_lo:+.1f}..{roll_hi:+.1f}  "
                f"pitch {pitch_lo:+.1f}..{pitch_hi:+.1f}"
            )
        if ctu:
            thrs = [x["thr"] for x in ctu if x["thr"] is not None]
            if thrs:
                hi = max(thrs)
                scale = 100.0 if hi <= 1.0 else 10.0 if hi <= 100 else 1.0
                print(f"  throttle : max {hi * scale:.0f}%   samples {len(thrs)}")
        if bat:
            vs = [x["volt"] for x in bat if x["volt"]]
            cs = [x["curr"] for x in bat if x["curr"] is not None]
            if vs:
                print(
                    f"  battery  : {max(vs):.2f} -> {min(vs):.2f} V   peak {max(cs or [0]):.1f} A"
                )
                if max(vs) - min(vs) > 0.8:
                    print("  ! pack sagged > 0.8 V — weak pack or bad connector")
        if rco and ctu:
            # spread at the lowest throttle samples
            pairs = []
            for rc in rco:
                near = [c for c in ctu if abs(c["us"] - rc["us"]) < 100000 and c["thr"] is not None]
                if near:
                    pairs.append((near[0]["thr"], rc))
            pairs = [p for p in pairs if max(p[1]["c1"], p[1]["c2"], p[1]["c3"], p[1]["c4"]) > 1050]
            pairs.sort(key=lambda p: -p[0])
            for thr, rc in pairs[:3]:
                vals = [rc["c1"], rc["c2"], rc["c3"], rc["c4"]]
                spread = max(vals) - min(vals)
                scale = 100.0 if thr <= 1.0 else 10.0 if thr <= 100 else 1.0
                print(
                    f"  mix @ {thr * scale:3.0f}% (max thrust in window): {vals}  spread {spread} us"
                    + (
                        "   ! saturated mix — attitude fight or thrust imbalance"
                        if spread > 200
                        else ""
                    )
                )

    # ---------- events / text ----------
    if events:
        fs = [(us, FS_EVENTS[i]) for us, i in events if i in FS_EVENTS]
        if fs:
            print("\nfailsafe events:")
            for us, name in fs:
                print(f"  t={(us - first_us) / 1e6:6.1f}s  {name}")
    if modes:
        print("\nmode changes:")
        for us, name in modes:
            print(f"  t={(us - first_us) / 1e6:6.1f}s  {name}")
    interesting = [
        m
        for m in msgs
        if any(
            k in m[1]
            for k in ("EKF", "failsafe", "Failsafe", "Motor", "calibrat", "Crash", "thrust")
        )
    ]
    if interesting:
        print("\nnotable messages:")
        for us, text in interesting[-15:]:
            print(f"  t={(us - first_us) / 1e6:6.1f}s  {text}")

    if want_csv:
        # merge per-timestamp records into one row per log tick
        series = {}
        for r in rows:
            if r["us"] is None:
                continue
            slot = series.setdefault(r["us"], {})
            slot.update({k: v for k, v in r.items() if k not in ("us", "type")})
        out = os.path.splitext(path)[0] + "-timeseries.csv"
        with open(out, "w") as fh:
            fh.write("t_s,roll,pitch,thr,alt,c1,c2,c3,c4,volt,curr\n")
            for us in sorted(series):
                s = series[us]
                cols = ",".join(
                    ""
                    if s.get(k) is None
                    else f"{s[k]:.4f}"
                    if isinstance(s.get(k), float)
                    else str(s.get(k))
                    for k in ("roll", "pitch", "thr", "alt", "c1", "c2", "c3", "c4", "volt", "curr")
                )
                fh.write(f"{(us - first_us) / 1e6:.3f},{cols}\n")
        print(f"\ncsv: {out}")
    return 0


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="download + diagnose a dataflash log")
    p.add_argument("logfile", nargs="?", help=".bin log to analyse")
    p.add_argument(
        "--download", action="store_true", help="download the newest log from /dev/ttyACM0"
    )
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--out", default="runs/logs")
    p.add_argument("--csv", action="store_true", help="also write a time-series CSV")
    args = p.parse_args(argv)

    path = args.logfile
    if args.download:
        path = download_newest(args.port, args.out)
    if not path:
        p.error("give a logfile or --download")
    return analyse(path, args.csv)


if __name__ == "__main__":
    sys.exit(main())
