#!/usr/bin/env python3
"""Verify the flight-mode switch actually selects the modes you think it does.

ArduPilot maps a 6-position switch to FLTMODE1..FLTMODE6 using fixed PWM bands:

    <1231         -> FLTMODE1     (slot 1)
    1231..1360    -> FLTMODE2
    1361..1490    -> FLTMODE3
    1491..1620    -> FLTMODE4
    1621..1749    -> FLTMODE5
    >=1750        -> FLTMODE6

A normal 3-position switch only ever hits slots **1, 4 and 6**, so settings placed
in FLTMODE2/3/5 never apply — which is the classic reason "my Loiter switch does
nothing".

Usage
-----
    python tools/switch_check.py              # one-shot snapshot
    python tools/switch_check.py --scan 30    # flip the switch through all
                                              # positions within 30 s, then
                                              # report the verified map
    python tools/switch_check.py --watch      # live table until Ctrl-C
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
        "    ./.venv/bin/python tools/switch_check.py ...\n"
        "or activate it first:\n"
        "    source .venv/bin/activate\n"
    )
    raise SystemExit(2) from None


MODES = {
    0: "STABILIZE",
    1: "ACRO",
    2: "ALT_HOLD",
    3: "AUTO",
    4: "GUIDED",
    5: "LOITER",
    6: "RTL",
    7: "CIRCLE",
    9: "LAND",
    11: "DRIFT",
    13: "SPORT",
    14: "FLIP",
    15: "AUTOTUNE",
    16: "POSHOLD",
    17: "BRAKE",
    18: "THROW",
    19: "AVOID_ADSB",
    20: "GUIDED_NOGPS",
    21: "SMART_RTL",
    22: "FLOWHOLD",
    23: "FOLLOW",
    24: "ZIGZAG",
    25: "SYSTEMID",
    26: "AUTOROTATE",
    27: "AUTO_RTL",
}

# ArduPilot RC_Channel::read_6pos_switch thresholds
BANDS = [(1231, 1), (1361, 2), (1491, 3), (1621, 4), (1750, 5)]


def band(pwm: int) -> int:
    """Return the 1-based flight-mode slot for a switch PWM value."""
    for limit, slot in BANDS:
        if pwm < limit:
            return slot
    return 6


def mode_name(num: int) -> str:
    return MODES.get(num, f"mode {num}")


class Link:
    def __init__(self, port: str) -> None:
        self.m = mavutil.mavlink_connection(
            port, baud=115200, source_system=255, source_component=190
        )
        self.m.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
        )
        self.m.wait_heartbeat(timeout=20)
        self.m.mav.request_data_stream_send(
            self.m.target_system, self.m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1
        )

    def param(self, name: str):
        for _ in range(4):
            self.m.mav.param_request_read_send(
                self.m.target_system, self.m.target_component, name.encode(), -1
            )
            t0 = time.time()
            while time.time() - t0 < 1.2:
                msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.3)
                if msg and msg.param_id.split("\x00")[0] == name:
                    return msg.param_value
        return None

    def sample(self):
        """Latest (switch_pwm, flight_mode) seen; None values if not available."""
        pwm = None
        mode = None
        t0 = time.time()
        while time.time() - t0 < 1.0:
            msg = self.m.recv_match(blocking=True, timeout=0.2)
            if not msg:
                continue
            if msg.get_type() == "RC_CHANNELS":
                pwm = msg
            elif msg.get_type() == "HEARTBEAT" and msg.get_srcSystem() == self.m.target_system:
                mode = msg.custom_mode
        return pwm, mode


def channel_value(pwm_msg, ch: int):
    if pwm_msg is None:
        return None
    v = getattr(pwm_msg, f"chan{ch}_raw", 0)
    return v or None


def print_map(link: Link, ch: int, fltmodes: dict[int, float], current: int | None) -> None:
    print(f"mode switch channel: CH{ch}")
    print("  slot  PWM band        FLTMODE   mode")
    bands = [
        (1, "  <1231"),
        (2, "1231-1360"),
        (3, "1361-1490"),
        (4, "1491-1620"),
        (5, "1621-1749"),
        (6, " >=1750"),
    ]
    for slot, text in bands:
        val = fltmodes.get(slot)
        name = mode_name(int(val)) if val is not None else "?"
        mark = ""
        if val is not None and val == 0 and slot in (2, 3, 5):
            mark = "  (unreachable on a 3-pos switch)"
        if slot in (1, 4, 6):
            mark = "  <- reachable"
        print(f"  {slot}     {text:<15} {name:<10}{mark}")
    if current is not None:
        print(
            f"\ncurrent switch -> slot {band(current)} (PWM {current}) -> FLTMODE{band(current)} "
            f"= {mode_name(int(fltmodes.get(band(current), -1)))}"
        )


def scan(link: Link, ch: int, fltmodes: dict[int, float], seconds: float) -> int:
    print(f"scanning for {seconds:.0f}s — flip the mode switch through EVERY position,")
    print("holding each one for about 2 seconds...\n", flush=True)
    observed: dict[int, set[int]] = {}
    last_pwm = None
    t0 = time.time()
    while time.time() - t0 < seconds:
        pwm_msg, mode = link.sample()
        pwm = channel_value(pwm_msg, ch)
        if pwm is None:
            continue
        slot = band(pwm)
        if last_pwm is None or abs(pwm - last_pwm) > 60:
            last_pwm = pwm
            if mode is not None:
                observed.setdefault(slot, set()).add(mode)
                print(
                    f"  t={time.time() - t0:4.1f}s  PWM={pwm:4d}  slot {slot}  FC mode = {mode_name(mode)}",
                    flush=True,
                )

    print("\nverified switch map:")
    ok = True
    for slot in sorted(observed):
        expected = fltmodes.get(slot)
        modes = observed[slot]
        exp_name = mode_name(int(expected)) if expected is not None else "?"
        seen = ", ".join(mode_name(m) for m in sorted(modes))
        match = expected is not None and modes == {int(expected)}
        print(
            f"  slot {slot}: expected {exp_name:<10} -> observed {seen:<10} "
            + ("OK" if match else "MISMATCH")
        )
        ok &= match

    reachable = set(observed)
    if reachable and reachable != {1, 4, 6}:
        print(
            f"  note: observed slots {sorted(reachable)} — a 3-position switch normally uses 1/4/6"
        )
    print("\nRESULT:", "switch map verified" if ok else "MISMATCH — fix FLTMODE params")
    return 0 if ok else 1


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="verify the flight-mode switch")
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument(
        "--scan",
        type=float,
        default=0.0,
        metavar="SECONDS",
        help="record every switch position for this long, then verify",
    )
    p.add_argument("--watch", action="store_true", help="live table until Ctrl-C")
    args = p.parse_args(argv)

    link = Link(args.port)
    ch_val = link.param("FLTMODE_CH")
    ch = int(ch_val) if ch_val else 6
    fltmodes = {i: link.param(f"FLTMODE{i}") for i in range(1, 7)}
    tko = link.param("PILOT_TKO_ALT_M")

    print_map(link, ch, fltmodes, None)
    print(f"\npilot takeoff altitude: {tko} m" if tko is not None else "")

    if args.scan > 0:
        return scan(link, ch, fltmodes, args.scan)

    if args.watch:
        print("\nlive (Ctrl-C to stop):")
        last_mismatch = None
        try:
            while True:
                pwm_msg, mode = link.sample()
                pwm = channel_value(pwm_msg, ch)
                if pwm is None or mode is None:
                    continue
                slot = band(pwm)
                expected = fltmodes.get(slot)
                exp_name = mode_name(int(expected)) if expected is not None else "?"
                ok = expected is not None and int(expected) == mode
                line = (
                    f"  PWM={pwm:4d}  slot {slot}  expected {exp_name:<10} "
                    f"actual {mode_name(mode):<10} " + ("OK" if ok else "MISMATCH")
                )
                if line != last_mismatch:
                    print(line, flush=True)
                    last_mismatch = line
        except KeyboardInterrupt:
            return 0

    pwm_msg, mode = link.sample()
    pwm = channel_value(pwm_msg, ch)
    print()
    if pwm is None:
        print("no RC input — transmitter off?")
        return 1
    slot = band(pwm)
    expected = fltmodes.get(slot)
    exp_name = mode_name(int(expected)) if expected is not None else "?"
    actual = mode_name(mode) if mode is not None else "?"
    ok = expected is not None and mode is not None and int(expected) == mode
    print(
        f"now: PWM={pwm} slot {slot} -> expected {exp_name}, actual {actual} "
        + ("OK" if ok else "MISMATCH")
    )
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
