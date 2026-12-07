#!/usr/bin/env python3
"""Offline self-test: verifies OpenCV + the tracker + the guidance signs.

Run this first on any new machine (especially the Pi) before pointing a camera
at anything:

    python tools/selftest.py

Prints PASS/FAIL and exits non-zero on failure.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tracker_app.guidance import Guidance
from tracker_app.objecttracker import ObjectTracker

W, H, N = 640, 480, 120
RADIUS, START = 26, (294, 214, 52, 52)


def scene(frame_idx: int, background: np.ndarray):
    frame = background.copy()
    phase = 2 * math.pi * frame_idx / N
    cx = W / 2 + (W / 2 - 90) * math.sin(phase)
    cy = H / 2 + 70 * math.sin(2 * phase)
    cv2.circle(frame, (int(cx), int(cy)), RADIUS, (30, 30, 210), -1, cv2.LINE_AA)
    cv2.circle(frame, (int(cx), int(cy)), RADIUS, (240, 240, 240), 1, cv2.LINE_AA)
    return frame, cx, cy


def main() -> int:
    rng = np.random.default_rng(7)
    background = rng.integers(40, 90, size=(H, W, 3), dtype=np.uint8)

    tracker = ObjectTracker("csrt")
    guidance = Guidance()
    ok_all = True

    frame, cx, _ = scene(0, background)
    tracker.init(frame, START)

    errs, states = [], set()
    for i in range(1, N):
        frame, cx, _ = scene(i, background)
        state, box = tracker.update(frame)
        states.add(state.value)
        if box:
            err = guidance.error(box, frame)
            errs.append(abs(err.cx - cx))

    mean_err = sum(errs) / max(1, len(errs))
    tracked = states == {"TRACKING"}

    print(f"tracker      : {'PASS' if tracked else 'FAIL'}  states={sorted(states)}")
    print(
        f"accuracy     : mean centroid error {mean_err:.2f} px "
        f"({'PASS' if mean_err < 5.0 else 'FAIL'})"
    )
    ok_all &= tracked and mean_err < 5.0

    # Sign convention: target to the right must give positive (clockwise) yaw.
    right_box = (W - 120, H // 2 - 25, 60, 50)
    left_box = (60, H // 2 - 25, 60, 50)
    cmd_r = guidance.command(guidance.error(right_box, frame), tracking=True)
    cmd_l = guidance.command(guidance.error(left_box, frame), tracking=True)
    sign_ok = cmd_r.yaw_rate > 0 and cmd_l.yaw_rate < 0
    print(
        f"yaw signs    : right={cmd_r.yaw_rate:+.1f} deg/s left={cmd_l.yaw_rate:+.1f} deg/s "
        f"({'PASS' if sign_ok else 'FAIL — use --invert-yaw'})"
    )
    ok_all &= sign_ok

    # A target far away on screen should command forward motion.
    small_box = (W // 2 - 20, H // 2 - 20, 40, 40)
    fwd = guidance.command(guidance.error(small_box, frame), tracking=True).forward
    print(
        f"approach     : small target -> forward={fwd:+.2f} m/s ({'PASS' if fwd > 0 else 'FAIL'})"
    )
    ok_all &= fwd > 0

    print("RESULT:", "PASS" if ok_all else "FAIL")
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
