#!/usr/bin/env python3
"""Generate a synthetic clip with a moving target, for offline tracker tests.

python tools/make_test_video.py /tmp/opencode/synthetic.mp4          # 240 frames
python tools/make_test_video.py /tmp/opencode/synthetic.mp4 2400     # longer demo
"""

from __future__ import annotations

import math
import sys

import cv2
import numpy as np

W, H, FPS, N = 640, 480, 30, 240


def main(path: str = "/tmp/opencode/synthetic.mp4", frames: int = N) -> None:
    writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
    if not writer.isOpened():
        raise SystemExit("cannot open writer")

    rng = np.random.default_rng(7)
    background = rng.integers(40, 90, size=(H, W, 3), dtype=np.uint8)
    for f in range(frames):
        frame = background.copy()
        phase = 2 * math.pi * f / N
        cx = W / 2 + (W / 2 - 90) * math.sin(phase)
        cy = H / 2 + 70 * math.sin(2 * phase)
        cv2.circle(frame, (int(cx), int(cy)), 26, (30, 30, 210), -1, cv2.LINE_AA)
        cv2.circle(frame, (int(cx), int(cy)), 26, (240, 240, 240), 1, cv2.LINE_AA)
        writer.write(frame)
    writer.release()
    print(f"wrote {path} ({frames} frames)")


if __name__ == "__main__":
    main(
        sys.argv[1] if len(sys.argv) > 1 else "/tmp/opencode/synthetic.mp4",
        int(sys.argv[2]) if len(sys.argv) > 2 else N,
    )
