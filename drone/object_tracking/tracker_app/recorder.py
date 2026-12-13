"""CSV + video logging.

Every frame of a run writes one CSV row, so the tracking performance can be
analysed offline (that is usually what a thesis chapter needs: error vs time,
frames tracked, target loss events).
"""

from __future__ import annotations

import csv
import os
import time
from dataclasses import asdict, dataclass


@dataclass
class FrameRecord:
    t: float
    frame: int
    state: str
    cx: float
    cy: float
    err_x: float
    err_y: float
    size_frac: float
    yaw_rate: float
    forward: float
    fps: float


class Recorder:
    def __init__(self, out_dir: str, video_fps: float = 20.0, write_video: bool = True) -> None:
        os.makedirs(out_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d-%H%M%S")
        self.csv_path = os.path.join(out_dir, f"track-{stamp}.csv")
        self.video_path = os.path.join(out_dir, f"track-{stamp}.mp4") if write_video else None
        self._csv = open(self.csv_path, "w", newline="")  # noqa: SIM115 - kept open for the run
        self._writer = csv.DictWriter(
            self._csv, fieldnames=list(asdict(FrameRecord(0, 0, "", 0, 0, 0, 0, 0, 0, 0, 0)))
        )
        self._writer.writeheader()
        self._video = None
        self._video_fps = video_fps

    def log(self, rec: FrameRecord) -> None:
        self._writer.writerow(asdict(rec))
        self._csv.flush()

    def video(self, frame) -> None:
        if self.video_path is None:
            return
        if self._video is None:
            import cv2

            h, w = frame.shape[:2]
            self._video = cv2.VideoWriter(
                self.video_path, cv2.VideoWriter_fourcc(*"mp4v"), self._video_fps, (w, h)
            )
        self._video.write(frame)

    def close(self) -> None:
        self._csv.close()
        if self._video is not None:
            self._video.release()
            self._video = None


class Stats:
    def __init__(self) -> None:
        self.frames = 0
        self.tracked = 0
        self.lost_events = 0
        self.sum_abs_err_x = 0.0
        self.sum_abs_err_y = 0.0
        self._prev_state = "IDLE"
        self.t0 = time.time()

    def add(self, state: str, err_x: float, err_y: float) -> None:
        self.frames += 1
        if state == "TRACKING":
            self.tracked += 1
            self.sum_abs_err_x += abs(err_x)
            self.sum_abs_err_y += abs(err_y)
        if state == "LOST" and self._prev_state != "LOST":
            self.lost_events += 1
        self._prev_state = state

    def note_lost(self) -> None:
        """Count a target loss that is handled before ``add`` sees a LOST frame
        (run.py goes straight back to browse mode)."""
        if self._prev_state != "LOST":
            self.lost_events += 1
        self._prev_state = "LOST"

    def summary(self) -> str:
        dur = max(1e-6, time.time() - self.t0)
        pct = 100.0 * self.tracked / max(1, self.frames)
        fx = self.sum_abs_err_x / max(1, self.tracked)
        fy = self.sum_abs_err_y / max(1, self.tracked)
        return (
            f"frames={self.frames} ({self.frames / dur:.1f} fps)  "
            f"tracked={pct:.1f}%  lost_events={self.lost_events}  "
            f"mean|err_x|={fx:.3f}  mean|err_y|={fy:.3f}"
        )
