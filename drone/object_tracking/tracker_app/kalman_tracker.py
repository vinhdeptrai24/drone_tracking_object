"""Kalman filter for smoothing and predicting the tracked target's centroid.

Why Kalman here
---------------
The raw CSRT bounding-box centroid is noisy: camera shake, motion blur and
CSRT's own drift all add jitter.  When that noisy signal goes straight into the
P-controller, the drone oscillates.  A Kalman filter with a constant-velocity
model:

* smooths frame-to-frame jitter  → drone moves more steadily
* predicts position 1–2 frames ahead  → less lag when target accelerates
* holds a plausible position during brief occlusion (target hidden 1-3 frames)
  → drone doesn't jerk when it regains tracking

State vector:  x = [cx, cy, vx, vy]  (centroid + velocity, pixels/frame)
Measurement:   z = [cx, cy]           (centroid of CSRT or YOLO bbox)

Constant-velocity process model:
    x_{k+1} = F · x_k + noise
    z_k     = H · x_k + noise

Usage
-----
    kf = KalmanBoxTracker(initial_bbox)
    kf.register(frame_bbox)   # update with current measurement
    smooth_bbox = kf.smooth_bbox(raw_bbox)  # use this for guidance
    cx, cy = kf.predict_center()            # predict for next frame
"""

from __future__ import annotations

from typing import Tuple

import numpy as np

BBox = Tuple[int, int, int, int]  # x, y, w, h


def _center(bbox: BBox) -> tuple[float, float]:
    x, y, w, h = bbox
    return x + w / 2.0, y + h / 2.0


class KalmanBoxTracker:
    """
    Single-target constant-velocity Kalman filter.

    Parameters
    ----------
    dt          : seconds per frame (default 1/30)
    process_std : std-dev of acceleration noise (pixels/frame²)
    meas_std    : std-dev of centroid measurement noise (pixels)
    """

    def __init__(
        self,
        bbox: BBox,
        dt: float = 1 / 30,
        process_std: float = 5.0,
        meas_std: float = 3.0,
    ) -> None:
        self.dt = dt

        # ── state transition: constant-velocity model ──────────────────────
        self.F = np.array(
            [
                [1, 0, dt, 0],
                [0, 1, 0, dt],
                [0, 0, 1, 0],
                [0, 0, 0, 1],
            ],
            dtype=float,
        )

        # ── measurement matrix: observe only position ──────────────────────
        self.H = np.array(
            [[1, 0, 0, 0], [0, 1, 0, 0]],
            dtype=float,
        )

        # ── noise covariances ──────────────────────────────────────────────
        q = process_std**2
        self._q = q
        self.Q = np.diag([q * dt**2, q * dt**2, q, q])  # process noise
        r = meas_std**2
        self.R = np.diag([r, r])  # measurement noise

        # ── initial state ──────────────────────────────────────────────────
        cx, cy = _center(bbox)
        self.x = np.array([[cx], [cy], [0.0], [0.0]], dtype=float)

        # Initial covariance: high for velocity (unknown), low for position
        self.P = np.diag([r, r, 1000.0, 1000.0])

        # diagnostics
        self.age = 0  # total frames seen
        self.hits = 1  # measurement updates received
        self.frames_since_hit = 0  # frames since last measurement update

    # ---------------------------------------------------------------- public
    def set_dt(self, dt: float) -> None:
        """Use the measured interval (seconds) since the previous frame.

        The loop on a Pi runs at 3-8 FPS, not at the camera's nominal 30 FPS,
        so a fixed ``dt`` would mis-scale the px/s velocity estimate.
        """
        dt = min(max(float(dt), 1e-3), 1.0)
        if dt == self.dt:
            return
        self.dt = dt
        self.F[0, 2] = dt
        self.F[1, 3] = dt
        q = self._q
        self.Q = np.diag([q * dt**2, q * dt**2, q, q])

    def predict(self) -> tuple[float, float]:
        """Advance state one frame; return predicted (cx, cy)."""
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q
        self.age += 1
        self.frames_since_hit += 1
        return float(self.x[0, 0]), float(self.x[1, 0])

    def update(self, bbox: BBox) -> tuple[float, float]:
        """
        Incorporate a new measurement; return corrected (cx, cy).

        Call once per frame when CSRT (or YOLO) gives a valid box. If
        ``predict()`` has not yet been called for this frame step, a prediction
        step is performed automatically so position-velocity cross-covariance
        is updated properly.
        """
        if self.frames_since_hit == 0:
            self.predict()

        cx, cy = _center(bbox)
        z = np.array([[cx], [cy]], dtype=float)

        S = self.H @ self.P @ self.H.T + self.R  # innovation cov
        K = self.P @ self.H.T @ np.linalg.inv(S)  # Kalman gain
        y = z - self.H @ self.x  # innovation

        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ self.H) @ self.P

        self.hits += 1
        self.frames_since_hit = 0
        return float(self.x[0, 0]), float(self.x[1, 0])

    def smooth_bbox(self, raw_bbox: BBox) -> BBox:
        """
        Return a bbox with the Kalman-smoothed centroid but original w/h.

        Use this in place of the raw CSRT bbox for guidance.
        """
        _, _, w, h = raw_bbox
        cx = float(self.x[0, 0])
        cy = float(self.x[1, 0])
        x = int(round(cx - w / 2))
        y = int(round(cy - h / 2))
        return (x, y, w, h)

    def predict_bbox(self, last_wh: tuple[int, int]) -> BBox:
        """
        Predict next-frame bbox from current state/velocity estimate.
        Used when CSRT has lost the target (brief occlusion).
        """
        w, h = last_wh
        step_dt = self.dt if self.frames_since_hit == 0 else 0.0
        cx = float(self.x[0, 0]) + float(self.x[2, 0]) * step_dt
        cy = float(self.x[1, 0]) + float(self.x[3, 0]) * step_dt
        x = int(round(cx - w / 2))
        y = int(round(cy - h / 2))
        return (x, y, w, h)

    def reset(self, bbox: BBox) -> None:
        """Re-initialise after re-acquisition (keep velocity estimate)."""
        cx, cy = _center(bbox)
        # keep velocity from previous state; reset only position
        self.x[0, 0] = cx
        self.x[1, 0] = cy
        self.P[0, 0] = self.R[0, 0]
        self.P[1, 1] = self.R[1, 1]
        self.hits += 1
        self.frames_since_hit = 0

    @property
    def velocity(self) -> tuple[float, float]:
        return float(self.x[2, 0]), float(self.x[3, 0])

    @property
    def center(self) -> tuple[float, float]:
        return float(self.x[0, 0]), float(self.x[1, 0])
