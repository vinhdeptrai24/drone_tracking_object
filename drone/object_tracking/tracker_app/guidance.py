"""Turn a tracked bounding box into a guidance command.

Two levels of output:

* ``TargetError`` – pure image-space numbers (normalised offsets, apparent size).
  Useful for logging/analysis even if the drone is not being commanded.
* ``ControlCommand`` – yaw-rate + forward-velocity setpoints, produced by a
  simple proportional controller with a dead-band. These map directly onto a
  MAVLink velocity setpoint (see :mod:`tracker_app.mavlink_out`).

Keeping the controller trivially simple is deliberate: for a first working
system a P controller with rate limits is much easier to validate (and defend
in a thesis) than anything adaptive.
"""

from __future__ import annotations

from dataclasses import dataclass

from .objecttracker import BBox, bbox_center, frame_center


@dataclass
class GuidanceConfig:
    deadband: float = 0.06          # fraction of half-width/height ignored
    yaw_gain: float = 45.0          # deg/s of yaw per unit normalised error
    max_yaw_rate: float = 30.0      # deg/s, hard limit
    forward_gain: float = 0.8       # m/s per unit size error
    max_forward: float = 0.6        # m/s
    desired_height_frac: float = 0.30   # target bbox height / frame height
    invert_yaw: bool = False        # flip if your camera/airframe needs it


@dataclass
class TargetError:
    err_x: float          # -1 (left edge) .. +1 (right edge)
    err_y: float          # -1 (top) .. +1 (bottom)
    cx: float
    cy: float
    size_frac: float      # bbox height as a fraction of frame height
    active: bool          # outside dead-band?


@dataclass
class ControlCommand:
    yaw_rate: float       # deg/s, positive = clockwise (MAVLink convention)
    forward: float        # m/s, positive = forward
    vertical: float = 0.0  # m/s, unused for now
    active: bool = False


class Guidance:
    def __init__(self, cfg: GuidanceConfig | None = None) -> None:
        self.cfg = cfg or GuidanceConfig()

    def error(self, bbox: BBox | None, frame) -> TargetError:
        h, w = frame.shape[:2]
        fcx, fcy = frame_center(frame)
        if bbox is None:
            return TargetError(0.0, 0.0, fcx, fcy, 0.0, False)

        cx, cy = bbox_center(bbox)
        err_x = (cx - fcx) / (w / 2.0)
        err_y = (cy - fcy) / (h / 2.0)
        size_frac = bbox[3] / float(h)
        active = abs(err_x) > self.cfg.deadband or abs(err_y) > self.cfg.deadband
        return TargetError(err_x, err_y, cx, cy, size_frac, active)

    def command(self, err: TargetError, tracking: bool) -> ControlCommand:
        if not tracking:
            return ControlCommand(0.0, 0.0)

        ex = 0.0 if abs(err.err_x) <= self.cfg.deadband else err.err_x
        yaw = self.cfg.yaw_gain * ex
        if self.cfg.invert_yaw:
            yaw = -yaw
        yaw = max(-self.cfg.max_yaw_rate, min(self.cfg.max_yaw_rate, yaw))

        # Distance hold: too small on screen -> move forward.
        size_err = self.cfg.desired_height_frac - err.size_frac
        fwd = 0.0
        if abs(size_err) > 0.05:
            fwd = self.cfg.forward_gain * size_err
        fwd = max(-self.cfg.max_forward, min(self.cfg.max_forward, fwd))

        return ControlCommand(yaw_rate=yaw, forward=fwd, active=err.active or abs(fwd) > 1e-3)
