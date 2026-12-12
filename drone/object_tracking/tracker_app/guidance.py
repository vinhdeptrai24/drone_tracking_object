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

Forward/backward distance estimation
-------------------------------------
Without a depth sensor, apparent box height relative to frame height is used
as a distance proxy.  The desired_height_frac is set once when the operator
selects the target (via ``set_target_reference``), locking in the selection
distance as the goal.  An EMA filter smooths the raw size measurement to
prevent oscillation.
"""

from __future__ import annotations

from dataclasses import dataclass

from .objecttracker import BBox, bbox_center, frame_center


@dataclass
class GuidanceConfig:
    """Configuration parameters for proportional visual-servoing guidance."""

    deadband: float = 0.06  # fraction of half-width/height ignored
    yaw_gain: float = 45.0  # deg/s of yaw per unit normalised error
    max_yaw_rate: float = 30.0  # deg/s, hard limit
    forward_gain: float = 0.8  # m/s per unit size error
    max_forward: float = 0.3  # m/s, hard limit (conservative for the first flights)
    desired_height_frac: float = 0.30  # target bbox height / frame height
    invert_yaw: bool = False  # flip if your camera/airframe needs it
    size_ema_alpha: float = 0.15  # EMA smoothing for size_frac (lower = smoother)
    fwd_deadband: float = 0.05  # size error deadband before commanding forward


@dataclass
class TargetError:
    err_x: float  # -1 (left edge) .. +1 (right edge)
    err_y: float  # -1 (top) .. +1 (bottom)
    cx: float
    cy: float
    size_frac: float  # bbox height as a fraction of frame height (smoothed)
    active: bool  # outside dead-band?


@dataclass
class ControlCommand:
    yaw_rate: float  # deg/s, positive = clockwise (MAVLink convention)
    forward: float  # m/s, positive = forward
    vertical: float = 0.0  # m/s, unused for now
    active: bool = False


class Guidance:
    def __init__(self, cfg: GuidanceConfig | None = None) -> None:
        self.cfg = cfg or GuidanceConfig()
        self._desired_frac: float = self.cfg.desired_height_frac
        self._size_ema: float | None = None  # smoothed size, init on first obs

    def set_target_reference(self, bbox: BBox, frame) -> None:
        """Call once when the operator selects a new target.

        Records the apparent box height at selection time as the desired
        distance reference, so the drone holds that distance regardless of
        how close or far the selection was made.
        """
        if frame is None or frame.ndim < 2 or frame.shape[0] <= 0:
            return
        if bbox is None or bbox[2] <= 0 or bbox[3] <= 0:
            return
        h = frame.shape[0]
        frac = bbox[3] / float(h)
        # Clamp to a sensible range so an accidental close/far click doesn't
        # lock in an impossible setpoint.
        self._desired_frac = max(0.10, min(0.80, frac))
        self._size_ema = self._desired_frac  # seed the EMA filter at the initial observation

    def reset(self) -> None:
        """Call when the tracker resets to browse mode."""
        self._desired_frac = self.cfg.desired_height_frac
        self._size_ema = None

    def error(self, bbox: BBox | None, frame) -> TargetError:
        """Compute normalised horizontal/vertical centroid error and apparent size."""
        if frame is None or frame.ndim < 2:
            return TargetError(0.0, 0.0, 0.0, 0.0, 0.0, False)
        h, w = frame.shape[:2]
        if h <= 0 or w <= 0:
            return TargetError(0.0, 0.0, 0.0, 0.0, 0.0, False)

        fcx, fcy = frame_center(frame)
        if bbox is None or bbox[2] <= 0 or bbox[3] <= 0:
            return TargetError(0.0, 0.0, fcx, fcy, 0.0, False)

        cx, cy = bbox_center(bbox)
        err_x = max(-1.0, min(1.0, (cx - fcx) / (w / 2.0)))
        err_y = max(-1.0, min(1.0, (cy - fcy) / (h / 2.0)))

        raw_frac = max(0.0, min(1.0, bbox[3] / float(h)))
        # EMA smoothing: seed on first observation
        if self._size_ema is None:
            self._size_ema = raw_frac
        else:
            a = self.cfg.size_ema_alpha
            self._size_ema = a * raw_frac + (1 - a) * self._size_ema
        size_frac = self._size_ema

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

        # Distance hold using reference size captured at selection time.
        size_err = self._desired_frac - err.size_frac
        fwd = 0.0
        if abs(size_err) > self.cfg.fwd_deadband:
            fwd = self.cfg.forward_gain * size_err
        fwd = max(-self.cfg.max_forward, min(self.cfg.max_forward, fwd))

        return ControlCommand(yaw_rate=yaw, forward=fwd, active=err.active or abs(fwd) > 1e-3)
