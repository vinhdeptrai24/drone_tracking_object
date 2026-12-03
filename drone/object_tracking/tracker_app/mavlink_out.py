"""Optional MAVLink output: visual servoing in GUIDED mode.

SAFETY
------
* ``dry_run`` is the default: nothing is transmitted, commands are only logged.
* Even with ``dry_run=False`` a command is dropped unless the vehicle reports
  GUIDED mode *and* armed. That prevents the tracker from silently changing
  modes on a disarmed or manually flown aircraft.
* Frames are body-relative: +x forward, +y right, +z down (MAV_FRAME_BODY_NED),
  with yaw held fixed and only yaw-rate commanded.
"""

from __future__ import annotations

import time
from dataclasses import dataclass

# MAVLink set_position_target_local_ned type_mask bits
_IGNORE_POS = 0b111            # x, y, z
_IGNORE_ACC = 0b111000         # vx, vy, vz   (bits 6..8)
_IGNORE_FORCE = 0b1000000000   # bit 9
_IGNORE_YAW = 0b10000000000    # bit 10
VELOCITY_YAW_RATE_MASK = _IGNORE_POS | _IGNORE_ACC | _IGNORE_FORCE | _IGNORE_YAW

GUIDED_MODE = 4  # ArduCopter custom_mode for GUIDED


@dataclass
class SentCommand:
    t: float
    yaw_rate: float
    forward: float
    sent: bool
    reason: str = ""


class MavlinkLink:
    def __init__(
        self,
        url: str,
        source_system: int = 250,
        source_component: int = 190,
        dry_run: bool = True,
        send_hz: float = 10.0,
    ) -> None:
        self.url = url
        self.source_system = source_system
        self.source_component = source_component
        self.dry_run = dry_run
        self.period = 1.0 / send_hz
        self._last_send = 0.0
        self._last_hb = 0.0
        self._conn = None
        self.history: list[SentCommand] = []

    # ------------------------------------------------------------------ setup
    def connect(self) -> "MavlinkLink":
        try:
            from pymavlink import mavutil  # lazy: only needed when --mavlink is used
        except ImportError:
            raise SystemExit(
                "pymavlink is not installed for this interpreter.\n"
                "use the project venv:  ./.venv/bin/python run.py ... \n"
                "or:  source .venv/bin/activate"
            )

        self._mavutil = mavutil
        self._conn = mavutil.mavlink_connection(
            self.url, source_system=self.source_system, source_component=self.source_component
        )
        # Do not block the tracker if the autopilot is not talking yet; we keep
        # sending heartbeats and the first send() will simply be dropped.
        try:
            self._conn.wait_heartbeat(timeout=3)
        except Exception:
            print(f"warning: no heartbeat yet on {self.url}")
        self._heartbeat()
        return self

    def _heartbeat(self) -> None:
        m = self._mavutil.mavlink
        self._conn.mav.heartbeat_send(m.MAV_TYPE_GCS, m.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        self._last_hb = time.time()

    # ------------------------------------------------------------------ state
    def vehicle_state(self) -> tuple[int, bool]:
        """(custom_mode, armed) from the latest heartbeat."""
        hb = self._conn.wait_heartbeat(timeout=2) if self._conn else None
        if hb is None:
            return -1, False
        return hb.custom_mode, bool(hb.base_mode & 0x80)

    # ------------------------------------------------------------------ send
    def send(self, yaw_rate: float, forward: float, vertical: float = 0.0) -> SentCommand:
        now = time.time()
        if now - self._last_hb > 1.0:
            self._heartbeat()

        if self.dry_run:
            cmd = SentCommand(now, yaw_rate, forward, False, "dry-run")
            self.history.append(cmd)
            return cmd

        if now - self._last_send < self.period:
            return SentCommand(now, yaw_rate, forward, False, "rate-limited")

        mode, armed = self.vehicle_state()
        if not armed:
            cmd = SentCommand(now, yaw_rate, forward, False, "not armed")
            self.history.append(cmd)
            return cmd
        if mode != GUIDED_MODE:
            cmd = SentCommand(now, yaw_rate, forward, False, f"mode {mode} != GUIDED")
            self.history.append(cmd)
            return cmd

        m = self._mavutil.mavlink
        self._conn.mav.set_position_target_local_ned_send(
            0,                                    # time_boot_ms
            self._conn.target_system,
            self._conn.target_component,
            m.MAV_FRAME_BODY_NED,
            VELOCITY_YAW_RATE_MASK,
            0.0, 0.0, 0.0,                        # position (ignored)
            float(forward), 0.0, float(vertical),  # velocity NED (body)
            0.0, 0.0, 0.0,                        # acceleration (ignored)
            0.0,                                  # yaw (ignored)
            float(yaw_rate * 3.141592653589793 / 180.0),  # yaw rate: deg/s -> rad/s
        )
        self._last_send = now
        cmd = SentCommand(now, yaw_rate, forward, True, "sent")
        self.history.append(cmd)
        return cmd

    def close(self) -> None:
        if self._conn is not None:
            self._conn.close()
            self._conn = None
