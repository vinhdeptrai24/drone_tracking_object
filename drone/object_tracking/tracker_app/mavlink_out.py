"""Optional MAVLink output: visual servoing in GUIDED mode.

SAFETY
------
* ``dry_run`` is the default: nothing is transmitted, commands are only logged.
* Even with ``dry_run=False`` a command is dropped unless the vehicle reports
  GUIDED mode *and* armed within ``hb_timeout`` seconds. That prevents the
  tracker from silently commanding a disarmed, manually flown, or disconnected
  aircraft.
* Frames are body-relative: +x forward, +y right, +z down (MAV_FRAME_BODY_NED),
  with yaw held fixed and only yaw-rate commanded.
* When the target is lost or the link closes, a zero-velocity hover command
  (vx=0, vy=0, vz=0, yaw_rate=0) is transmitted immediately (bypassing the
  normal rate limit if the previous command was non-zero) so the vehicle never
  coasts on stale velocity vectors.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from collections import deque
from dataclasses import dataclass

logger = logging.getLogger(__name__)

# MAVLink SET_POSITION_TARGET_LOCAL_NED type_mask bits (1 = ignore field):
#   bits 0..2 : X, Y, Z position ignore       (1 | 2 | 4 = 7)
#   bits 3..5 : VX, VY, VZ velocity ignore    (8 | 16 | 32 = 56) -> 0 (USED)
#   bits 6..8 : AX, AY, AZ accel ignore       (64 | 128 | 256 = 448)
#   bit 9     : FORCE_SET (512)               -> MUST be 0 (not force control)
#   bit 10    : YAW ignore                    (1024)
#   bit 11    : YAW_RATE ignore               (2048) -> 0 (USED)
_IGNORE_POS = 0b000000000111  # bits 0..2 (7)
_IGNORE_ACC = 0b000111000000  # bits 6..8 (448)
_IGNORE_YAW = 0b010000000000  # bit 10 (1024)
VELOCITY_YAW_RATE_MASK = _IGNORE_POS | _IGNORE_ACC | _IGNORE_YAW  # 1479 (0x05C7)

GUIDED_MODE = 4  # ArduCopter custom_mode for GUIDED
DEFAULT_MAVLINK_BAUD = 115200
DEFAULT_SEND_HZ = 10.0
DEFAULT_HB_TIMEOUT_S = 3.0
DEFAULT_MAX_HISTORY = 1000
_MAV_TYPE_GCS = 6
_MAV_MODE_FLAG_SAFETY_ARMED = 0x80


@dataclass
class SentCommand:
    """Record of a MAVLink velocity/yaw-rate command attempt."""

    t: float
    yaw_rate: float
    forward: float
    sent: bool
    reason: str = ""


class MavlinkLink:
    """Thread-safe MAVLink 2 velocity/yaw-rate sender with heartbeat gating."""

    def __init__(
        self,
        url: str,
        source_system: int = 250,
        source_component: int = 190,
        baud: int = DEFAULT_MAVLINK_BAUD,
        dry_run: bool = True,
        send_hz: float = DEFAULT_SEND_HZ,
        hb_timeout: float = DEFAULT_HB_TIMEOUT_S,
        bypass_checks: bool = False,
        max_history: int = DEFAULT_MAX_HISTORY,
    ) -> None:
        self.url = url
        self.source_system = source_system
        self.source_component = source_component
        self.baud = baud
        self.dry_run = dry_run
        self.period = 1.0 / max(0.1, float(send_hz))
        self.hb_timeout = max(0.5, float(hb_timeout))
        self.bypass_checks = bypass_checks

        self._t0 = time.time()
        self._last_send = 0.0
        self._last_hb = 0.0
        self._last_sent_nonzero = False
        self._conn = None
        self._mavutil = None
        self._io_lock = threading.Lock()
        self.history: deque[SentCommand] = deque(maxlen=max_history)

        # Heartbeat cache — updated by background thread, never blocks main loop
        self._cached_mode = -1
        self._cached_armed = False
        self._last_rx_hb = 0.0
        self._hb_lock = threading.Lock()
        self._hb_thread: threading.Thread | None = None
        self._hb_running = False

    # ------------------------------------------------------------------ setup
    def connect(self) -> MavlinkLink:
        """Open the MAVLink connection and start the background heartbeat monitor."""
        try:
            from pymavlink import mavutil  # lazy: only needed when --mavlink is used
        except ImportError as exc:
            raise SystemExit(
                "pymavlink is not installed for this interpreter.\n"
                "use the project venv:  ./.venv/bin/python run.py ... \n"
                "or:  source .venv/bin/activate"
            ) from exc

        self._mavutil = mavutil
        self._open_connection()

        self._hb_running = True
        self._hb_thread = threading.Thread(target=self._hb_worker, name="mavlink-hb", daemon=True)
        self._hb_thread.start()

        # Give the flight controller up to 3 s to reply with its first heartbeat.
        t0 = time.time()
        while time.time() - t0 < 3.0:
            with self._hb_lock:
                if self._cached_mode != -1 and self._last_rx_hb > 0.0:
                    break
            time.sleep(0.05)
        else:
            logger.warning("no heartbeat yet on %s", self.url)
        return self

    def _open_connection(self) -> bool:
        """Create or recreate the underlying pymavlink connection."""
        if self._mavutil is None:
            return False
        try:
            conn = self._mavutil.mavlink_connection(
                self.url,
                baud=self.baud,
                source_system=self.source_system,
                source_component=self.source_component,
            )
            with self._io_lock:
                self._conn = conn
            self._heartbeat()
            return True
        except Exception as exc:  # noqa: BLE001 - serial/socket open error
            logger.warning("mavlink connection to %s failed: %s", self.url, exc)
            with self._io_lock:
                self._conn = None
            return False

    def _hb_worker(self) -> None:
        """Background thread: blocks on recv, updates cache — never touches main loop."""
        last_reconnect = 0.0
        while self._hb_running:
            conn = self._conn
            if conn is None:
                now = time.time()
                if now - last_reconnect >= 2.0:
                    last_reconnect = now
                    self._open_connection()
                time.sleep(0.1)
                continue
            try:
                msg = conn.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            except Exception as exc:  # noqa: BLE001 - serial disconnect or read error
                logger.warning("mavlink recv error on %s: %s", self.url, exc)
                with self._io_lock:
                    try:
                        conn.close()
                    except Exception:  # noqa: BLE001
                        pass
                    if self._conn is conn:
                        self._conn = None
                with self._hb_lock:
                    self._cached_mode = -1
                    self._cached_armed = False
                time.sleep(0.2)
                continue

            if msg is not None:
                # Ignore heartbeats originating from a GCS or our own system ID
                if getattr(msg, "type", None) == _MAV_TYPE_GCS:
                    continue
                if hasattr(msg, "get_srcSystem") and msg.get_srcSystem() == self.source_system:
                    continue
                with self._hb_lock:
                    self._cached_mode = int(msg.custom_mode)
                    self._cached_armed = bool(msg.base_mode & _MAV_MODE_FLAG_SAFETY_ARMED)
                    self._last_rx_hb = time.time()

    def _heartbeat(self) -> None:
        """Send a GCS heartbeat to announce companion presence."""
        with self._io_lock:
            if self._conn is None or self._mavutil is None:
                return
            try:
                m = self._mavutil.mavlink
                self._conn.mav.heartbeat_send(m.MAV_TYPE_GCS, m.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                self._last_hb = time.time()
            except Exception as exc:  # noqa: BLE001 - serial write failure
                logger.warning("mavlink heartbeat send failed: %s", exc)

    # ------------------------------------------------------------------ state
    def vehicle_state(self) -> tuple[int, bool]:
        """Return ``(custom_mode, armed)`` from the non-blocking heartbeat cache.

        If no heartbeat has been received within ``hb_timeout`` seconds (when
        ``_last_rx_hb > 0``), the vehicle state is treated as stale/disconnected
        and returns ``(-1, False)``.
        """
        with self._hb_lock:
            if self._last_rx_hb > 0.0 and (time.time() - self._last_rx_hb) > self.hb_timeout:
                return -1, False
            return self._cached_mode, self._cached_armed

    # ------------------------------------------------------------------ send
    def send(
        self,
        yaw_rate: float,
        forward: float,
        vertical: float = 0.0,
        *,
        force: bool = False,
    ) -> SentCommand:
        """Transmit a body-frame velocity + yaw-rate setpoint if safety gates pass."""
        now = time.time()
        if now - self._last_hb > 1.0:
            self._heartbeat()

        is_zero_cmd = abs(yaw_rate) < 1e-6 and abs(forward) < 1e-6 and abs(vertical) < 1e-6

        if self.dry_run:
            cmd = SentCommand(now, yaw_rate, forward, False, "dry-run")
            self.history.append(cmd)
            return cmd

        # Bypass rate-limit when commanding an immediate stop after non-zero motion
        bypass_rate_limit = force or (is_zero_cmd and self._last_sent_nonzero)
        if not bypass_rate_limit and (now - self._last_send < self.period):
            return SentCommand(now, yaw_rate, forward, False, "rate-limited")

        if not self.bypass_checks:
            mode, armed = self.vehicle_state()
            if not armed:
                reason = "heartbeat timeout" if mode == -1 and self._last_rx_hb > 0 else "not armed"
                cmd = SentCommand(now, yaw_rate, forward, False, reason)
                self.history.append(cmd)
                return cmd
            if mode != GUIDED_MODE:
                cmd = SentCommand(now, yaw_rate, forward, False, f"mode {mode} != GUIDED")
                self.history.append(cmd)
                return cmd

        with self._io_lock:
            if self._conn is None or self._mavutil is None:
                cmd = SentCommand(now, yaw_rate, forward, False, "disconnected")
                self.history.append(cmd)
                return cmd
            try:
                m = self._mavutil.mavlink
                time_boot_ms = int((now - self._t0) * 1000.0) & 0xFFFFFFFF
                self._conn.mav.set_position_target_local_ned_send(
                    time_boot_ms,
                    self._conn.target_system,
                    self._conn.target_component,
                    m.MAV_FRAME_BODY_NED,
                    VELOCITY_YAW_RATE_MASK,
                    0.0,
                    0.0,
                    0.0,  # position (ignored)
                    float(forward),
                    0.0,
                    float(vertical),  # velocity NED (body)
                    0.0,
                    0.0,
                    0.0,  # acceleration (ignored)
                    0.0,  # yaw (ignored)
                    float(yaw_rate * math.pi / 180.0),  # yaw rate: deg/s -> rad/s
                )
            except Exception as exc:  # noqa: BLE001 - serial write error
                logger.warning("mavlink setpoint send failed: %s", exc)
                try:
                    self._conn.close()
                except Exception:  # noqa: BLE001
                    pass
                self._conn = None
                cmd = SentCommand(now, yaw_rate, forward, False, "send-error")
                self.history.append(cmd)
                return cmd

        self._last_send = now
        self._last_sent_nonzero = not is_zero_cmd
        cmd = SentCommand(now, yaw_rate, forward, True, "sent")
        self.history.append(cmd)
        return cmd

    def send_stop(self) -> SentCommand:
        """Immediately command zero velocity and zero yaw-rate (hover failsafe)."""
        return self.send(0.0, 0.0, 0.0, force=True)

    def close(self) -> None:
        """Send a final zero-velocity hover command and close the MAVLink connection."""
        if not self.dry_run and self._conn is not None:
            try:
                self.send_stop()
            except Exception:  # noqa: BLE001
                pass
        self._hb_running = False
        if self._hb_thread:
            self._hb_thread.join(timeout=2.0)
            self._hb_thread = None
        with self._io_lock:
            if self._conn is not None:
                try:
                    self._conn.close()
                except Exception:  # noqa: BLE001
                    pass
                self._conn = None
