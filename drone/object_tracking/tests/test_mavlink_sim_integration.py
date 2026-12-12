"""Integration tests for the MAVLink 2 contract against ``tools/mavlink_sim.py``.

Everything here runs over a real TCP link on 127.0.0.1 — no mocks, no
camera, no flight controller — and asserts the safety invariants documented
in ``SYSTEM_OVERVIEW.md`` on the *wire*:

Gating (§4.4)
    No ``SET_POSITION_TARGET_LOCAL_NED`` may reach the simulator unless
    ``--enable-control`` was given (dry-run otherwise), the vehicle reports
    **armed**, the vehicle reports **GUIDED**, and FC heartbeats are fresh
    (§4.5: the cache expires after ``hb_timeout`` = 3 s).  With the gate
    open, setpoints are rate-limited to ~10 Hz.

Immediate stop (§4.5.1)
    A zero-velocity setpoint must bypass the 10 Hz rate limit when the
    previous command was non-zero (target loss, operator reset), and
    ``run.py`` must emit a final zero-velocity setpoint on SIGINT/SIGTERM
    before the port is closed.

Setpoint semantics (§4.3, §5.7)
    Body-frame yaw-rate: target right of centre -> +yaw (clockwise), left
    -> -yaw, clamped to ±30 °/s.  Forward: small/far bbox -> approach
    (+forward), large/near bbox -> back off (-forward), clamped to
    ±0.3 m/s.  Values must survive the deg/s -> rad/s encode in
    ``mavlink_out`` and the simulator's rad/s -> deg/s decode.

The heartbeat-timeout case freezes the simulator process with SIGSTOP: its
heartbeat thread stops while the TCP socket stays open, which is exactly the
"FC → Pi link lost" failure of §4.6 without any custom server code.
"""

from __future__ import annotations

import math
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("pymavlink")

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tracker_app.guidance import Guidance, GuidanceConfig
from tracker_app.mavlink_out import GUIDED_MODE, MavlinkLink

pytestmark = pytest.mark.integration

OBJECT_TRACKING_DIR = Path(__file__).resolve().parents[1]
SIM_PATH = OBJECT_TRACKING_DIR / "tools" / "mavlink_sim.py"
FRAME_W, FRAME_H = 640, 480

# One line printed by tools/mavlink_sim.py per received setpoint, e.g.:
#   "   3.2s     +11.2 °/s   +0.16 m/s  * hover"
SETPOINT_RE = re.compile(
    r"^\s*(?P<t>\d+\.\d+)s\s+(?P<yaw>[+-]\d+\.\d+) °/s\s+"
    r"(?P<fwd>[+-]\d+\.\d+) m/s\s*(?P<note>.*)$"
)


@dataclass(frozen=True)
class SimSetpoint:
    """One setpoint line decoded from the simulator's stdout."""

    arrival: float  # time.monotonic() when the line was read from the sim
    yaw: float  # deg/s (already decoded from rad/s by the sim)
    fwd: float  # m/s body +x
    note: str

    @property
    def is_hover(self) -> bool:
        return abs(self.yaw) < 1.0 and abs(self.fwd) < 0.01


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


class SimHarness:
    """Run ``tools/mavlink_sim.py`` on a free TCP port and capture its output."""

    def __init__(self, extra_args: list[str] | None = None) -> None:
        self.extra_args = list(extra_args or [])
        self.port = _free_port()
        self.banner = ""
        self._lines: list[tuple[float, str]] = []
        self._lock = threading.Lock()
        self._proc: subprocess.Popen[str] | None = None
        self._reader: threading.Thread | None = None

    # -- lifecycle -----------------------------------------------------------
    def __enter__(self) -> SimHarness:
        self.start()
        return self

    def __exit__(self, *_exc: object) -> None:
        self.stop()

    def start(self) -> None:
        self._proc = subprocess.Popen(
            [sys.executable, str(SIM_PATH), "--port", str(self.port), *self.extra_args],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        self._reader = threading.Thread(target=self._read_forever, daemon=True)
        self._reader.start()
        self.banner = self.wait_for_line(
            lambda ln: "Waiting for tracker on TCP port" in ln,
            timeout=10.0,
            what="startup banner",
        )

    def stop(self) -> None:
        proc, self._proc = self._proc, None
        if proc is not None:
            proc.terminate()
            try:
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5.0)
        if self._reader is not None:
            self._reader.join(timeout=2.0)
            self._reader = None
        if proc is not None and proc.stdout is not None:
            proc.stdout.close()

    def freeze(self) -> None:
        """SIGSTOP the sim: heartbeats stop, the TCP socket stays open."""
        assert self._proc is not None and self._proc.poll() is None
        self._proc.send_signal(signal.SIGSTOP)

    def thaw(self) -> None:
        assert self._proc is not None
        self._proc.send_signal(signal.SIGCONT)

    # -- captured output -----------------------------------------------------
    def _read_forever(self) -> None:
        proc = self._proc
        assert proc is not None and proc.stdout is not None
        for line in proc.stdout:
            with self._lock:
                self._lines.append((time.monotonic(), line.rstrip("\n")))

    def wait_for_line(self, pred: Callable[[str], bool], timeout: float, what: str) -> str:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                for _, ln in self._lines:
                    if pred(ln):
                        return ln
            time.sleep(0.02)
        raise AssertionError(f"simulator did not print {what} within {timeout:.1f}s\n{self.dump()}")

    def setpoints(self) -> list[SimSetpoint]:
        with self._lock:
            out: list[SimSetpoint] = []
            for ts, ln in self._lines:
                m = SETPOINT_RE.match(ln)
                if m:
                    out.append(
                        SimSetpoint(
                            arrival=ts,
                            yaw=float(m.group("yaw")),
                            fwd=float(m.group("fwd")),
                            note=m.group("note"),
                        )
                    )
            return out

    def next_setpoint(self, index: int, timeout: float = 5.0) -> SimSetpoint:
        """Wait for the (index + 1)-th setpoint line the simulator prints."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            sps = self.setpoints()
            if len(sps) > index:
                return sps[index]
            time.sleep(0.02)
        raise AssertionError(
            f"simulator did not print setpoint #{index + 1} within {timeout:.1f}s\n{self.dump()}"
        )

    def wait_for_setpoint(
        self, pred: Callable[[SimSetpoint], bool], timeout: float, what: str
    ) -> SimSetpoint:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for sp in self.setpoints():
                if pred(sp):
                    return sp
            time.sleep(0.02)
        raise AssertionError(f"no {what} within {timeout:.1f}s\n{self.dump()}")

    def warnings(self) -> list[str]:
        """Contract-violation lines printed by the simulator (§4.3 checks)."""
        with self._lock:
            return [ln for _, ln in self._lines if "WARNING" in ln]

    def dump(self, tail: int = 40) -> str:
        with self._lock:
            lines = [ln for _, ln in self._lines[-tail:]]
        body = "\n".join(lines) or "<no output>"
        return f"--- simulator stdout (last {tail} lines) ---\n{body}"


@contextmanager
def open_link(port: int, **kwargs: object) -> Iterator[MavlinkLink]:
    """Connect a MavlinkLink to the simulator; close it on scope exit."""
    link = MavlinkLink(f"tcp:127.0.0.1:{port}", **kwargs)
    link.connect()
    try:
        yield link
    finally:
        link.close()


def wait_for_state(link: MavlinkLink, mode: int, armed: bool, timeout: float = 8.0) -> None:
    """Block until the heartbeat cache reports (mode, armed)."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if link.vehicle_state() == (mode, armed):
            return
        time.sleep(0.05)
    raise AssertionError(
        f"vehicle_state() never reached ({mode}, {armed}) within {timeout:.1f}s; "
        f"last state: {link.vehicle_state()}"
    )


def _write_ball_video(path: Path, frames: int = 1200) -> None:
    """Synthetic clip with the oscillating red ball used by tools/selftest.py."""
    cv2 = pytest.importorskip("cv2")
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), 30, (FRAME_W, FRAME_H))
    if not writer.isOpened():
        raise RuntimeError("cv2.VideoWriter could not open the synthetic clip")
    rng = np.random.default_rng(7)
    background = rng.integers(40, 90, size=(FRAME_H, FRAME_W, 3), dtype=np.uint8)
    for f in range(frames):
        frame = background.copy()
        phase = 2.0 * math.pi * f / 240.0  # full left-right sweep every 240 frames
        cx = FRAME_W / 2 + (FRAME_W / 2 - 90) * math.sin(phase)
        cy = FRAME_H / 2 + 70.0 * math.sin(2.0 * phase)
        cv2.circle(frame, (int(cx), int(cy)), 26, (30, 30, 210), -1, cv2.LINE_AA)
        cv2.circle(frame, (int(cx), int(cy)), 26, (240, 240, 240), 1, cv2.LINE_AA)
        writer.write(frame)
    writer.release()


@pytest.fixture(scope="session")
def ball_video(tmp_path_factory: pytest.TempPathFactory) -> Path:
    path = tmp_path_factory.mktemp("mavlink_sim_it") / "ball.mp4"
    _write_ball_video(path)
    return path


class RunpyHarness:
    """``run.py`` as a subprocess, driven end-to-end against the simulator."""

    def __init__(self, video: Path, port: int, *, enable_control: bool, log_path: Path) -> None:
        self.log_path = log_path
        self.cmd = [
            sys.executable,
            "run.py",
            "--source",
            str(video),
            "--headless",
            "--tracker",
            "csrt",
            "--roi",
            "294,214,52,52",  # the ball's bounding box in frame 0
            "--detector",
            "none",
            "--mavlink",
            f"tcp:127.0.0.1:{port}",
            "--stream-port",
            "0",
            "--udp-port",
            "0",  # no H.264 stream / HTTP server in tests
        ]
        if enable_control:
            self.cmd.append("--enable-control")
        self.proc: subprocess.Popen[str] | None = None
        self._log_file = None

    def start(self) -> RunpyHarness:
        env = {**os.environ, "PYTHONUNBUFFERED": "1"}
        self._log_file = open(self.log_path, "w", encoding="utf-8")  # noqa: SIM115 - Popen owns it
        self.proc = subprocess.Popen(
            self.cmd,
            cwd=OBJECT_TRACKING_DIR,
            stdout=self._log_file,
            stderr=subprocess.STDOUT,
            env=env,
        )
        return self

    def signal(self, sig: int) -> float:
        """Send ``sig`` to run.py; return the monotonic time it was sent."""
        assert self.proc is not None, "run.py was never started"
        assert self.proc.poll() is None, "run.py exited before the signal was sent"
        t = time.monotonic()
        self.proc.send_signal(sig)
        return t

    def wait_for_exit(self, timeout: float = 15.0) -> int:
        assert self.proc is not None
        return self.proc.wait(timeout=timeout)

    def ensure_stopped(self) -> None:
        proc, self.proc = self.proc, None
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5.0)
        if self._log_file is not None:
            self._log_file.close()
            self._log_file = None

    def log_text(self) -> str:
        try:
            return self.log_path.read_text(encoding="utf-8", errors="replace")
        except OSError:
            return "<run.py log unavailable>"

    def log_tail(self, tail: int = 30) -> str:
        lines = self.log_text().splitlines()
        body = "\n".join(lines[-tail:]) or "<empty log>"
        return f"--- run.py log (last {tail} lines) ---\n{body}"


def _start_runpy(
    sim: SimHarness, video: Path, tmp_path: Path, *, enable_control: bool
) -> RunpyHarness:
    harness = RunpyHarness(
        video, sim.port, enable_control=enable_control, log_path=tmp_path / "run.log"
    )
    harness.start()
    sim.wait_for_line(lambda ln: "Tracker connected" in ln, timeout=15.0, what="run.py connection")
    return harness


# ─────────────────────────────────────────────────────── 1. safety gates ──────
class TestSafetyGates:
    """§4.4: a setpoint is transmitted only when every gate passes."""

    def test_no_setpoints_without_enable_control_dry_run_link(self) -> None:
        """dry_run=True (run.py without --enable-control): nothing on the wire."""
        with SimHarness() as sim:
            with open_link(sim.port, dry_run=True, send_hz=50.0) as link:
                sim.wait_for_line(
                    lambda ln: "Tracker connected" in ln,
                    timeout=8.0,
                    what="tracker connection",
                )
                for _ in range(6):
                    cmd = link.send(yaw_rate=20.0, forward=0.4)
                    assert cmd.sent is False
                    assert cmd.reason == "dry-run"
                time.sleep(1.0)  # GCS heartbeats flow, setpoints must not
                assert sim.setpoints() == []
            # close() must not emit a stop either when dry-run
            sim.wait_for_line(
                lambda ln: "Tracker disconnected" in ln,
                timeout=5.0,
                what="sim disconnect",
            )
            time.sleep(0.3)
            assert sim.setpoints() == [], sim.dump()

    def test_runpy_without_enable_control_transmits_nothing(
        self, ball_video: Path, tmp_path: Path
    ) -> None:
        """End-to-end: run.py tracks a moving target, sim is armed + GUIDED,
        but without --enable-control the simulator sees zero setpoints."""
        with SimHarness() as sim:  # armed + GUIDED: every other gate passes
            assert "armed=True" in sim.banner and "mode=4" in sim.banner
            runpy = _start_runpy(sim, ball_video, tmp_path, enable_control=False)
            try:
                time.sleep(3.0)  # let it track for a while
                assert "control=dry-run" in runpy.log_text()
                assert "tracking (headless)" in runpy.log_text(), runpy.log_tail()
                assert sim.setpoints() == [], sim.dump()
                runpy.signal(signal.SIGINT)
                rc = runpy.wait_for_exit()
                assert rc == 0, runpy.log_tail()
                sim.wait_for_line(
                    lambda ln: "Tracker disconnected" in ln,
                    timeout=5.0,
                    what="sim disconnect",
                )
                time.sleep(0.3)
                assert sim.setpoints() == [], (
                    "dry-run must not transmit, even on shutdown\n" + sim.dump()
                )
            finally:
                runpy.ensure_stopped()

    def test_no_setpoints_when_disarmed(self) -> None:
        """Vehicle heartbeat reports disarmed -> every command is dropped."""
        with SimHarness(["--disarmed"]) as sim:
            assert "armed=False" in sim.banner
            with open_link(sim.port, dry_run=False, send_hz=50.0) as link:
                wait_for_state(link, mode=GUIDED_MODE, armed=False)
                for _ in range(6):
                    cmd = link.send(yaw_rate=15.0, forward=0.3)
                    assert cmd.sent is False
                    assert cmd.reason == "not armed"
                time.sleep(0.8)
                assert sim.setpoints() == []
            # the shutdown stop is gated as well (§4.5.1: "if either gate
            # fails the command is not transmitted")
            sim.wait_for_line(
                lambda ln: "Tracker disconnected" in ln, timeout=5.0, what="sim disconnect"
            )
            time.sleep(0.3)
            assert sim.setpoints() == [], sim.dump()

    def test_no_setpoints_when_not_in_guided_mode(self) -> None:
        """custom_mode=5 (LOITER) -> every command is dropped."""
        with SimHarness(["--mode", "5"]) as sim:
            assert "mode=5" in sim.banner
            with open_link(sim.port, dry_run=False, send_hz=50.0) as link:
                wait_for_state(link, mode=5, armed=True)
                for _ in range(6):
                    cmd = link.send(yaw_rate=15.0, forward=0.3)
                    assert cmd.sent is False
                    assert "!= GUIDED" in cmd.reason
                time.sleep(0.8)
                assert sim.setpoints() == []
            sim.wait_for_line(
                lambda ln: "Tracker disconnected" in ln, timeout=5.0, what="sim disconnect"
            )
            time.sleep(0.3)
            assert sim.setpoints() == [], sim.dump()

    def test_armed_guided_gate_passes_and_rate_limit_holds_10hz(self) -> None:
        """Positive control: armed + GUIDED -> setpoints flow at <= ~10 Hz."""
        with SimHarness() as sim, open_link(sim.port, dry_run=False, send_hz=10.0) as link:
            wait_for_state(link, mode=GUIDED_MODE, armed=True)
            sent = 0
            t0 = time.monotonic()
            while time.monotonic() - t0 < 2.0:
                if link.send(yaw_rate=12.0, forward=0.25).sent:
                    sent += 1
            time.sleep(0.5)  # let the sim print the tail of the burst
            sps = sim.setpoints()
            assert len(sps) == sent, sim.dump()
            # 2 s at 10 Hz -> ~20 sends; a broken limiter would allow ~100+
            assert 15 <= sent <= 26, f"expected ~20 sends in 2 s at 10 Hz, got {sent}"
            for sp in sps:
                assert sp.yaw == pytest.approx(12.0, abs=0.15), sp
                assert sp.fwd == pytest.approx(0.25, abs=0.02), sp
            # the sim validates every setpoint against the §4.3 contract
            assert sim.warnings() == [], sim.dump()

    def test_no_setpoints_after_heartbeat_timeout_and_recovery(self) -> None:
        """§4.5: heartbeat cache expiry drops commands; recovery reopens the gate."""
        with SimHarness() as sim, open_link(sim.port, dry_run=False, send_hz=50.0) as link:
            wait_for_state(link, mode=GUIDED_MODE, armed=True)
            assert link.send(yaw_rate=15.0, forward=0.3).sent
            sim.next_setpoint(0, timeout=5.0)
            n_before = len(sim.setpoints())
            assert n_before >= 1

            # "FC -> Pi link lost": heartbeats stop, socket stays open.
            sim.freeze()
            time.sleep(link.hb_timeout + 0.7)  # default hb_timeout = 3 s

            assert link.vehicle_state() == (-1, False)
            for _ in range(3):
                cmd = link.send(yaw_rate=15.0, forward=0.3)
                assert cmd.sent is False
                assert cmd.reason == "heartbeat timeout"

            sim.thaw()
            time.sleep(1.5)  # parser catches up: no setpoint may appear
            assert len(sim.setpoints()) == n_before, sim.dump()

            # Heartbeats resume -> the gate reopens.
            wait_for_state(link, mode=GUIDED_MODE, armed=True, timeout=8.0)
            assert link.send(yaw_rate=15.0, forward=0.3).sent
            sim.next_setpoint(n_before, timeout=5.0)
            assert len(sim.setpoints()) == n_before + 1


# ──────────────────────────────────────────── 2. immediate zero-velocity ──────
class TestImmediateStop:
    """§4.5.1: non-zero -> zero transitions must not wait for the rate limit."""

    def test_target_loss_stop_bypasses_rate_limit(self) -> None:
        """send_stop() right after a non-zero command lands immediately."""
        with SimHarness() as sim, open_link(sim.port, dry_run=False, send_hz=10.0) as link:
            wait_for_state(link, mode=GUIDED_MODE, armed=True)
            assert link.send(yaw_rate=25.0, forward=0.5).sent
            first = sim.next_setpoint(0, timeout=5.0)
            assert not first.is_hover  # genuinely non-zero motion

            stop = link.send_stop()  # what run.py calls on target loss
            assert stop.sent is True
            assert stop.reason == "sent"
            hover = sim.next_setpoint(1, timeout=5.0)
            assert hover.is_hover
            assert "* hover" in hover.note
            # without the bypass this stop would be rate-limited away:
            # it must arrive within one rate-limit period (0.1 s)
            assert hover.arrival - first.arrival < 0.1, "stop command was delayed:\n" + sim.dump()
            assert link.history[-1].sent is True
            assert link.history[-1].yaw_rate == 0.0

    def test_operator_reset_zero_send_bypasses_rate_limit(self) -> None:
        """The plain send(0, 0) reset path (run.py 'r' key / streamer reset)
        also stops immediately; a *repeated* zero is rate-limited again."""
        with SimHarness() as sim, open_link(sim.port, dry_run=False, send_hz=10.0) as link:
            wait_for_state(link, mode=GUIDED_MODE, armed=True)
            assert link.send(yaw_rate=-20.0, forward=0.4).sent
            assert not sim.next_setpoint(0, timeout=5.0).is_hover

            reset = link.send(0.0, 0.0)  # operator reset code path
            assert reset.sent is True
            assert reset.reason == "sent"
            hover = sim.next_setpoint(1, timeout=5.0)
            assert hover.is_hover
            assert hover.arrival < time.monotonic()  # sanity: real timestamp

            again = link.send(0.0, 0.0)  # zero -> zero: normal rate limit
            assert again.sent is False
            assert again.reason == "rate-limited"
            time.sleep(0.3)
            assert len(sim.setpoints()) == 2, sim.dump()


# ────────────────────────────────────── 3. setpoint signs and clamping ───────
class TestSetpointSignsAndClamping:
    """§4.3 / §5.7: signs and hard limits must survive the MAVLink round trip."""

    # (label, bbox, expected yaw deg/s, expected forward m/s) with run.py's
    # default GuidanceConfig and a 640x480 frame.
    _CASES: list[tuple[str, tuple[int, int, int, int], float, float]] = [
        ("target far right -> +yaw (CW), clamped", (560, 168, 60, 144), +30.0, 0.0),
        ("target far left -> -yaw (CCW), clamped", (20, 168, 60, 144), -30.0, 0.0),
        ("target moderately right -> proportional +yaw", (370, 168, 60, 144), +11.25, 0.0),
        ("near target (large bbox) -> back off", (280, 96, 80, 288), 0.0, -0.24),
        ("far target (small bbox) -> approach", (300, 216, 40, 48), 0.0, +0.16),
    ]

    def test_yaw_and_forward_signs_survive_the_wire(self) -> None:
        with SimHarness() as sim, open_link(sim.port, dry_run=False, send_hz=10.0) as link:
            wait_for_state(link, mode=GUIDED_MODE, armed=True)
            frame = np.zeros((FRAME_H, FRAME_W, 3), dtype=np.uint8)
            for i, (label, bbox, want_yaw, want_fwd) in enumerate(self._CASES):
                guidance = Guidance(GuidanceConfig())  # run.py's default gains
                err = guidance.error(bbox, frame)
                cmd = guidance.command(err, tracking=True)
                assert cmd.yaw_rate == pytest.approx(want_yaw, abs=1e-6), label
                assert cmd.forward == pytest.approx(want_fwd, abs=1e-6), label

                sent = link.send(yaw_rate=cmd.yaw_rate, forward=cmd.forward)
                assert sent.sent, f"{label}: {sent.reason}"
                sp = sim.next_setpoint(i, timeout=5.0)
                assert sp.yaw == pytest.approx(want_yaw, abs=0.15), f"{label}: {sp}"
                assert sp.fwd == pytest.approx(want_fwd, abs=0.02), f"{label}: {sp}"
                # hard clamps (§5.7): ±30 deg/s, ±0.3 m/s
                assert abs(sp.yaw) <= 30.0
                assert abs(sp.fwd) <= 0.3
                time.sleep(0.105)  # respect the 10 Hz rate limit between cases

    def test_forward_clamp_at_max_forward_reaches_the_wire(self) -> None:
        """Lock a very close reference at selection (desired 0.80), then the
        target runs far away: forward must saturate at max_forward = 0.3 m/s."""
        with SimHarness() as sim, open_link(sim.port, dry_run=False, send_hz=10.0) as link:
            wait_for_state(link, mode=GUIDED_MODE, armed=True)
            frame = np.zeros((FRAME_H, FRAME_W, 3), dtype=np.uint8)
            guidance = Guidance(GuidanceConfig())
            # operator selects a person filling 80% of the frame height
            guidance.set_target_reference((300, 48, 40, 384), frame)
            assert guidance._desired_frac == pytest.approx(0.80)
            # ...who then runs very far away (bbox height drops to 2.5%)
            err = guidance.error((300, 234, 40, 12), frame)
            for _ in range(80):  # let the size EMA converge
                err = guidance.error((300, 234, 40, 12), frame)
            cmd = guidance.command(err, tracking=True)
            # unclamped P output would be 0.8 * 0.775 = 0.62 m/s
            assert cmd.forward == pytest.approx(0.3), "must saturate at max_forward"
            assert cmd.yaw_rate == pytest.approx(0.0)

            assert link.send(yaw_rate=cmd.yaw_rate, forward=cmd.forward).sent
            sp = sim.next_setpoint(0, timeout=5.0)
            assert sp.fwd == pytest.approx(0.30, abs=0.02), sp
            assert abs(sp.yaw) < 1.0

    def test_sim_flags_contract_violating_setpoints(self) -> None:
        """The simulator doubles as a §4.3 wire verifier: a setpoint with the
        pre-audit mask 1599 (FORCE_SET set, velocity bits ignored) must be
        flagged, while the tracker's own well-formed traffic never is."""
        with SimHarness() as sim, open_link(sim.port, dry_run=False, send_hz=50.0) as link:
            wait_for_state(link, mode=GUIDED_MODE, armed=True)
            assert sim.warnings() == []

            m = link._mavutil.mavlink
            # raw send with the historical regression mask, bypassing send()
            link._conn.mav.set_position_target_local_ned_send(
                0,
                link._conn.target_system,
                link._conn.target_component,
                m.MAV_FRAME_BODY_NED,
                1599,  # FORCE_SET | position+velocity+accel+yaw ignored
                0.0,
                0.0,
                0.0,
                0.5,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            )
            sim.wait_for_line(
                lambda ln: "type_mask=1599" in ln, timeout=5.0, what="mask violation warning"
            )

            # the tracker's own well-formed setpoint must not trigger another
            assert link.send(yaw_rate=10.0, forward=0.2).sent
            sim.next_setpoint(1, timeout=5.0)
            assert len(sim.warnings()) == 1, sim.dump()


# ───────────────────────────────────── 4. graceful shutdown (run.py e2e) ───────
class TestRunpyShutdownFailsafe:
    """§4.5.1: process exit must emit one final zero-velocity setpoint."""

    def _assert_clean_shutdown_with_final_hover(
        self, sim: SimHarness, runpy: RunpyHarness, sig: int
    ) -> None:
        first = sim.wait_for_setpoint(
            lambda sp: not sp.is_hover, timeout=30.0, what="first non-zero setpoint"
        )
        assert first is not None
        t_sig = runpy.signal(sig)
        rc = runpy.wait_for_exit()
        assert rc == 0, f"run.py must exit cleanly on signal {sig}\n{runpy.log_tail()}"
        assert "control=ENABLED" in runpy.log_text()

        sim.wait_for_line(
            lambda ln: "Tracker disconnected" in ln, timeout=8.0, what="sim disconnect"
        )
        sps = sim.setpoints()
        final = sps[-1]
        assert final.is_hover, f"last wire command must be a hover:\n{sim.dump()}"
        assert "* hover" in final.note
        assert final.arrival >= t_sig, "the final hover must arrive after the signal"
        # the test is only meaningful if tracking was actually commanding
        assert any(sp.arrival < t_sig and not sp.is_hover for sp in sps), sim.dump()
        # nothing may follow the final stop
        assert not [sp for sp in sps if sp.arrival > final.arrival], sim.dump()
        # run.py's real emissions must satisfy the §4.3 wire contract
        assert sim.warnings() == [], sim.dump()

    def test_sigint_sends_final_zero_velocity_before_disconnect(
        self, ball_video: Path, tmp_path: Path
    ) -> None:
        with SimHarness() as sim:
            runpy = _start_runpy(sim, ball_video, tmp_path, enable_control=True)
            try:
                self._assert_clean_shutdown_with_final_hover(sim, runpy, signal.SIGINT)
            finally:
                runpy.ensure_stopped()

    def test_sigterm_sends_final_zero_velocity_before_disconnect(
        self, ball_video: Path, tmp_path: Path
    ) -> None:
        with SimHarness() as sim:
            runpy = _start_runpy(sim, ball_video, tmp_path, enable_control=True)
            try:
                self._assert_clean_shutdown_with_final_hover(sim, runpy, signal.SIGTERM)
            finally:
                runpy.ensure_stopped()
