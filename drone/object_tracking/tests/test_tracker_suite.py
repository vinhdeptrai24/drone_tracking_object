"""Unit tests for the drone object-tracking companion application.

Covers:
1. Guidance / proportional controller output for centered, off-center,
   out-of-range, and degenerate bounding boxes.
2. Target-lost failsafe behavior (immediate zero-velocity hover commands,
   rate-limit bypass on stop, and shutdown stop transmission).
3. Mocked MAVLink heartbeat caching, timeout expiration, GCS/self filtering,
   type_mask accuracy, and SET_POSITION_TARGET_LOCAL_NED transmission.
4. KalmanBoxTracker velocity estimation (including the measured frame
   interval) and occlusion prediction, plus IdentityGuard Hungarian matching
   and division-by-zero safety.
5. run.py exit code when a live camera stops vs. when a video file ends.
"""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path
from unittest.mock import MagicMock, patch

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tracker_app.guidance import ControlCommand, Guidance, GuidanceConfig
from tracker_app.identity_guard import GuardStatus, IdentityGuard, _proximity_score
from tracker_app.kalman_tracker import KalmanBoxTracker
from tracker_app.mavlink_out import (
    GUIDED_MODE,
    VELOCITY_YAW_RATE_MASK,
    MavlinkLink,
)

FRAME_W, FRAME_H = 640, 480


@pytest.fixture
def dummy_frame() -> np.ndarray:
    """Return a standard 640x480 BGR test frame."""
    return np.zeros((FRAME_H, FRAME_W, 3), dtype=np.uint8)


# ─────────────────────────────────────────────────────────── 1. Guidance ────
class TestGuidanceController:
    """Test suite for image-space error calculation and P-controller output."""

    def test_centered_target_at_desired_distance_commands_zero(
        self, dummy_frame: np.ndarray
    ) -> None:
        """A centered bbox at the desired height fraction must command 0 yaw and 0 forward."""
        guidance = Guidance(GuidanceConfig(desired_height_frac=0.30))
        bh = int(FRAME_H * 0.30)  # 144 px
        bw = 60
        bx = FRAME_W // 2 - bw // 2
        by = FRAME_H // 2 - bh // 2

        err = guidance.error((bx, by, bw, bh), dummy_frame)
        cmd = guidance.command(err, tracking=True)

        assert abs(err.err_x) < 1e-6
        assert abs(err.err_y) < 1e-6
        assert err.active is False
        assert cmd.yaw_rate == pytest.approx(0.0)
        assert cmd.forward == pytest.approx(0.0)
        assert cmd.vertical == pytest.approx(0.0)
        assert cmd.active is False

    def test_off_center_left_and_right_yaw_signs_and_clamping(
        self, dummy_frame: np.ndarray
    ) -> None:
        """Target to the right commands +yaw (CW); target to the left commands -yaw (CCW)."""
        cfg = GuidanceConfig(yaw_gain=45.0, max_yaw_rate=30.0, deadband=0.06)
        guidance = Guidance(cfg)
        bh = int(FRAME_H * 0.30)

        # Far right: should saturate at +max_yaw_rate (+30 deg/s)
        right_box = (FRAME_W - 80, FRAME_H // 2 - bh // 2, 60, bh)
        cmd_right = guidance.command(guidance.error(right_box, dummy_frame), tracking=True)
        assert cmd_right.yaw_rate == pytest.approx(30.0)
        assert cmd_right.active is True

        # Far left: should saturate at -max_yaw_rate (-30 deg/s)
        left_box = (20, FRAME_H // 2 - bh // 2, 60, bh)
        cmd_left = guidance.command(guidance.error(left_box, dummy_frame), tracking=True)
        assert cmd_left.yaw_rate == pytest.approx(-30.0)
        assert cmd_left.active is True

        # Moderate right offset (err_x = +0.25 -> yaw = 45 * 0.25 = +11.25 deg/s)
        mid_right_cx = int(FRAME_W * 0.625)
        mid_right_box = (mid_right_cx - 30, FRAME_H // 2 - bh // 2, 60, bh)
        cmd_mid = guidance.command(guidance.error(mid_right_box, dummy_frame), tracking=True)
        assert cmd_mid.yaw_rate == pytest.approx(11.25, rel=1e-2)

    def test_invert_yaw_flips_direction(self, dummy_frame: np.ndarray) -> None:
        """Enabling invert_yaw must negate the commanded yaw rate."""
        guidance = Guidance(GuidanceConfig(invert_yaw=True))
        bh = int(FRAME_H * 0.30)
        right_box = (FRAME_W - 80, FRAME_H // 2 - bh // 2, 60, bh)
        cmd = guidance.command(guidance.error(right_box, dummy_frame), tracking=True)
        assert cmd.yaw_rate < 0.0

    def test_distance_proxy_forward_and_reverse(self, dummy_frame: np.ndarray) -> None:
        """Small bbox -> approach (+forward); oversized bbox -> back off (-forward)."""
        g_far = Guidance(GuidanceConfig(desired_height_frac=0.30, max_forward=0.6))
        small_box = (FRAME_W // 2 - 20, FRAME_H // 2 - 24, 40, 48)  # 10% height
        cmd_far = g_far.command(g_far.error(small_box, dummy_frame), tracking=True)
        assert cmd_far.forward > 0.0
        assert cmd_far.forward <= 0.6

        g_near = Guidance(GuidanceConfig(desired_height_frac=0.30, max_forward=0.6))
        large_box = (FRAME_W // 2 - 60, FRAME_H // 2 - 144, 120, 288)  # 60% height
        cmd_near = g_near.command(g_near.error(large_box, dummy_frame), tracking=True)
        assert cmd_near.forward < 0.0
        assert cmd_near.forward >= -0.6

    def test_out_of_range_and_degenerate_bboxes_are_safe(self, dummy_frame: np.ndarray) -> None:
        """Out-of-frame and zero-dimension bboxes must not raise or command runaway motion."""
        guidance = Guidance()

        # Out-of-range coordinates (e.g. predicted outside image bounds)
        oob_box = (-500, -300, 100, 144)
        err_oob = guidance.error(oob_box, dummy_frame)
        cmd_oob = guidance.command(err_oob, tracking=True)
        assert -1.0 <= err_oob.err_x <= 1.0
        assert -1.0 <= err_oob.err_y <= 1.0
        assert abs(cmd_oob.yaw_rate) <= guidance.cfg.max_yaw_rate
        assert abs(cmd_oob.forward) <= guidance.cfg.max_forward

        # Degenerate zero-size bbox must be treated as invalid (zero command)
        zero_box = (300, 200, 0, 0)
        err_zero = guidance.error(zero_box, dummy_frame)
        assert err_zero.active is False
        assert err_zero.size_frac == 0.0

        # Empty/zero-dimension frame must not raise ZeroDivisionError
        empty_frame = np.zeros((0, 0, 3), dtype=np.uint8)
        err_empty = guidance.error((10, 10, 50, 50), empty_frame)
        assert err_empty.active is False


# ─────────────────────────────────────────── 2. Target-Lost Failsafe ────────
class TestTargetLostFailsafe:
    """Verify that target loss immediately commands zero velocity (hover)."""

    def test_guidance_commands_zero_when_not_tracking(self, dummy_frame: np.ndarray) -> None:
        """When tracking=False, guidance must always output zero yaw_rate and forward."""
        guidance = Guidance()
        off_center = (FRAME_W - 60, 40, 40, 40)
        err = guidance.error(off_center, dummy_frame)
        cmd = guidance.command(err, tracking=False)
        assert cmd == ControlCommand(yaw_rate=0.0, forward=0.0, vertical=0.0, active=False)

    def test_mavlink_stop_bypasses_rate_limit_after_nonzero_command(self) -> None:
        """Transitioning from non-zero velocity to (0, 0) must bypass the 10 Hz rate limit."""
        link = MavlinkLink("udp:127.0.0.1:14550", dry_run=False, send_hz=10.0)
        link._mavutil = MagicMock()
        link._conn = MagicMock()
        link._conn.target_system = 1
        link._conn.target_component = 1
        link._cached_mode = GUIDED_MODE
        link._cached_armed = True
        link._last_rx_hb = time.time()
        link._last_hb = time.time()

        # Frame N: send active tracking command
        c1 = link.send(yaw_rate=20.0, forward=0.5)
        assert c1.sent is True

        # Frame N+1 (10 ms later, inside the 100 ms rate-limit window):
        # A non-zero update is rate-limited...
        c2 = link.send(yaw_rate=18.0, forward=0.4)
        assert c2.sent is False
        assert c2.reason == "rate-limited"

        # ...but a target-lost zero-velocity command MUST bypass the rate limit immediately!
        c_stop = link.send(yaw_rate=0.0, forward=0.0)
        assert c_stop.sent is True
        assert c_stop.reason == "sent"

        # Verify the last MAVLink call commanded vx=0, vy=0, vz=0, yaw_rate=0
        args, _ = link._conn.mav.set_position_target_local_ned_send.call_args
        assert args[8] == pytest.approx(0.0)  # vx (forward)
        assert args[9] == pytest.approx(0.0)  # vy
        assert args[10] == pytest.approx(0.0)  # vz
        assert args[15] == pytest.approx(0.0)  # yaw_rate

    def test_close_sends_final_zero_velocity_command(self) -> None:
        """Closing an active MavlinkLink must transmit a final zero-velocity stop setpoint."""
        link = MavlinkLink("udp:127.0.0.1:14550", dry_run=False, bypass_checks=True)
        link._mavutil = MagicMock()
        mock_conn = MagicMock()
        mock_conn.target_system = 1
        mock_conn.target_component = 1
        link._conn = mock_conn
        link._last_hb = time.time()

        link.close()

        mock_conn.mav.set_position_target_local_ned_send.assert_called_once()
        args, _ = mock_conn.mav.set_position_target_local_ned_send.call_args
        assert args[8] == pytest.approx(0.0)  # vx
        assert args[15] == pytest.approx(0.0)  # yaw_rate
        mock_conn.close.assert_called_once()


# ─────────────────────────────────────────── 3. Mocked MAVLink Transport ────
class TestMavlinkTransport:
    """Test MAVLink bitmask encoding, safety gating, and heartbeat handling."""

    def test_velocity_yaw_rate_bitmask_is_valid_for_arducopter(self) -> None:
        """Verify type_mask enables VX, VY, VZ and YAW_RATE while leaving FORCE_SET=0."""
        # Bits 0..2 (Pos X,Y,Z) = 7 (ignored)
        assert (VELOCITY_YAW_RATE_MASK & 0b111) == 0b111
        # Bits 3..5 (Vel VX,VY,VZ) = 0 (USED — must NOT be ignored!)
        assert (VELOCITY_YAW_RATE_MASK & 0b111000) == 0
        # Bits 6..8 (Acc AX,AY,AZ) = 0b111000000 (ignored)
        assert (VELOCITY_YAW_RATE_MASK & 0b111000000) == 0b111000000
        # Bit 9 (FORCE_SET = 512) MUST be 0 or ArduCopter rejects the message
        assert (VELOCITY_YAW_RATE_MASK & 512) == 0
        # Bit 10 (YAW = 1024) = 1024 (ignored)
        assert (VELOCITY_YAW_RATE_MASK & 1024) == 1024
        # Bit 11 (YAW_RATE = 2048) = 0 (USED)
        assert (VELOCITY_YAW_RATE_MASK & 2048) == 0
        assert VELOCITY_YAW_RATE_MASK == 1479

    def test_safety_gates_block_when_dry_run_disarmed_wrong_mode_or_stale_hb(self) -> None:
        """Commands must only transmit when dry_run=False, armed=True, mode=GUIDED, and HB fresh."""
        # 1. Dry-run gate
        dry_link = MavlinkLink("/dev/ttyACM0", dry_run=True)
        dry_link._last_hb = time.time()
        res = dry_link.send(15.0, 0.3)
        assert res.sent is False
        assert res.reason == "dry-run"

        # 2. Disarmed gate
        link = MavlinkLink("/dev/ttyACM0", dry_run=False)
        link._mavutil = MagicMock()
        link._conn = MagicMock()
        link._last_hb = time.time()
        link._cached_mode = GUIDED_MODE
        link._cached_armed = False
        link._last_rx_hb = time.time()
        res_disarmed = link.send(15.0, 0.3)
        assert res_disarmed.sent is False
        assert res_disarmed.reason == "not armed"

        # 3. Wrong flight mode gate (e.g. LOITER = 5)
        link._cached_armed = True
        link._cached_mode = 5
        res_mode = link.send(15.0, 0.3)
        assert res_mode.sent is False
        assert "!= GUIDED" in res_mode.reason

        # 4. Heartbeat timeout gate
        link._cached_mode = GUIDED_MODE
        link._cached_armed = True
        link._last_rx_hb = time.time() - (link.hb_timeout + 1.0)
        res_timeout = link.send(15.0, 0.3)
        assert res_timeout.sent is False
        assert res_timeout.reason == "heartbeat timeout"

        # 5. Armed + GUIDED + fresh heartbeat -> TRANSMITS
        link._last_rx_hb = time.time()
        res_ok = link.send(30.0, 0.4)
        assert res_ok.sent is True
        assert res_ok.reason == "sent"
        args, _ = link._conn.mav.set_position_target_local_ned_send.call_args
        assert args[4] == VELOCITY_YAW_RATE_MASK
        assert args[8] == pytest.approx(0.4)
        assert args[15] == pytest.approx(math.radians(30.0))

    def test_connect_and_heartbeat_worker_with_mock_connection(self) -> None:
        """The heartbeat worker caches FC state and ignores GCS heartbeats."""
        hb_gcs = MagicMock()
        hb_gcs.type = 6  # MAV_TYPE_GCS
        hb_gcs.custom_mode = 0
        hb_gcs.base_mode = 0
        hb_gcs.get_srcSystem.return_value = 255

        hb_fc = MagicMock()
        hb_fc.type = 2  # MAV_TYPE_QUADROTOR
        hb_fc.custom_mode = GUIDED_MODE
        hb_fc.base_mode = 0x80  # MAV_MODE_FLAG_SAFETY_ARMED
        hb_fc.get_srcSystem.return_value = 1

        scripted = [hb_gcs, hb_fc]
        mock_conn = MagicMock()

        def _recv(*_args, **_kwargs):
            if scripted:
                return scripted.pop(0)
            time.sleep(0.01)
            return None

        mock_conn.recv_match.side_effect = _recv

        with patch("pymavlink.mavutil.mavlink_connection", return_value=mock_conn):
            link = MavlinkLink("udp:127.0.0.1:14550", dry_run=True).connect()
            try:
                deadline = time.time() + 2.0
                mode, armed = link.vehicle_state()
                while time.time() < deadline and mode != GUIDED_MODE:
                    time.sleep(0.02)
                    mode, armed = link.vehicle_state()
                assert mode == GUIDED_MODE
                assert armed is True
            finally:
                link.close()


# ──────────────────────────────────────── 4. Kalman & Identity Guard ────────
class TestKalmanAndIdentityGuard:
    """Verify Kalman velocity estimation/prediction and IdentityGuard edge cases."""

    def test_kalman_estimates_velocity_and_predicts_occlusion(self) -> None:
        """KalmanBoxTracker must learn non-zero velocity from position updates."""
        kf = KalmanBoxTracker((100, 200, 50, 100), dt=1.0 / 30.0)
        for step in range(1, 10):
            kf.update((100 + step * 6, 200, 50, 100))

        vx, vy = kf.velocity
        assert vx > 50.0  # moving right at ~180 px/s
        assert abs(vy) < 1e-3

        # Simulate 2 frames of occlusion
        cx1, _ = kf.predict()
        pred_box = kf.predict_bbox((50, 100))
        assert pred_box[0] + pred_box[2] / 2.0 == pytest.approx(cx1, abs=1.0)

    def test_identity_guard_zero_dimension_safety(self, dummy_frame: np.ndarray) -> None:
        """IdentityGuard and _proximity_score must not divide by zero on degenerate inputs."""
        assert _proximity_score((0, 0, 10, 10), (0, 0, 10, 10), 0, 0) == 0.0

        guard = IdentityGuard(check_every=1)
        guard.register(dummy_frame, (100, 100, 60, 120))
        res = guard.verify(dummy_frame, (100, 100, 60, 120), [(200, 200, 0, 0)])
        assert res.status in (GuardStatus.UNCERTAIN, GuardStatus.CONFIRMED)

    def test_kalman_velocity_uses_measured_frame_interval(self) -> None:
        """On a Pi the loop runs at ~5 FPS, not the camera's nominal 30 FPS.

        A target moving 40 px per frame at dt = 0.2 s moves at 200 px/s.  The
        filter is created with dt = 1/30 like run.py, so set_dt() must rescale
        the model; with the fixed 1/30 s it would report ~1200 px/s.
        """
        kf = KalmanBoxTracker((100, 200, 50, 100), dt=1.0 / 30.0)
        for step in range(1, 21):
            kf.set_dt(0.2)
            kf.update((100 + step * 40, 200, 50, 100))
        vx, vy = kf.velocity
        assert vx == pytest.approx(200.0, rel=0.05)
        assert abs(vy) < 1e-3


# ──────────────────────────────────────────────── 5. run.py exit code ───────
class _FakeSource:
    """Stand-in for VideoSource: a few frames, then the source stops."""

    def __init__(self, live: bool, frames: int = 5) -> None:
        self.is_live = live
        self._left = frames
        self._frame = np.full((FRAME_H, FRAME_W, 3), 90, dtype=np.uint8)
        self._frame[150:310, 200:280] = (40, 40, 200)

    def open(self) -> _FakeSource:
        return self

    def read(self):
        if self._left <= 0:
            return False, None
        self._left -= 1
        return True, self._frame.copy()

    def release(self) -> None:
        pass


class TestRunpyExitCode:
    """A live camera that stops delivering frames must exit non-zero so that
    systemd's Restart=on-failure restarts the service; a video file that ends
    is a normal exit."""

    @pytest.mark.parametrize(("live", "expected"), [(True, 1), (False, 0)])
    def test_source_loss_exit_code(self, monkeypatch, live: bool, expected: int) -> None:
        import run

        monkeypatch.setattr(run, "VideoSource", lambda *a, **k: _FakeSource(live))
        rc = run.main(
            [
                "--source",
                "0",
                "--headless",
                "--tracker",
                "kcf",
                "--roi",
                "200,150,80,160",
                "--max-seconds",
                "10",
            ]
        )
        assert rc == expected


# ──────────────────────────────── 6. target loss, web token, camera paths ───
_TARGET = (100, 150, 60, 140)  # red person, selected by the operator
_OTHER = (400, 100, 120, 300)  # larger blue person


class _TwoPeopleSource(_FakeSource):
    """A video file with a red target and a larger blue bystander."""

    def __init__(self, frames: int = 20) -> None:
        super().__init__(live=False, frames=frames)
        self._frame[:] = 90
        x, y, w, h = _TARGET
        self._frame[y : y + h, x : x + w] = (30, 30, 210)
        x, y, w, h = _OTHER
        self._frame[y : y + h, x : x + w] = (210, 60, 30)


class _FakeYolo:
    def __init__(self, *args, **kwargs) -> None:
        pass

    def detect(self, frame) -> list:
        return [_TARGET, _OTHER]

    def largest(self, frame):
        return _OTHER


class _FakeAsync:
    def __init__(self, det) -> None:
        self._det = det

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def submit(self, frame, frame_id=None) -> list:
        self._id = frame_id
        return self._det.detect(frame)

    def latest(self) -> list:
        return self._det.detect(None)

    def latest_result(self):
        return self._det.detect(None), getattr(self, "_id", None), _TwoPeopleSource()._frame

    def detect_now(self, frame) -> list:
        return self._det.detect(frame)


class _LosingTracker:
    """Tracks the first selection for 3 frames, then reports LOST; any later
    selection keeps tracking.  Records every init() box."""

    inits: list = []

    def __init__(self, kind: str = "kcf", lost_after: int = 10, max_side: int = 0) -> None:
        self._bbox = None
        self._n = 0
        _LosingTracker.inits = []

    def init(self, frame, bbox) -> None:
        self._bbox = tuple(bbox)
        self._n = 0
        _LosingTracker.inits.append(tuple(bbox))

    def update(self, frame):
        from tracker_app.objecttracker import TrackState

        if self._bbox is None:
            return TrackState.IDLE, None
        self._n += 1
        if len(_LosingTracker.inits) == 1 and self._n > 3:
            return TrackState.LOST, None
        return TrackState.TRACKING, self._bbox

    @property
    def bbox(self):
        return self._bbox

    @property
    def misses(self) -> int:
        return 0

    def reset(self) -> None:
        self._bbox = None


class TestTargetLossAndWebControl:
    def _run(self, monkeypatch, caplog, extra: list[str]) -> int:
        import logging

        import run

        monkeypatch.setattr(run, "VideoSource", lambda *a, **k: _TwoPeopleSource())
        monkeypatch.setattr(run, "YoloDetector", _FakeYolo)
        monkeypatch.setattr(run, "AsyncDetector", _FakeAsync)
        monkeypatch.setattr(run, "ObjectTracker", _LosingTracker)
        caplog.set_level(logging.INFO)
        x, y, w, h = _TARGET
        return run.main(
            ["--source", "clip.mp4", "--headless", "--detector", "yolo", "--identity-guard"]
            + ["--roi", f"{x},{y},{w},{h}", "--max-seconds", "10"]
            + extra
        )

    def test_manual_selection_never_switches_person_after_loss(self, monkeypatch, caplog) -> None:
        """Default (no --auto-acquire): a lost target means hover + wait for a
        click.  The old code jumped to the largest person on its own."""
        assert self._run(monkeypatch, caplog, []) == 0
        assert _LosingTracker.inits == [_TARGET]  # never re-initialised
        assert "target lost — hovering, select a target again" in caplog.text
        assert "lost_events=1" in caplog.text  # the loss is now counted

    def test_auto_acquire_prefers_the_same_colours_over_the_largest(
        self, monkeypatch, caplog
    ) -> None:
        assert self._run(monkeypatch, caplog, ["--auto-acquire"]) == 0
        assert _LosingTracker.inits == [_TARGET, _TARGET]  # not the larger _OTHER
        assert "re-acquired the same target" in caplog.text

    def test_best_match_refuses_ambiguous_or_different_people(self) -> None:
        frame = _TwoPeopleSource()._frame
        guard = IdentityGuard()
        guard.register(frame, _TARGET)
        assert guard.best_match(frame, [_TARGET, _OTHER]) == _TARGET
        assert guard.best_match(frame, [_OTHER]) is None  # different colours
        twin = (250, 150, 60, 140)
        frame2 = frame.copy()
        frame2[150:290, 250:310] = (30, 30, 210)  # a second red person
        assert guard.best_match(frame2, [_TARGET, twin]) is None  # ambiguous

    def test_enable_control_with_web_page_requires_a_token(self, monkeypatch) -> None:
        import run

        monkeypatch.delenv("TRACKER_WEB_TOKEN", raising=False)
        rc = run.main(["--source", "0", "--stream-port", "8099", "--enable-control"])
        assert rc == 2

    def test_web_click_and_reset_need_the_token(self) -> None:
        import json
        import socket
        import urllib.error
        import urllib.request

        from tracker_app.streamer import VideoStreamer

        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            port = s.getsockname()[1]
        st = VideoStreamer(http_port=port, udp_port=0, token="s3cret")
        st.start()
        try:
            base = f"http://127.0.0.1:{port}"

            def post(path: str, token: str | None) -> int:
                req = urllib.request.Request(
                    base + path, data=json.dumps({"x": 0.5, "y": 0.5}).encode(), method="POST"
                )
                req.add_header("Content-Type", "application/json")
                if token is not None:
                    req.add_header("X-Token", token)
                try:
                    return urllib.request.urlopen(req, timeout=5).status
                except urllib.error.HTTPError as exc:
                    return exc.code

            assert post("/click", None) == 403
            assert post("/click", "wrong") == 403
            assert post("/reset", None) == 403
            assert st.get_click() is None and not st.check_reset()
            assert post("/click", "s3cret") == 204
            assert st.get_click() == (0.5, 0.5)
            assert post("/reset", "s3cret") == 204
            assert st.check_reset()
            # the page itself still loads with ?token= in the URL
            assert urllib.request.urlopen(base + "/?token=s3cret", timeout=5).status == 200
        finally:
            st.stop()

    def test_dev_video_path_is_a_live_camera(self) -> None:
        from tracker_app.camera import VideoSource

        src = VideoSource("/dev/video99", 640, 480, 30, "MJPG")
        with pytest.raises(RuntimeError):
            src.open()  # no such device here; only the classification matters
        assert src.is_live is True


# ──────────────────────────────── 7. fast motion vs. late YOLO results ──────
class _FastPersonClip:
    """A person-like block swinging left/right at up to ~23 px per frame."""

    W, H, BW, BH, PERIOD = 640, 480, 70, 160, 60

    def __init__(self, frames: int = 150) -> None:
        rng = np.random.default_rng(0)
        bg = rng.integers(40, 200, (self.H // 16 + 1, self.W // 16 + 1, 3), dtype=np.uint8)
        self.bg = bg.repeat(16, 0).repeat(16, 1)[: self.H, : self.W].copy()
        self.n = frames
        self.i = -1

    def truth(self, i: int) -> tuple[int, int, int, int]:
        cx = self.W / 2 + 220 * np.sin(2 * np.pi * i / self.PERIOD)
        return (int(cx - self.BW / 2), 160, self.BW, self.BH)

    def render(self, i: int):
        f = self.bg.copy()
        x, y, w, h = self.truth(i)
        f[y : y + h, x : x + w] = (40, 40, 200)
        f[y + 20 : y + 60, x + 15 : x + 55] = (180, 200, 230)
        f[y + 90 : y + h, x : x + w : 10] = (20, 20, 120)
        return f


class TestFastMotionWithLateDetections:
    def test_async_detector_reports_the_frame_it_looked_at(self) -> None:
        import time

        from tracker_app.objecttracker import AsyncDetector

        class Det:
            def detect(self, frame):
                return [(int(frame[0, 0, 0]), 0, 10, 10)]

        adet = AsyncDetector(Det())
        adet.start()
        try:
            frame = np.full((20, 20, 3), 7, np.uint8)
            adet.submit(frame, 41)
            for _ in range(200):
                boxes, fid, f = adet.latest_result()
                if fid is not None:
                    break
                time.sleep(0.01)
            assert fid == 41 and boxes == [(7, 0, 10, 10)] and int(f[0, 0, 0]) == 7
            assert adet.detect_now(np.full((20, 20, 3), 9, np.uint8)) == [(9, 0, 10, 10)]
        finally:
            adet.stop()

    def test_guard_patience_counts_frames_when_checks_are_sparse(self) -> None:
        guard = IdentityGuard(check_every=1, patience=20)
        frame = np.zeros((100, 100, 3), np.uint8)
        guard.register(frame, (10, 10, 20, 40))
        results = [guard.verify(frame, (10, 10, 20, 40), [], weight=5).status for _ in range(4)]
        assert results[:3] == [GuardStatus.UNCERTAIN] * 3 and results[3] is GuardStatus.LOST

    def test_fast_person_is_not_pulled_back_to_where_yolo_saw_them(
        self, monkeypatch, caplog
    ) -> None:
        """YOLO results arrive 1-6 frames late (--detect-every 5).  The guard
        used to compare them with the *current* tracker box, judged the
        tracker to have drifted and re-initialised it on the old position:
        25-41 false corrections and a lost target at ~23 px/frame."""
        import logging

        import run

        clip = _FastPersonClip()

        class Src:
            is_live = False

            def __init__(self, *a, **k) -> None:
                pass

            def open(self) -> None:
                pass

            def read(self):
                clip.i += 1
                if clip.i >= clip.n:
                    return False, None
                return True, clip.render(clip.i)

            def release(self) -> None:
                pass

        class Yolo:
            def __init__(self, *a, **k) -> None:
                pass

            def detect(self, frame):
                return [clip.truth(clip.i)]

            def largest(self, frame):
                return clip.truth(clip.i)

        class LateAsync:
            """The result for a submitted frame shows up one frame later."""

            def __init__(self, det) -> None:
                self.queue: list = []
                self.res: tuple = ([], None, None)

            def start(self) -> None:
                pass

            def stop(self) -> None:
                pass

            def _tick(self) -> None:
                while self.queue and self.queue[0][0] + 1 <= clip.i:
                    fid, frame = self.queue.pop(0)
                    self.res = ([clip.truth(fid)], fid, frame)

            def submit(self, frame, frame_id=None) -> list:
                self._tick()
                self.queue.append((clip.i, frame.copy()))
                return list(self.res[0])

            def latest(self) -> list:
                self._tick()
                return list(self.res[0])

            def latest_result(self) -> tuple:
                self._tick()
                return self.res

            def detect_now(self, frame) -> list:
                return [clip.truth(clip.i)]

        monkeypatch.setattr(run, "VideoSource", Src)
        monkeypatch.setattr(run, "YoloDetector", Yolo)
        monkeypatch.setattr(run, "AsyncDetector", LateAsync)
        caplog.set_level(logging.INFO)
        x, y, w, h = clip.truth(0)
        rc = run.main(
            ["--source", "clip.mp4", "--headless", "--detector", "yolo", "--identity-guard"]
            + ["--tracker", "kcf", "--track-scale", "0.5", "--detect-every", "5"]
            + ["--roi", f"{x},{y},{w},{h}"]
        )
        assert rc == 0
        assert "drift corrected" not in caplog.text
        assert "target lost" not in caplog.text
        assert "tracked=100.0%" in caplog.text


class _MissingTracker(_LosingTracker):
    """Reports misses (failure) from the 3rd update until it is re-initialised."""

    def update(self, frame):
        from tracker_app.objecttracker import TrackState

        if self._bbox is None:
            return TrackState.IDLE, None
        self._n += 1
        if len(_LosingTracker.inits) == 1 and self._n > 2:
            self._misses = self._n - 2
            if self._misses >= 10:
                return TrackState.LOST, None
            return TrackState.TRACKING, self._bbox
        self._misses = 0
        return TrackState.TRACKING, self._bbox

    @property
    def misses(self) -> int:
        return getattr(self, "_misses", 0)


class TestReseedWhileTrackerMisses:
    def test_failing_tracker_is_reseeded_on_the_same_person(self, monkeypatch, caplog) -> None:
        """KCF reports misses (fast move, turn): before --lost-after turns it
        LOST, YOLO on the current frame re-seeds it on the person with the
        target's colours (not the larger bystander)."""
        import logging

        import run

        monkeypatch.setattr(run, "VideoSource", lambda *a, **k: _TwoPeopleSource())
        monkeypatch.setattr(run, "YoloDetector", _FakeYolo)
        monkeypatch.setattr(run, "AsyncDetector", _FakeAsync)
        monkeypatch.setattr(run, "ObjectTracker", _MissingTracker)
        caplog.set_level(logging.INFO)
        x, y, w, h = _TARGET
        rc = run.main(
            ["--source", "clip.mp4", "--headless", "--detector", "yolo", "--identity-guard"]
            + ["--roi", f"{x},{y},{w},{h}"]
        )
        assert rc == 0
        assert _LosingTracker.inits == [_TARGET, _TARGET]
        assert "re-seeded on the same person" in caplog.text
        assert "target lost" not in caplog.text


class TestTrackerMaxSide:
    def test_large_target_is_tracked_on_a_smaller_frame(self) -> None:
        """A person close to the camera: the tracker works on a shrunk frame
        and still returns boxes in the caller's coordinates."""
        from tracker_app.objecttracker import ObjectTracker, TrackState

        rng = np.random.default_rng(1)
        bg = rng.integers(0, 255, (30, 40, 3), dtype=np.uint8).repeat(8, 0).repeat(8, 1)
        full = ObjectTracker("kcf")
        small = ObjectTracker("kcf", max_side=128)
        for trk in (full, small):
            trk.init(bg, (40, 10, 180, 220))
        assert full.work_scale == 1.0 and abs(small.work_scale - 128 / 220) < 1e-6
        for i in range(1, 6):
            frame = np.roll(bg, 4 * i, axis=1)
            (_, b_full), (s_small, b_small) = full.update(frame), small.update(frame)
        assert s_small is TrackState.TRACKING and b_full[0] > 40
        assert all(abs(p - q) <= 6 for p, q in zip(b_full, b_small))

    def test_small_target_is_not_rescaled(self) -> None:
        from tracker_app.objecttracker import ObjectTracker

        frame = np.zeros((240, 320, 3), np.uint8)
        trk = ObjectTracker("kcf", max_side=128)
        trk.init(frame, (10, 10, 43, 90))
        assert trk.work_scale == 1.0
        assert trk.update(frame)[1] == (10, 10, 43, 90)  # size kept despite rounding
