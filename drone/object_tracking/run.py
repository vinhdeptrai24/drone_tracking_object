#!/usr/bin/env python3
"""Single-object tracker for the drone — laptop first, Raspberry Pi later.

Examples
--------
Laptop, click on a detected person to follow::

    python run.py --source 0 --detector yolo

Laptop, pick the target with the mouse (draw a box)::

    python run.py --source 2

Auto-acquire a person with YOLO when the tracker is lost (needs ultralytics)::

    python run.py --source 2 --detector yolo --classes person

Headless on the Pi, recording video + CSV::

    python run.py --source picam --headless --record runs/

Send yaw-rate/forward commands to a flight controller (off by default)::

    python run.py --source 2 --mavlink /dev/ttyACM0 --enable-control

Keys in the preview window
--------------------------
    s  select a new target (draw box)   d  re-acquire with the detector
    r  reset tracker (back to browse)   p  pause
    q / ESC  quit
"""

from __future__ import annotations

import argparse
import logging
import math
import os
import signal
import sys
import threading
import time


def _configure_qt() -> None:
    """OpenCV's wheel only ships the Qt *xcb* plugin."""
    plat = os.environ.get("QT_QPA_PLATFORM", "")
    if (
        os.environ.get("WAYLAND_DISPLAY")
        and os.environ.get("DISPLAY")
        and (not plat or "wayland" in plat)
    ):
        os.environ["QT_QPA_PLATFORM"] = "xcb"
    if "QT_QPA_FONTDIR" not in os.environ:
        for cand in ("/usr/share/fonts/TTF", "/usr/share/fonts/truetype/dejavu"):
            if os.path.isdir(cand):
                os.environ["QT_QPA_FONTDIR"] = cand
                break


_configure_qt()

# ruff: noqa: E402 - cv2 and the app import must happen after the Qt env setup above
import cv2

from tracker_app.camera import VideoSource
from tracker_app.guidance import Guidance, GuidanceConfig
from tracker_app.identity_guard import GuardStatus, IdentityGuard
from tracker_app.kalman_tracker import KalmanBoxTracker
from tracker_app.mavlink_out import DEFAULT_MAVLINK_BAUD, MavlinkLink
from tracker_app.objecttracker import (
    AsyncDetector,
    ObjectTracker,
    TrackState,
    YoloDetector,
    draw_bbox,
    select_roi_interactive,
)
from tracker_app.recorder import FrameRecord, Recorder, Stats
from tracker_app.streamer import VideoStreamer

logger = logging.getLogger("tracker")


# ──────────────────────────────────────────────────────── mouse click state ──
_click_lock = threading.Lock()
_click: dict = {"x": -1, "y": -1, "pressed": False}


def _mouse_cb(event, x, y, flags, param) -> None:
    if event == cv2.EVENT_LBUTTONDOWN:
        with _click_lock:
            _click["x"] = x
            _click["y"] = y
            _click["pressed"] = True


def _consume_click():
    """Return (x, y) if a click is pending, else None; clears the flag."""
    with _click_lock:
        if _click["pressed"]:
            _click["pressed"] = False
            return _click["x"], _click["y"]
    return None


def _point_in_bbox(px: int, py: int, bbox) -> bool:
    bx, by, bw, bh = bbox
    return bx <= px <= bx + bw and by <= py <= by + bh


def _norm_to_pixel(xn: float, yn: float, frame) -> tuple[int, int]:
    """Convert normalised [0,1] streamer click to pixel coordinates."""
    h, w = frame.shape[:2]
    return int(xn * w), int(yn * h)


def _near(box, detections, reach: float = 1.5) -> list:
    """Detections whose centre is within reach x the larger side of *box*."""
    x, y, w, h = box
    cx, cy, r = x + w / 2, y + h / 2, reach * max(w, h)
    return [d for d in detections if math.hypot(d[0] + d[2] / 2 - cx, d[1] + d[3] / 2 - cy) <= r]


def _best_yolo_box(tracker_box, yolo_dets, min_iou: float = 0.2):
    """Return the YOLO detection box that best overlaps tracker_box, or None."""
    if not yolo_dets or tracker_box is None:
        return None
    tx, ty, tw, th = tracker_box
    best_iou, best_box = 0.0, None
    for dx, dy, dw, dh in yolo_dets:
        ix1, iy1 = max(tx, dx), max(ty, dy)
        ix2, iy2 = min(tx + tw, dx + dw), min(ty + th, dy + dh)
        if ix2 <= ix1 or iy2 <= iy1:
            continue
        inter = (ix2 - ix1) * (iy2 - iy1)
        union = tw * th + dw * dh - inter
        iou = inter / union if union > 0 else 0.0
        if iou > best_iou:
            best_iou, best_box = iou, (dx, dy, dw, dh)
    return best_box if best_iou >= min_iou else None


# ──────────────────────────────────────────────────────────────── arg parse ──
def parse_args(argv=None):
    p = argparse.ArgumentParser(description="single-object tracker")
    src = p.add_argument_group("video")
    src.add_argument(
        "--source", default="2", help="camera index, /dev/videoN, file, rtsp://, or 'picam'"
    )
    src.add_argument("--width", type=int, default=640)
    src.add_argument("--height", type=int, default=480)
    src.add_argument("--fps", type=int, default=30)
    src.add_argument("--fourcc", default="MJPG")
    src.add_argument("--headless", action="store_true", help="no preview window (Pi / ssh)")
    src.add_argument(
        "--max-seconds", type=float, default=0.0, help="stop after N seconds (0 = forever)"
    )

    trk = p.add_argument_group("tracking")
    trk.add_argument("--tracker", default="csrt", choices=["csrt", "kcf", "mil"])
    trk.add_argument("--roi", default="", help="initial box as x,y,w,h (skips the mouse selection)")
    trk.add_argument(
        "--auto-acquire",
        action="store_true",
        help="when no --roi is given, start on the largest detection and re-acquire "
        "after a loss (prefers the same colours). Without it the operator selects by "
        "click (window or web page) and a lost target means hover + select again",
    )
    trk.add_argument("--detector", default="none", choices=["none", "yolo"])
    trk.add_argument("--model", default="yolov8n.pt")
    trk.add_argument("--classes", default="person")
    trk.add_argument("--conf", type=float, default=0.35)
    trk.add_argument("--imgsz", type=int, default=320)
    trk.add_argument("--lost-after", type=int, default=10, help="frames without update before LOST")
    trk.add_argument(
        "--track-scale",
        type=float,
        default=1.0,
        help="downscale frames for the tracker (0.5 = 2x faster on a Pi)",
    )
    trk.add_argument(
        "--track-max-side",
        type=int,
        default=128,
        help="shrink the tracker's frame further so the target box is at most this many "
        "pixels on its longer side, and round the box to multiples of 8 (a person close "
        "to the camera made KCF take ~210 ms per frame on a Pi 4); 0 = off",
    )
    trk.add_argument(
        "--detect-every",
        type=int,
        default=1,
        help="run YOLO every N frames in browse mode (1=every frame)",
    )
    trk.add_argument(
        "--no-kalman",
        action="store_true",
        help="disable Kalman filter smoothing (use raw CSRT box)",
    )
    trk.add_argument(
        "--kalman-occlusion",
        type=int,
        default=5,
        help="frames to hold Kalman prediction when CSRT loses target (default 5)",
    )

    g = p.add_argument_group("guidance")
    g.add_argument("--deadband", type=float, default=0.06)
    g.add_argument("--yaw-gain", type=float, default=45.0)
    g.add_argument("--max-yaw-rate", type=float, default=30.0)
    g.add_argument("--forward-gain", type=float, default=0.8)
    g.add_argument("--max-forward", type=float, default=0.3)
    g.add_argument("--desired-size", type=float, default=0.30)
    g.add_argument("--invert-yaw", action="store_true")

    guard = p.add_argument_group("identity guard")
    guard.add_argument(
        "--identity-guard",
        action="store_true",
        help="prevent tracker drifting to wrong person (needs --detector yolo)",
    )
    guard.add_argument(
        "--guard-check-every",
        type=int,
        default=2,
        help="the guard checks every new YOLO result; patience = --guard-patience x N "
        "frames (default 2 -> 20 frames)",
    )
    guard.add_argument(
        "--guard-iou-thresh",
        type=float,
        default=0.20,
        help="min IoU to consider CSRT box on a detection (default 0.20)",
    )
    guard.add_argument(
        "--guard-appear-thresh",
        type=float,
        default=0.45,
        help="min appearance similarity to confirm target (default 0.45)",
    )
    guard.add_argument(
        "--guard-patience",
        type=int,
        default=10,
        help="uncertain time before LOST, in units of --guard-check-every frames (default 10)",
    )

    out = p.add_argument_group("output")
    out.add_argument("--record", default="", help="directory for CSV + mp4")
    out.add_argument("--no-video", action="store_true")
    out.add_argument(
        "--stream-port",
        type=int,
        default=0,
        help="HTTP control UI / click / reset / status port (e.g. 8080); 0 = disabled",
    )
    out.add_argument(
        "--web-token",
        default=os.environ.get("TRACKER_WEB_TOKEN", ""),
        help="access token for POST /click and /reset; open http://<PI_IP>:PORT/?token=... "
        "(default: $TRACKER_WEB_TOKEN). Required with --enable-control",
    )
    out.add_argument(
        "--udp-host",
        default="127.0.0.1",
        help="operator laptop IP for the H.264 RTP/UDP stream (default: 127.0.0.1)",
    )
    out.add_argument(
        "--udp-port",
        type=int,
        default=5600,
        help="RTP/UDP destination port for the H.264 video (default: 5600; 0 = disable video)",
    )
    out.add_argument(
        "--stream-bitrate",
        type=int,
        default=1500,
        help="H.264 target bitrate in kbit/s (default: 1500)",
    )
    out.add_argument(
        "--stream-encoder",
        default="auto",
        choices=["auto", "v4l2", "x264"],
        help="H.264 encoder: auto (v4l2h264enc then x264enc), v4l2 (hardware), or x264 (software)",
    )
    out.add_argument("--mavlink", default="", help="e.g. /dev/ttyACM0, udp:127.0.0.1:14550")
    out.add_argument(
        "--mavlink-baud",
        type=int,
        default=DEFAULT_MAVLINK_BAUD,
        help=f"serial baud rate for MAVLink (default: {DEFAULT_MAVLINK_BAUD})",
    )
    out.add_argument("--enable-control", action="store_true", help="actually transmit commands")
    out.add_argument(
        "--bypass-arm-check",
        action="store_true",
        help="skip GUIDED+armed check — for simulator testing only",
    )
    return p.parse_args(argv)


def parse_roi(text: str):
    if not text:
        return None
    parts = [int(float(v)) for v in text.replace(" ", "").split(",")]
    if len(parts) != 4:
        raise SystemExit("--roi must be x,y,w,h")
    return tuple(parts)


def _scale_box(box, f: float):
    return tuple(int(round(v * f)) for v in box)


def _imshow(win: str, frame) -> bool:
    """Show a frame; return False if the GUI backend is unusable."""
    try:
        cv2.imshow(win, frame)
        return True
    except cv2.error as exc:
        first = str(exc).strip().splitlines()[0]
        logger.warning("preview window unavailable (%s); continuing headless", first)
        return False


def _select_roi(frame):
    try:
        return select_roi_interactive(frame)
    except cv2.error as exc:
        logger.warning("cannot open the selection window (%s)", str(exc).strip().splitlines()[0])
        logger.info("hint: QT_QPA_PLATFORM=xcb python run.py ...  (or pass --roi x,y,w,h)")
        return None


# ─────────────────────────────────────────────────────────────────── HUD ────
def hud(
    frame,
    state,
    err,
    cmd,
    fps,
    tracker_kind,
    recording,
    browse_mode=False,
    guard_note="",
    kalman_vel=None,
):
    h, w = frame.shape[:2]
    cv2.line(frame, (w // 2, 0), (w // 2, h), (60, 60, 60), 1)
    cv2.line(frame, (0, h // 2), (w, h // 2), (60, 60, 60), 1)

    if browse_mode:
        colour = (0, 220, 255)
        label = f"BROWSE  {tracker_kind}  {fps:4.1f} fps"
    else:
        colour = (0, 220, 0) if state == TrackState.TRACKING else (0, 140, 255)
        label = f"{state.value}  {tracker_kind}  {fps:4.1f} fps"

    cv2.putText(frame, label, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colour, 1, cv2.LINE_AA)
    cv2.putText(
        frame,
        f"err x={err.err_x:+.2f} y={err.err_y:+.2f} size={err.size_frac:.2f}",
        (8, 40),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (220, 220, 220),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        frame,
        f"yaw={cmd.yaw_rate:+.1f} deg/s  fwd={cmd.forward:+.2f} m/s",
        (8, 60),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.5,
        (220, 220, 220),
        1,
        cv2.LINE_AA,
    )

    if guard_note and guard_note not in ("", "skip", "not registered", "CONFIRMED"):
        guard_colours = {
            "CORRECTED": (255, 0, 255),
            "UNCERTAIN": (0, 165, 255),
            "LOST": (0, 0, 220),
        }
        gc = guard_colours.get(guard_note, (200, 200, 200))
        cv2.putText(
            frame,
            f"GUARD: {guard_note}",
            (8, 80),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            gc,
            1,
            cv2.LINE_AA,
        )

    if kalman_vel is not None:
        vx, vy = kalman_vel
        cv2.putText(
            frame,
            f"KF vx={vx:+.1f} vy={vy:+.1f} px/s",
            (8, 100),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (160, 255, 160),
            1,
            cv2.LINE_AA,
        )

    if browse_mode:
        cv2.putText(
            frame,
            "Click on a person to track",
            (8, h - 12),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 220, 255),
            1,
            cv2.LINE_AA,
        )
    else:
        cv2.putText(
            frame,
            "r=reset  s=select  q=quit",
            (8, h - 12),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (160, 160, 160),
            1,
            cv2.LINE_AA,
        )

    if recording:
        cv2.circle(frame, (w - 18, 18), 6, (0, 0, 220), -1)
        cv2.putText(
            frame, "REC", (w - 62, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 220), 1, cv2.LINE_AA
        )
    step = int(w * 0.06)
    cv2.rectangle(
        frame, (w // 2 - step, h // 2 - step), (w // 2 + step, h // 2 + step), (90, 90, 90), 1
    )


# ───────────────────────────────────────────────────────────────── main ─────
def main(argv=None) -> int:
    if not logging.getLogger().handlers:
        logging.basicConfig(level=logging.INFO, format="%(message)s")

    args = parse_args(argv)
    if args.enable_control and args.stream_port and not args.web_token:
        # Anyone on the Wi-Fi could otherwise pick the person the drone follows.
        logger.error("--enable-control with --stream-port needs --web-token (or TRACKER_WEB_TOKEN)")
        return 2

    stop_event = threading.Event()
    stop_signals: list[int] = []

    def _handle_signal(signum, _frame) -> None:
        # No logging here: writing to stderr from a signal handler while the
        # main thread is writing raises "reentrant call" (seen on the Pi at
        # systemctl restart).  The signal is logged after the loop.
        stop_signals.append(signum)
        stop_event.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            signal.signal(sig, _handle_signal)
        except (ValueError, OSError):
            # signal.signal only works on the main thread
            pass

    source = VideoSource(args.source, args.width, args.height, args.fps, args.fourcc)
    detector = None
    yolo = None
    link = None
    rec = None
    streamer = None
    gui_ok = False
    stats = Stats()
    exit_code = 0

    try:
        try:
            source.open()
        except RuntimeError as exc:
            logger.error("cannot open video source: %s", exc)
            logger.error(
                "hint: check the device path/index, that no other process owns the "
                "camera, and that the user is in the 'video' group"
            )
            return 1
        ok, frame = source.read()
        if not ok or frame is None:
            raise SystemExit("no frame from source")

        # ── detector ──────────────────────────────────────────────────────────
        if args.detector == "yolo":
            classes = tuple(c.strip() for c in args.classes.split(",") if c.strip())
            yolo = YoloDetector(args.model, classes, args.conf, args.imgsz)
            detector = AsyncDetector(yolo)
            detector.start()
            logger.info("detector: %s  classes=%s  (async thread)", args.model, classes)

        # ── tracker / guidance / mavlink ──────────────────────────────────────
        tracker = ObjectTracker(
            args.tracker, lost_after=args.lost_after, max_side=max(0, args.track_max_side)
        )
        guidance = Guidance(
            GuidanceConfig(
                deadband=args.deadband,
                yaw_gain=args.yaw_gain,
                max_yaw_rate=args.max_yaw_rate,
                forward_gain=args.forward_gain,
                max_forward=args.max_forward,
                desired_height_frac=args.desired_size,
                invert_yaw=args.invert_yaw,
            )
        )

        if args.mavlink:
            link = MavlinkLink(
                args.mavlink,
                baud=args.mavlink_baud,
                dry_run=not args.enable_control,
                bypass_checks=args.bypass_arm_check,
            ).connect()
            logger.info(
                "mavlink: %s  control=%s",
                args.mavlink,
                "ENABLED" if args.enable_control else "dry-run",
            )

        rec = (
            Recorder(args.record, video_fps=float(args.fps), write_video=not args.no_video)
            if args.record
            else None
        )

        # ── identity guard (optional) ─────────────────────────────────────────
        guard = None
        if args.identity_guard:
            if detector is None:
                logger.warning("warning: --identity-guard needs --detector yolo; guard disabled")
            else:
                # The guard checks each new YOLO result once, in the frame YOLO
                # looked at (see the tracking loop), so its counters are in frames.
                frames_per_unit = max(1, args.guard_check_every)
                guard = IdentityGuard(
                    check_every=1,
                    iou_thresh=args.guard_iou_thresh,
                    appear_thresh=args.guard_appear_thresh,
                    patience=args.guard_patience * frames_per_unit,
                    occlusion_patience=20 * frames_per_unit,
                    post_occlusion_frames=6 * frames_per_unit,
                )
                logger.info(
                    "identity guard: ON  (every YOLO result, iou=%s appear=%s "
                    "patience=%d frames correction=0.55 margin=0.08)",
                    args.guard_iou_thresh,
                    args.guard_appear_thresh,
                    guard.patience,
                )

        # ── video stream + HTTP control (optional) ─────────────────────────────
        # Video is H.264 over RTP/UDP; the HTTP server only carries the control UI
        # (click / reset / status) and is independent of the video path.
        if args.stream_port or args.udp_port:
            streamer = VideoStreamer(
                http_port=args.stream_port,
                udp_host=args.udp_host,
                udp_port=args.udp_port,
                bitrate_kbps=args.stream_bitrate,
                fps=args.fps,
                encoder=args.stream_encoder,
                token=args.web_token,
            )
            streamer.start()

        # ── initial target ─────────────────────────────────────────────────────
        bbox = parse_roi(args.roi)

        # --auto-acquire: choose the largest detection once, at start-up. In
        # headless mode there is no mouse, so this is the only way to begin.
        if bbox is None and yolo is not None and args.auto_acquire:
            bbox = yolo.largest(frame)
            if bbox:
                logger.info("detector acquired %s", bbox)

        # browse_mode = True when YOLO is active and no initial target is set
        browse_mode = (detector is not None) and (bbox is None)

        if bbox is None and not args.headless and not browse_mode:
            bbox = _select_roi(frame)
            if bbox is None:
                logger.info("no target selected — press s to select one")
        if bbox is None and args.headless and not browse_mode:
            logger.info("no --roi given and no detector: running untracked")

        scale = max(0.2, min(1.0, args.track_scale))
        small = frame if scale == 1.0 else cv2.resize(frame, None, fx=scale, fy=scale)
        if scale != 1.0:
            logger.info("tracking on %dx%d (scale %s)", small.shape[1], small.shape[0], scale)

        # Kalman filter state (None until a target is selected). Initialised
        # before the acquisition block so the first target keeps its filter.
        kf = None
        last_wh = (80, 180)  # last known w,h used for occlusion prediction

        if bbox:
            tracker.init(small, _scale_box(bbox, scale))
            browse_mode = False
            guidance.set_target_reference(bbox, frame)
            if guard:
                guard.register(frame, bbox)
            if not args.no_kalman:
                kf = KalmanBoxTracker(bbox, dt=1.0 / max(1, args.fps))
                last_wh = (bbox[2], bbox[3])

        # ── loop state ─────────────────────────────────────────────────────────
        paused = False
        t_start = time.time()
        fps_ema = 0.0
        last_t = time.time()
        last_detect_try = 0.0
        frame_idx = 0
        detect_every = max(1, int(args.detect_every))

        # cached detections for browse mode (avoid running YOLO every single frame)
        cached_detections: list = []
        # tracker box per frame id, tagged with the tracker generation: YOLO
        # results arrive a few frames late and are checked against the box the
        # tracker had in the frame YOLO looked at
        track_hist: dict[int, tuple[int, tuple]] = {}
        # while the tracker reports misses, look for the target with YOLO at
        # these miss counts (before --lost-after turns the track LOST)
        reseed_at = {3, max(4, args.lost_after - 2)}
        last_guard: tuple[int, int] | None = None  # (generation, frame id) last checked

        gui_ok = not args.headless
        WIN = "tracker"

        if gui_ok:
            cv2.namedWindow(WIN)
            cv2.setMouseCallback(WIN, _mouse_cb)

        if browse_mode:
            logger.info("browse mode — YOLO scanning, click on a person to track")
        else:
            logger.info(
                "tracking — r=reset, s=select, d=detect, p=pause, q=quit"
                if gui_ok
                else "tracking (headless)"
            )

        while not stop_event.is_set():
            if args.max_seconds and time.time() - t_start >= args.max_seconds:
                break
            if frame_idx > 0:
                ok, frame = source.read()
                if not ok or frame is None:
                    if stop_event.is_set():
                        # the signal interrupted the read: a stop, not a camera fault
                        break
                    if source.is_live:
                        # A live camera stopped delivering frames (unplugged,
                        # USB reset).  Exit non-zero so that systemd's
                        # Restart=on-failure restarts the service.
                        logger.error("camera stopped delivering frames — exiting with code 1")
                        exit_code = 1
                    else:
                        logger.info("end of stream")
                    break
            frame_idx += 1
            small = frame if scale == 1.0 else cv2.resize(frame, None, fx=scale, fy=scale)

            now = time.time()
            dt = now - last_t
            last_t = now
            inst_fps = 1.0 / dt if dt > 1e-6 else 0.0
            fps_ema = inst_fps if fps_ema == 0 else 0.9 * fps_ema + 0.1 * inst_fps

            if paused:
                if link is not None:
                    link.send(0.0, 0.0)
                if gui_ok:
                    gui_ok = _imshow(WIN, frame)
                    if gui_ok:
                        key = cv2.waitKey(1) & 0xFF
                        if key in (27, ord("q")):
                            break
                        elif key == ord("p"):
                            paused = not paused
                if args.record and rec is not None:
                    rec.video(frame)
                time.sleep(0.03)
                continue

            vis = frame.copy()

            # ── BROWSE MODE ────────────────────────────────────────────────
            if browse_mode and detector is not None:
                if streamer:
                    streamer.set_status("BROWSE", fps_ema)

                # Honour --detect-every in browse mode
                if frame_idx % detect_every == 0 or not cached_detections:
                    cached_detections = detector.submit(frame, frame_idx)
                else:
                    cached_detections = detector.latest()

                # draw all detected persons
                for i, det_box in enumerate(cached_detections):
                    draw_bbox(vis, det_box, (0, 220, 0), f"person {i + 1}")

                # check for click → select target (mouse or streamer)
                click = _consume_click()
                if click is None and streamer:
                    raw = streamer.get_click()
                    if raw is not None:
                        click = _norm_to_pixel(raw[0], raw[1], frame)
                if click is not None:
                    cx, cy = click
                    hit = None
                    for det_box in cached_detections:
                        if _point_in_bbox(cx, cy, det_box):
                            hit = det_box
                            break
                    if hit is not None:
                        tracker.init(small, _scale_box(hit, scale))
                        browse_mode = False
                        guidance.set_target_reference(hit, frame)
                        if guard:
                            guard.register(frame, hit)
                        if not args.no_kalman:
                            kf = KalmanBoxTracker(hit, dt=1.0 / max(1, args.fps))
                            last_wh = (hit[2], hit[3])
                        logger.info("tracking target at %s", hit)
                    else:
                        logger.info("clicked empty area — still in browse mode")

                # Headless/autonomous: there is no mouse, so take the largest
                # detection as soon as one appears. Also re-acquires after a
                # target loss without operator input.
                if args.auto_acquire and browse_mode and cached_detections:
                    hit = max(cached_detections, key=lambda b: b[2] * b[3])
                    tracker.init(small, _scale_box(hit, scale))
                    browse_mode = False
                    guidance.set_target_reference(hit, frame)
                    if guard:
                        guard.register(frame, hit)
                    if not args.no_kalman:
                        kf = KalmanBoxTracker(hit, dt=1.0 / max(1, args.fps))
                        last_wh = (hit[2], hit[3])
                    logger.info("auto-acquired target at %s", hit)

                # SAFETY: always command zero velocity (hover) in browse mode
                err = guidance.error(None, frame)
                cmd = guidance.command(err, tracking=False)
                if link is not None:
                    link.send(cmd.yaw_rate, cmd.forward)

                hud(
                    vis,
                    TrackState.IDLE,
                    err,
                    cmd,
                    fps_ema,
                    args.tracker,
                    bool(args.record),
                    browse_mode=True,
                )
                stats.add("BROWSE", 0.0, 0.0)

                if gui_ok:
                    gui_ok = _imshow(WIN, vis)
                if gui_ok:
                    key = cv2.waitKey(1) & 0xFF
                    if key in (27, ord("q")):
                        break
                    elif key == ord("p"):
                        paused = not paused

                if streamer:
                    streamer.push(vis)
                if args.record and rec is not None:
                    rec.log(
                        FrameRecord(
                            t=now - t_start,
                            frame=frame_idx,
                            state="BROWSE",
                            cx=0,
                            cy=0,
                            err_x=0,
                            err_y=0,
                            size_frac=0,
                            yaw_rate=0,
                            forward=0,
                            fps=fps_ema,
                        )
                    )
                    rec.video(vis)
                continue

            # ── TRACKING MODE ──────────────────────────────────────────────
            # Keep YOLO detections fresh (async, non-blocking, respecting --detect-every)
            if detector is not None and frame_idx % detect_every == 0:
                detector.submit(frame, frame_idx)

            state, box = tracker.update(small)
            if box is not None and scale != 1.0:
                box = _scale_box(box, 1.0 / scale)
            gen = getattr(tracker, "generation", 0)
            if state is TrackState.TRACKING and box is not None:
                track_hist[frame_idx] = (gen, box)
                if len(track_hist) > 120:
                    for old in [k for k in track_hist if k < frame_idx - 60]:
                        del track_hist[old]

            # ── identity guard check ───────────────────────────────────────
            # A YOLO result is a few frames old when it arrives.  Compare it with
            # the tracker box of the frame YOLO looked at, in that frame: against
            # the current box, a person who moves fast looks like a drift and
            # the guard used to "correct" the tracker back to where they had been.
            guard_note = ""
            if guard is not None and box is not None and state is TrackState.TRACKING:
                dets, det_id, det_frame = detector.latest_result()
                past = track_hist.get(det_id) if det_id is not None else None
                if past is not None and past[0] == gen and last_guard != (gen, det_id):
                    if last_guard is not None and last_guard[0] == gen and det_id > last_guard[1]:
                        weight = det_id - last_guard[1]
                    else:
                        weight = detect_every
                    last_guard = (gen, det_id)
                    gresult = guard.verify(det_frame, past[1], dets, weight=weight)
                    guard_note = gresult.status.value
                else:
                    gresult = None

                if (
                    gresult is not None
                    and gresult.status is GuardStatus.CORRECTED
                    and gresult.box is not None
                ):
                    # The tracker was on the wrong person in that frame.  Find the
                    # target in *this* frame before re-initialising the tracker.
                    new_box = gresult.box
                    if det_id != frame_idx:
                        new_box = guard.best_match(frame, detector.detect_now(frame))
                    if new_box is None:
                        guard_note = "UNCERTAIN"
                        logger.info(
                            "[guard] %s, but not confirmed in the current frame", gresult.note
                        )
                    else:
                        logger.info("[guard] %s", gresult.note)
                        tracker.init(small, _scale_box(new_box, scale))
                        box = new_box
                        state = TrackState.TRACKING
                        if kf is not None and not args.no_kalman:
                            kf.reset(box)
                            last_wh = (box[2], box[3])

                elif gresult is not None and gresult.status is GuardStatus.LOST:
                    # gave up after too many uncertain frames — command immediate hover!
                    logger.info("[guard] %s", gresult.note)
                    logger.info("target lost — hovering, select a target again")
                    stats.note_lost()
                    tracker.reset()
                    guard.reset()
                    guidance.reset()
                    kf = None
                    if link is not None:
                        link.send(0.0, 0.0)
                    if detector is not None:
                        browse_mode = True
                        cached_detections = []
                    continue

            # ── tracker failing: find the same person with YOLO ─────────────
            # KCF/CSRT report misses when the person moves fast or turns; after
            # --lost-after misses the target is LOST.  Before that, run YOLO on
            # this frame and re-seed the tracker on the person who matches the
            # target's colours, near where the tracker last had them.
            if (
                guard is not None
                and state is TrackState.TRACKING
                and box is not None
                and tracker.misses in reseed_at
            ):
                found = guard.best_match(frame, _near(box, detector.detect_now(frame)))
                if found is not None:
                    logger.info(
                        "[guard] tracker missed %d frames, re-seeded on the same person at %s",
                        tracker.misses,
                        found,
                    )
                    tracker.init(small, _scale_box(found, scale))
                    box = found
                    if kf is not None and not args.no_kalman:
                        kf.reset(box)
                        last_wh = (box[2], box[3])

            # ── target lost ───────────────────────────────────────────────
            # Manual selection (default): hover and wait for the operator to
            # select again — never switch to another person on our own.
            # --auto-acquire: re-acquire, preferring the person whose colours
            # match the lost target, otherwise the largest detection.
            if (
                state is TrackState.LOST
                and detector is not None
                and (not args.auto_acquire or now - last_detect_try > 0.5)
            ):
                last_detect_try = now
                stats.note_lost()
                found = None
                if args.auto_acquire:
                    boxes = detector.detect_now(frame)
                    if guard is not None:
                        found = guard.best_match(frame, boxes)
                    if found is not None:
                        logger.info("re-acquired the same target at %s", found)
                    elif boxes:
                        found = max(boxes, key=lambda b: b[2] * b[3])
                        guidance.set_target_reference(found, frame)
                        logger.info("re-acquired the largest person at %s", found)
                if found:
                    tracker.init(small, _scale_box(found, scale))
                    state, box = TrackState.TRACKING, found
                    if guard:
                        guard.register(frame, found)
                    if not args.no_kalman:
                        kf = KalmanBoxTracker(found, dt=1.0 / max(1, args.fps))
                        last_wh = (found[2], found[3])
                else:
                    # manual mode, or nothing to re-acquire → hover, back to browse mode
                    tracker.reset()
                    guidance.reset()
                    if guard:
                        guard.reset()
                    kf = None
                    if link is not None:
                        link.send(0.0, 0.0)
                    browse_mode = True
                    cached_detections = []
                    logger.info("target lost — hovering, select a target again")
                    continue

            # ── Kalman filter: smooth box, predict during brief occlusion ──
            guidance_box = box if (state is TrackState.TRACKING and tracker.misses == 0) else None
            if kf is not None and not args.no_kalman:
                if source.is_live:
                    # Live camera: the real interval between frames (3-8 FPS on
                    # the Pi, not the nominal --fps).  A video file is read
                    # faster than real time, so its frames keep dt = 1 / --fps.
                    kf.set_dt(dt)
                if state is TrackState.TRACKING and box is not None and tracker.misses == 0:
                    last_wh = (box[2], box[3])
                    kf.update(box)
                    guidance_box = kf.smooth_bbox(box)
                else:
                    kf.predict()
                    if kf.frames_since_hit <= args.kalman_occlusion:
                        guidance_box = kf.predict_bbox(last_wh)
                    else:
                        guidance_box = None

            active_tracking = state is TrackState.TRACKING and guidance_box is not None
            err = guidance.error(guidance_box, frame)
            cmd = guidance.command(err, tracking=active_tracking)
            if link is not None:
                link.send(cmd.yaw_rate, cmd.forward)

            stats.add(state.value, err.err_x, err.err_y)

            if guidance_box:
                colour = (0, 220, 0) if state is TrackState.TRACKING else (0, 140, 255)
                if guard_note == "UNCERTAIN":
                    colour = (0, 165, 255)  # orange = uncertain
                elif guard_note == "CORRECTED":
                    colour = (255, 0, 255)  # magenta = just corrected

                # Draw where the tracker sees the target now; the Kalman box
                # (used for control) is the faint one.  A YOLO box is tighter but
                # usually a few frames old, so it is used only if from this frame.
                display_box = guidance_box
                if state is TrackState.TRACKING and box is not None and tracker.misses == 0:
                    display_box = box
                if detector is not None and state is TrackState.TRACKING:
                    dets, det_id, _ = detector.latest_result()
                    yolo_match = _best_yolo_box(display_box, dets) if det_id == frame_idx else None
                    if yolo_match is not None:
                        display_box = yolo_match

                draw_bbox(vis, display_box, colour, f"{state.value} {err.cx:.0f},{err.cy:.0f}")
                # faint gray = raw tracker box for reference
                if display_box != guidance_box:
                    draw_bbox(vis, guidance_box, (80, 80, 80))
            kalman_vel = kf.velocity if (kf is not None and not args.no_kalman) else None
            hud(
                vis,
                state,
                err,
                cmd,
                fps_ema,
                args.tracker,
                bool(args.record),
                guard_note=guard_note,
                kalman_vel=kalman_vel,
            )

            if streamer:
                streamer.set_status(
                    guard_note
                    if guard_note and guard_note not in ("skip", "not registered", "CONFIRMED")
                    else state.value,
                    fps_ema,
                )
                streamer.push(vis)
            if args.record and rec is not None:
                rec.log(
                    FrameRecord(
                        t=now - t_start,
                        frame=frame_idx,
                        state=state.value,
                        cx=err.cx,
                        cy=err.cy,
                        err_x=err.err_x,
                        err_y=err.err_y,
                        size_frac=err.size_frac,
                        yaw_rate=cmd.yaw_rate,
                        forward=cmd.forward,
                        fps=fps_ema,
                    )
                )
                rec.video(vis)

            if gui_ok:
                gui_ok = _imshow(WIN, vis)
            if gui_ok:
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q")):
                    break
                if key == ord("p"):
                    paused = not paused
                elif key == ord("r"):
                    tracker.reset()
                    kf = None
                    guidance.reset()
                    if guard:
                        guard.reset()
                    if link is not None:
                        link.send(0.0, 0.0)
                    if detector is not None:
                        browse_mode = True
                        cached_detections = []
                        logger.info("reset — back to browse mode")
                    else:
                        logger.info("reset — press s to select a new target")
                elif key == ord("s"):
                    if box:
                        tracker.reset()
                        kf = None
                    if link is not None:
                        link.send(0.0, 0.0)
                    new = _select_roi(frame)
                    if new:
                        tracker.init(small, _scale_box(new, scale))
                        guidance.set_target_reference(new, frame)
                        if guard:
                            guard.register(frame, new)
                        if not args.no_kalman:
                            kf = KalmanBoxTracker(new, dt=1.0 / max(1, args.fps))
                            last_wh = (new[2], new[3])
                    else:
                        logger.info("selection cancelled — press s to try again")
                elif key == ord("d") and detector is not None:
                    boxes = detector.latest()
                    found = max(boxes, key=lambda b: b[2] * b[3]) if boxes else None
                    if found:
                        tracker.init(small, _scale_box(found, scale))
                        guidance.set_target_reference(found, frame)
                        if guard:
                            guard.register(frame, found)
                        if not args.no_kalman:
                            kf = KalmanBoxTracker(found, dt=1.0 / max(1, args.fps))
                            last_wh = (found[2], found[3])

            # check for click in tracking mode → switch target (mouse or streamer)
            # also check streamer reset button
            if streamer and streamer.check_reset():
                tracker.reset()
                kf = None
                guidance.reset()
                if guard:
                    guard.reset()
                if link is not None:
                    link.send(0.0, 0.0)
                if detector is not None:
                    browse_mode = True
                    cached_detections = []
                    logger.info("reset (streamer) — back to browse mode")

            if detector is not None:
                click = _consume_click() if gui_ok else None
                if click is None and streamer:
                    raw = streamer.get_click()
                    if raw is not None:
                        click = _norm_to_pixel(raw[0], raw[1], frame)
                if click is not None:
                    dets = detector.latest()
                    hit = None
                    for det_box in dets:
                        if _point_in_bbox(click[0], click[1], det_box):
                            hit = det_box
                            break
                    if hit is not None:
                        tracker.init(small, _scale_box(hit, scale))
                        guidance.set_target_reference(hit, frame)
                        if guard:
                            guard.register(frame, hit)
                        if not args.no_kalman:
                            kf = KalmanBoxTracker(hit, dt=1.0 / max(1, args.fps))
                            last_wh = (hit[2], hit[3])
                        logger.info("switched target to %s", hit)
                    elif gui_ok:
                        tracker.reset()
                        kf = None
                        guidance.reset()
                        if guard:
                            guard.reset()
                        if link is not None:
                            link.send(0.0, 0.0)
                        browse_mode = True
                        cached_detections = []
                        logger.info("click on empty area — back to browse mode")

    except KeyboardInterrupt:
        pass
    finally:
        if stop_signals:
            logger.info("received signal %d — stopped cleanly", stop_signals[0])
        logger.info("summary: %s", stats.summary())
        if rec:
            logger.info(
                "csv: %s%s",
                rec.csv_path,
                f"  video: {rec.video_path}" if rec.video_path else "",
            )
            rec.close()
        if link is not None:
            link.close()
        source.release()
        if detector:
            detector.stop()
        if streamer:
            streamer.stop()
        if gui_ok:
            cv2.destroyAllWindows()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
