"""Single-object tracking: OpenCV correlation trackers + optional YOLO re-detection.

Design notes
------------
* CSRT is the default: noticeably more robust than KCF when the target scales or
  rotates, and still fast enough at 640x480 on a Raspberry Pi 4/5 (~20-30 fps).
* KCF/MIL are kept as lighter alternatives for weak hardware.
* A tracker alone drifts and eventually fails; when it reports failure for
  ``lost_after`` frames we mark the target LOST and (if a detector is loaded)
  try to re-acquire automatically.
"""

from __future__ import annotations

import logging
import sys
import threading
from enum import Enum
from typing import Tuple

import cv2
import numpy as np

logger = logging.getLogger(__name__)

BBox = Tuple[int, int, int, int]  # x, y, w, h


class TrackState(str, Enum):
    IDLE = "IDLE"
    TRACKING = "TRACKING"
    LOST = "LOST"


def _make_tracker(kind: str):
    """Create an OpenCV tracker, tolerating the 4.x/5.x API split."""
    kind = kind.lower()
    factories = {
        "csrt": ("TrackerCSRT_create", "TrackerCSRT"),
        "kcf": ("TrackerKCF_create", "TrackerKCF"),
        "mil": ("TrackerMIL_create", "TrackerMIL"),
    }
    if kind not in factories:
        raise ValueError(f"unknown tracker {kind!r} (use csrt, kcf or mil)")

    for base in ("", "legacy."):
        for name in factories[kind]:
            getter = getattr(cv2, f"{base}{name}", None) if base else getattr(cv2, name, None)
            if getter is None:
                continue
            try:
                return getter()
            except Exception:
                continue
    raise RuntimeError(
        f"OpenCV build has no {kind} tracker. Install opencv-contrib-python "
        "(not opencv-python); see requirements.txt. Check with: "
        "python -c \"import cv2; print(cv2.__version__, hasattr(cv2,'TrackerCSRT_create'))\""
    )


def clamp_bbox(bbox: BBox, width: int, height: int) -> BBox:
    x, y, w, h = (int(round(v)) for v in bbox)
    x = max(0, min(x, width - 2))
    y = max(0, min(y, height - 2))
    w = max(2, min(w, width - x))
    h = max(2, min(h, height - y))
    return x, y, w, h


def select_roi_interactive(frame, window: str = "select target") -> BBox | None:
    """Let the operator drag a box. Returns None if cancelled."""
    roi = cv2.selectROI(window, frame, showCrosshair=True, fromCenter=False)
    cv2.destroyWindow(window)
    x, y, w, h = (int(v) for v in roi)
    if w <= 1 or h <= 1:
        return None
    return clamp_bbox((x, y, w, h), frame.shape[1], frame.shape[0])


class ObjectTracker:
    def __init__(self, kind: str = "csrt", lost_after: int = 10, max_side: int = 0) -> None:
        self.kind = kind
        self.lost_after = lost_after
        # KCF/CSRT work on a window ~2.5x the target, so their cost grows with
        # the box, and KCF's FFT is slow for awkward sizes (Pi 4: 181x234 took
        # 208 ms, 43x100 31 ms, 48x96 26 ms, 64x128 11 ms).  With max_side > 0
        # the tracker sees the frame shrunk so the box's longer side is at
        # most max_side, and the box it tracks is rounded to multiples of 8.
        # Boxes are returned in the caller's coordinates with the selected
        # size (the correlation trackers do not change the size anyway).
        self.max_side = max(0, int(max_side))
        self._k = 1.0
        self._wh = (0, 0)
        self._tracker = None
        self._bbox: BBox | None = None
        self._misses = 0
        self.state = TrackState.IDLE
        # bumped on every init(): lets callers tell boxes of the current track
        # from boxes recorded before a re-initialisation
        self.generation = 0

    # ------------------------------------------------------------------ api
    def init(self, frame, bbox: BBox) -> None:
        self._tracker = _make_tracker(self.kind)
        self.generation += 1
        self._bbox = clamp_bbox(bbox, frame.shape[1], frame.shape[0])
        side = max(self._bbox[2], self._bbox[3])
        self._k = min(1.0, self.max_side / side) if self.max_side else 1.0
        self._wh = self._bbox[2:]
        self._tracker.init(self._work(frame), self._to_work(self._bbox))
        self._misses = 0
        self.state = TrackState.TRACKING

    def update(self, frame):
        """Returns (state, bbox_or_None)."""
        if self._tracker is None or self._bbox is None:
            return TrackState.IDLE, None

        ok, box = self._tracker.update(self._work(frame))
        if ok:
            if self.max_side:
                # map the centre back and keep the selected size
                cx = (box[0] + box[2] / 2) / self._k
                cy = (box[1] + box[3] / 2) / self._k
                w, h = self._wh
                box = (cx - w / 2, cy - h / 2, w, h)
            self._bbox = clamp_bbox(tuple(box), frame.shape[1], frame.shape[0])
            self._misses = 0
            self.state = TrackState.TRACKING
        else:
            self._misses += 1
            if self._misses >= self.lost_after:
                self.state = TrackState.LOST
        return self.state, (self._bbox if self.state is TrackState.TRACKING else None)

    def _work(self, frame):
        if self._k >= 1.0:
            return frame
        return cv2.resize(frame, None, fx=self._k, fy=self._k, interpolation=cv2.INTER_AREA)

    def _to_work(self, box: BBox) -> BBox:
        if not self.max_side:
            return box
        x, y, w, h = box
        k = self._k
        ww = max(16, int(round(w * k / 8)) * 8)
        hh = max(16, int(round(h * k / 8)) * 8)
        return (int(round((x + w / 2) * k - ww / 2)), int(round((y + h / 2) * k - hh / 2)), ww, hh)

    @property
    def work_scale(self) -> float:
        """Extra downscale applied for the current target (1.0 = none)."""
        return self._k

    @property
    def bbox(self) -> BBox | None:
        return self._bbox

    @property
    def misses(self) -> int:
        """Number of consecutive frames where the correlation tracker missed."""
        return self._misses

    def reset(self) -> None:
        self._tracker = None
        self._bbox = None
        self._misses = 0
        self.state = TrackState.IDLE


class YoloDetector:
    """Optional detector used to acquire / re-acquire a target automatically.

    Install with ``pip install ultralytics``. On the Pi consider exporting to
    NCNN/ONNX (``yolo export format=ncnn``) and pointing ``model`` at it.
    """

    def __init__(
        self,
        model: str = "yolov8n.pt",
        classes: tuple[str, ...] = ("person",),
        conf: float = 0.35,
        imgsz: int = 416,
        device: str = "cpu",
    ) -> None:
        try:
            from ultralytics import YOLO  # imported lazily: never required for CSRT
        except ImportError as exc:
            raise SystemExit(
                "ultralytics is not installed for this interpreter:\n"
                f"  {sys.executable}\n"
                "Run with the project virtual environment instead:\n"
                "  .venv/bin/python run.py ...\n"
                "or activate it first:\n"
                "  source .venv/bin/activate\n"
                "Install with:\n"
                "  .venv/bin/pip install ultralytics"
            ) from exc

        self.model = YOLO(model)
        self.names = self.model.names
        self.wanted = {i for i, n in self.names.items() if n in classes}
        if not self.wanted:
            raise ValueError(f"no class in {classes} for model {model}")
        self.conf = conf
        self.imgsz = imgsz
        self.device = device

    def detect(self, frame) -> list[BBox]:
        res = self.model.predict(
            frame, conf=self.conf, imgsz=self.imgsz, device=self.device, verbose=False
        )[0]
        out: list[BBox] = []
        if res.boxes is None:
            return out
        for box, cls in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.cls.cpu().numpy()):
            if int(cls) not in self.wanted:
                continue
            x1, y1, x2, y2 = box
            out.append(clamp_bbox((x1, y1, x2 - x1, y2 - y1), frame.shape[1], frame.shape[0]))
        return out

    def largest(self, frame) -> BBox | None:
        boxes = self.detect(frame)
        if not boxes:
            return None
        return max(boxes, key=lambda b: b[2] * b[3])


class AsyncDetector:
    """Wraps YoloDetector and runs inference in a background thread.

    The main loop calls ``submit(frame)`` every iteration — the call returns
    instantly with the *previous* result while YOLO processes the new frame in
    the background.  This keeps the display loop at full camera FPS instead of
    being blocked by YOLO's ~70 ms inference time.

    Usage::

        adet = AsyncDetector(yolo_detector)
        adet.start()
        while True:
            ok, frame = cam.read()
            boxes = adet.submit(frame)   # never blocks
            # boxes = last completed detection result
        adet.stop()
    """

    def __init__(self, detector: YoloDetector) -> None:
        self._det = detector
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._pending: tuple | None = None  # (frame, frame_id) waiting to be processed
        self._result: list[BBox] = []
        # id of the frame the result was computed on, and that frame: by the time
        # a result is read the camera has moved on by a few frames
        self._result_id: int | None = None
        self._result_frame = None
        self._infer_lock = threading.Lock()  # the YOLO model is not safe to call concurrently
        self._running = False
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._running = True
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        with self._cond:
            self._running = False
            self._cond.notify_all()
        if self._thread:
            self._thread.join(timeout=2.0)

    def submit(self, frame, frame_id: int | None = None) -> list[BBox]:
        """Submit a new frame for detection; return the last completed result immediately."""
        with self._cond:
            self._pending = (frame.copy(), frame_id)
            self._cond.notify_all()
            return list(self._result)

    def latest(self) -> list[BBox]:
        """Return the last completed detection result without submitting a new frame."""
        with self._lock:
            return list(self._result)

    def latest_result(self) -> tuple[list[BBox], int | None, object]:
        """Last completed result, the id given to submit() for its frame, and that frame."""
        with self._lock:
            return list(self._result), self._result_id, self._result_frame

    def detect_now(self, frame) -> list[BBox]:
        """Run YOLO on *this* frame and wait for it (rare: corrections, re-acquire)."""
        with self._infer_lock:
            return self._det.detect(frame)

    def _worker(self) -> None:
        while True:
            with self._cond:
                while self._pending is None and self._running:
                    self._cond.wait()
                if not self._running:
                    break
                frame, frame_id = self._pending
                self._pending = None
            # run YOLO outside the lock so submit() never waits for it
            try:
                with self._infer_lock:
                    boxes = self._det.detect(frame)
            except Exception as exc:  # noqa: BLE001 - keep worker alive
                logger.warning("async detector inference error: %s", exc)
                continue
            with self._lock:
                self._result = boxes
                self._result_id = frame_id
                self._result_frame = frame


def bbox_center(bbox: BBox) -> tuple[float, float]:
    x, y, w, h = bbox
    return x + w / 2.0, y + h / 2.0


def draw_bbox(frame, bbox: BBox, colour=(0, 220, 0), label: str | None = None) -> None:
    x, y, w, h = bbox
    cv2.rectangle(frame, (x, y), (x + w, y + h), colour, 2)
    if label:
        ty = max(14, y - 6)
        cv2.putText(frame, label, (x, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1, cv2.LINE_AA)


def frame_center(frame) -> tuple[float, float]:
    h, w = frame.shape[:2]
    return w / 2.0, h / 2.0


def diagonal(frame) -> float:
    h, w = frame.shape[:2]
    return float(np.hypot(w, h))
