"""Video source abstraction.

Works with:
  * laptop / Pi USB webcam      -> ``--source 2`` or ``--source /dev/video2``
  * recorded file or RTSP       -> ``--source clip.mp4`` / ``--source rtsp://...``
  * Raspberry Pi camera module  -> ``--source picam``  (needs ``picamera2``)

Everything downstream only sees ``read() -> (ok, frame_bgr)``.
"""

from __future__ import annotations

import sys
import time

import cv2


class VideoSource:
    def __init__(
        self,
        source: str,
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        fourcc: str = "MJPG",
        warmup_s: float = 1.0,
    ) -> None:
        self.source = str(source)
        self.width = width
        self.height = height
        self.fps = fps
        self.fourcc = fourcc
        self.warmup_s = warmup_s
        self.cap: cv2.VideoCapture | None = None
        self._picam = None
        self.is_live = True

    # ------------------------------------------------------------------ open
    def open(self) -> VideoSource:
        if self.source.lower() in {"picam", "picamera", "libcamera"}:
            self._open_picam()
            return self

        target: int | str
        if self.source.isdigit():
            target = int(self.source)
        else:
            target = self.source
            # /dev/videoN is a V4L2 camera, not a file
            if not self.source.startswith(("rtsp://", "http://", "https://", "/dev/video")):
                self.is_live = False

        # DirectShow backend on Windows gives much better USB camera FPS
        backend = (
            cv2.CAP_DSHOW if (sys.platform == "win32" and isinstance(target, int)) else cv2.CAP_ANY
        )
        self.cap = cv2.VideoCapture(target, backend)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open video source {self.source!r}")

        if self.is_live:
            # MJPG buys us 30 fps on most UVC cams (YUYV usually caps at 5-15).
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            self.cap.set(cv2.CAP_PROP_FPS, self.fps)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self._warmup()
        return self

    def _open_picam(self) -> None:
        try:
            from picamera2 import Picamera2  # type: ignore
        except ImportError as exc:  # pragma: no cover - Pi only
            raise RuntimeError(
                "picamera2 is not installed; use a USB camera or install "
                "'python3-picamera2' on the Raspberry Pi"
            ) from exc
        self._picam = Picamera2()
        config = self._picam.create_preview_configuration(
            main={"size": (self.width, self.height), "format": "RGB888"}
        )
        self._picam.configure(config)
        self._picam.start()
        time.sleep(self.warmup_s)

    def _warmup(self) -> None:
        """Discard the first frames: auto-exposure needs a moment and the
        first read after changing format is often a stale buffer."""
        deadline = time.time() + self.warmup_s
        while time.time() < deadline:
            self.cap.read()

    # ------------------------------------------------------------------ read
    def read(self):
        if self._picam is not None:
            frame = self._picam.capture_array()
            if frame is None:
                return False, None
            # Picamera2 "RGB888" is already stored as B, G, R — what OpenCV expects
            return True, frame
        assert self.cap is not None
        return self.cap.read()

    def release(self) -> None:
        if self._picam is not None:
            self._picam.stop()
            self._picam.close()
            self._picam = None
        if self.cap is not None:
            self.cap.release()
            self.cap = None

    def __enter__(self) -> VideoSource:
        return self.open()

    def __exit__(self, *exc) -> None:
        self.release()
