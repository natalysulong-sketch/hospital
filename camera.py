"""Camera frame source for delivery verification.

Wraps the car's MJPG stream through OpenCV and yields small grayscale frames for
motion detection. ``cv2`` is imported lazily inside :meth:`open`, so the rest of
the package imports fine on a host without OpenCV; :meth:`open` simply returns
False there and the mission falls back to a timed wait. On the Pi (cv2 present)
this reads the real camera -- it is the actual delivery-confirm sensor.

Downscaling to CAM_W x CAM_H keeps the per-frame diff cheap on the Pi. Stale
buffered frames are flushed on open so the first diff reflects the live scene.
"""
from __future__ import annotations

from typing import Any, Optional

from .. import config


class Camera:
    """OpenCV MJPG capture. ``read_gray`` returns downscaled grayscale frames."""

    def __init__(self, cfg: Any = config) -> None:
        self._c = cfg
        self._cv2: Any = None
        self._cap: Any = None

    def open(self) -> bool:
        """Open the stream. Returns False if cv2 or the stream is unavailable."""
        try:
            import cv2  # type: ignore
        except Exception:
            return False
        cap = cv2.VideoCapture(self._c.CAM_URL)
        if not cap.isOpened():
            cap.release()
            return False
        self._cv2 = cv2
        self._cap = cap
        for _ in range(5):          # flush stale buffered frames
            cap.read()
        return True

    def read_gray(self) -> Optional[Any]:
        """Grab one frame, downscale, and convert to grayscale. None on failure."""
        if self._cap is None:
            return None
        ok, frame = self._cap.read()
        if not ok or frame is None:
            return None
        cv2 = self._cv2
        small = cv2.resize(frame, (self._c.CAM_W, self._c.CAM_H))
        return cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)

    def release(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None
