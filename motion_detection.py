"""Motion-based delivery confirmation (no face recognition).

Delivery at Room B is confirmed by seeing a hand reach into the camera's view to
take the medicine. That is a **burst of motion that then settles**: the fraction
of changed pixels between consecutive frames spikes (the reach), then falls back
toward zero (the hand withdrew, scene still). :func:`motion_fraction` measures the
change between two grayscale frames; :class:`MotionDetector` is the pure "reach
then settle" state machine fed those fractions.

Both are hardware-free: ``motion_fraction`` takes numpy arrays (real camera frames
on the Pi, or synthetic frames in tests), and ``MotionDetector`` takes plain
floats. The camera I/O lives in ``hardware/camera.py``; the wait/blink/timeout
orchestration lives in ``mission.py``.
"""
from __future__ import annotations

from typing import Any

import numpy as np


def motion_fraction(prev: Any, gray: Any, pix_threshold: int) -> float:
    """Fraction of pixels that changed by more than ``pix_threshold`` (0.0..1.0).

    ``prev`` and ``gray`` are equal-shape grayscale frames. Difference is taken in
    signed space so it is a true absolute difference (not uint8 wrap-around).
    """
    diff = np.abs(gray.astype(np.int16) - prev.astype(np.int16))
    return float((diff > pix_threshold).sum()) / diff.size


class MotionDetector:
    """Reports pickup once motion has spiked above ``on`` and then fallen below ``off``."""

    def __init__(self, on: float, off: float) -> None:
        self._on = on
        self._off = off
        self._seen_reach = False

    @property
    def seen_reach(self) -> bool:
        return self._seen_reach

    def update(self, frac: float) -> bool:
        """Feed one frame's motion fraction; return True when pickup is confirmed."""
        if frac > self._on:
            self._seen_reach = True
            return False                 # hand is still in frame -- wait for settle
        if self._seen_reach and frac < self._off:
            return True                  # reached, then settled -> picked up
        return False

    def reset(self) -> None:
        self._seen_reach = False
