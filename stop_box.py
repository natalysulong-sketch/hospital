"""Stop-box / feature detection.

A stop box and an intersection both read all-black (``0 0 0 0``) to the tracker,
so detection happens in two stages:

1. :class:`StopBoxDetector` -- a debounced, self-rearming trigger. It fires once
   when all-black has held for ``STOPBOX_DEBOUNCE`` seconds ("a feature is here,
   stop and look"), then will not fire again until the robot has left the black
   (so sitting on one box cannot double-count -- the "feature consumed" latch).
2. :func:`is_terminal` -- the pure discriminator applied *after* the robot peeks
   forward past the black: all-white ahead = a dead-end = a **station** (stop box);
   any tape still present = the line continues = an **intersection**.

The active peek/scan motion that produces the probe reading lives in
``intersection.py``; everything here is pure and unit-tested without movement.
"""
from __future__ import annotations

import time
from typing import Any, Callable

from ..hardware import line_sensor
from ..hardware.line_sensor import Reading, TimedConfirm


def is_terminal(probe: Reading) -> bool:
    """True if a reading taken past the black is all-white (a dead-end station).

    A station sits at the end of a stub, so once the sensor bar clears the box
    there is no tape ahead. At an intersection the line continues, so at least
    one channel still sees black.
    """
    return line_sensor.all_white(probe)


class StopBoxDetector:
    """Debounced, self-rearming all-black trigger.

    Feed :meth:`update` a reading every loop. It returns True exactly once per
    feature -- when all-black has held for the debounce window -- and then stays
    silent until a non-all-black reading rearms it for the next feature.
    """

    def __init__(self, debounce: float, clock: Callable[[], float] = time.time) -> None:
        self._confirm = TimedConfirm(debounce, clock=clock)
        self._armed = True

    def update(self, reading: Reading) -> bool:
        black = line_sensor.all_black(reading)
        if not self._armed:
            # already fired for this feature -- wait until we drive off the black
            if not black:
                self._armed = True
            self._confirm.reset()
            return False
        if self._confirm.update(black):
            self._armed = False          # fire once; rearm only after leaving the box
            return True
        return False

    def reset(self) -> None:
        """Clear the timer and rearm (e.g. after handling a feature manually)."""
        self._confirm.reset()
        self._armed = True
