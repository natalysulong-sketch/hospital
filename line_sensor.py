"""4-channel IR line-tracker abstraction.

The tracker gives four digital channels; ``0`` = black tape, ``1`` = white floor.
Channels left-to-right are ``L1 L2 R1 R2`` (outer-left, inner-left, inner-right,
outer-right); centred on the tape reads ``1 0 0 1`` (the inner pair straddles it).

Reading *interpretation* lives in module-level pure functions so it can be tested
without any hardware; :class:`LineSensor` is only the device that produces
readings. :class:`TimedConfirm` is a generic debouncer reused by the stop-box and
intersection detectors.
"""
from __future__ import annotations

import time
from typing import Any, Callable, Optional, Tuple

from .. import config

# (L1, L2, R1, R2); each 0 = black tape, 1 = white floor.
Reading = Tuple[int, int, int, int]

# Lateral position weights, left (-) to right (+). The inner pair straddles the
# centreline, the outer pair sits further out, so the spacing is -3/-1/+1/+3.
_WEIGHTS: Tuple[float, float, float, float] = (-3.0, -1.0, 1.0, 3.0)


def on_line(r: Reading) -> bool:
    """True if any channel sees black -- we are over the tape somewhere."""
    return not (r[0] and r[1] and r[2] and r[3])


def all_black(r: Reading) -> bool:
    """True if all four channels see black -- an intersection or a stop box."""
    return r == (0, 0, 0, 0)


def all_white(r: Reading) -> bool:
    """True if all four channels see white -- off the tape (a gap or a dead-end)."""
    return r == (1, 1, 1, 1)


def position(r: Reading) -> Optional[float]:
    """Weighted lateral offset of the tape beneath the sensor bar.

    Negative = tape is to the left, positive = to the right, ``0`` = centred.
    Returns ``None`` when no channel sees black (nothing to follow). ``all_black``
    also yields ``0`` and must be handled by the caller before following.
    """
    active = [w for w, v in zip(_WEIGHTS, r) if v == 0]
    if not active:
        return None
    return sum(active) / len(active)


class LineSensor:
    """Reads the four tracker channels through the injected GPIO backend."""

    def __init__(self, gpio: Any, cfg: Any = config) -> None:
        self._g = gpio
        self._c = cfg

    def setup(self) -> None:
        c, g = self._c, self._g
        for pin in (c.TRACK_L1, c.TRACK_L2, c.TRACK_R1, c.TRACK_R2):
            g.setup(pin, g.IN)

    def read(self) -> Reading:
        """Sample all four channels once."""
        c, g = self._c, self._g
        return (
            g.input(c.TRACK_L1),
            g.input(c.TRACK_L2),
            g.input(c.TRACK_R1),
            g.input(c.TRACK_R2),
        )

    # convenience wrappers over a fresh reading
    def on_line(self) -> bool:
        return on_line(self.read())

    def all_black(self) -> bool:
        return all_black(self.read())

    def all_white(self) -> bool:
        return all_white(self.read())

    def position(self) -> Optional[float]:
        return position(self.read())


class TimedConfirm:
    """Debouncer: reports True only once a condition has held for ``hold`` seconds.

    Call :meth:`update` with a boolean every loop. It latches the moment the
    condition first becomes True and returns True once the condition has stayed
    True continuously for at least ``hold`` seconds; any False resets the timer.
    The clock is injected so tests can advance time deterministically.
    """

    def __init__(self, hold: float, clock: Callable[[], float] = time.time) -> None:
        self._hold = hold
        self._clock = clock
        self._since: Optional[float] = None

    def update(self, condition: bool) -> bool:
        if not condition:
            self._since = None
            return False
        now = self._clock()
        if self._since is None:
            self._since = now
        return (now - self._since) >= self._hold

    def reset(self) -> None:
        self._since = None
