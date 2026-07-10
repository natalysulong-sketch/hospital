"""Ultrasonic ranger + obstacle-monitoring logic.

:class:`Ultrasonic` wraps the HC-SR04-style trigger/echo timing from the proven
``webui_avoid.py`` (unchanged) and adds a median filter to reject the sensor's
occasional wild reading. :class:`ObstacleMonitor` is a pure hysteresis state
machine: it declares "blocked" when something is within ``STOP_CM`` and only
declares "clear" again once the way stays beyond ``CLEAR_CM`` for ``CLEAR_HOLD``
seconds -- so a person hovering at the threshold cannot make the robot flicker
between stop and go. A distance of ``-1`` means "no echo" = nothing close = clear.

The filter and the state machine are pure and unit-tested without hardware; the
brake-and-wait actuation (with the red LED) is composed in ``mission.py``.
"""
from __future__ import annotations

import time
from typing import Any, Callable, List

from .. import config

_PING_TIMEOUT = 0.03    # seconds to wait for an echo edge before giving up (-> -1)
_NO_ECHO = -1.0


def median_of_valid(vals: List[float]) -> float:
    """Median of the readings, or ``-1`` if there were none (treated as clear)."""
    if not vals:
        return _NO_ECHO
    ordered = sorted(vals)
    return ordered[len(ordered) // 2]


class Ultrasonic:
    """Distance sensor. ``ping`` is one raw shot; ``measure`` is median-filtered."""

    def __init__(self, gpio: Any, cfg: Any = config) -> None:
        self._g = gpio
        self._c = cfg

    def setup(self) -> None:
        g, c = self._g, self._c
        g.setup(c.ECHO, g.IN)
        g.setup(c.TRIG, g.OUT)

    def ping(self) -> float:
        """One trigger/echo cycle -> distance in cm, or ``-1`` on timeout/no echo."""
        g, c = self._g, self._c
        g.output(c.TRIG, g.LOW)
        time.sleep(0.000002)
        g.output(c.TRIG, g.HIGH)
        time.sleep(0.000015)
        g.output(c.TRIG, g.LOW)
        t0 = time.time()
        while not g.input(c.ECHO):
            if time.time() - t0 > _PING_TIMEOUT:
                return _NO_ECHO
        t1 = time.time()
        while g.input(c.ECHO):
            if time.time() - t1 > _PING_TIMEOUT:
                return _NO_ECHO
        t2 = time.time()
        return ((t2 - t1) * 340 / 2) * 100

    def measure(self, samples: int = 0,
                sleep: Callable[[float], None] = time.sleep) -> float:
        """Median of ``samples`` pings (ignoring out-of-range readings)."""
        n = samples or self._c.US_SAMPLES
        vals: List[float] = []
        for _ in range(n):
            d = self.ping()
            if 0 < d < 500:
                vals.append(d)
            sleep(0.01)
        return median_of_valid(vals)


class ObstacleMonitor:
    """Hysteresis: blocked within STOP_CM; clear only after CLEAR_CM held for hold."""

    def __init__(self, cfg: Any = config, clock: Callable[[], float] = time.time) -> None:
        self._c = cfg
        self._clock = clock
        self._blocked = False
        self._clear_since = None  # type: Any

    @property
    def is_blocked(self) -> bool:
        return self._blocked

    def update(self, distance: float) -> bool:
        """Feed one measurement; return the current blocked state."""
        c = self._c
        near = 0 < distance < c.US_STOP_CM
        far = (distance < 0) or (distance > c.US_CLEAR_CM)
        if not self._blocked:
            if near:
                self._blocked = True
                self._clear_since = None
        else:
            if far:
                now = self._clock()
                if self._clear_since is None:
                    self._clear_since = now
                elif now - self._clear_since >= c.US_CLEAR_HOLD:
                    self._blocked = False
                    self._clear_since = None
            else:
                self._clear_since = None     # re-obstructed -> restart the hold timer
        return self._blocked

    def reset(self) -> None:
        self._blocked = False
        self._clear_since = None
