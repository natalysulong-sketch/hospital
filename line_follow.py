"""Weighted-position proportional line follower.

The 4-channel tracker is *digital*, so the lateral error :func:`line_sensor.position`
returns has only a handful of levels (0, +-1, +-2, +-3). A true PID would add a
derivative term that is pure quantisation noise on such an input, so this is an
honest **proportional** controller: steer by a correction proportional to the
error, and when the correction saturates (a wheel would stall) fall back to an
in-place spin -- i.e. a sharp track curve or a 90-degree turn onto a new line.

The steering decision (:func:`plan`) is a pure function of the reading so it is
unit-tested without hardware; :class:`LineFollower` only applies the plan to the
motors and handles the drive/brake pulse.
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from enum import Enum
from typing import Any, Callable

from .. import config
from ..hardware import line_sensor
from ..hardware.line_sensor import Reading


class Drive(Enum):
    """What a single follow step should do."""
    STRAIGHT = "straight"       # differential drive with a proportional correction
    SPIN_LEFT = "spin_left"     # sharp correction: turn in place toward a left tape
    SPIN_RIGHT = "spin_right"   # sharp correction: turn in place toward a right tape
    LOST = "lost"               # no channel sees tape -- caller must recover/stop
    FEATURE = "feature"         # all-black -- an intersection/stop box, not a follow case


@dataclass
class Command:
    """A concrete motor command: which motion, and the two wheel duties."""
    drive: Drive
    left: float = 0.0
    right: float = 0.0


def plan(reading: Reading, cfg: Any = config) -> Command:
    """Decide one follow step from a tracker reading (pure, no side effects).

    Positive position error = tape to the right, so we speed the left wheel and
    slow the right (turn right); negative mirrors it. If a correction would drop
    a wheel below the stall floor, we spin in place toward the tape instead.
    """
    if line_sensor.all_black(reading):
        return Command(Drive.FEATURE)

    err = line_sensor.position(reading)
    if err is None:                          # all white -- tape lost
        return Command(Drive.LOST)

    base = float(cfg.DUTY_CRUISE)
    corr = cfg.FOLLOW_KP * err
    left = base + corr
    right = base - corr

    # A saturated correction means a sharp turn -> spin in place toward the tape.
    if left < cfg.FOLLOW_MIN_WHEEL or right < cfg.FOLLOW_MIN_WHEEL:
        turn = float(cfg.DUTY_TURN)
        if err < 0:
            return Command(Drive.SPIN_LEFT, turn, turn)
        return Command(Drive.SPIN_RIGHT, turn, turn)

    left = max(0.0, min(100.0, left))
    right = max(0.0, min(100.0, right))
    return Command(Drive.STRAIGHT, left, right)


class LineFollower:
    """Applies :func:`plan` to the motors, one pulsed step at a time."""

    def __init__(
        self,
        motors: Any,
        cfg: Any = config,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        self._m = motors
        self._c = cfg
        self._sleep = sleep

    def step(self, reading: Reading) -> Command:
        """Follow one step for ``reading``; return the command that was applied."""
        cmd = plan(reading, self._c)
        if cmd.drive is Drive.STRAIGHT:
            self._m.forward(cmd.left, cmd.right)
            self._pulse()
        elif cmd.drive is Drive.SPIN_LEFT:
            self._m.spin_left(cmd.left, cmd.right)
            self._pulse()
        elif cmd.drive is Drive.SPIN_RIGHT:
            self._m.spin_right(cmd.left, cmd.right)
            self._pulse()
        else:                                # LOST or FEATURE: stop, let caller decide
            self._m.brake()
        return cmd

    def _pulse(self) -> None:
        """Drive for PULSE_ON, then brake for PULSE_OFF (the proven pulsed cadence)."""
        self._sleep(self._c.FOLLOW_PULSE_ON)
        self._m.brake()
        self._sleep(self._c.FOLLOW_PULSE_OFF)

    def recover(self, sensor: Any) -> bool:
        """Sweep the nose left, right, then back to re-find a briefly lost line.

        Net heading is unchanged if nothing is found. Returns True as soon as any
        channel sees tape again, False if the bounded sweep finds nothing (the
        caller then counts it toward a fault). Reused from the proven recover
        pattern in webui_slalom/webui_delivery.
        """
        for direction, n in (("L", 3), ("R", 6), ("L", 3)):
            spin = self._m.spin_left if direction == "L" else self._m.spin_right
            for _ in range(n):
                spin(self._c.DUTY_TURN, self._c.DUTY_TURN)
                self._sleep(self._c.RECOVER_PULSE)
                self._m.brake()
                if line_sensor.on_line(sensor.read()):
                    return True
        return False
