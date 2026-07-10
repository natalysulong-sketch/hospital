"""Motor abstraction for the 4WD drive base.

Wraps the direction-pin + PWM-duty pattern that every existing ``webui_*.py``
re-implements by hand, so mission logic never touches GPIO. The pin polarities
below are copied verbatim from the proven ``webui_line.py`` / ``webui_avoid.py``
primitives -- the motion is identical, only the packaging changed.

Duty values are percentages (0..100), matching ``ChangeDutyCycle``. Left-side
speed goes to ENA, right-side to ENB.

Convention (all four wheels): a "spin" turns in place (wheels drive opposite
ways); a "pivot" is a gentle turn with one side coasting; "forward"/"backward"
drive straight.
"""
from __future__ import annotations

from typing import Any

from .. import config


class Motors:
    """Thin, testable controller over the dual-channel motor driver."""

    def __init__(self, gpio: Any, cfg: Any = config) -> None:
        self._g = gpio
        self._c = cfg
        self._pwm_left: Any = None
        self._pwm_right: Any = None
        self._started = False

    # -- lifecycle --
    def setup(self) -> None:
        """Configure pins and start the PWM channels at 0 % (stopped)."""
        g, c = self._g, self._c
        for pin in (c.IN1, c.IN2, c.IN3, c.IN4):
            g.setup(pin, g.OUT, initial=g.LOW)
        g.setup(c.ENA, g.OUT, initial=g.HIGH)
        g.setup(c.ENB, g.OUT, initial=g.HIGH)
        self._pwm_left = g.PWM(c.ENA, c.PWM_FREQ_HZ)
        self._pwm_right = g.PWM(c.ENB, c.PWM_FREQ_HZ)
        self._pwm_left.start(0)
        self._pwm_right.start(0)
        self._started = True

    def _duty(self, left: float, right: float) -> None:
        self._pwm_left.ChangeDutyCycle(max(0.0, min(100.0, left)))
        self._pwm_right.ChangeDutyCycle(max(0.0, min(100.0, right)))

    def _dirs(self, in1: int, in2: int, in3: int, in4: int) -> None:
        g, c = self._g, self._c
        g.output(c.IN1, g.HIGH if in1 else g.LOW)
        g.output(c.IN2, g.HIGH if in2 else g.LOW)
        g.output(c.IN3, g.HIGH if in3 else g.LOW)
        g.output(c.IN4, g.HIGH if in4 else g.LOW)

    # -- motions (pin patterns identical to the proven webui_* primitives) --
    def forward(self, left: float, right: float) -> None:
        """Drive straight ahead."""
        self._dirs(1, 0, 1, 0)
        self._duty(left, right)

    def backward(self, left: float, right: float) -> None:
        """Drive straight back."""
        self._dirs(0, 1, 0, 1)
        self._duty(left, right)

    def pivot_left(self, left: float, right: float) -> None:
        """Gentle left turn: left wheels coast, right wheels drive forward."""
        self._dirs(0, 0, 1, 0)
        self._duty(left, right)

    def pivot_right(self, left: float, right: float) -> None:
        """Gentle right turn: right wheels coast, left wheels drive forward."""
        self._dirs(1, 0, 0, 0)
        self._duty(left, right)

    def spin_left(self, left: float, right: float) -> None:
        """Turn in place to the left (left wheels back, right wheels forward)."""
        self._dirs(0, 1, 1, 0)
        self._duty(left, right)

    def spin_right(self, left: float, right: float) -> None:
        """Turn in place to the right (left wheels forward, right wheels back)."""
        self._dirs(1, 0, 0, 1)
        self._duty(left, right)

    def brake(self) -> None:
        """Stop immediately: all direction pins low, PWM to 0 %."""
        self._dirs(0, 0, 0, 0)
        if self._pwm_left is not None:
            self._duty(0, 0)

    def stop(self) -> None:
        """Brake and release the PWM channels (call on shutdown)."""
        self.brake()
        if self._pwm_left is not None:
            self._pwm_left.stop()
            self._pwm_right.stop()
            self._started = False
