"""RGB status LED with mission-named states.

The LED is driven digitally (on/off per channel, no PWM mixing), so the palette
is the seven on/off combinations. Methods are named for what they *mean* in the
mission, not for their colour, so call sites read as intent:

    idle/complete = GREEN      travelling = WHITE     loading = BLUE
    obstacle      = RED        success/error = flashing GREEN / RED

Blinks take an injected ``sleep`` so tests need not wait in real time.
"""
from __future__ import annotations

import time
from typing import Any, Callable, Tuple

from .. import config

Rgb = Tuple[int, int, int]

GREEN: Rgb = (0, 1, 0)
WHITE: Rgb = (1, 1, 1)
BLUE: Rgb = (0, 0, 1)
RED: Rgb = (1, 0, 0)
OFF: Rgb = (0, 0, 0)


class StatusLed:
    """Named status colours for the mission's single RGB LED."""

    def __init__(self, gpio: Any, cfg: Any = config) -> None:
        self._g = gpio
        self._c = cfg

    def setup(self) -> None:
        g, c = self._g, self._c
        for pin in (c.LED_R, c.LED_G, c.LED_B):
            g.setup(pin, g.OUT)

    def _set(self, rgb: Rgb) -> None:
        g, c = self._g, self._c
        r, gr, b = rgb
        g.output(c.LED_R, g.HIGH if r else g.LOW)
        g.output(c.LED_G, g.HIGH if gr else g.LOW)
        g.output(c.LED_B, g.HIGH if b else g.LOW)

    # -- steady states --
    def off(self) -> None:
        self._set(OFF)

    def idle(self) -> None:
        self._set(GREEN)

    def travelling(self) -> None:
        self._set(WHITE)

    def loading(self) -> None:
        self._set(BLUE)

    def obstacle(self) -> None:
        self._set(RED)

    def waiting_pickup(self) -> None:
        self._set(BLUE)

    def complete(self) -> None:
        self._set(GREEN)

    # -- blinks --
    def blink(self, rgb: Rgb, times: int, half: float = 0.25,
              sleep: Callable[[float], None] = time.sleep) -> None:
        for _ in range(times):
            self._set(rgb)
            sleep(half)
            self._set(OFF)
            sleep(half)

    def success_flash(self, sleep: Callable[[float], None] = time.sleep) -> None:
        self.blink(GREEN, self._c.SUCCESS_BLINKS, sleep=sleep)

    def error_flash(self, sleep: Callable[[float], None] = time.sleep) -> None:
        self.blink(RED, self._c.SUCCESS_BLINKS, sleep=sleep)
