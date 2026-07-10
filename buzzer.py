"""Buzzer with mission beep patterns -- a silent no-op until a pin is configured.

No existing module on this car exposes a buzzer pin, so ``config.BUZZER`` is
``None`` and every method here does nothing (audio degrades to LED-only). The full
API still exists, so enabling sound later is a one-line change: set ``config.BUZZER``
to the buzzer's BCM pin and the patterns below start working -- no call sites change.

Patterns follow the spec: 1 beep = started, 2 = medicine loaded, one long =
obstacle, 3 short = delivery success. Assumes an active buzzer (drive the pin
high to sound); injected ``sleep`` keeps tests instant.
"""
from __future__ import annotations

import time
from typing import Any, Callable

from .. import config


class Buzzer:
    """Beep patterns; a no-op while ``config.BUZZER`` is None."""

    def __init__(self, gpio: Any, cfg: Any = config) -> None:
        self._g = gpio
        self._c = cfg
        self._pin = cfg.BUZZER

    @property
    def enabled(self) -> bool:
        return self._pin is not None

    def setup(self) -> None:
        if self._pin is not None:
            self._g.setup(self._pin, self._g.OUT, initial=self._g.LOW)

    def _beep(self, on: float, off: float, times: int,
              sleep: Callable[[float], None]) -> None:
        if self._pin is None:
            return                       # silent: no buzzer wired
        for _ in range(times):
            self._g.output(self._pin, self._g.HIGH)
            sleep(on)
            self._g.output(self._pin, self._g.LOW)
            sleep(off)

    # -- mission patterns --
    def started(self, sleep: Callable[[float], None] = time.sleep) -> None:
        self._beep(0.15, 0.0, 1, sleep)

    def loaded(self, sleep: Callable[[float], None] = time.sleep) -> None:
        self._beep(0.10, 0.10, 2, sleep)

    def obstacle(self, sleep: Callable[[float], None] = time.sleep) -> None:
        self._beep(0.60, 0.0, 1, sleep)

    def success(self, sleep: Callable[[float], None] = time.sleep) -> None:
        self._beep(0.08, 0.08, 3, sleep)
