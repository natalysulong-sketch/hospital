"""GPIO backend seam.

On the Raspberry Pi this returns the real :mod:`RPi.GPIO` module. On any other
host (a Windows/Mac dev machine) the import fails, so we fall back to
:class:`FakeGpio` -- an in-memory stand-in with the same surface. This single
seam is what lets the mission logic import and unit-test off the robot.

Only the slice of the RPi.GPIO API the project actually uses is faked:
``setmode / setwarnings / setup / output / input / PWM / cleanup`` plus the
``BCM / OUT / IN / HIGH / LOW`` constants.
"""
from __future__ import annotations

from typing import Any, Dict


class FakePwm:
    """Stand-in for ``RPi.GPIO.PWM``. Records the last duty cycle set."""

    def __init__(self, pin: int, frequency: float) -> None:
        self.pin = pin
        self.frequency = frequency
        self.duty: float = 0.0
        self.running = False

    def start(self, duty: float) -> None:
        self.running = True
        self.duty = duty

    def ChangeDutyCycle(self, duty: float) -> None:  # noqa: N802 (match RPi.GPIO)
        self.duty = duty

    def ChangeFrequency(self, frequency: float) -> None:  # noqa: N802
        self.frequency = frequency

    def stop(self) -> None:
        self.running = False
        self.duty = 0.0


class FakeGpio:
    """Minimal in-memory replacement for the ``RPi.GPIO`` module.

    Output pin states and input pin values live in dictionaries so tests can set
    an input (``set_input``) and assert on outputs (``state``). Inputs default to
    HIGH (1 = white floor / released button), which is the safe idle reading.
    """

    BCM = "BCM"
    OUT = "OUT"
    IN = "IN"
    HIGH = 1
    LOW = 0

    def __init__(self) -> None:
        self.mode: Any = None
        self.warnings = True
        self._setup: Dict[int, str] = {}
        self._out: Dict[int, int] = {}
        self._in: Dict[int, int] = {}

    # -- module-level API mirrored from RPi.GPIO --
    def setmode(self, mode: Any) -> None:
        self.mode = mode

    def setwarnings(self, flag: bool) -> None:
        self.warnings = flag

    def setup(self, pin: int, direction: str, initial: int = LOW) -> None:
        self._setup[pin] = direction
        if direction == self.OUT:
            self._out[pin] = initial

    def output(self, pin: int, value: int) -> None:
        self._out[pin] = int(value)

    def input(self, pin: int) -> int:
        return self._in.get(pin, self.HIGH)

    def PWM(self, pin: int, frequency: float) -> FakePwm:  # noqa: N802
        return FakePwm(pin, frequency)

    def cleanup(self) -> None:
        self._out.clear()
        self._in.clear()
        self._setup.clear()

    # -- test helpers (not part of the RPi.GPIO API) --
    def set_input(self, pin: int, value: int) -> None:
        """Force the value that ``input(pin)`` will return (test-only)."""
        self._in[pin] = int(value)

    def state(self, pin: int) -> int:
        """Last value written to an output pin (test-only)."""
        return self._out.get(pin, self.LOW)


def get_gpio() -> Any:
    """Return the real ``RPi.GPIO`` module on the Pi, else a :class:`FakeGpio`.

    Import failure is the intended signal that we are off the robot; we do not
    guess based on platform strings.
    """
    try:
        import RPi.GPIO as GPIO  # type: ignore
        return GPIO
    except Exception:  # ImportError on a dev host, RuntimeError if not on a Pi
        return FakeGpio()


def is_real(gpio: Any) -> bool:
    """True when ``gpio`` is the genuine RPi.GPIO module (not the fake)."""
    return not isinstance(gpio, FakeGpio)
