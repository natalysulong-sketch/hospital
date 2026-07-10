"""Active feature classification: is this all-black a station or a junction?

When :class:`~hospital.perception.stop_box.StopBoxDetector` fires, the robot sits
on an all-black patch that is either a dead-end **station** (stop box) or an
**intersection** where the line continues. :func:`classify_feature` resolves it by
*peeking*: creep straight forward until the sensor bar clears the patch, then read
what is ahead -- all-white = dead-end = STATION; tape still present = JUNCTION.

Only forward motion is used, so classification adds no lateral drift (important
with no odometry). Turning onto a side arm is handled by the closed-loop turn in
``navigation``; a T-junction with no straight-through is therefore driven by the
route table's TURN action rather than by this peek (which would see white ahead).
"""
from __future__ import annotations

import time
from enum import Enum
from typing import Any, Callable

from .. import config
from ..hardware import line_sensor
from .stop_box import is_terminal


class Feature(Enum):
    """What a peeked all-black patch turned out to be."""
    STATION = "station"     # dead-end: white ahead -> a stop-box station
    JUNCTION = "junction"   # the line continues ahead -> an intersection


def advance_off_black(
    motors: Any,
    sensor: Any,
    cfg: Any = config,
    sleep: Callable[[float], None] = time.sleep,
) -> line_sensor.Reading:
    """Creep straight forward until the sensor bar clears the black patch.

    Returns the first non-all-black reading past the patch (or the last reading if
    the creep cap is hit). Used both to peek at a feature and to *depart* a
    starting station so the box the robot begins on is not counted as a feature.
    """
    r = sensor.read()
    creeps = 0
    while line_sensor.all_black(r) and creeps < cfg.PEEK_MAX_CREEPS:
        motors.forward(cfg.PEEK_DUTY, cfg.PEEK_DUTY)
        sleep(cfg.PEEK_CREEP_ON)
        motors.brake()
        creeps += 1
        r = sensor.read()
    return r


def classify_feature(
    motors: Any,
    sensor: Any,
    cfg: Any = config,
    sleep: Callable[[float], None] = time.sleep,
) -> Feature:
    """Creep forward off the current black patch and classify what lies beyond.

    Returns :attr:`Feature.STATION` if the tape dead-ends past the patch, else
    :attr:`Feature.JUNCTION`. Leaves the robot just past the patch, braked.
    """
    r = advance_off_black(motors, sensor, cfg, sleep)
    return Feature.STATION if is_terminal(r) else Feature.JUNCTION
