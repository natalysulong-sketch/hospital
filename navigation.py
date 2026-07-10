"""Navigation: decide what to do at each feature, and turn there closed-loop.

Because the car has no odometry, it localises by *counting* features (all-black
patches) along each mission leg. A leg's plan is a list of :class:`Action`\\s, one
per feature in order, ending in ``STOP`` at the destination station. The
:class:`Navigator` walks that list and cross-checks each planned action against
the feature the perception layer actually saw (``STATION`` vs ``JUNCTION``); a
mismatch or an overrun means the count has slipped -> the caller drives the robot
to the fail-loud ERROR state instead of wandering.

Turns are closed-loop: a short blind spin clears the current line, then the robot
seeks until a centre sensor locks onto the new arm (no timed navigation). The same
seek performs the 180 turn-around at a dead-end station.

The turn directions in :data:`ROUTE` are placeholders -- TUNE them against the
physical tape; the mechanism does not depend on the exact values.
"""
from __future__ import annotations

import time
from enum import Enum
from typing import Any, Callable, Dict, List, Optional

from .. import config
from ..perception.intersection import Feature


class Action(Enum):
    """What to do at a feature along a leg."""
    GO_STRAIGHT = "straight"    # a junction: keep going through it
    TURN_LEFT = "left"          # a junction: turn left onto the crossing arm
    TURN_RIGHT = "right"        # a junction: turn right onto the crossing arm
    STOP = "stop"               # the destination station (dead-end): stop here
    TURN_AROUND = "around"      # 180 in place (e.g. leave a dead-end to return)


# Mission legs (kept as strings so the FSM can reference them without an import
# cycle). Each maps to the ordered actions taken at successive features.
LEG_TO_PHARMACY = "GO_TO_PHARMACY"
LEG_TO_ROOM_B = "GO_TO_ROOM_B"
LEG_RETURN_HOME = "RETURN_HOME"

# ROUTE PLAN for the plus-shaped track (one central hub; four dead-end stop
# boxes: START west, Pharmacy south, Room B east, Room A north/decorative). The
# robot starts on the START box FACING THE HUB. Each leg lists the action at each
# feature in order; the final action is always STOP. If you build a different
# track or start facing another way, this is the one table to re-derive.
ROUTE: Dict[str, List[Action]] = {
    LEG_TO_PHARMACY: [Action.TURN_RIGHT,  Action.STOP],  # hub: turn right (south) -> Pharmacy
    LEG_TO_ROOM_B:   [Action.TURN_RIGHT,  Action.STOP],  # after 180: hub right (east) -> Room B
    LEG_RETURN_HOME: [Action.GO_STRAIGHT, Action.STOP],  # after 180: hub straight (west) -> START
}

# Legs that begin at a dead-end station and so must turn 180 before following.
# (The mission starts already facing out of the charging station, so the first
# leg is not in this set.)
LEGS_START_WITH_TURNAROUND = {LEG_TO_ROOM_B, LEG_RETURN_HOME}

# Actions whose correctness we confirm against the forward peek. TURN_* and
# TURN_AROUND deliberately ignore the peek (a T-junction reads white ahead like a
# dead-end), so they are not validated against the classified feature.
_EXPECT_STATION = {Action.STOP}
_EXPECT_JUNCTION = {Action.GO_STRAIGHT}


class Navigator:
    """Walks a leg's action list and validates each feature against the plan."""

    def __init__(self, route: Dict[str, List[Action]] = ROUTE) -> None:
        self._route = route
        self._leg: Optional[str] = None
        self._i = 0

    def start_leg(self, leg: str) -> None:
        """Begin a leg, resetting the feature counter."""
        if leg not in self._route:
            raise KeyError("unknown leg: %s" % leg)
        self._leg = leg
        self._i = 0

    @property
    def features_seen(self) -> int:
        return self._i

    def peek_action(self) -> Optional[Action]:
        """The planned action for the *next* feature, or None if the leg overran."""
        assert self._leg is not None, "start_leg() first"
        steps = self._route[self._leg]
        if self._i >= len(steps):
            return None                      # more features than planned -> miscount
        return steps[self._i]

    def advance(self) -> None:
        """Consume the current feature (call after acting on it)."""
        self._i += 1

    @staticmethod
    def validate(action: Action, feature: Feature) -> bool:
        """True if the classified feature is consistent with the planned action."""
        if action in _EXPECT_STATION:
            return feature is Feature.STATION
        if action in _EXPECT_JUNCTION:
            return feature is Feature.JUNCTION
        return True                          # turns: peek is not authoritative


def _direction_of(action: Action) -> str:
    return "L" if action is Action.TURN_LEFT else "R"


def _seek_arm(motors: Any, sensor: Any, direction: str, cfg: Any,
              sleep: Callable[[float], None]) -> bool:
    """Spin toward ``direction`` until a centre sensor locks onto tape, or time out.

    Returns True on lock (a centre channel reads black), False if the seek cap is
    exceeded (the expected arm was not found -> navigation error).
    """
    spin = motors.spin_left if direction == "L" else motors.spin_right
    elapsed = 0.0
    while elapsed < cfg.TURN_SEEK_MAX:
        _, l2, r1, _ = sensor.read()
        if l2 == 0 or r1 == 0:               # a centre sensor is on the new line
            motors.brake()
            return True
        spin(cfg.DUTY_TURN, cfg.DUTY_TURN)
        sleep(cfg.TURN_SEEK_STEP)
        motors.brake()
        elapsed += cfg.TURN_SEEK_STEP
    motors.brake()
    return False


def turn(motors: Any, sensor: Any, action: Action, cfg: Any = config,
         sleep: Callable[[float], None] = time.sleep) -> bool:
    """Closed-loop 90-ish turn onto the crossing arm for a TURN_LEFT/RIGHT action."""
    direction = _direction_of(action)
    spin = motors.spin_left if direction == "L" else motors.spin_right
    spin(cfg.DUTY_TURN, cfg.DUTY_TURN)       # blind kick to clear the current line
    sleep(cfg.TURN_KICK)
    motors.brake()
    return _seek_arm(motors, sensor, direction, cfg, sleep)


def turn_around(motors: Any, sensor: Any, cfg: Any = config,
                sleep: Callable[[float], None] = time.sleep,
                direction: str = "L") -> bool:
    """180 in place at a dead-end: back onto the tape, blind-kick past ~90, then seek."""
    motors.backward(cfg.DUTY_BACK, cfg.DUTY_BACK)
    sleep(cfg.TURN_AROUND_BACKUP)
    motors.brake()
    spin = motors.spin_left if direction == "L" else motors.spin_right
    spin(cfg.DUTY_TURN, cfg.DUTY_TURN)       # blind spin past the ~90 false catch
    sleep(cfg.TURN_AROUND_KICK)
    motors.brake()
    return _seek_arm(motors, sensor, direction, cfg, sleep)
