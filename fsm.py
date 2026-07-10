"""Finite state machine driver for the delivery mission.

Pure logic: :meth:`on_event` maps ``(state, event)`` to the next state and nothing
else -- it commands no hardware. The mission loop (``mission.py``) reads
``fsm.state``/``fsm.leg`` to decide what to *do*, and feeds events back in. Keeping
the graph free of side effects is what lets the whole mission flow be unit-tested.

Two rules are handled generally rather than as table rows:
  * ``FAULT`` from any state -> ERROR (the fail-loud watchdog).
  * ``OBSTACLE`` while driving parks in WAIT_OBSTACLE and remembers the leg to
    resume; ``CLEAR`` returns to it. So obstacle handling is re-entrant from any
    driving leg without duplicating transitions.
Events that do not apply in the current state are ignored (the state is unchanged),
which makes the machine robust to stray/rate-limited events from the main loop.
"""
from __future__ import annotations

from typing import Dict, Optional, Tuple

from .states import Event, State


class Fsm:
    """Holds the current state and advances it on events."""

    #: states in which the robot is actively following a leg
    DRIVING = (State.GO_TO_PHARMACY, State.GO_TO_ROOM_B, State.RETURN_HOME)

    #: terminal states -- the mission loop exits when reached
    TERMINAL = (State.MISSION_COMPLETE, State.ERROR)

    #: the ordinary progression (obstacle/fault handled separately)
    _TABLE: Dict[Tuple[State, Event], State] = {
        (State.IDLE, Event.START): State.GO_TO_PHARMACY,
        (State.GO_TO_PHARMACY, Event.ARRIVED): State.LOAD_MEDICINE,
        (State.LOAD_MEDICINE, Event.LOADED): State.GO_TO_ROOM_B,
        (State.GO_TO_ROOM_B, Event.ARRIVED): State.VERIFY_DELIVERY,
        (State.VERIFY_DELIVERY, Event.VERIFIED): State.RETURN_HOME,
        (State.RETURN_HOME, Event.ARRIVED): State.MISSION_COMPLETE,
    }

    def __init__(self) -> None:
        self.state = State.IDLE
        self._resume: Optional[State] = None

    def on_event(self, event: Event) -> State:
        """Apply an event and return the (possibly unchanged) new state."""
        if event is Event.FAULT:
            self.state = State.ERROR
            return self.state

        if event is Event.OBSTACLE and self.state in self.DRIVING:
            self._resume = self.state
            self.state = State.WAIT_OBSTACLE
            return self.state

        if event is Event.CLEAR and self.state is State.WAIT_OBSTACLE:
            assert self._resume is not None
            self.state = self._resume
            self._resume = None
            return self.state

        nxt = self._TABLE.get((self.state, event))
        if nxt is not None:
            self.state = nxt
        return self.state                # unknown (state, event) -> no-op

    @property
    def is_terminal(self) -> bool:
        return self.state in self.TERMINAL

    @property
    def is_driving(self) -> bool:
        return self.state in self.DRIVING

    @property
    def leg(self) -> Optional[str]:
        """The navigation leg key for the current driving state, else None.

        Driving-state names match ``navigation.ROUTE`` keys by construction.
        """
        return self.state.name if self.state in self.DRIVING else None
