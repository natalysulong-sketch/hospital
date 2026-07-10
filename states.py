"""Mission states and the events that drive transitions between them.

Kept in their own module (no hardware imports) so the state graph is a pure,
inspectable object the FSM and its tests share. The driving-state names
(``GO_TO_PHARMACY`` etc.) deliberately match the route keys in ``navigation`` so
the current leg is simply ``state.name`` -- no extra mapping table.
"""
from __future__ import annotations

from enum import Enum


class State(Enum):
    """Where the mission is right now."""
    IDLE = "idle"                       # armed, waiting to start
    GO_TO_PHARMACY = "go_to_pharmacy"   # driving leg 1
    LOAD_MEDICINE = "load_medicine"     # parked at pharmacy: blue, wait, buzzer
    GO_TO_ROOM_B = "go_to_room_b"       # driving leg 2
    VERIFY_DELIVERY = "verify_delivery" # parked at Room B: camera motion detection
    RETURN_HOME = "return_home"         # driving leg 3
    MISSION_COMPLETE = "mission_complete"  # parked home (terminal)
    WAIT_OBSTACLE = "wait_obstacle"     # transient: stopped for a blocked path
    ERROR = "error"                     # fail-loud (miscount/watchdog) (terminal)


class Event(Enum):
    """Something that can change the state."""
    START = "start"         # begin the mission (IDLE -> first leg)
    ARRIVED = "arrived"     # reached the destination station of the current leg
    LOADED = "loaded"       # medicine loaded at the pharmacy
    VERIFIED = "verified"   # delivery confirmed (or timed out -> deliver anyway)
    OBSTACLE = "obstacle"   # path blocked ahead
    CLEAR = "clear"         # path cleared
    FAULT = "fault"         # navigation watchdog tripped -> go to ERROR
