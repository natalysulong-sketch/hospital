"""Integration tests for the mission orchestration (control/mission.py).

The motion primitives (classify_feature / turn / turn_around / advance_off_black)
are replaced with spies so we test the LOOP LOGIC -- feature handling, leg entry,
the obstacle safety layer, and the FSM wiring -- deterministically, without timing.
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import hospital.mission as mission_mod
from hospital.mission import Mission
from hospital.hardware.backend import FakeGpio
from hospital.control.states import State
from hospital.control.navigation import Action, Feature, Navigator
from hospital.control import navigation

NOSLEEP = lambda s: None


class Clock:
    """Monotonic fake clock advancing a fixed step each call."""
    def __init__(self, step=1.0):
        self.t = 0.0
        self.step = step
    def __call__(self):
        v = self.t
        self.t += self.step
        return v


def make_mission():
    m = Mission(gpio=FakeGpio(), sleep=NOSLEEP, clock=Clock(), log=lambda s: None)
    m.setup()
    return m


class HandleFeatureTest(unittest.TestCase):
    def setUp(self):
        # neutralise motion; each test sets the classified feature it wants
        self._saved = (mission_mod.classify_feature, mission_mod.turn,
                       mission_mod.turn_around, mission_mod.advance_off_black)
        mission_mod.turn = lambda *a, **k: True
        mission_mod.turn_around = lambda *a, **k: True
        mission_mod.advance_off_black = lambda *a, **k: (1, 0, 0, 1)

    def tearDown(self):
        (mission_mod.classify_feature, mission_mod.turn,
         mission_mod.turn_around, mission_mod.advance_off_black) = self._saved

    # These use their own known route so they don't depend on the real ROUTE.
    LEG = navigation.LEG_TO_PHARMACY
    LEG_TURN = navigation.LEG_TO_ROOM_B

    def _with_route(self, m, actions, leg):
        m.nav = Navigator({leg: list(actions)})
        m.nav.start_leg(leg)

    def test_straight_advances_count(self):
        mission_mod.classify_feature = lambda *a, **k: Feature.JUNCTION
        m = make_mission()
        m.fsm.on_event(mission_mod.Event.START)      # -> GO_TO_PHARMACY
        self._with_route(m, [Action.GO_STRAIGHT, Action.STOP], self.LEG)
        m._handle_feature()
        self.assertEqual(m.nav.features_seen, 1)
        self.assertIs(m.fsm.state, State.GO_TO_PHARMACY)   # still driving

    def test_stop_at_station_arrives(self):
        mission_mod.classify_feature = lambda *a, **k: Feature.STATION
        m = make_mission()
        m.fsm.on_event(mission_mod.Event.START)
        self._with_route(m, [Action.STOP], self.LEG)
        m._handle_feature()
        self.assertIs(m.fsm.state, State.LOAD_MEDICINE)

    def test_miscount_faults(self):
        # expected a JUNCTION (GO_STRAIGHT) but classified a STATION -> fail-loud
        mission_mod.classify_feature = lambda *a, **k: Feature.STATION
        m = make_mission()
        m.fsm.on_event(mission_mod.Event.START)
        self._with_route(m, [Action.GO_STRAIGHT, Action.STOP], self.LEG)
        m._handle_feature()
        self.assertIs(m.fsm.state, State.ERROR)

    def test_turn_action_executes_and_stays_driving(self):
        mission_mod.classify_feature = lambda *a, **k: Feature.JUNCTION
        calls = []
        mission_mod.turn = lambda *a, **k: (calls.append(a[2]) or True)
        m = make_mission()
        for e in (mission_mod.Event.START, mission_mod.Event.ARRIVED, mission_mod.Event.LOADED):
            m.fsm.on_event(e)                          # -> GO_TO_ROOM_B
        self._with_route(m, [Action.TURN_RIGHT, Action.STOP], self.LEG_TURN)
        m._handle_feature()
        self.assertEqual(calls, [Action.TURN_RIGHT])
        self.assertIs(m.fsm.state, State.GO_TO_ROOM_B)

    def test_turn_miss_faults(self):
        mission_mod.classify_feature = lambda *a, **k: Feature.JUNCTION
        mission_mod.turn = lambda *a, **k: False       # arm not found
        m = make_mission()
        for e in (mission_mod.Event.START, mission_mod.Event.ARRIVED, mission_mod.Event.LOADED):
            m.fsm.on_event(e)
        self._with_route(m, [Action.TURN_RIGHT, Action.STOP], self.LEG_TURN)
        m._handle_feature()
        self.assertIs(m.fsm.state, State.ERROR)


class EnterLegTest(unittest.TestCase):
    def setUp(self):
        self._saved = (mission_mod.turn_around, mission_mod.advance_off_black)
        self.turnarounds = []
        mission_mod.turn_around = lambda *a, **k: (self.turnarounds.append(1) or True)
        mission_mod.advance_off_black = lambda *a, **k: (1, 0, 0, 1)

    def tearDown(self):
        (mission_mod.turn_around, mission_mod.advance_off_black) = self._saved

    def test_first_leg_no_turnaround(self):
        m = make_mission()
        m.fsm.on_event(mission_mod.Event.START)        # GO_TO_PHARMACY
        m._enter_leg_if_new()
        self.assertEqual(self.turnarounds, [])
        self.assertEqual(m._current_leg, navigation.LEG_TO_PHARMACY)

    def test_return_legs_turn_around(self):
        m = make_mission()
        for e in (mission_mod.Event.START, mission_mod.Event.ARRIVED, mission_mod.Event.LOADED):
            m.fsm.on_event(e)                          # -> GO_TO_ROOM_B (a turnaround leg)
        m._enter_leg_if_new()
        self.assertEqual(self.turnarounds, [1])

    def test_enter_is_idempotent(self):
        m = make_mission()
        m.fsm.on_event(mission_mod.Event.START)
        m._enter_leg_if_new()
        m._enter_leg_if_new()                          # same leg -> no second start
        self.assertEqual(m.nav.features_seen, 0)


class SafetyLayerTest(unittest.TestCase):
    def _mission_with_us(self, distances):
        m = make_mission()
        seq = iter(distances)
        m.us.measure = lambda **k: next(seq)
        m._last_measure = -10.0                        # past the rate-limit gate
        m._start = 0.0
        m.fsm.on_event(mission_mod.Event.START)        # a driving state
        return m

    def test_clear_path_not_blocked(self):
        m = self._mission_with_us([50])
        self.assertFalse(m._safety_blocked())
        self.assertIs(m.fsm.state, State.GO_TO_PHARMACY)

    def test_obstacle_stops_then_resumes(self):
        # blocked once, then clear for long enough (clock steps 1.0s > 0.8 hold)
        m = self._mission_with_us([20, 50, 50, 50])
        m._start = 0.0
        consumed = m._safety_blocked()
        self.assertTrue(consumed)
        self.assertIs(m.fsm.state, State.GO_TO_PHARMACY)   # resumed the leg after CLEAR


if __name__ == "__main__":
    unittest.main()
