"""Unit tests for the Smart Hospital Delivery robot's pure logic.

Runs entirely on the dev host (no Pi): the GPIO backend, motors, sensors, camera
frames and clocks are all faked/injected. Covers the hardware wrappers,
perception, and control decision logic.
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import numpy as np

from hospital import config
from hospital.hardware.backend import FakeGpio, get_gpio, is_real
from hospital.hardware.motors import Motors
from hospital.hardware import line_sensor
from hospital.hardware.line_sensor import LineSensor, TimedConfirm
from hospital.hardware.ultrasonic import Ultrasonic, ObstacleMonitor, median_of_valid
from hospital.hardware.led import StatusLed, GREEN, RED, WHITE, BLUE
from hospital.hardware.buzzer import Buzzer
from hospital.perception.stop_box import StopBoxDetector, is_terminal
from hospital.perception.intersection import classify_feature, advance_off_black, Feature
from hospital.perception.motion_detection import motion_fraction, MotionDetector
from hospital.control.line_follow import plan, Drive, LineFollower
from hospital.control import navigation
from hospital.control.navigation import Navigator, Action, turn, turn_around

BLACK = (0, 0, 0, 0)
WHITE_R = (1, 1, 1, 1)
LINE = (1, 0, 0, 1)


class SeqSensor:
    """Sensor stub returning a scripted sequence of readings (repeats the last)."""
    def __init__(self, seq):
        self.seq = list(seq)
        self.i = 0

    def read(self):
        r = self.seq[min(self.i, len(self.seq) - 1)]
        self.i += 1
        return r


class SpyMotors:
    def __init__(self):
        self.log = []
    def forward(self, l, r): self.log.append("F")
    def backward(self, l, r): self.log.append("B")
    def spin_left(self, l, r): self.log.append("SL")
    def spin_right(self, l, r): self.log.append("SR")
    def brake(self): self.log.append("_")


NOSLEEP = lambda s: None


class BackendTest(unittest.TestCase):
    def test_host_uses_fake_backend(self):
        self.assertFalse(is_real(get_gpio()))

    def test_fake_gpio_records_outputs_and_inputs(self):
        g = FakeGpio()
        g.setup(5, g.OUT, initial=g.LOW)
        g.output(5, g.HIGH)
        self.assertEqual(g.state(5), 1)
        g.set_input(3, g.LOW)
        self.assertEqual(g.input(3), 0)
        self.assertEqual(g.input(99), g.HIGH)  # default idle = white/released


class MotorsTest(unittest.TestCase):
    def setUp(self):
        self.g = FakeGpio()
        self.m = Motors(self.g)
        self.m.setup()

    def _dirs(self):
        c = config
        return [self.g.state(p) for p in (c.IN1, c.IN2, c.IN3, c.IN4)]

    def test_forward_pattern_and_duty(self):
        self.m.forward(35, 40)
        self.assertEqual(self._dirs(), [1, 0, 1, 0])
        self.assertEqual(self.m._pwm_left.duty, 35)
        self.assertEqual(self.m._pwm_right.duty, 40)

    def test_spin_and_brake(self):
        self.m.spin_left(30, 30)
        self.assertEqual(self._dirs(), [0, 1, 1, 0])
        self.m.brake()
        self.assertEqual(self._dirs(), [0, 0, 0, 0])
        self.assertEqual(self.m._pwm_left.duty, 0)

    def test_duty_is_clamped(self):
        self.m.forward(250, -5)
        self.assertEqual(self.m._pwm_left.duty, 100)
        self.assertEqual(self.m._pwm_right.duty, 0)


class LineSensorTest(unittest.TestCase):
    def test_predicates(self):
        self.assertTrue(line_sensor.all_black(BLACK))
        self.assertTrue(line_sensor.all_white(WHITE_R))
        self.assertTrue(line_sensor.on_line(LINE))
        self.assertFalse(line_sensor.on_line(WHITE_R))

    def test_position(self):
        self.assertEqual(line_sensor.position(LINE), 0.0)
        self.assertEqual(line_sensor.position((0, 0, 1, 1)), -2.0)
        self.assertEqual(line_sensor.position((1, 1, 1, 0)), 3.0)
        self.assertIsNone(line_sensor.position(WHITE_R))

    def test_device_read(self):
        g = FakeGpio()
        s = LineSensor(g); s.setup()
        for pin, val in zip((config.TRACK_L1, config.TRACK_L2, config.TRACK_R1, config.TRACK_R2), LINE):
            g.set_input(pin, val)
        self.assertEqual(s.read(), LINE)

    def test_timed_confirm(self):
        t = [0.0]
        d = TimedConfirm(0.3, clock=lambda: t[0])
        self.assertFalse(d.update(True))
        t[0] = 0.35
        self.assertTrue(d.update(True))
        self.assertFalse(d.update(False))


class UltrasonicTest(unittest.TestCase):
    def test_median_of_valid(self):
        self.assertEqual(median_of_valid([]), -1.0)
        self.assertEqual(median_of_valid([10.0, 200.0, 11.0, 12.0, 13.0]), 12.0)

    def test_measure_drops_invalid(self):
        u = Ultrasonic(FakeGpio())
        seq = iter([25.0, -1.0, 26.0, 900.0, 24.0, 27.0])
        u.ping = lambda: next(seq)
        self.assertEqual(u.measure(samples=6, sleep=NOSLEEP), 26.0)

    def test_hysteresis(self):
        t = [0.0]
        mon = ObstacleMonitor(clock=lambda: t[0])
        self.assertFalse(mon.update(50))
        self.assertTrue(mon.update(25))       # blocked
        self.assertTrue(mon.update(35))       # inside hysteresis band
        t[0] = 0.1
        self.assertTrue(mon.update(45))       # clear but hold not met
        t[0] = 1.2
        self.assertFalse(mon.update(45))      # sustained clear -> resume
        self.assertFalse(mon.update(-1))      # no echo = clear


class LedBuzzerTest(unittest.TestCase):
    def test_led_named_states(self):
        g = FakeGpio(); led = StatusLed(g); led.setup()
        led.travelling()
        self.assertEqual([g.state(p) for p in (config.LED_R, config.LED_G, config.LED_B)], list(WHITE))
        led.obstacle()
        self.assertEqual([g.state(p) for p in (config.LED_R, config.LED_G, config.LED_B)], list(RED))
        led.idle()
        self.assertEqual([g.state(p) for p in (config.LED_R, config.LED_G, config.LED_B)], list(GREEN))

    def test_buzzer_is_noop_without_pin(self):
        g = FakeGpio(); bz = Buzzer(g); bz.setup()
        self.assertFalse(bz.enabled)
        bz.started(NOSLEEP); bz.loaded(NOSLEEP)   # must not raise

    def test_buzzer_beeps_when_pin_configured(self):
        class Cfg:
            BUZZER = 12
        g = FakeGpio(); bz = Buzzer(g, Cfg); bz.setup()
        self.assertTrue(bz.enabled)
        bz.started(NOSLEEP)                        # drives the pin, no error


class StopBoxTest(unittest.TestCase):
    def test_is_terminal(self):
        self.assertTrue(is_terminal(WHITE_R))
        self.assertFalse(is_terminal(LINE))

    def test_detector_fires_once_and_rearms(self):
        t = [0.0]
        det = StopBoxDetector(0.12, clock=lambda: t[0])
        self.assertFalse(det.update(BLACK))
        t[0] = 0.13
        self.assertTrue(det.update(BLACK))        # fire
        self.assertFalse(det.update(BLACK))       # no refire on same box
        self.assertFalse(det.update(LINE))        # rearm
        t[0] = 0.30
        self.assertFalse(det.update(BLACK))
        t[0] = 0.50
        self.assertTrue(det.update(BLACK))        # next feature

    def test_brief_crossing_ignored(self):
        t = [0.0]
        det = StopBoxDetector(0.12, clock=lambda: t[0])
        self.assertFalse(det.update(BLACK))
        t[0] = 0.07
        self.assertFalse(det.update(LINE))


class IntersectionTest(unittest.TestCase):
    def test_station_vs_junction(self):
        m = SpyMotors()
        self.assertIs(classify_feature(m, SeqSensor([BLACK, BLACK, WHITE_R]), sleep=NOSLEEP), Feature.STATION)
        self.assertIs(classify_feature(m, SeqSensor([BLACK, LINE]), sleep=NOSLEEP), Feature.JUNCTION)

    def test_advance_off_black_stops_at_first_clear(self):
        m = SpyMotors()
        r = advance_off_black(m, SeqSensor([BLACK, BLACK, LINE]), sleep=NOSLEEP)
        self.assertEqual(r, LINE)


class MotionTest(unittest.TestCase):
    def test_motion_fraction(self):
        still = np.full((120, 160), 100, dtype=np.uint8)
        self.assertEqual(motion_fraction(still, still.copy(), 25), 0.0)
        hand = still.copy(); hand[30:90, 40:120] = 220
        self.assertGreater(motion_fraction(still, hand, 25), 0.06)

    def test_reach_then_settle(self):
        det = MotionDetector(0.06, 0.02)
        self.assertFalse(det.update(0.0))
        self.assertFalse(det.update(0.15))     # reach
        self.assertTrue(det.update(0.01))      # settle -> confirmed

    def test_no_confirm_without_reach(self):
        det = MotionDetector(0.06, 0.02)
        for f in (0.0, 0.01, 0.0):
            self.assertFalse(det.update(f))


class LineFollowTest(unittest.TestCase):
    def test_plan_cases(self):
        self.assertIs(plan(LINE).drive, Drive.STRAIGHT)
        self.assertEqual(plan(LINE).left, plan(LINE).right)
        self.assertGreater(plan((1, 1, 0, 1)).left, plan((1, 1, 0, 1)).right)  # steer right
        self.assertIs(plan((1, 1, 1, 0)).drive, Drive.SPIN_RIGHT)
        self.assertIs(plan((0, 1, 1, 1)).drive, Drive.SPIN_LEFT)
        self.assertIs(plan(WHITE_R).drive, Drive.LOST)
        self.assertIs(plan(BLACK).drive, Drive.FEATURE)

    def test_step_actuates_and_pulses(self):
        m = SpyMotors()
        f = LineFollower(m, sleep=NOSLEEP)
        f.step((1, 1, 0, 1))
        self.assertEqual(m.log, ["F", "_"])    # forward then brake pulse
        m.log = []
        f.step(WHITE_R)
        self.assertEqual(m.log, ["_"])          # lost -> brake, no drive

    def test_recover_finds_line(self):
        m = SpyMotors()
        f = LineFollower(m, sleep=NOSLEEP)
        # sweep reads: not on line, then on line
        self.assertTrue(f.recover(SeqSensor([WHITE_R, LINE])))
        self.assertFalse(f.recover(SeqSensor([WHITE_R])))


class NavigationTest(unittest.TestCase):
    def test_counting_validation_overrun(self):
        # explicit route so the test is independent of the tuned ROUTE
        nav = Navigator({navigation.LEG_TO_PHARMACY:
                         [Action.GO_STRAIGHT, Action.GO_STRAIGHT, Action.STOP]})
        nav.start_leg(navigation.LEG_TO_PHARMACY)
        self.assertIs(nav.peek_action(), Action.GO_STRAIGHT)
        self.assertTrue(Navigator.validate(Action.GO_STRAIGHT, Feature.JUNCTION))
        self.assertFalse(Navigator.validate(Action.GO_STRAIGHT, Feature.STATION))
        nav.advance(); nav.advance()
        self.assertIs(nav.peek_action(), Action.STOP)
        self.assertTrue(Navigator.validate(Action.STOP, Feature.STATION))
        self.assertFalse(Navigator.validate(Action.STOP, Feature.JUNCTION))
        nav.advance()
        self.assertIsNone(nav.peek_action())    # overrun

    def test_turn_locks_or_times_out(self):
        NO = (1, 1, 1, 1)
        self.assertTrue(turn(SpyMotors(), SeqSensor([NO, NO, LINE]), Action.TURN_RIGHT, sleep=NOSLEEP))
        self.assertFalse(turn(SpyMotors(), SeqSensor([NO]), Action.TURN_LEFT, sleep=NOSLEEP))

    def test_turn_around_backs_up_then_relocks(self):
        m = SpyMotors()
        self.assertTrue(turn_around(m, SeqSensor([(1, 1, 1, 1), LINE]), sleep=NOSLEEP))
        self.assertEqual(m.log[0], "B")


if __name__ == "__main__":
    unittest.main()
