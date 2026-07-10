"""Mission orchestration: wire the modules together and run the FSM loop.

This is the composition root. It owns no clever logic of its own -- every decision
lives in a tested module (follower, navigation, fsm, detectors). The loop just:

  * checks the obstacle safety layer first (rate-limited ping -> hysteresis),
  * follows the tape while driving,
  * on a confirmed feature, classifies it and asks navigation what to do,
  * runs the parked behaviours (load medicine, verify delivery via camera),
  * and drives the LED/buzzer status.

Everything is injected (gpio, sleep, clock, log) so the whole flow can be run with
fakes off the robot; :func:`main` builds the real thing for ``webui_hospital.py``.
"""
from __future__ import annotations

import time
from typing import Any, Callable

from . import config
from .control import navigation
from .control.fsm import Fsm
from .control.line_follow import Drive, LineFollower
from .control.navigation import Action, Navigator, turn, turn_around
from .control.states import Event, State
from .hardware.backend import get_gpio
from .hardware.buzzer import Buzzer
from .hardware.camera import Camera
from .hardware.led import BLUE, StatusLed
from .hardware.line_sensor import LineSensor
from .hardware.motors import Motors
from .hardware.ultrasonic import ObstacleMonitor, Ultrasonic
from .perception.intersection import advance_off_black, classify_feature
from .perception.motion_detection import MotionDetector, motion_fraction
from .perception.stop_box import StopBoxDetector


class Mission:
    """Holds every device/component and runs the delivery mission loop."""

    def __init__(self, gpio: Any = None, cfg: Any = config,
                 sleep: Callable[[float], None] = time.sleep,
                 clock: Callable[[], float] = time.time,
                 log: Callable[[str], None] = print) -> None:
        self.c = cfg
        self.sleep = sleep
        self.clock = clock
        self.log = log
        g = gpio if gpio is not None else get_gpio()
        self.gpio = g
        # hardware
        self.motors = Motors(g, cfg)
        self.line = LineSensor(g, cfg)
        self.us = Ultrasonic(g, cfg)
        self.led = StatusLed(g, cfg)
        self.buzzer = Buzzer(g, cfg)
        self.camera = Camera(cfg)
        # control / perception
        self.follower = LineFollower(self.motors, cfg, sleep)
        self.nav = Navigator()
        self.fsm = Fsm()
        self.detector = StopBoxDetector(cfg.STOPBOX_DEBOUNCE, clock=clock)
        self.monitor = ObstacleMonitor(cfg, clock=clock)
        # loop bookkeeping
        self._current_leg = None      # type: Any
        self._lost_steps = 0
        self._last_measure = 0.0
        self._start = 0.0

    # -- setup / teardown --
    def setup(self) -> None:
        self.motors.setup()
        self.line.setup()
        self.us.setup()
        self.led.setup()
        self.buzzer.setup()

    def shutdown(self) -> None:
        self.motors.stop()
        self.led.off()

    # -- the loop --
    def run(self) -> State:
        """Run until a terminal state or the time cap; return the final state."""
        self.sleep(self.c.ARM_DELAY)         # arm delay (matches other modules)
        self.setup()
        self.log("STARTED")
        self._start = self.clock()
        self.fsm.on_event(Event.START)
        self.buzzer.started(self.sleep)

        while True:
            if self.clock() - self._start > self.c.MISSION_MAXSEC:
                self.log("TIME_CAP_STOP (state=%s)" % self.fsm.state.name)
                break

            state = self.fsm.state
            if state is State.MISSION_COMPLETE:
                self.log("MISSION_COMPLETE (t=%.2f)" % (self.clock() - self._start))
                self.motors.brake()
                self.led.success_flash(self.sleep)
                self.led.complete()
                break
            if state is State.ERROR:
                self.log("ERROR -> stopped (fail-loud)")
                self.motors.brake()
                self.led.error_flash(self.sleep)
                break
            if state is State.LOAD_MEDICINE:
                self._load_medicine()
                self.fsm.on_event(Event.LOADED)
                continue
            if state is State.VERIFY_DELIVERY:
                self._verify_delivery(self._start)
                self.fsm.on_event(Event.VERIFIED)
                continue

            # -- a driving leg --
            self._enter_leg_if_new()
            if self._safety_blocked():
                continue
            self._drive_step()

        self.shutdown()
        self.log("DONE_SAFE_STOP")
        return self.fsm.state

    # -- driving-leg helpers --
    def _enter_leg_if_new(self) -> None:
        """On first entry to a leg, start its counter and depart the station."""
        leg = self.fsm.leg
        if leg == self._current_leg:
            return
        self._current_leg = leg
        self.nav.start_leg(leg)
        self._lost_steps = 0
        self.log("LEG %s" % leg)
        if leg in navigation.LEGS_START_WITH_TURNAROUND:
            turn_around(self.motors, self.line, self.c, self.sleep)
        # drive off the station box so it is not counted as a feature
        advance_off_black(self.motors, self.line, self.c, self.sleep)
        self.detector.reset()

    def _safety_blocked(self) -> bool:
        """Rate-limited obstacle check; if blocked, stop and wait until clear.

        Returns True if the loop iteration was consumed by obstacle handling.
        """
        now = self.clock()
        if now - self._last_measure < self.c.US_MEASURE_INTERVAL:
            return False
        self._last_measure = now
        distance = self.us.measure(sleep=self.sleep)
        if not self.monitor.update(distance):
            return False
        # blocked
        self.fsm.on_event(Event.OBSTACLE)
        self.motors.brake()
        self.led.obstacle()
        self.buzzer.obstacle(self.sleep)
        self.log("OBSTACLE_STOP -> waiting")
        while True:
            if self.clock() - self._start > self.c.MISSION_MAXSEC:
                self.fsm.on_event(Event.FAULT)
                return True
            d = self.us.measure(sleep=self.sleep)
            if not self.monitor.update(d):
                break
            self.sleep(0.05)
        self.log("PATH_CLEAR_RESUME")
        self.fsm.on_event(Event.CLEAR)
        return True

    def _drive_step(self) -> None:
        reading = self.line.read()
        if self.detector.update(reading):
            self._handle_feature()
            return
        # normal follow
        self.led.travelling()
        cmd = self.follower.step(reading)
        if cmd.drive is Drive.LOST:
            if self.follower.recover(self.line):
                self._lost_steps = 0
            else:
                self._lost_steps += 1
                if self._lost_steps >= self.c.LOST_MAX_STEPS:
                    self.log("LINE_LOST -> FAULT")
                    self.fsm.on_event(Event.FAULT)
        else:
            self._lost_steps = 0

    def _handle_feature(self) -> None:
        feature = classify_feature(self.motors, self.line, self.c, self.sleep)
        action = self.nav.peek_action()
        if action is None or not Navigator.validate(action, feature):
            self.log("MISCOUNT (feature=%s action=%s) -> FAULT"
                     % (feature.value, action.value if action else None))
            self.fsm.on_event(Event.FAULT)
            return
        self.nav.advance()
        self.log("FEATURE #%d: %s -> %s" % (self.nav.features_seen, feature.value, action.value))
        if action is Action.STOP:
            self.motors.brake()
            self.fsm.on_event(Event.ARRIVED)
        elif action in (Action.TURN_LEFT, Action.TURN_RIGHT):
            if not turn(self.motors, self.line, action, self.c, self.sleep):
                self.log("TURN missed the arm -> FAULT")
                self.fsm.on_event(Event.FAULT)
        # GO_STRAIGHT: already crept past the patch; resume following next loop
        self.detector.reset()

    # -- parked behaviours --
    def _load_medicine(self) -> None:
        self.motors.brake()
        self.log("LOAD_MEDICINE (blue, dwell %.1fs)" % self.c.LOAD_SECONDS)
        self.led.loading()
        self.sleep(self.c.LOAD_SECONDS)
        self.buzzer.loaded(self.sleep)
        self.log("MEDICINE_LOADED")

    def _verify_delivery(self, start: float) -> None:
        self.motors.brake()
        self.log("VERIFY_DELIVERY -> watching camera for pickup")
        confirmed = self._watch_for_pickup(start)
        if confirmed:
            self.log("PICKUP_CONFIRMED")
            self.buzzer.success(self.sleep)
            self.led.success_flash(self.sleep)
        else:
            self.log("PICKUP_TIMEOUT -> delivering anyway")

    def _watch_for_pickup(self, start: float) -> bool:
        """Blue-blink while frame-differencing the camera; True once a pickup settles."""
        if not self.camera.open():
            self.log("CAM unavailable -> timed fallback")
            self.led.blink(BLUE, int(self.c.PICKUP_FALLBACK / self.c.PICKUP_BLINK_SEC / 2) or 1,
                           half=self.c.PICKUP_BLINK_SEC, sleep=self.sleep)
            return False
        detector = MotionDetector(self.c.MOTION_ON, self.c.MOTION_OFF)
        prev = self.camera.read_gray()
        t0 = self.clock()
        blink_on = False
        last_blink = 0.0
        try:
            while self.clock() - t0 < self.c.PICKUP_TIMEOUT:
                now = self.clock()
                if now - last_blink > self.c.PICKUP_BLINK_SEC:
                    blink_on = not blink_on
                    self.led._set(BLUE if blink_on else (0, 0, 0))
                    last_blink = now
                gray = self.camera.read_gray()
                if gray is None or prev is None:
                    prev = gray
                    self.sleep(0.05)
                    continue
                frac = motion_fraction(prev, gray, self.c.MOTION_PIX)
                prev = gray
                if detector.update(frac):
                    return True
                self.sleep(0.05)
            return False
        finally:
            self.camera.release()


def main() -> None:
    """Entry point used by ``webui_hospital.py``."""
    mission = Mission()
    try:
        mission.run()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            mission.shutdown()
        finally:
            if hasattr(mission.gpio, "cleanup"):
                mission.gpio.cleanup()


if __name__ == "__main__":
    main()
