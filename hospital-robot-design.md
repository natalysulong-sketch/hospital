# Smart Hospital Medicine Delivery Robot — Design Document

**Platform:** Yahboom Raspberry Pi 4WD Smart Car · **Entry point:** `car-scripts/webui/webui_hospital.py`
**Status:** architecture approved 2026-07-09; implemented incrementally (motors → sensors → follow → perception → navigation → FSM → integration).

---

## 1. Mission

Autonomous medicine-delivery robot inside a hospital, driven entirely by a finite
state machine:

```
IDLE ─▶ GO_TO_PHARMACY ─▶ LOAD_MEDICINE ─▶ GO_TO_ROOM_B ─▶ VERIFY_DELIVERY ─▶ RETURN_HOME ─▶ MISSION_COMPLETE
                                                                    │
        WAIT_OBSTACLE (re-entrant from any driving state)   ERROR (fail-loud)
```

1. Start at the charging station (Stop Box 1), wait for the WebUI start.
2. Drive to the Pharmacy (Stop Box 2): blue LED, wait 3 s, "medicine loaded".
3. Turn around, drive to Room B (Stop Box 4).
4. Camera motion-detection = customer present → delivery confirmed (green), else timeout → failed.
5. Return to the charging station and park (mission complete).
6. Ultrasonic obstacle monitoring runs the **entire** journey (stop-and-wait, never swerve).

Room A (Stop Box 3) is decorative in this mission; the "recognise a station and
deliberately skip it" branch is documented as future work.

## 2. Hardware constraints that shape the design

| Fact | Consequence |
|---|---|
| **No wheel encoders / no odometry** | The robot cannot "replay a path". Localisation must come from *counting* track features, and every open-loop timed move is banned. |
| **4-channel IR tracker is digital** (0 = black, 1 = white) | Position error has only ~5 discrete levels → proportional control, not PID (a D-term is noise). |
| **A stop box and an intersection both read `0 0 0 0`** | Cannot be told apart instantaneously — needs a topology/dead-end discriminator. |
| **Boxes/obstacles read white to the tracker** | Only the tape is black; obstacles are seen only by ultrasonic. |
| **RGB LED is on/off (no PWM mixing)** | Status colours are on/off combos + time-based blinks. |
| **No buzzer pin in any existing module** | Audio feedback is stubbed (LED-only) until a pin is supplied. |
| **Framework launches one file via a subprocess** | Entry stays `webui_hospital.py`; it launches the `hospital/` package. |

## 3. Navigation model

- **Localisation = feature counting keyed to FSM state.** No QR/markers (per spec).
- **`classify_feature()`** — on every sustained `0 0 0 0`, stop and read the local
  topology (which arms carry line): `STATION` (dead-end: white ahead & sides),
  `CROSSROAD`/`STRAIGHT`, or `T_JUNCTION`. Because stations sit at dead-ends,
  station-vs-intersection is a **geometric fact**, not a fragile timer.
- **Route as data** — each leg is a `(expected_feature, action)` list in `config.py`;
  `navigation.py` walks it by `(state, features_seen)`. Turn directions are tuned
  against the physical tape by editing data, never logic.
- **Miscount watchdog** — if the next expected feature does not arrive within a soft
  bound, enter `ERROR` (flashing red) and stop. **Fail loud, never wander.**
- **Motion primitives are closed-loop only:** weighted-position proportional line
  follow; 90° turns and 180° turn-arounds do a short blind kick past the ~90°
  false-catch, then seek to re-lock the line (proven `TURN_MIN` pattern).

## 4. Software architecture

```
car-scripts/webui/
  webui_hospital.py         # thin launcher: hospital.mission:main()   (the file the server runs)
  hospital/
    config.py               # pins, duties, thresholds, timings, route table
    hardware/
      backend.py            # GPIO seam: real RPi.GPIO on the Pi, fake on the host -> tests run anywhere
      motors.py             # Motors class (forward/back/spin/pivot/brake)
      line_sensor.py        # LineSensor.read() -> (L1,L2,R1,R2); on_line(); debounced all-black
      ultrasonic.py         # Ultrasonic.measure() with median filter
      led.py                # StatusLed with named states
      buzzer.py             # Buzzer beep patterns (no-op stub until a pin exists)
      camera.py             # MJPG capture wrapper
    perception/
      stop_box.py           # debounce + terminal-vs-intersection classification
      intersection.py       # classify_feature() arm topology
      motion_detection.py   # frame-diff motion (no face recognition)
    control/
      line_follow.py        # weighted-position proportional follower
      navigation.py         # (state, count) -> decision, from the route table
      states.py             # State + Action enums
      fsm.py                # state-machine driver
    mission.py              # wires everything, runs the loop with the obstacle safety layer
    utils.py                # logging / timing helpers
  tests/                    # host-side unit tests (fsm, navigation, stop_box, motion)
```

**Reuse, not rewrite:** motor primitives (all modules), median `measure()`
(`webui_avoid.py`), line decision tree (`webui_line.py`), stop-and-wait loop +
camera frame-diff (`webui_hospital.py` / `webui_delivery.py`), closed-loop turn
(`webui_delivery.py`).

## 5. Framework integration

- **`server.py`** — one surgical change: a per-experiment interpreter map so
  `hospital` launches under **python3** (real `Enum` + type hints; cv2 present in
  py3). Every other experiment stays `python2`.
- **`webui_hospital.py`** — body replaced by a thin launcher into `hospital.mission`.
- **`index.html`** — the existing 💊 button is relabelled (cosmetic).
- **`hospital` is already in `EXPERIMENTS`** — no registration change needed.

## 6. Reliability

Debounced stop-box detection; median-filtered ranging; obstacle hysteresis
(`STOP_CM`/`CLEAR_CM` + hold); "feature already consumed" latch so stopping on a
crossing cannot double-count; miscount watchdog → `ERROR`; hard mission time cap;
clean brake on `SIGINT`; camera path always releases (timeout / fallback) so a demo
can never hang.

## 7. Testability

Hardware sits behind `hardware/backend.py`. On the Pi it is real `RPi.GPIO`; on a
dev host the import fails and a `FakeGpio` is used instead, so `fsm`, `navigation`,
`stop_box`, and `motion_detection` import and unit-test on Windows with no robot.
