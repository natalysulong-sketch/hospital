"""Central configuration for the Smart Hospital Delivery Robot.

All GPIO pin numbers (BCM), motor duty levels, and (later) timing/threshold
constants live here so behaviour can be tuned without touching logic.

The pin map is byte-for-byte identical to the existing ``webui_line.py`` and
``webui_avoid.py`` modules. Do not change it -- it mirrors the car's physical
wiring, and the whole point of reusing this framework is hardware compatibility.
"""
from __future__ import annotations

from typing import Optional

# --- GPIO pin map (BCM) -----------------------------------------------------
# Motor driver: two direction pins per side + one PWM "enable" per side.
IN1: int = 20          # left  motor direction A
IN2: int = 21          # left  motor direction B
IN3: int = 19          # right motor direction A
IN4: int = 26          # right motor direction B
ENA: int = 16          # left  side PWM enable (speed)
ENB: int = 13          # right side PWM enable (speed)

KEY: int = 8           # onboard start button (unused by the WebUI path, kept for parity)

# 4-channel IR line tracker. Each channel reads 0 = black tape, 1 = white floor.
TRACK_L1: int = 3      # left-outer  (the recalibrated channel)
TRACK_L2: int = 5      # left-inner
TRACK_R1: int = 4      # right-inner
TRACK_R2: int = 18     # right-outer

# Ultrasonic ranger.
ECHO: int = 0
TRIG: int = 1

# RGB status LED (driven digitally, active-high: no brightness, on/off only).
LED_R: int = 22
LED_G: int = 27
LED_B: int = 24

# Buzzer: no existing module exposes a buzzer pin on this car. Left as None so
# buzzer.py stays a silent no-op; set this to the BCM pin to enable real beeps.
BUZZER: Optional[int] = None

# --- motor tuning -----------------------------------------------------------
PWM_FREQ_HZ: int = 2000     # motor PWM carrier frequency (matches existing modules)

# Duty-cycle levels (0..100 %). Named by role so call sites read clearly.
DUTY_CRUISE: int = 35       # straight-ahead follow speed
DUTY_TURN: int = 35         # in-place spins (intersection turns, turn-arounds)
DUTY_PIVOT: int = 35        # one-wheel gentle corrections while following
DUTY_BACK: int = 25         # small reverse (e.g. backing up before a turn-around)

# --- stop-box / feature detection -------------------------------------------
STOPBOX_DEBOUNCE: float = 0.12  # seconds all-black must hold continuously before
                                # we accept it as a real feature (rejects a single
                                # noisy sample); the peek in intersection.py then
                                # decides whether it is a station or a junction.

# --- mission ----------------------------------------------------------------
MISSION_MAXSEC: float = 180.0    # hard safety cap on the whole mission (raised for
                                 # ~1 m arms: ~6 m of slow pulsed travel + dwell +
                                 # camera verify + 3 turns must fit under this)
ARM_DELAY: float = 2.0           # startup delay before any motion (matches other modules)
LOAD_SECONDS: float = 3.0        # dwell at the pharmacy while "loading medicine"
LOST_MAX_STEPS: int = 12         # consecutive lost-line follow steps before FAULT
RECOVER_PULSE: float = 0.08      # spin pulse while sweeping to recover a lost line
SUCCESS_BLINKS: int = 6          # flashing-green count on delivery success / home

# --- camera pickup-confirm (OpenCV motion detection at Room B) ---------------
CAM_URL: str = "http://127.0.0.1:8080/?action=stream"  # localhost MJPG = low latency
CAM_W: int = 160                 # downscale each frame -> fast diff on the Pi
CAM_H: int = 120
MOTION_PIX: int = 25             # per-pixel intensity change counted as "moved"
MOTION_ON: float = 0.06          # fraction of frame changed = a hand reached in
MOTION_OFF: float = 0.02         # fraction below this after a reach = scene settled
PICKUP_TIMEOUT: float = 20.0     # give up watching and release (delivery "failed")
PICKUP_FALLBACK: float = 4.0     # if the camera cannot open, just wait this long
PICKUP_BLINK_SEC: float = 0.25   # half-period of the "waiting for pickup" blue blink

# --- ultrasonic obstacle monitoring -----------------------------------------
US_SAMPLES: int = 6              # pings per measurement (median-filtered)
US_STOP_CM: int = 30             # obstacle within this distance -> stop for safety
US_CLEAR_CM: int = 40            # must read beyond this to resume (hysteresis band
                                 # so a person at the threshold does not flicker)
US_CLEAR_HOLD: float = 0.8       # seconds the way must stay clear before resuming
US_MEASURE_INTERVAL: float = 0.2 # minimum seconds between pings in the main loop
                                 # (pinging every loop slows control enough to
                                 # wander off a curve -- lesson from slalom tuning)

# --- turns (closed-loop, no odometry) ---------------------------------------
TURN_KICK: float = 0.25          # blind spin to clear the current line before we
                                 # start hunting the new arm (skips the immediate
                                 # "still on the old line" false lock)
TURN_SEEK_STEP: float = 0.04     # seek pulse length while hunting the new arm
TURN_SEEK_MAX: float = 2.5       # cap on the seek phase; exceeding it = arm not
                                 # found = a navigation error (watchdog)
TURN_AROUND_BACKUP: float = 0.30 # small reverse so the bar sits back on the tape
                                 # before a 180 (the spin then starts on the line)
TURN_AROUND_KICK: float = 0.75   # blind spin past the ~90-degree false catch for a
                                 # 180 turn (tune UP if it stops sideways, DOWN if
                                 # it overshoots past the tape)

# --- feature peek (active classification past a black patch) -----------------
PEEK_DUTY: int = 28          # gentle forward duty while creeping past a black patch
PEEK_CREEP_ON: float = 0.08  # seconds per small forward creep during the peek
PEEK_MAX_CREEPS: int = 12    # cap on creeps to clear the patch (never run away);
                             # raised so a longer station square is still peeked
                             # off its far edge to confirm the dead-end

# --- line following (weighted-position proportional controller) -------------
FOLLOW_KP: float = 18.0     # correction duty per unit of lateral position error
FOLLOW_MIN_WHEEL: float = 8.0   # below this a wheel stalls; if a correction would
                                # drop a wheel under it, turn in place instead
FOLLOW_PULSE_ON: float = 0.10   # seconds driving per follow step (sample the tape
FOLLOW_PULSE_OFF: float = 0.12  # this often -> corrects sooner on a curve)
