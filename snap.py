#-*- coding:UTF-8 -*-
# Read-only tracker sampler for Topic-3 slalom setup. NO motor/servo motion.
# Samples the 4-way IR line tracker for ~2.5s and prints L1 L2 R1 R2 each read.
# Car is centered on the tape when this reads:  1 0 0 1   (L2 + R1 on black).
import RPi.GPIO as GPIO
import time

TrackSensorLeftPin1  = 3   # L1
TrackSensorLeftPin2  = 5   # L2
TrackSensorRightPin1 = 4   # R1
TrackSensorRightPin2 = 18  # R2

GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)
for p in (TrackSensorLeftPin1, TrackSensorLeftPin2,
          TrackSensorRightPin1, TrackSensorRightPin2):
    GPIO.setup(p, GPIO.IN)

print("sampling ~2.5s (no motion). centered = 1 0 0 1")
counts = {}
t0 = time.time()
while time.time() - t0 < 2.5:
    t = (GPIO.input(TrackSensorLeftPin1),
         GPIO.input(TrackSensorLeftPin2),
         GPIO.input(TrackSensorRightPin1),
         GPIO.input(TrackSensorRightPin2))
    print("L1=%d L2=%d R1=%d R2=%d" % t)
    counts[t] = counts.get(t, 0) + 1
    time.sleep(0.1)

best = max(counts, key=counts.get)
print("---")
print("most common: %d %d %d %d" % best)
if best == (1, 0, 0, 1):
    print("CENTERED (1 0 0 1) -> good to run")
else:
    print("NOT centered -> nudge the car until it reads 1 0 0 1")
GPIO.cleanup()
