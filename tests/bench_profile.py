# -*- coding: utf-8 -*-
"""On-device profile baseline. No motion: constructs one stepper and times rebuilds.

Prints two JSON lines:
  BENCH {...}
  GOLDEN {...}
"""

import json
import time

from smartstepper import smartStepper

STEP_PIN = 13
DIR_PIN = 14


def _freeze(points):
    return [[freq, pulses] for freq, pulses in points]


def main():
    s = smartStepper.SmartStepper(STEP_PIN, DIR_PIN)
    s.stepsPerUnit = 96
    s.minSpeed = 5
    s.maxSpeed = 50
    s.acceleration = 300

    t0 = time.ticks_us()
    s._accelPoints(5, 50)
    accel_us = time.ticks_diff(time.ticks_us(), t0)

    t0 = time.ticks_us()
    points = s._buildProfile(5, 100)
    profile_us = time.ticks_diff(time.ticks_us(), t0)

    t0 = time.ticks_us()
    built = s._pulseGenerator._buildSequence(points)
    if not isinstance(built, tuple):
        raise RuntimeError("expected (sequence, count)")
    sequence_us = time.ticks_diff(time.ticks_us(), t0)

    t0 = time.ticks_us()
    value = None
    for _ in range(31):
        value = s._profile_time(40, forced_peak=35)
    many_us = time.ticks_diff(time.ticks_us(), t0)

    bench = {
        "accel_us": accel_us,
        "profile_us": profile_us,
        "sequence_us": sequence_us,
        "profile_time_x31_us": many_us,
        "profile_time_value": value,
    }

    cases = {
        "trapezoid": _freeze(s._buildProfile(s.minSpeed, 100)),
        "triangular": _freeze(s._buildProfile(s.minSpeed, 100, triangular=True)),
        "forced_peak": _freeze(s._buildProfile(s.minSpeed, 40, forced_peak=35)),
    }
    s.maxSpeed = 25
    cases["decel_from_above"] = _freeze(s._buildProfile(50, 80))
    s.maxSpeed = 50
    times = {
        "distance_100": s._profile_time(100),
        "distance_40_peak_35": s._profile_time(40, forced_peak=35),
        "distance_30": s._profile_time(30),
    }

    print("BENCH " + json.dumps(bench))
    print("GOLDEN " + json.dumps({"points": cases, "profile_time": times}))


main()
