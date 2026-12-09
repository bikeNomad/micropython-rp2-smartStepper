# -*- coding: utf-8 -*-
"""Mid-cruise replan whose target is already behind the axis."""

import time

from smartstepper import smartStepper

s = smartStepper.SmartStepper(13, 14, 15)
s.stepsPerUnit = 96
s.minSpeed = 5
s.maxSpeed = 50
s.acceleration = 300

s.moveTo(100)
time.sleep_ms(400)
s._target = s.position - 5
s.maxSpeed = 40
s.waitEndOfMove()
target_steps = round(s._target * s.stepsPerUnit)
print(f"steps={s._pulseCounter.value} target_steps={target_steps} dir={s._direction}")
