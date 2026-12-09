"""HIL script: replan toward a target already behind the axis.

Starts moveTo(100), then during cruise sets the target 5 units behind the
current position and changes maxSpeed so _replan() runs. The direction pin
must flip and the move must finish on that target.
"""

import time

from smartstepper import smartStepper
from test_config import STEP_PIN, DIR_PIN, ENABLE_PIN

s = smartStepper.SmartStepper(STEP_PIN, DIR_PIN, ENABLE_PIN)
s.stepsPerUnit = 96
s.minSpeed = 5
s.maxSpeed = 50
s.acceleration = 300

s.moveTo(100)
time.sleep_ms(500)
s._target = s.position - 5
s.maxSpeed = 40
s.waitEndOfMove()
print(f"done steps={s._pulseCounter.value}")
print(f"done target_steps={round(s._target * s.stepsPerUnit)}")
print(f"done dir={s._direction}")
