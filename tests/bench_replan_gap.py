# -*- coding: utf-8 -*-
"""Time one mid-cruise maxSpeed change. On the old stop/rebuild path this is the pulse gap."""

import time

from smartstepper import smartStepper

s = smartStepper.SmartStepper(13, 14, 15)
s.stepsPerUnit = 96
s.minSpeed = 5
s.maxSpeed = 50
s.acceleration = 300

commits = []
pg = s._pulseGenerator
_commit = pg._commitSequence


def _timed_commit(sequence, count, before_trigger=None, adjust=None):
    t0 = time.ticks_us()
    _commit(sequence, count, before_trigger, adjust)
    commits.append(time.ticks_diff(time.ticks_us(), t0))


pg._commitSequence = _timed_commit

s.moveTo(100)
time.sleep_ms(400)
t0 = time.ticks_us()
s.maxSpeed = 25
replan_us = time.ticks_diff(time.ticks_us(), t0)
s.waitEndOfMove()
commit_us = commits[0] if commits else -1
print(
    f"replan_us={replan_us} commit_us={commit_us} steps={s._pulseCounter.value} dir={s._direction}"
)
