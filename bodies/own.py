"""A body with the control numbers of its makers in the place of the common ones: a switch, to see what the common ones flatter.

Every body is simulated with goals that arrive at 200 Hz and with a damping that suits its joints. AhaRobot's firmware
recomputes its joints every 15 ms (66 Hz in the paper) and has no damping term, only the back-EMF of four servos.

aharobot_66hz   lift, shoulder and elbow get a new goal at every third step of 5 ms and hold it between
aharobot_own    the same, and the damping of their firmware (own_kd in data/bodies.json)

What stays common, because the shared robot model has no switch for it: the three wrist joints, whose bus schedule belongs to
the common wrist, a torque recomputed at every physics step from the held goal, a gain that in truth falls to a third
beyond 3 mrad, and the timing of the planner, which knows nothing of their 2.45 rad/s2.
"""
import contextlib

import numpy as np

from rig import g7 as sim

from . import model

TICKS = dict(aharobot_66hz=3, aharobot_own=3)
TAKE = dict(aharobot_own={"loop_kd": "own_kd"})             # field of the descriptor -> the field that replaces it


def slower(stepper, ticks):
    """The same stepper on a robot whose own loop runs at every ``ticks``-th control step."""
    class Slower(stepper):
        taken = None

        def block(self, i, n):
            r = self.r
            if i % r.count == 0:                        # right after the servo wrote its goals, before any physics
                ids = r.servo.ids[np.arange(12) % 6 < 3]
                if self.taken is None or i // r.count % ticks == 0:
                    self.taken = r.v.ctrl[ids].copy()
                r.v.ctrl[ids] = self.taken
            super().block(i, n)
    return Slower


@contextlib.contextmanager
def installed(variant, body):
    keep = dict(sim.STEPPERS)
    try:
        sim.STEPPERS.update({k: slower(s, TICKS[variant]) for k, s in keep.items()})
        with model.changed(body, {k: model.number(body, own) for k, own in TAKE.get(variant, {}).items()}):
            yield
    finally:
        sim.STEPPERS.update(keep)
