"""A body with numbers of its makers in the place of the common ones: a switch, to see what the common ones flatter or cost.

Every body is simulated with goals that arrive at 200 Hz and with a damping that suits its joints. AhaRobot's firmware
recomputes its joints every 15 ms (66 Hz in the paper) and has no damping term, only the back-EMF of four servos. The program
that XLeRobot's makers run on the robot sends its goals at most 30 times a second (max_loop_freq_hz, data/bodies.json).

aharobot_66hz   lift, shoulder and elbow get a new goal at every third step of 5 ms and hold it between
aharobot_own    the same, and the damping of their firmware (own_kd in data/bodies.json)
xlerobot_30hz   all five moving joints of each arm and both wheels get a new goal 30 times a second (after 7, 7 and 6 steps of
                5 ms in turn) and hold it between; the position loops inside the servos go on as before
xlerobot_light  as light as its makers built it: the common hand with the weight of their jaw, 113 g and not 479, and no arm brakes. The
                shape stays that of the common hand, so this is the best case for the body and no machine that exists

What stays common, because the shared robot model has no switch for it. AhaRobot: the three wrist joints, whose bus schedule
belongs to the common wrist, a torque recomputed at every physics step from the held goal, a gain that in truth falls to a third
beyond 3 mrad, and the timing of the planner, which knows nothing of their 2.45 rad/s2. XLeRobot: the jaws, which are the common ones.
"""
import contextlib

import numpy as np

from rig import g7 as sim

from . import model

PERIOD = dict(aharobot_66hz=.015, aharobot_own=.015, xlerobot_30hz=1. / 30.)       # s between two goals
WHOLE = ("xlerobot_30hz",)                                 # every joint and the wheels, not only the first three joints of each arm
TAKE = dict(aharobot_own={"loop_kd": "own_kd"},             # field of the descriptor -> the field that replaces it, or a number
            xlerobot_light={"hand_kg": "stock_hand_kg", "arm_brake_kg": 0.})


def slower(stepper, period, whole=False):
    """The same stepper on a robot that gets new goals only once per ``period``, at the first control step after it is over."""
    class Slower(stepper):
        beat, kept = -1, None

        def block(self, i, n):
            r = self.r
            if i % r.count == 0:                        # right after the servo wrote its goals, before any physics
                s = r.servo
                ids = np.r_[s.ids[np.arange(12) % 6 < 3], s.wheel] if whole else s.ids[np.arange(12) % 6 < 3]
                beat = int(i * r.dt / period + 1e-6)
                if beat != self.beat:
                    self.beat, self.kept = beat, (r.v.ctrl[ids].copy(), s.wrist_target.copy())
                r.v.ctrl[ids] = self.kept[0]
                if whole:                               # the last three joints take their goal from here, robot/bus_time.py
                    s.wrist_target[:] = self.kept[1]
            super().block(i, n)
    return Slower


@contextlib.contextmanager
def installed(variant, body):
    keep = dict(sim.STEPPERS)
    try:
        if variant in PERIOD:
            sim.STEPPERS.update({k: slower(s, PERIOD[variant], variant in WHOLE) for k, s in keep.items()})
        with model.changed(body, {k: model.number(body, own) if isinstance(own, str) else own for k, own in TAKE.get(variant, {}).items()}):
            yield
    finally:
        sim.STEPPERS.update(keep)
