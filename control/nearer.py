"""One more frame of the robot's own depth camera from farther in, before planning, for a request that the first frame gives no plan for. The planner switch nearer (score/controllers.py), off by default.

The camera looks 36 degrees down from .24 m beside the middle. From the start of a run it stands .5 to .8 m in front of the counter, and two things stay out of its picture that it sees from up to .30 m farther in:
the cup on the floor of a deep sink, behind the front rim, and the space above a high counter, under a wall cabinet that hangs above the picture. There control/see.py guesses the lowest cabinet
that the frame doesn't rule out, and the guess refuses plans that the true one allows.

The robot drives in with folded arms, no nearer to the counter than KEEP, stands, takes the frame, drives back to where it began and plans again with both frames. The article stays that of the first frame where
that showed it. The way is worked out from the first frame alone. For the tops of side returns this is no help (attempts.jsonl, 28 December: 0 of 27).

ASSUMED: the drive is as free as the same drive at the beginning of every program, which goes farther in with folded arms. It is not simulated: the robot stands still for its seconds.
"""
from dataclasses import replace

import numpy as np

KEEP = .40              # m from the base to the front of the counter. Programs stop at .33 to .37
MOST, SURE = .30, .12   # m farther in at most, and where the first frame shows no counter front: no kitchen of the generator has less than .16
SPEED, PAUSE, FRAME = .15, .5, .35      # m/s, s for starting and stopping one way, s for standing still and the frame


def way(task, calibration, image):
    """m to drive in, from the first frame."""
    from robot.depth_pose import Unseen, worktop
    try:
        return round(float(np.clip(worktop(task, calibration, image).front - KEEP, 0., MOST)), 3)
    except Unseen:
        return SURE


def moved(calibration, d):
    """The nominal calibration of the same camera with the base ``d`` farther in, in the frame of the start."""
    return replace(calibration, eye=(calibration.eye[0] + d, *calibration.eye[1:]), look=(calibration.look[0] + d, *calibration.look[1:]))


def seconds(d):
    return round(2. * (d / SPEED + PAUSE) + FRAME, 2)
