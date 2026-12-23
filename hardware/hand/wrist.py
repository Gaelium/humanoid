"""The joint between palm and wrist axle: what it carries in the scored runs, and what it can carry. Simulated loads, calculated strength.

  python -m simq submit --batch NAME --track pkg5 --entry hardware.hand.wrist:loads --jobs hardware/hand/jobs/wrist_30.jsonl
  python -m hardware.hand.wrist table NAME        the largest loads of that batch, and the stress they cause
  python -m hardware.hand.wrist                   the strength, and the rough case of a fall

A job of ``loads`` takes the parameters of bodies.trial:one and returns the same scored runs. Beside them it reads, once per control
tick of 5 ms, the force between the wrist and everything that turns with the roll joint, and moves it to the seat of the axle. A blow
shorter than a tick can be higher than what is read here.
"""
import argparse
from math import hypot, pi, sqrt

import numpy as np

from . import params as P

KEEP = ("pull", "side", "bend", "twist")


class Meter:
    """Largest load at the axle seat of either hand. pull: N along the axle, away from the wrist. side: N across it. bend and twist: N m."""

    def __init__(self, robot):
        import mujoco as mj
        self.mj, self.robot, self.bodies = mj, robot, [robot.m.body(t + "wrist").id for t in "ab"]
        self.seat = 1e-3 * np.array([P.PALM[1], 0., 0.])
        self.top = {k: 0. for k in KEEP}
        self.worst = dict(bend=0.)

    def __call__(self, phase):
        m, v = self.robot.m, self.robot.v
        self.mj.mj_rnePostConstraint(m, v)
        for tag, b in zip("ab", self.bodies):
            R = v.xmat[b].reshape(3, 3)
            force, seat = v.cfrc_int[b, 3:], v.xpos[b] + R @ self.seat
            moment = v.cfrc_int[b, :3] + np.cross(v.subtree_com[m.body_rootid[b]] - seat, force)
            f, t = -R.T @ force, R.T @ moment
            now = dict(pull=float(f[0]), side=float(hypot(f[1], f[2])), bend=float(hypot(t[1], t[2])), twist=float(abs(t[0])))
            self.top = {k: max(self.top[k], now[k]) for k in KEEP}
            if now["bend"] > self.worst["bend"]:
                self.worst = dict(now, hand=tag, t=round(float(v.time), 3), phase=phase)


def loads(p):
    """simq entry: bodies.trial:one with the load on the axle seats in every record's metrics."""
    from bodies import trial
    from rig import g7
    step, meters = g7.G7Robot.step, {}

    def tick(self, command):
        out = step(self, command)
        if self not in meters:
            meters[self] = Meter(self)
        meters[self](getattr(command, "phase", ""))
        return out

    g7.G7Robot.step = tick
    try:
        out = trial.one(p)
    finally:
        g7.G7Robot.step = step
    ran = sorted((r for r in out["runs"] if r["executed"]), key=lambda r: r["metrics"]["order"])
    if len(ran) != len(meters):
        raise ValueError(f"{len(ran)} runs moved, {len(meters)} robots were read")
    for r, meter in zip(ran, meters.values()):
        r["metrics"]["axle"] = dict({k: round(x, 3) for k, x in meter.top.items()},
                                    worst={k: round(x, 3) if isinstance(x, float) else x for k, x in meter.worst.items()})
    return out
