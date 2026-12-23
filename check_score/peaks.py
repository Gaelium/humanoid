"""The peak of a fingertip touch at every physics step against the 5 ms sampling of score/observe.py.

    python -m simq submit ... --entry check_score.peaks:one     parameters of score.run:one, one condition

The run itself is the committed one on the Python stepper; this only looks at the contacts after every step.
"""
import mujoco as mj
import numpy as np


def one(p):
    from rig import g7
    from score import observe, run
    from . import tricks
    kept = []

    class Each(g7.PythonStepper):
        name = "python, contacts read at every step"

        def __init__(self, robot):
            super().__init__(robot)
            m = robot.m
            names = [m.geom(i).name for i in range(m.ngeom)]
            self.tip = {i: n[0] for i, n in enumerate(names) if n[:2] in ("al", "ar", "bl", "br") and n[2:] in observe.TIP}
            self.all = [n for n in names if n[:2] in ("al", "ar", "bl", "br")]
            self.support = robot.task.support
            self.supports = [names[i] for i in self.support]
            self.steps = []                     # (step, force of hand a, force of hand b) while touching
            self.wrench = np.zeros(6)
            kept.append(self)

        def block(self, i, n):
            for j in range(i, i + n):
                super().block(j, 1)
                f = dict(a=0., b=0.)
                hit = False
                for k, (x, y) in enumerate(self.r.v.contact.geom):
                    x, y = (int(x), int(y)) if int(x) in self.tip else (int(y), int(x))
                    if x in self.tip and y in self.support:
                        mj.mj_contactForce(self.r.m, self.r.v, k, self.wrench)
                        f[self.tip[x]] += max(0., self.wrench[0])
                        hit = True
                if hit:
                    self.steps.append((j, f["a"], f["b"]))
    g7.STEPPERS["each"] = Each
    try:
        r = (tricks if p.get("options") else run).one(dict(p, stepper="each"))["runs"][0]
    finally:
        del g7.STEPPERS["each"]
    s, = kept
    dt, count = s.r.dt, s.r.count
    out = []
    for z in r["metrics"]["observed"]["touches"]:
        side = 1 + "ab".index(z["hand"])
        a, b = round(z["start"] / dt), round(z["end"] / dt) + count
        inside = [x[side] for x in s.steps if a - count < x[0] < b]
        ticks = [x[side] for x in s.steps if a <= x[0] < b and x[0] % count == 0]
        out.append(dict(hand=z["hand"], phase=z["phase"], start=z["start"], end=z["end"], recorded_N=z["peak_N"],
                        sampled_N=max(ticks, default=0.), every_step_N=max(inside, default=0.)))
    # Contacts that never fell on a tick are in no record at all.
    seen = [(round(z["start"] / dt) - count, round(z["end"] / dt) + count, z["hand"]) for z in r["metrics"]["observed"]["touches"]]
    missed = [x for x in s.steps for k in (1, 2) if x[k] > 0. and not any(a < x[0] < b and h == "ab"[k - 1] for a, b, h in seen)]
    return dict(index=p["index"], task=r["request"]["task"], condition=p["conditions"], options=p.get("options"), dt=dt, count=count, final=r["hashes"]["final"], events=r["events"],
                finger_geoms=s.all, supports=s.supports, touches=out, missed_steps=len(missed), missed_peak_N=max((max(x[1:]) for x in missed), default=0.),
                verdict=[r[k] for k in ("delivered_with_touch", "delivered", "strict", "cause")])
