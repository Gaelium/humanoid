"""What the hands and the article do in a scored run: score.run:one with one more read-only observer beside the scorer's. The idea is that of study7/trace.py (int-study9).

    python -m simq smoke --entry study10.trace:one --params '{...as for score.run:one, "watch": ["Enter", "Grip", "Lift"]}'

runs[n]["trace"] is a list of rows, one per EVERY ticks of the watched phases (all of them without "watch"): time, phase, place and tilt of the article, and per hand its true and sent TCP, the article in the axes
of the hand (along it, closing direction, along the pads), jaw opening, force of both pads and of the cell; and every contact of the robot with something that is not itself, with its peak force since the
last row. Simulation side only: the controller gets nothing of it, and the verdicts are those of score.run.
"""
from unittest.mock import patch

import mujoco as mj
import numpy as np

EVERY = 5           # ticks of 5 ms


def r1(x, n=1):
    return [round(float(y), n) for y in np.ravel(x)]


class Trace:
    def __init__(self, watch=()):
        self.robot, self.watch, self.rows, self.hits, self.n = None, watch, [], {}, 0

    def start(self, robot):
        self.robot, m = robot, robot.m
        self.name = [m.geom(i).name for i in range(m.ngeom)]
        self.wrench, self.home = np.zeros(6), robot.task.item.xpos.copy()
        self.site = {k: m.site(k + "tcp").id for k in "ab"}

    def __call__(self, robot, t, phase, closed, pairs):
        if self.robot is None:
            self.start(robot)
        self.n += 1
        if self.watch and not any(w in phase for w in self.watch):
            return
        m, v, k, mon = robot.m, robot.v, robot.task, robot.mon
        for j in range(v.ncon):
            a, b = map(int, v.contact.geom[j])
            a, b = (a, b) if a in mon.robot else (b, a)
            if a not in mon.robot and (a not in k.object or b == mon.floor) or b in mon.robot or b == mon.floor:
                continue
            mj.mj_contactForce(m, v, j, self.wrench)
            key = self.name[a] + ">" + self.name[b]
            self.hits[key] = max(self.hits.get(key, 0.), float(self.wrench[0]))
        if self.n % EVERY:
            return
        x, gap = k.item.xpos, robot.servo.gap().reshape(2, 2)
        R0 = k.item.xmat.reshape(3, 3)
        read = robot.last[4] if robot.last else (0., 0.)
        row = dict(t=round(t, 3), ph=phase, art=r1(1e3 * (x - self.home)), tilt=round(float(np.degrees(np.arccos(np.clip(R0[2, 2], -1., 1.)))), 1))
        for i, h in enumerate("ab"):
            R, p = v.site_xmat[self.site[h]].reshape(3, 3), v.site_xpos[self.site[h]]
            row[h] = dict(tcp=r1(1e3 * (p - self.home)), at=r1(1e3 * R.T @ (x - p)), gap=r1(1e3 * gap[i]), cell=round(float(read[i] or 0.), 2))
        row["on"] = {a: round(f, 1) for a, f in self.hits.items() if f > .05}
        self.hits = {}
        self.rows.append(row)


def one(p):
    from score import run
    p = dict(p)
    watch, made, build = tuple(p.pop("watch", ())), [], run.build

    def built(prog, c, options, **kw):
        made.append(Trace(watch))
        return build(prog, c, options, **dict(kw, observers=(*kw.get("observers", ()), made[-1])))
    with patch.object(run, "build", built):
        out = run.one(p)
    done = [x for x in made if x.robot is not None]         # the decoy of the leak check is built and never steps
    for r in out["runs"]:
        if r["executed"] and r["metrics"].get("broke") is None:
            r["trace"] = done[r["metrics"]["order"]].rows
    return out
