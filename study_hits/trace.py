"""What really happens in a scored run: score.run:one with one more read-only observer beside the scorer's.

    python -m simq submit --batch NAME --track pkg3 --entry study_hits.trace:one --jobs jobs.jsonl --priority 27

Copied from study7/trace.py (int-study7, fc24750), unchanged but for this name. A job has the parameters of score.run:one. runs[n]["trace"] holds, every EVERY ticks, the true and the sent joint values, the place of the base, the pose of the article, the jaw openings and the
forces of the pads (columns COLS, scaled by SCALE, int32, zlib, base64), and in "bad" the full state at the first tick of every forbidden contact. Everything here is simulation side: the
controller gets nothing of it, and the verdicts are those of score.run. The idea is that of study_side/trace.py (int-check5, f586d1e); the state is kept, so that distances can be worked out later.
"""
import base64
from unittest.mock import patch
import zlib

import mujoco as mj
import numpy as np

EVERY = 10          # ticks of 5 ms
MOST = 24           # states kept at forbidden contacts
JOINTS = [f"{k}{t}{n}" for k in ("true_", "sent_") for t in "ab" for n in range(6)]
COLS = ("t", "program", "phase", *JOINTS, "sent_x", "base_x", "base_y", "base_yaw", "x", "y", "z", "qw", "qx", "qy", "qz", "gap_a", "gap_b", "al", "ar", "bl", "br", "cell_a", "cell_b", "tcp_ax", "tcp_ay", "tcp_az",
        "tcp_bx", "tcp_by", "tcp_bz")
SCALE = 1e5


def packed(rows):
    a = np.rint(np.asarray(rows, dtype=float) * SCALE).astype("<i4")
    return dict(shape=list(a.shape), data=base64.b64encode(zlib.compress(a.T.tobytes(), 9)).decode())


def unpacked(z):
    a = np.frombuffer(zlib.decompress(base64.b64decode(z["data"])), dtype="<i4").reshape(z["shape"][::-1])
    return a.T / SCALE


class Trace:
    def __init__(self):
        self.robot, self.rows, self.phases, self.bad, self.n, self.k = None, [], [], [], 0, 0

    def start(self, robot):
        self.robot, m = robot, robot.m
        self.name = [m.geom(i).name for i in range(m.ngeom)]
        self.pads = [m.geom(t + s + "pad").id for t in "ab" for s in "lr"]
        self.mine, self.seen, self.wrench = set(robot.task.object), set(), np.zeros(6)
        self.root = m.body_rootid[m.site(m.site("atcp").id).bodyid[0]]

    def __call__(self, robot, t, phase, closed, pairs):
        if self.robot is None:
            self.start(robot)
        m, v, k, mon = robot.m, robot.v, robot.task, robot.mon
        if phase not in self.phases:
            self.phases.append(phase)
        waits = phase[:1] == "+"
        for j, (a, b) in enumerate(pairs):
            if a not in mon.robot or a in mon.ground and b == mon.floor or (a, b) in k.allowed or (b, a) in k.allowed:
                continue
            key = self.name[a], self.name[b]
            if key not in self.seen and len(self.bad) < MOST:
                self.seen.add(key)
                mj.mj_contactForce(m, v, j, self.wrench)
                self.bad.append(dict(t=round(t, 4), program=round(self.k * .005, 4), phase=phase, pair=key, N=round(float(self.wrench[0]), 1), qpos=[round(float(x), 6) for x in v.qpos],
                                     sent=[[round(float(x), 6) for x in robot.sent.q[h]] for h in "ab"], base=float(robot.sent.base[0])))
        if self.n % EVERY == 0:
            force = [0.] * 4
            for j in range(v.ncon):
                a, b = map(int, v.contact.geom[j])
                for i, g in enumerate(self.pads):
                    if (a == g and b in self.mine) or (b == g and a in self.mine):
                        mj.mj_contactForce(m, v, j, self.wrench)
                        force[i] += float(self.wrench[0])
            q = v.qpos[robot.servo.q]
            R = v.xmat[self.root].reshape(3, 3)
            read = robot.last[4] if robot.last else (0., 0.)
            gap = robot.servo.gap().reshape(2, 2).sum(axis=1)
            self.rows.append([t, self.k * .005, self.phases.index(phase), *q[:12], *robot.sent.q["a"], *robot.sent.q["b"], robot.sent.base[0], *v.xpos[self.root][:2], np.arctan2(R[1, 0], R[0, 0]),
                              *k.item.xpos, *k.item.xquat, *gap, *force, *read, *v.site("atcp").xpos, *v.site("btcp").xpos])
        self.n += 1
        self.k += not waits

    def report(self):
        return None if self.robot is None else dict(cols=COLS, phases=self.phases, rows=packed(self.rows), bad=self.bad)


def one(p):
    from score import run
    made, build = [], run.build

    def built(prog, c, options, **kw):
        made.append(Trace())
        return build(prog, c, options, **dict(kw, observers=(*kw.get("observers", ()), made[-1])))
    with patch.object(run, "build", built):
        out = run.one(p)
    done = [x for x in made if x.robot is not None]         # the decoy of the leak check is built and never steps
    for r in out["runs"]:
        if r["executed"] and r["metrics"].get("broke") is None:
            r["trace"] = done[r["metrics"]["order"]].report()
    return out
