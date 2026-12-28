"""One scored run with a time stream beside it: what presses the article on its support, when, and what the readings say then.

    python -m simq smoke --entry study12.trace:one --params '{... of score.run:one, "watch": [phases]}'

Every second tick of 5 ms (columns COLS), and around every peak of the press above PEAK newtons all steps of .25 ms (columns FINE) with the contacts of the highest one. The press is that of score/press.py.
After study_gentle/trace.py on int-check2 (1e7522b). World side: the controller gets nothing of it, and the verdicts are those of score.run.
"""
from collections import deque
from unittest.mock import patch

import mujoco as mj
import numpy as np

from score import run

WATCH = ("Enter", "Grip", "Lift", "Lower", "Tare", "Place", "Land", "Release", "Clear", "Withdraw")
COLS = ("t", "phase", "z", "side", "tilt", "press", "up_a", "up_b", "al", "ar", "bl", "br", "read_a", "read_b", "tcp_a", "tcp_b", "want_a", "want_b", "gap_a", "gap_b", "force_a", "force_b")
FINE = ("t", "press", "up_a", "up_b", "z", "vz", "net")
# net: the vertical force of the support on the article beyond its weight, N. The press adds up the normal forces instead, and where the foot of a dish rubs over an edge the contact of one step can have
# its normal turned round: 5 N down and 5 N up are then a press of 10 N, and nothing presses
PEAK, ROUND = 8., 40        # N; steps kept before and after


class Trace:
    def __init__(self, watch):
        self.watch, self.rows, self.phases, self.n, self.kind = watch, [], [], 0, None
        self.ring, self.peaks, self.after, self.top, self.most = deque(maxlen=ROUND), [], 0, 0., {}       # most: by phase, highest press, highest net force and ms of that above 10 N

    def start(self, robot):
        m, task = robot.m, robot.task
        self.kind = np.zeros(m.ngeom, int)
        self.kind[list(robot.mon.robot)] = 2
        self.kind[list(task.object)] = 1
        self.names = [m.geom(g).name for g in range(m.ngeom)]
        self.hand = np.array([1 if m.body(int(m.geom_bodyid[g])).name.startswith("b") else 0 for g in range(m.ngeom)])
        self.first, self.w = task.item.xpos.copy(), np.zeros(6)
        self.weight = -m.opt.gravity[2] * m.body_subtreemass[task.item.id]

    def look(self, robot, names=False):
        """-> press, upward force of each hand on the article, normal force of each finger, contacts"""
        v, total, up, push, pads, seen = robot.v, 0., 0., [0., 0.], [0.] * 4, []
        for j in range(v.ncon):
            a, b = map(int, v.contact.geom[j])
            if (self.kind[a] == 1) == (self.kind[b] == 1):
                continue
            mj.mj_contactForce(robot.m, v, j, self.w)
            if not self.w[0] > 0.:
                continue
            other, sign = (a, 1.) if self.kind[b] == 1 else (b, -1.)
            rise = sign * float(self.w[:3] @ v.contact.frame[j].reshape(3, 3)[:, 2])
            if self.kind[other] == 2:
                push[self.hand[other]] += rise
                if self.names[other][1:2] in "lr":
                    pads[2 * self.hand[other] + (self.names[other][1] == "r")] += float(self.w[0])
            else:
                total, up = total + float(self.w[0]), up + sign * float(v.contact.frame[j][2] * self.w[0])
            if names and self.w[0] > .5:
                seen.append([self.names[other], self.names[b if other == a else a], round(float(self.w[0]), 1), round(rise, 1), [round(1e3 * float(x), 1) for x in v.contact.pos[j] - robot.task.item.xpos]])
        held = any(pads) or any(push)
        self.net = max(0., up - self.weight) if held else 0.
        return (total - min(max(up, 0.), self.weight) if held else 0.), push, pads, seen

    def __call__(self, robot, t, phase, closed, pairs):
        if self.kind is None:
            self.start(robot)
        self.on, self.phase = phase in self.watch or phase[:1] == "+" and "+" in self.watch, phase
        self.n += 1
        if self.on:
            self.between(robot, t)
        if self.n % 2 or not self.on:
            return
        if phase not in self.phases:
            self.phases.append(phase)
        k, x, R = robot.task, robot.task.item.xpos, robot.task.item.xmat
        press, push, pads, _ = self.look(robot)
        read = robot.last[4] if robot.last else (0., 0.)
        want = [robot.kin[h].fk(robot.sent.q[h])[0][2] for h in "ab"]
        gap = [1e3 * float(robot.last[2][2 * i] + robot.last[2][2 * i + 1]) for i in (0, 1)] if robot.last else (0., 0.)
        force = [robot.sent.jaw[h].force_N or 0. for h in "ab"]
        self.rows.append([round(t, 3), self.phases.index(phase), *(round(float(c), 2) for c in (
            1e3 * (x[2] - self.first[2]), 1e3 * np.hypot(*(x[:2] - self.first[:2])), np.degrees(np.arccos(np.clip(R[8], -1., 1.))), press, *push, *pads, *read, *(1e3 * k.tcp[i][2] for i in (0, 1)),
            *(1e3 * z for z in want), *gap, *force))])

    def near(self, robot):
        return self.on

    def between(self, robot, t):
        press, push, _, _ = self.look(robot)
        v, item = robot.v, robot.task.item.id
        row = [round(t, 5), *(round(float(c), 3) for c in (press, *push, 1e3 * (v.xpos[item][2] - self.first[2]), 1e3 * v.qvel[robot.m.body_dofadr[item] + 2], self.net))]
        most = self.most.setdefault(self.phase, [0., 0., 0.])
        for i, x in enumerate((press, self.net)):
            most[i] = max(most[i], round(x, 2))
        most[2] += .25 * (self.net > 10.)
        self.ring.append(row)
        if self.after:
            self.after -= 1
            self.peaks[-1]["steps"].append(row)
            if press > self.top:
                self.top, self.peaks[-1]["contacts"], self.peaks[-1]["at"], self.peaks[-1]["peak"] = press, self.look(robot, True)[3], row[0], round(press, 2)
                self.after = min(ROUND, self.after + 1)
        elif press > PEAK and len(self.peaks) < 60:
            self.top, self.after = press, ROUND
            self.peaks.append(dict(phase=self.phase, at=row[0], peak=round(press, 2), steps=[list(x) for x in self.ring], contacts=self.look(robot, True)[3]))


def one(p):
    p, traces, build = dict(p), [], run.build
    watch, short = tuple(p.pop("watch", WATCH)), p.pop("short", False)          # short: only the highest values

    def built(prog, c, options, **kw):
        traces.append(Trace(watch))
        kw["observers"] = (*kw.get("observers", ()), traces[-1])
        return build(prog, c, options, **kw)
    with patch.object(run, "build", built):
        out = run.one(p)
    done = [x for x in traces if x.kind is not None]
    for r in out["runs"]:
        n = r["metrics"].get("order")
        if r["executed"] and n is not None and n < len(done):              # a controller that breaks while it is made has no stream
            x = done[n]
            r["trace"] = dict(most=x.most) if short else dict(cols=COLS, fine=FINE, phases=x.phases, rows=x.rows, peaks=x.peaks, most=x.most)
    return out
