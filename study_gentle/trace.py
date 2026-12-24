"""Where a press comes from: one scored run with a time stream beside it, and faults of the load cell planted on the way to the controller.

Entry for simq: study_gentle.trace:one, with the parameters of score.run:one and
    watch   true: keep every second tick of the phases in WATCH in runs[n]["trace"] (columns COLS)
    fault   {"kind": dead | stuck | poor | drift | late, "hand": "ab", "from_s": 0, "size": ..., "of": cell | load}: what the controller reads instead
Everything here is simulation side. The controller gets nothing of it but the readings with the fault, and the verdicts are those of score.run.
"""
from dataclasses import replace
from unittest.mock import patch

import mujoco as mj
import numpy as np

from score import run

WATCH = ("Enter", "Grip", "Lift", "Lower", "Tare", "Place", "Land", "Release", "Withdraw", "Clear")
COLS = ("t", "phase", "z", "side", "tilt", "support", "push_a", "push_b", "al", "ar", "bl", "br", "cell_a", "cell_b", "read_a", "read_b", "tcp_a", "tcp_b", "want_a", "want_b",
        "gap_a", "gap_b")


class Trace:
    def __init__(self):
        self.rows, self.n, self.phases, self.first, self.touching = [], 0, [], None, []

    def __call__(self, robot, t, phase, closed, pairs):
        if self.first is None:
            m = robot.m
            self.first = robot.task.item.xpos.copy()
            self.kind = np.zeros(m.ngeom, int)
            self.kind[list(robot.mon.robot)] = 2
            self.kind[list(robot.task.object)] = 1
            self.pad = {m.geom(k + s + p).id: 2 * i + j for i, k in enumerate("ab") for j, s in enumerate("lr") for p in ("pad", "strip", "nose") if self.there(m, k + s + p)}
            self.hand = np.array([1 if m.body(int(m.geom_bodyid[g])).name.startswith("b") and self.kind[g] == 2 else 0 for g in range(m.ngeom)])
            self.wrench = np.zeros(6)
        self.n += 1
        if self.n % 2 or not (phase in WATCH or phase[:1] == "+"):
            return
        if phase not in self.phases:
            self.phases.append(phase)
        v, support, push, pads = robot.v, 0., [0., 0.], [0.] * 4
        for j in range(v.ncon):
            a, b = map(int, v.contact.geom[j])
            if (self.kind[a] == 1) == (self.kind[b] == 1):
                continue
            mj.mj_contactForce(robot.m, v, j, self.wrench)
            other, sign = (a, 1.) if self.kind[b] == 1 else (b, -1.)
            if self.kind[other] == 2:
                push[self.hand[other]] += sign * float(self.wrench[:3] @ v.contact.frame[j].reshape(3, 3)[:, 2])
                if other in self.pad:
                    pads[self.pad[other]] += float(self.wrench[0])
            else:
                support += float(self.wrench[0])
        k, x, R = robot.task, robot.task.item.xpos, robot.task.item.xmat
        q = [v.qpos[robot.servo.q[i * 6:i * 6 + 6]] for i in (0, 1)]
        cell = [robot.kin[h].axial(robot.mon.forces[i], q[i]) for i, h in enumerate("ab")]
        read = robot.last[4] if robot.last else (0., 0.)
        want = [robot.kin[h].fk(robot.sent.q[h])[0][2] for h in "ab"]
        gap = [1e3 * float(robot.last[2][2 * i] + robot.last[2][2 * i + 1]) for i in (0, 1)] if robot.last else (0., 0.)
        self.rows.append([round(float(c), 2) for c in (t, self.phases.index(phase), 1e3 * (x[2] - self.first[2]), 1e3 * np.hypot(*(x[:2] - self.first[:2])),
                          np.degrees(np.arccos(np.clip(R[8], -1., 1.))), support, *push, *pads, *cell, *read, *(1e3 * k.tcp[i][2] for i in (0, 1)), *(1e3 * z for z in want), *gap)])
        self.rows[-1][0] = round(t, 3)
        if phase == "Grip" and self.n % 16 == 0:    # t, finger, mm from the axis of the article and above its origin, share of the normal that points up, N. Then both TCPs
            here = []
            for j in range(v.ncon):
                a, b = map(int, v.contact.geom[j])
                if (self.kind[a] == 1) != (self.kind[b] == 1) and 2 in (self.kind[a], self.kind[b]):
                    mj.mj_contactForce(robot.m, v, j, self.wrench)
                    p, sign = R.reshape(3, 3).T @ (v.contact.pos[j] - x), 1. if self.kind[a] == 1 else -1.
                    if self.wrench[0] > .3:
                        here.append([robot.m.geom(b if self.kind[b] == 2 else a).name, round(1e3 * float(np.hypot(*p[:2])), 1), round(1e3 * float(p[2]), 1), round(sign * float(v.contact.frame[j][2]), 2),
                                     round(float(self.wrench[0]), 1), robot.m.geom(a if self.kind[b] == 2 else b).name, round(1e3 * float(v.contact.dist[j]), 2),
                                     [round(1e3 * float(c), 1) for c in R.reshape(3, 3).T @ (v.geom_xpos[b if self.kind[b] == 2 else a] - x)]])
            hands = [[round(1e3 * float(c), 1) for c in (np.hypot(*(k.tcp[i] - x)[:2]), (k.tcp[i] - x)[2])] for i in (0, 1)]
            self.touching.append([round(t, 3), hands, here])

    @staticmethod
    def there(m, name):
        return mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, name) >= 0


class Cell:
    """A broken load cell: changes Reading.wrist_N, and nothing in the world. With ``of="load"`` the motor loads instead: dead, stuck, poor or nan."""

    def __init__(self, robot, kind, hand="ab", from_s=0., size=None, of="cell"):
        self.of = of
        self.robot, self.kind, self.hand, self.since, self.size = robot, kind, hand, from_s, size
        self.read, self.held, self.rng, self.late = robot._read, None, np.random.default_rng(20261224), []
        robot._read = self

    def __call__(self):
        r = self.read()
        if self.of == "load":
            if r.t < self.since:
                return r
            load = {k: np.array(v, dtype=float) for k, v in r.load.items()}
            self.held = self.held or load
            for k in self.hand:
                load[k] = {"dead": lambda: 0. * load[k], "stuck": lambda: self.held[k], "nan": lambda: load[k] * np.nan,
                           "poor": lambda: load[k] + (self.size or .1) * self.rng.normal(size=len(load[k]))}[self.kind]()
            return replace(r, load=load)
        x, z = dict(r.wrist_N), self.size
        self.late = [*self.late[-400:], dict(x)]
        if r.t >= self.since:
            self.held = self.held or dict(x)
            for k in self.hand:
                noise = float(self.rng.normal())
                x[k] = {"dead": lambda: 0., "stuck": lambda: self.held[k], "poor": lambda: x[k] + (z or 2.) * noise, "gone": lambda: None, "nan": lambda: float("nan"),
                        "weak": lambda: x[k] * (z or .1), "drift": lambda: x[k] + (z or 2.) * (r.t - self.since),
                        "late": lambda: self.late[max(0, len(self.late) - 1 - round((z or .3) / .005))][k]}[self.kind]()
        return replace(r, wrist_N=x)


def one(p):
    p, traces, build = dict(p), [], run.build
    watch, fault = p.pop("watch", False), p.pop("fault", None)

    def built(prog, c, options, **kw):
        if watch:
            traces.append(Trace())
            kw["observers"] = (*kw.get("observers", ()), traces[-1])
        robot = build(prog, c, options, **kw)
        if fault:
            Cell(robot, **fault)
        return robot
    with patch.object(run, "build", built):
        out = run.one(p)
    done = [x for x in traces if x.first is not None]
    for r in out["runs"]:
        if watch and r["executed"]:
            x = done[r["metrics"]["order"]]
            r["trace"] = dict(cols=COLS, phases=x.phases, rows=x.rows, grip=x.touching)
        if fault:
            r["fault"] = fault
    return out
