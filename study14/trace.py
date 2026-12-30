"""One scored run with every contact between the article and its supports looked at, at every step of .25 ms: contacts whose normal is turned round, what they do to the motion, and several ways to
add the forces up. Simulated. World side: the controller gets nothing of it, and the verdicts are those of score.run.

    python -m simq smoke --entry study14.trace:one --params '{... of score.run:one}'            also "old": true, the collision detector of before MuJoCo 3.3 (libccd) in the whole run

TURNED. Two convex shapes that touch can be parted by a plane, and the normal, from the support to the article, points from the middle of the one to the middle of the other: n . (c_article - c_support) > 0
as long as the overlap is smaller than the two shapes are thick. Every shape here is convex (box, cylinder, capsule, ellipsoid). Where the product is negative the normal is turned round, whatever way the
support faces, and the solver then pulls the article into the support.
WHAT IT DOES. A step with a turned normal is made once more from the state before it, with libccd in place of the native detector (nativeccd), and the speeds of the article afterwards are compared. First the
same step is made once more unchanged: only if that gives the very bits of the run is the comparison counted (``again``).
FORCES of a step, in N, beyond the weight that the supports carry, while a hand is on the article (as in score/press.py):
    sum     the lengths of all normal forces added up: the press of score/press.py
    piece   the normal forces of one support piece added as vectors, then the lengths of the pieces added up
    net     only what goes up: a load cell under all supports together
    point   the largest force at one contact point, nothing taken off
each as the highest value at one step and as the highest mean over 1, 5 and 10 ms.
"""
from collections import Counter, deque
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import patch

import mujoco as mj
import numpy as np

from rig import record
from score import press, run, verdict

WAYS = "sum", "piece", "net", "point"
SPANS = 1, 4, 20, 40            # steps
BEFORE, USER = mj.mjtState.mjSTATE_FULLPHYSICS | mj.mjtState.mjSTATE_WARMSTART, mj.mjtState.mjSTATE_USER
LIBCCD = int(mj.mjtDisableBit.mjDSBL_NATIVECCD)
KIND = {int(getattr(mj.mjtGeom, k)): k[7:].lower() for k in dir(mj.mjtGeom) if k.startswith("mjGEOM_")}
SHOWN, REDONE = 4, 400          # turned contacts written out, and steps made once more, at most, per run


class Look:
    def __init__(self, old=False):
        self.m, self.old = None, old

    def start(self, robot):
        self.m, self.v, self.task = m, v, task = robot.m, robot.v, robot.task
        self.kind = np.zeros(m.ngeom, int)
        self.kind[list(robot.mon.robot)] = 2
        self.kind[list(task.object)] = 1
        self.name = [m.geom(g).name for g in range(m.ngeom)]
        self.what = [KIND[int(t)] for t in m.geom_type]
        self.item, self.dof = task.item.id, int(m.body_dofadr[task.item.id])
        self.weight = -m.opt.gravity[2] * m.body_subtreemass[self.item]
        self.w, self.spare, self.dt = np.zeros(6), mj.MjData(m), m.opt.timestep
        self.state, self.now = np.zeros(mj.mj_stateSize(m, BEFORE)), np.zeros(mj.mj_stateSize(m, USER))
        self.ready, self.sunk, self.phase, self.idle = False, False, "", 0
        self.ring = {k: deque([0.] * max(SPANS), maxlen=max(SPANS)) for k in WAYS}
        self.most, self.above, self.pairs, self.runs, self.long = {}, Counter(), {}, Counter(), 0
        self.steps, self.shown, self.moved, self.again, self.redone = Counter(), [], [], 0, 0

    def __call__(self, robot, t, phase, closed, pairs):
        if self.m is None:
            self.start(robot)
        self.phase = f"{press.Press.part(SimpleNamespace(robot=robot, phase=phase))} {phase}"
        self.look(robot.i)

    def near(self, robot):
        return True

    def between(self, robot, t):
        self.look(round(t / self.dt))

    def look(self, step):
        m, v, kind = self.m, self.v, self.kind
        g = v.contact.geom
        k = kind[g] if len(g) else np.zeros((0, 2), int)
        mine = np.flatnonzero((k[:, 0] == 1) != (k[:, 1] == 1))
        rest = [int(j) for j in mine if k[j].sum() != 3]
        f = dict.fromkeys(WAYS, 0.)
        if rest:
            f = self.forces(step, g, k, [int(j) for j in mine], rest)
        elif self.long:
            self.runs[self.long] += 1
            self.long = 0
        if not rest:
            self.sunk = False
        if f is not None:                       # else a step that score/press.py leaves out
            z = self.most.setdefault(self.phase, {x: [0.] * len(SPANS) for x in WAYS})
            self.idle = 0 if f["point"] > 0. else self.idle + 1
            if self.idle <= max(SPANS):         # else all of the last 10 ms is zero
                for x in WAYS:
                    r = self.ring[x]
                    r.append(f[x])
                    last = list(r)
                    z[x] = [max(a, sum(last[-n:]) / n) for a, n in zip(z[x], SPANS)]
        mj.mj_getState(m, v, self.state, BEFORE)
        self.ready = True

    def forces(self, step, g, k, mine, rest):
        m, v = self.m, self.v
        was, self.sunk = self.sunk, any(v.contact.dist[j] < -1e-3 * verdict.DEEP_MM for j in rest)
        total, up, point, hand, pieces, turned, seen = 0., 0., 0., np.zeros(3), {}, [], []
        for j in mine:
            mj.mj_contactForce(m, v, j, self.w)
            n, first = float(self.w[0]), k[j, 1] == 1
            sign, normal = 1. if first else -1., v.contact.frame[j][:3]
            if k[j].sum() == 3:
                if n > 0.:
                    hand += sign * (v.contact.frame[j].reshape(3, 3).T @ self.w[:3])
                continue
            other, own = (int(g[j, 0]), int(g[j, 1])) if first else (int(g[j, 1]), int(g[j, 0]))
            wrong = sign * float(normal @ (v.geom_xpos[own] - v.geom_xpos[other])) < 0.
            depth, name = -1e3 * float(v.contact.dist[j]), (self.what[other], self.name[other].rstrip("-0123456789_"), self.what[own], self.name[own].rstrip("-0123456789_"))
            z = self.pairs.setdefault(name, dict(contacts=0, turned=0, steps=0, turned_steps=0, last=-1, last_turned=-1, depth=[], usual=[], N=[]))
            z["contacts"] += 1
            z["steps"] += z["last"] != step
            z["last"] = step
            if wrong:
                z["turned"] += 1
                z["turned_steps"] += z["last_turned"] != step
                z["last_turned"] = step
                z["depth"].append(depth)
                z["N"].append(n)
                turned.append(j)
            elif z["contacts"] % 97 == 0:
                z["usual"].append(depth)
            seen.append([self.name[other], self.name[own], round(n, 2), round(sign * float(normal[2]), 3), round(depth, 4), [round(1e3 * float(x), 1) for x in v.contact.pos[j] - v.xpos[self.item]]])
            if n > 0.:
                total, up, point = total + n, up + sign * float(normal[2]) * n, max(point, n)
                pieces[other] = pieces.get(other, 0.) + sign * n * normal
        held = float(np.linalg.norm(hand)) > 0.
        self.steps.update(touching=1, held=held, turned=bool(turned), turned_held=bool(turned) and held, turned_alone=len(turned) == len(rest))
        borne = min(max(up, 0.), self.weight)
        f = dict(sum=total - borne, piece=sum(float(np.linalg.norm(x)) for x in pieces.values()) - borne, net=max(0., up - self.weight), point=point) if held and total > 0. else dict.fromkeys(WAYS, 0.)
        for x in WAYS[:3]:
            self.above[x] += f[x] > verdict.PRESS_N
        self.above["sum, a normal turned"] += f["sum"] > verdict.PRESS_N and bool(turned)
        if turned:
            self.long += 1
            if len(self.shown) < SHOWN and (f["sum"] > verdict.PRESS_N or not self.shown):
                self.shown.append(dict(step=step, phase=self.phase, forces={a: round(b, 2) for a, b in f.items()}, contacts=seen))
            if self.ready and self.redone < REDONE:
                self.redo(step, held)
        elif self.long:
            self.runs[self.long] += 1
            self.long = 0
        return None if self.sunk and not was else f

    def redo(self, step, held):
        """The same step from the state before it: as it was, and with libccd."""
        m, v, x = self.m, self.v, self.spare
        self.redone += 1
        mj.mj_getState(m, v, self.now, USER)
        flags, out = m.opt.disableflags, []
        for bits in (flags, flags ^ LIBCCD):
            mj.mj_resetData(m, x)
            mj.mj_setState(m, x, self.state, BEFORE)
            mj.mj_setState(m, x, self.now, USER)
            m.opt.disableflags = bits
            mj.mj_step(m, x)
            m.opt.disableflags = flags
            out.append(x.qvel.copy())
        if np.array_equal(out[0], v.qvel):
            self.again += 1
            d = self.dof
            change, old = out[0][d:d + 6] - out[1][d:d + 6], self.state[1 + m.nq:1 + m.nq + m.nv][d:d + 6]
            self.moved.append([*(1e3 * change[:3]), *np.degrees(change[3:]), *(1e3 * (out[0][d:d + 3] - old[:3])), float(held)])

    def report(self):
        few = lambda x: [round(float(q), 4) for q in np.quantile(x, (0., .25, .5, .75, 1.))] if len(x) else []
        z = np.array(self.moved).reshape(-1, 10)
        return dict(most={k: {a: [round(x, 3) for x in b] for a, b in y.items()} for k, y in self.most.items() if any(b[0] for b in y.values())},
                    steps=dict(self.steps), above=dict(self.above), streaks={str(k): n for k, n in sorted(self.runs.items())},
                    pairs=[dict(pair=list(k), **{a: y[a] for a in ("contacts", "turned", "steps", "turned_steps")}, depth_mm=few(y["depth"]), usual_mm=few(y["usual"]), N=few(y["N"])) for k, y in self.pairs.items()],
                    motion=dict(redone=self.redone, again=self.again, speed_mm_s=few(np.linalg.norm(z[:, :3], axis=1)), spin_deg_s=few(np.linalg.norm(z[:, 3:6], axis=1)), all_mm_s=[round(float(x), 3) for x in z[:, :3].sum(0)],
                                all_deg_s=[round(float(x), 3) for x in z[:, 3:6].sum(0)], step_mm_s=few(np.linalg.norm(z[:, 6:9], axis=1))), shown=self.shown)


def one(p):
    p, looks, build = dict(p), [], run.build
    old = p.pop("old", False)
    if old and not p.get("study"):
        raise ValueError("Another collision detector is a study and no score: the job has to say \"study\": true")

    def built(prog, c, options, **kw):
        looks.append(Look(old))
        kw["observers"] = (*kw.get("observers", ()), looks[-1])
        bot = build(prog, c, options, **kw)
        if old:
            bot.m.opt.disableflags |= LIBCCD
        return bot
    with patch.object(run, "build", built):
        out = run.one(p)
    done = [x for x in looks if x.m is not None]
    for r in out["runs"]:
        n = r["metrics"].get("order")
        if r["executed"] and n is not None and n < len(done):
            r["look"] = record.clean(dict(done[n].report(), old=old))
    return out
