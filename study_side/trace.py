"""Where the hands really are: score.run:one with a second observer beside the scorer's, and conditions that leave out one axis of the offset.

    python -m simq submit --batch NAME --track pkg3 --entry study_side.trace:one --jobs jobs.jsonl --priority 30

A job has the parameters of score.run:one. metrics.study holds the true errors of the hands. Entry study_side.trace:pair runs a job twice, as it
stands and with the parameters in "also" put over it, so that both sides of a comparison come from one job and one commit. Conditions for this study only:
NAME-nox, NAME-noy   NAME without the forward or without the sideways part of the scene's offset: what a perfect measurement of one axis could buy at most
NAME-nos             NAME without both. The arm's own errors, the height, the play and the friction stay
Everything here is simulation side; a controller gets nothing of it. ``Detail`` is copied from study_firstbuild/study.py on int-check4 (3739540).
"""
from contextlib import ExitStack
from dataclasses import replace
from unittest.mock import patch

import mujoco as mj
import numpy as np

LESS = dict(nox=(0., 1.), noy=(1., 0.), nos=(0., 0.))


def bare(name):
    """wall7 -> wall: the panels of a round article are one thing."""
    return name.rstrip("0123456789") if name.startswith("wall") else name


class Detail:
    """Read-only. Hand errors are true hand minus planned hand as seen from the scene, in mm: x forward, y left, z up in
    the room, and in the axes of the planned hand: deep (along the fingers), close (along the closing direction), wide."""

    def __init__(self):
        self.robot = None
        self.snaps, self.pairs, self.holds, self.pull = [], {}, [], []
        self.phase = self.held = None
        self.bad = self.early = None

    def start(self, robot):
        self.robot, m = robot, robot.m
        self.name = [m.geom(i).name for i in range(m.ngeom)]
        k = robot.task
        self.article = set(k.object)
        self.fingers = {t: [i for i, n in enumerate(self.name) if n[:1] == t and n[1:2] in "lr" and n[2:] in ("pad", "strip", "nose")] for t in "ab"}
        self.pads = {t: [m.geom(t + s + "pad").id for s in "lr"] for t in "ab"}
        self.top = max((float(robot.v.geom_xpos[b][2] + m.geom_aabb[b][2] + m.geom_aabb[b][5]) for b in k.support), default=0.)
        self.arms = next((s.grip for s in robot.plan.segments if s.name == "Grip"), "a")
        self.used = sorted({t for s in robot.plan.segments for t in s.grip})
        self.first = k.origin.copy()
        self.wrench = np.zeros(6)

    def hand(self, t):
        r = self.robot
        p, R = r.kin[t].fk(r.sent.q[t], r.sent.base[0])
        site = r.v.site(t + "tcp")
        Q = site.xmat.reshape(3, 3)
        return p, R, site.xpos.copy(), Q

    def tips(self, t):
        v, m = self.robot.v, self.robot.m           # batches chk4-src01 and chk4-opt01 took the nose, a cylinder, for a box: wrong for tilted hands
        half = lambda i: m.geom_size[i] if m.geom_type[i] == mj.mjtGeom.mjGEOM_BOX else m.geom_size[i][[0, 0, 1]]
        return min(float(v.geom_xpos[i][2] - np.abs(v.geom_xmat[i].reshape(3, 3)[2]) @ half(i)) for i in self.fingers[t]) - self.top

    def snap(self, t, phase):
        r = self.robot
        gap, art = r.servo.gap().reshape(2, 2).sum(axis=1), r.task.item
        z = dict(t=t, phase=phase, art=(1e3 * (art.xpos - self.first)).round(1).tolist(), lean=round(float(np.degrees(np.arccos(np.clip(art.xmat[8], -1, 1)))), 1), hands={})
        for k in self.used:
            p, R, q, Q = self.hand(k)
            z["hands"][k] = dict(raw=(q - p).tolist(), axes=R.tolist(), turn=np.degrees(np.arccos(np.clip((R * Q).sum(axis=0), -1, 1))).round(2).tolist(),
                                 tip_mm=round(1e3 * self.tips(k), 2), gap_mm=round(1e3 * float(gap["ab".index(k)]), 2), pads=self.touching(k), rel=(1e3 * (q - art.xpos)).round(1).tolist(),
                                 enc=(1e3 * (r.kin[k].fk(r.servo.sensor.position()[0]["ab".index(k) * 6:][:6], r.sent.base[0])[0] - p)).round(2).tolist())
        return z

    def touching(self, k):
        return "".join(s for s, i in zip("lr", self.pads[k]) if any((a == i and b in self.article) or (b == i and a in self.article) for a, b in self.now))

    def __call__(self, robot, t, phase, closed, pairs):
        if self.robot is None:
            self.start(robot)
        self.now, v, m, n = pairs, robot.v, robot.m, self.name
        new = phase != self.phase
        if new:
            self.phase = phase
            self.snaps.append(self.snap(t, phase))
        force, mon, k = {x: np.zeros(3) for x in "ab"}, robot.mon, robot.task
        for j, (a, b) in enumerate(pairs):
            if a not in mon.robot or a in mon.ground and b == mon.floor:
                continue
            mj.mj_contactForce(m, v, j, self.wrench)
            press = max(0., float(self.wrench[0]))
            if b in self.article and n[a][:1] in "ab":
                f = v.contact.frame[j].reshape(3, 3).T @ self.wrench[:3]
                force[n[a][:1]] += f if int(v.contact.geom[j][1]) in self.article else -f
            key = n[a], bare(n[b])
            z = self.pairs.get(key)
            if z is None:
                z = self.pairs[key] = dict(t=round(t, 3), phase=phase, ok=(a, b) in k.allowed, N=0., ms=0.)
            z["N"], z["ms"], z["last"] = max(z["N"], press), z["ms"] + 5., round(t, 3)
            if self.bad is None and (a, b) not in k.allowed and (b, a) not in k.allowed:
                self.bad = dict(self.snap(t, phase), pair=key)
            if self.early is None and b in self.article and t < k.grip - 1e-6:
                self.early = dict(self.snap(t, phase), pair=key)
        if closed or self.held:
            held = {x: self.touching(x) for x in self.used} if closed else None
            if held != self.held and len(self.holds) < 60:
                self.holds.append([round(t, 3), phase, held])
            self.held = held
        if closed and round(t / .005) % 10 == 0:
            tcp = [v.site(x + "tcp").xpos for x in "ab"]
            row = [round(t, 2), *force["a"].round(1).tolist(), *force["b"].round(1).tolist()]
            if len(self.arms) == 2:
                e = (tcp[1] - tcp[0]) / np.linalg.norm(tcp[1] - tcp[0])
                row += [round(float(.5 * (force["b"] - force["a"]) @ e), 1), round(1e3 * float(np.linalg.norm(tcp[1] - tcp[0])), 1)]
            self.pull.append(row)

    def report(self, shift):
        if self.robot is None:
            return None
        def seen(z):
            if z is None:
                return None
            z = dict(z, t=round(z["t"], 3), hands={k: dict(h) for k, h in z["hands"].items()})
            for h in z["hands"].values():
                e, R = np.array(h.pop("raw")) - shift, np.array(h.pop("axes"))
                h.update(off_mm=(1e3 * e).round(2).tolist(), hand_mm=(1e3 * R.T @ e).round(2).tolist(), down=round(-float(R[2, 0]), 2), closing=R[:, 1].round(3).tolist())
            return z
        k = self.robot.task
        return dict(arms=self.arms, used=self.used, shift_mm=(1e3 * np.asarray(shift)).round(2).tolist(), top=self.top, dims=[float(x) for x in k.d["dims"]], gap=1e3 * self.robot.plan.gap,
                    effort=self.robot.plan.effort, bad=seen(self.bad), early=seen(self.early), snaps=[seen(z) for z in self.snaps], holds=self.holds,
                    pairs=[dict(z, pair=key, N=round(z["N"], 1)) for key, z in sorted(self.pairs.items(), key=lambda x: x[1]["t"])][:40],
                    pull=self.pull[::4], hardest=max(self.pull, key=lambda x: abs(x[7]), default=None) if len(self.arms) == 2 else None)


def part(name):
    return LESS.get(name.rsplit("-", 1)[-1], (1., 1.))


def fewer(conditions):
    """Patches: the conditions of LESS, and an offset that keeps only the axes they leave."""
    more = {f"{n}-{k}": replace(c, name=f"{n}-{k}") for n, c in conditions.CONDITIONS.items() for k in LESS}
    shift, world = conditions.Errors.shift.fget, conditions.Errors.world

    def shifted(self):
        return shift(self) * (*part(self.condition.name), 1.)

    def moved(self, room):
        x, y = part(self.condition.name)
        w = world(self, room)
        if not x:
            w.update({k: room[k] for k in ("x", "wall", "front")})
        if not y:
            w["y"] = room["y"]
        return w
    return patch.dict(conditions.CONDITIONS, more), patch.object(conditions.Errors, "shift", property(shifted)), patch.object(conditions.Errors, "world", moved)


def one(p):
    from score import conditions, run
    made, build, execute = [], run.build, run._execute

    def built(prog, c, options, **kw):
        made.append(Detail())
        return build(prog, c, options, **dict(kw, observers=(*kw.get("observers", ()), made[-1])))

    def executed(r, plan, room, errors, *a):
        execute(r, plan, room, errors, *a)
        r["metrics"]["study"] = made[-1].report(errors.shift)
    with ExitStack() as s:
        for x in (*fewer(conditions), patch.object(run, "build", built), patch.object(run, "_execute", executed)):
            s.enter_context(x)
        return run.one(p)


def pair(p):
    p = dict(p)
    more = p.pop("also")
    a, b = one(p), one(dict(p, **more))
    return dict(runs=a["runs"] + b["runs"], replay=a["replay"], replay2=b["replay"])
