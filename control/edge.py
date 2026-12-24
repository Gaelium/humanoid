"""Where the furniture really is: feel for an edge of the supporting surface before the hand goes to the article.

A first build has the whole scene about 10 mm off to one side and 6 mm off in height, and nothing tells the robot before it grasps. The surface that a
fingertip may touch ends somewhere: at the front of the worktop, at its free end, at the outer side of the draining board. The open hand points
straight down with its pads across that edge, sinks once well inside for the height, and then a few times nearer to the edge and beyond it. Where it meets
the surface it is inside, where it sinks past it is outside. Each time it goes straight down at the speed of control.feel, and it goes along only while
it is clear of the surface. What it finds is the difference between the believed and the felt place in the terms of this arm, its own error
included, and it is kept as a correction of the hands to the end of the run.

One edge across x costs about 20 s and one across y another 12 s, so the planner decides who needs it: ``prog.notes["risk"]`` (control/ample.py) says how many of 24
offsets the plan does not stand. Everything here is planned in the believed room. No contact with anything but the supporting surface is meant.
"""
from dataclasses import dataclass, replace
from math import pi

import numpy as np

from fable import kin
from fable.plan import Context, Planner
from fable.skills_bimanual import SUPPORTS
from fable.world import World

from .core import Part
from .feel import TIP, Settings as Touch, lowest, rise, touch

HALF = TIP[0][2]                # m, from the TCP to the side of the fingertips
MARGIN = .004                   # of the arm to its limits, m or rad


@dataclass(frozen=True)
class Settings:
    risk: int = 1               # of 24 offsets that the plan does not stand: with fewer the hand goes straight to the article. 0: always
    axes: str = "xy"            # what is measured, where the room has such an edge
    inside: float = .020        # m behind the believed edge, where the height is felt
    step: float = .007          # m between two places until the edge lies between them, then half of it
    fine: float = .002          # m, the edge is known to so much on either side
    most: float = .021          # m, farthest from the believed edge
    over: float = .016          # m above the believed surface where the hand arrives
    hover: float = .010         # m above it where the first slow descent begins. It ends as far below
    high: float = .003          # m above the felt surface while the hand goes along
    above: float = .0012        # m above it where a further descent begins, and
    below: float = .0012        # m below it where it ends
    room: float = .014          # m to everything else that the hand should keep
    tried: int = 60             # places that are looked at
    checks: int = 4000          # collision checks after which no further place is looked at
    turns: int = 7              # joint goals on the way to a place at most
    limit: float = 100.         # s, more than this can never come together: the scorer's bound (plant/attempts.py)


def edges(w):
    """[(axis, x or y of the edge, direction to the inside, range along it, height)] of the boxes that a fingertip may touch."""
    out = []
    for name in SUPPORTS:
        if name == "basin" or name not in w.names:
            continue
        p, h = w.m.geom_pos[w.m.geom(name).id], w.m.geom_size[w.m.geom(name).id]
        low, high = p - h, p + h
        for axis, at, into in ((0, low[0], 1), (1, low[1], 1), (1, high[1], -1)):
            out.append((axis, float(at), into, (float(low[1 - axis]), float(high[1 - axis])), float(high[2])))
    return out


def find(prog, s, start):
    """(places, collision checks). A place is dict(tag, axis, into, way): joint goals of one arm from where it stands at the beginning of segment ``start`` to the
    pose with the side of its fingertips exactly over the believed edge and ``over`` above the surface, and ``q``, the same on the surface."""
    w = World(prog.c, s.room + .006)
    p = Planner(w, need=s.room)
    _, q0, base, _, _ = prog.at(start.t0)
    q0 = np.array(q0)
    free = Context(base=base, gaps=(prog.gap,) * 2)
    grip = next(x for x in prog.segments if x.name == "Grip")
    mine = "ab".index(grip.grip[0])
    around = np.cumsum(grip.q0[mine][1:3])          # directions of the two links at the grasp: like posture, like error
    best = {}
    for axis in (0, 1):
        if "xy"[axis] not in s.axes:
            continue
        list_ = []
        for ax, at, into, (lo, hi), top in edges(w):
            if ax != axis:
                continue
            for along in np.arange(lo + .045, hi - .044, .03):
                for yaw in ((0., pi) if axis == 0 else (.5 * pi, -.5 * pi)):
                    pose = np.array([0., 0., 0., yaw, .5 * pi, 0.])
                    pose[axis], pose[1 - axis] = at - into * HALF, along
                    pose[2] = top + lowest(kin.hand_axes(pose), prog.gap)
                    for i, tag in enumerate("ab"):
                        for branch in (1, -1):
                            q, margin = kin.inverse(w.arms[tag], pose, (base, 0., 0.), branch)
                            if margin < MARGIN:
                                continue
                            turn = np.abs(np.cumsum(q[1:3]) - around).sum() if i == mine else 2.
                            list_.append((turn + .3 * abs(along - (0. if axis else grip_y(prog, grip, mine))), len(list_), tag, i, branch, pose, into))
        for _, _, tag, i, branch, pose, into in sorted(list_, key=lambda x: x[:2])[:s.tried]:
            if p.calls > s.checks:
                break
            place = look(p, w, s, free, q0, axis, tag, i, branch, pose, into)
            if place:
                best["xy"[axis]] = place
                break
    return [best[k] for k in "xy" if k in best], p.calls


def grip_y(prog, grip, i):
    return float(kin.forward(prog.arms["ab"[i]], grip.q0[i], (grip.base0, 0., 0.))[1])


def look(p, w, s, free, q0, axis, tag, i, branch, pose, into):
    """The place with a way to it, or None."""
    def at(u, z):
        x = pose + np.eye(6)[2] * z
        x[axis] += into * u
        q, margin = kin.inverse(w.arms[tag], x, (free.base, 0., 0.), branch)
        q[3] = q0[i, 3] + kin.wrap(q[3] - q0[i, 3])
        pair = q0.copy()
        pair[i] = q
        return pair, margin >= MARGIN
    down = free.moved(held=tag, graze=SUPPORTS)
    for u in (0., -s.most, s.inside, -.5 * s.most):
        for z, ctx, need in ((.0005, down, s.room), (s.over, free, .8 * s.over)):
            q, ok = at(u, z)
            if not ok or not p.ok(ctx, q, min(need, s.room)):
                return None
    over, _ = at(s.inside, s.over)
    way = p.connect(free, q0, over, tags=tag, budget=600, need=s.room) if p.ok(free, q0, s.room) else None
    if way is None or len(way) - 1 > s.turns:
        return None
    return dict(tag=tag, axis="xy"[axis], into=into, way=[x[i].tolist() for x in way[1:]], q=at(0., 0.)[0][i].tolist())


class Edge(Part):
    def __init__(self, ctl, settings=Settings()):
        super().__init__(ctl)
        self.s = settings
        prog = ctl.prog
        names = [x.name for x in prog.segments]
        risk = prog.notes.get("risk")
        self.at = prog.segments[names.index("Reach")] if "Reach" in names else None
        self.places, self.checks = [], 0
        why = "the program has no way to the article" if self.at is None else "two hands" if len(ctl.arms) > 1 else \
            "nobody said how much the plan stands" if risk is None and settings.risk else \
            "the plan stands it" if settings.risk and risk < settings.risk else None
        if why is None:
            self.places, self.checks = find(prog, settings, self.at)
            why = None if self.places else "no free edge within reach"
        self.log = ctl.log["edge"] = dict(on=bool(self.places), why=why, axes="".join(x["axis"] for x in self.places), risk=risk, checks=self.checks)

    def before(self, name):
        ctl, s, log = self.ctl, self.s, self.log
        if not self.checks or ctl.segment() is not self.at:
            return
        if ctl.plain is None:
            return
        log["search_s"] = yield from ctl.think("Edge", self.checks)
        self.checks = 0
        found, z = {}, None
        for place in self.places:
            tag = place["tag"]
            home, mine = ctl.plain.q[tag], ctl.trim[tag].copy()
            for q in place["way"]:
                yield from ctl.swing("Edge", tag, q)
            z, u = yield from self.edge(place, z)
            if u is not None:
                found[place["axis"]] = u * place["into"]
            for q in [*place["way"][-2::-1], home]:
                yield from ctl.swing("Edge", tag, q)
            ctl.trim[tag][:] = mine
            if z is None:
                break
        log.update(found_mm={k: round(1e3 * v, 2) for k, v in found.items()}, z_mm=None if z is None else round(1e3 * z, 2))
        if z is not None:
            goal = np.array([found.get("x", 0.), found.get("y", 0.), z, 0.])
            yield from ctl.glide("Edge", {k: goal.copy() for k in ctl.arms})

    def edge(self, place, z):
        """Generator. -> (height of the surface or None, how far inside of the believed edge the real one is or None)"""
        ctl, s, tag = self.ctl, self.s, place["tag"]
        axis, into = "xy".index(place["axis"]), place["into"]
        feel, tests = Touch(), self.log.setdefault("tests", [])

        def goal(u, h):
            g = np.zeros(4)
            g[axis], g[2] = into * u, h
            return g
        # The arm stands over the inside. From here on the plan is the pose on the surface, and the trim says where the hand is.
        ctl.plain = replace(ctl.plain, q={**ctl.plain.q, tag: np.array(place["q"])})
        ctl.trim[tag][:] = goal(s.inside, s.over)
        yield ctl.wait("Edge")
        if z is None:
            yield from ctl.glide("Edge", {tag: goal(s.inside, s.hover)})
            z = yield from touch(ctl, tag, feel, s.hover, -s.hover, {}, label="feel edge")
            tests.append((place["axis"], round(1e3 * s.inside, 1), None if z is None else round(1e3 * z, 2)))
            yield from rise(ctl, tag, ctl.trim[tag][2] + s.high, feel.away, label="Edge")
            if z is None:
                yield from ctl.glide("Edge", {tag: goal(s.inside, s.over)})
                return None, None
        met = missed = None                         # nearest places inside and outside
        u = 0.
        while True:
            yield from ctl.glide("Edge", {tag: goal(u, z + s.high)})
            yield from ctl.glide("Edge", {tag: goal(u, z + s.above)}, feel.away)
            at = yield from touch(ctl, tag, feel, z + s.above, z - s.below, {}, label="feel edge")
            tests.append((place["axis"], round(1e3 * u, 2), None if at is None else round(1e3 * at, 2)))
            yield from rise(ctl, tag, z + s.high, feel.away, label="Edge")
            met, missed = (u, missed) if at is not None else (met, u)
            if met is not None and missed is not None:
                if abs(met - missed) <= 2 * s.fine:
                    break
                u = .5 * (met + missed)
            else:
                u += -s.step if at is not None else s.step
                if abs(u) > s.most + 1e-9:
                    break
        yield from ctl.glide("Edge", {tag: goal(s.inside, z + s.over)})
        ctl.plain = replace(ctl.plain, q={**ctl.plain.q, tag: self.back(tag, place)})
        ctl.trim[tag][:] = 0.
        return z, None if met is None or missed is None else .5 * (met + missed)

    def back(self, tag, place):
        """Joint goals where the hand is now, so that the way back starts without a jump."""
        q, _ = self.ctl.moved(tag, np.array(place["q"]), self.ctl.trim[tag], np.zeros(3))
        return q
