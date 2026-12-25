"""Where the furniture really is: feel for an edge of the supporting surface before the hand goes to the article.

A first build has the whole scene about 10 mm off to one side and 6 mm off in height, and nothing tells the robot before it grasps. The surface that a
fingertip may touch ends somewhere: at the front of the worktop, at its free end, at a side of the draining board. The open hand points
straight down with its pads across that edge, sinks once well inside for the height, and then a few times nearer to the edge and beyond it. Where it meets
the surface it is inside, where it sinks past it is outside. Each time it goes straight down at the speed of control.feel, and it goes along only while
it is clear of the surface. What it finds is the difference between the believed and the felt place in the terms of this arm, its own error
included, and it is kept as a correction of the hands to the end of the run.

Before each descent the joints come to rest from the same side as they do at the grasp, so that the play of the gears lies the same way there and here.

It takes 10 to 45 s, so it is done only where it is worth it: ``prog.notes["risk"]`` (control/ample.py) says how many of the offsets of a first build the plan does
not stand when nothing is known, the height, or the height and one axis. ``plan`` decides that before the start and finds the places in the believed room; the
part ``Edge`` goes there. No contact with anything but the supporting surface is meant.
"""
from collections import Counter
from dataclasses import asdict, dataclass, replace
from math import pi
from types import SimpleNamespace

import numpy as np

from fable import kin
from fable.plan import Context, Planner
from fable.skills_bimanual import SUPPORTS
from fable.world import World

from .core import Part, search_s
from .feel import TIP, Settings as Touch, lowest, rise, touch

HALF = TIP[0][2]                # m, from the TCP to the side of the fingertips
MARGIN = .004                   # of the arm to its limits, m or rad
PLAY = .018                     # rad that the joints go back and forth again: more than the play of a first build
SECONDS = dict(z=12., x=23., y=23., xy=38.)     # what knowing the height, and one axis or both, costs about


@dataclass(frozen=True)
class Settings:
    worth: float = 100.         # s that one more offset out of all is worth. 0: measure all there is, whatever the plan stands. A run that doesn't fail
                                # is worth 150 s, and in p3d-steps about 0.65 of the runs failed that the rating had fail
    axes: str = "xy"            # what may be measured, where the room has such an edge
    inside: float = .020        # m behind the believed edge, where the height is felt
    step: float = .007          # m between two places until the edge lies between them, then half of it
    fine: float = .001          # m, the edge is known to so much on either side
    most: float = .021          # m, farthest from the believed edge
    over: float = .016          # m above the believed surface where the hand arrives
    hover: float = .010         # m above it where the first slow descent begins. It ends as far below
    high: float = .003          # m above the felt surface while the hand goes along
    above: float = .0008        # m above it where a further descent begins, and
    below: float = .0007        # m below it where it ends. The height comes out the same within 0.2 mm all over the surface
    use: float = .55            # share of the joint speeds on the way there
    room: float = .014          # m to everything else that the hand should keep
    checks: int = 20000         # collision checks after which no further place is looked at
    turns: int = 7              # joint goals on the way to a place at most
    limit: float = 100.         # s, more than this can never come together: the scorer's bound (plant/attempts.py)


def edges(w):
    """[(axis, x or y of the edge, direction to the inside, range along it, height)] of the boxes that a fingertip may touch. The ends of the worktop only
    in a room without side panels: beside a panel there is no room for the hand, and the frame of the camera doesn't show where the worktop ends."""
    out, panels = [], w.d.get("skirt") or w.d.get("observed_sides")
    for name in SUPPORTS:
        if name == "basin" or name not in w.names:
            continue
        p, h = w.m.geom_pos[w.m.geom(name).id], w.m.geom_size[w.m.geom(name).id]
        low, high = p - h, p + h
        for axis, at, into in ((0, low[0], 1), *(() if panels and name == "surface" else ((1, low[1], 1), (1, high[1], -1)))):
            out.append((axis, float(at), into, (float(low[1 - axis]), float(high[1 - axis])), float(high[2])))
    return out


def sides(prog, i):
    """Signs of the last motion of shoulder, elbow and wrist yaw of arm number i before the jaws close: there the play of each is taken up."""
    grip = next(x for x in prog.segments if x.name == "Grip")
    t = np.arange(max(0., grip.t0 - 8.), grip.t0 + 1e-6, .05)
    q = np.array([prog.at(round(float(x), 7))[1][i][1:4] for x in t])
    away = q[-1] - q
    return np.array([np.sign(away[np.flatnonzero(np.abs(away[:, j]) > PLAY)[-1], j]) if (np.abs(away[:, j]) > PLAY).any() else 1. for j in range(3)])


class Places:
    """Looks for places in the believed room. A place is dict(tag, axis, into, q, way): joint goals ``q`` of one arm with the side of its fingertips exactly over
    the believed edge and the tips on the surface, and the ``way`` from where the arm stands to ``over`` above the inside."""

    def __init__(self, prog, s, start, prepare=None):
        self.s, self.prog = s, prog
        self.w = w = World(prog.c, s.room + .006)
        self.p = Planner(w, need=s.room)
        self.how = prepare(SimpleNamespace(p=self.p, w=w)) if prepare else None
        self.lost = Counter()
        _, q0, base, _, _ = prog.at(start.t0)
        self.q0 = np.array(q0)
        self.free = Context(base=base, gaps=(prog.gap,) * 2)
        grip = next(x for x in prog.segments if x.name == "Grip")
        self.mine = "ab".index(grip.grip[0])
        self.around = np.cumsum(grip.q0[self.mine][1:3])        # directions of the two links at the grasp: like posture, like error
        self.grip_y = float(kin.forward(prog.arms[grip.grip[0]], grip.q0[self.mine], (grip.base0, 0., 0.))[1])

    def find(self, axis, arms="ab", near=None):
        """The first good place for this axis, or None. ``near``: the place where the arm comes from."""
        out, w, base = [], self.w, self.free.base
        for ax, at, into, (lo, hi), top in edges(w):
            if ax != axis:
                continue
            for along in np.arange(lo + .045, hi - .044, .03):
                for yaw in ((0., pi) if axis == 0 else (.5 * pi, -.5 * pi)):
                    pose = np.array([0., 0., 0., yaw, .5 * pi, 0.])
                    pose[axis], pose[1 - axis] = at - into * HALF, along
                    pose[2] = top + lowest(kin.hand_axes(pose), self.prog.gap)
                    for i, tag in enumerate("ab"):
                        for branch in (1, -1) if tag in arms else ():
                            q, margin = kin.inverse(w.arms[tag], pose, (base, 0., 0.), branch)
                            if margin >= MARGIN:
                                turn = np.abs(np.cumsum(q[1:3]) - self.around).sum() if i == self.mine else 2.
                                turn += .3 * abs(along - (0. if axis else self.grip_y)) + (.3 * float(np.abs(q[1:4] - near["q"][1:4]).max()) if near else 0.)
                                out.append((turn, len(out), tag, i, branch, pose, into))
        for _, _, tag, i, branch, pose, into in sorted(out, key=lambda x: x[:2]):
            if self.p.calls > self.s.checks:
                break
            place = self.look(axis, tag, i, branch, pose, into)
            if place:
                return place

    def look(self, axis, tag, i, branch, pose, into):
        """The place with a way to it, or None."""
        s, p, free, q0 = self.s, self.p, self.free, self.q0

        def at(u, z, play=0.):
            x = pose + np.eye(6)[2] * z
            x[axis] += into * u
            q, margin = kin.inverse(self.w.arms[tag], x, (free.base, 0., 0.), branch)
            q[3] = q0[i, 3] + kin.wrap(q[3] - q0[i, 3])
            q[1:4] -= play
            pair = q0.copy()
            pair[i] = q
            return pair, margin >= MARGIN
        down, back = free.moved(held=tag, graze=SUPPORTS), PLAY * sides(self.prog, i)
        for u in (0., -s.most, s.inside, -.5 * s.most):
            for z, ctx, need, play in ((.0005, down, s.room, 0.), (s.over, free, .8 * s.over, 0.), (s.over, free, .4 * s.over, back)):
                q, ok = at(u, z, play)
                if not ok or not p.ok(ctx, q, min(need, s.room)):
                    return None
        kind = axis, tag, branch, round(float(pose[3]), 1), round(float(pose[1 - axis]) / .12)
        if self.lost[kind] or self.lost[axis, tag] > 2:         # no way to a place close by. To find that out costs most of the checks
            return None
        over, _ = at(s.inside, s.over)
        way = p.connect(free, q0, over, tags=tag, budget=600, need=s.room) if p.ok(free, q0, s.room) else None
        if way is None or len(way) - 1 > s.turns:
            self.lost.update((kind, (axis, tag)))
            return None
        return dict(tag=tag, axis="xy"[axis], into=into, way=[x[i].tolist() for x in way[1:]], over=over, q=at(0., 0.)[0][i].tolist(), back=back.tolist())

    def between(self, one, two):
        """Joint goals from over one place straight to over the other, or None."""
        i = "ab".index(one["tag"])
        way = self.p.connect(self.free, one["over"], two["over"], tags=one["tag"], budget=600, need=self.s.room) if one["tag"] == two["tag"] else None
        return None if way is None or len(way) - 1 > self.s.turns else [x[i].tolist() for x in way[1:]]


def worth(risk, s, there):
    """What to measure out of ``there``, the axes that have a place: the choice that costs least, with every offset that fails at its share of ``worth`` seconds."""
    if not s.worth:
        return there
    left = dict(risk, xy=0.)
    cost = {"": 0., **{k: v for k, v in SECONDS.items() if set(k) <= {*there, "z"}}}
    return min(cost, key=lambda k: cost[k] + s.worth * left[k])


def plan(prog, prepare=None, **settings):
    """Decides before the start whether to measure, what and where, and writes it into the notes of the program for the part below. -> note for the
    record. ``prepare``: as in control.roomy.plan."""
    s, risk, checks = Settings(**settings), prog.notes.get("risk"), 0
    names, arms = [x.name for x in prog.segments], next(x.grip for x in prog.segments if x.name == "Grip")
    why = "the program has no way to the article" if "Reach" not in names else "two hands" if len(arms) > 1 else \
        "nobody said how much the plan stands" if risk is None and s.worth else \
        "the plan stands enough" if s.worth and not worth(risk, s, s.axes) else None
    if why:
        return dict(on=False, why=why, risk=risk)
    look, places = Places(prog, s, prog.segments[names.index("Reach")], prepare), []
    for axis in ("xy".index(x) for x in s.axes):    # the second with the same arm if there is a place
        place = (look.find(axis, places[0]["tag"], places[0]) if places else None) or look.find(axis)
        places += [place] if place else []
    there = "".join(x["axis"] for x in places)
    want = worth(risk, s, there) if there else ""
    places = [x for x in places if x["axis"] in want] or places[:bool(want)]
    link = look.between(*places) if len(places) == 2 else None
    note = dict(on=bool(want), why=None if want else "what can be measured helps too little" if there else "no free edge within reach", want=want,
                places=[x["tag"] + x["axis"] for x in places], risk=risk, checks=look.p.calls, think_s=search_s(look.p.calls, look.how, prog.c["room"]["item"]))
    if want:
        prog.notes["edge"] = dict(want=want, link=link, settings=asdict(s), places=[{k: v for k, v in x.items() if k != "over"} for x in places])
    return note


class Edge(Part):
    """Goes where ``plan`` said. It is there in every run whose program has such a note."""

    def __init__(self, ctl):
        super().__init__(ctl)
        todo = ctl.prog.notes["edge"]
        self.s, self.want, self.places, self.link = Settings(**todo["settings"]), todo["want"], todo["places"], todo["link"]
        self.at = next(x for x in ctl.prog.segments if x.name == "Reach")
        self.log = ctl.log["edge"] = dict(on=True, want=self.want)

    def before(self, name):
        ctl, log, places = self.ctl, self.log, self.places
        if not places or ctl.segment() is not self.at:
            return
        self.places = []
        found, z = {}, None
        for n, place in enumerate(places):
            tag = place["tag"]
            if n and self.link:
                way = self.link
            else:
                home, way = ctl.plain.q[tag], place["way"]
            for q in way:
                yield from ctl.swing("Edge", tag, q, self.s.use)
            z, u = yield from self.feel(place, z)
            if u is not None:
                found[place["axis"]] = u * place["into"]
            if z is not None and self.link and not n:
                continue
            for q in [*place["way"][-2::-1], home]:
                yield from ctl.swing("Edge", tag, q, self.s.use)
            if z is None:
                break
        log.update(found_mm={k: round(1e3 * v, 2) for k, v in found.items()}, z_mm=None if z is None else round(1e3 * z, 2))
        if z is not None:
            goal = np.array([found.get("x", 0.), found.get("y", 0.), z, 0.])
            yield from ctl.glide("Edge", {k: goal.copy() for k in ctl.arms})

    def feel(self, place, z):
        """Generator. -> (height of the surface or None, how far inside of the believed edge the real one is or None)"""
        ctl, s, tag = self.ctl, self.s, place["tag"]
        axis, into = "xy".index(place["axis"]), place["into"]
        press, tests = Touch(), self.log.setdefault("tests", [])

        def goal(u, h):
            g = np.zeros(4)
            g[axis], g[2] = into * u, h
            return g

        def down(u, start, end):
            """Generator: take up the play, then sink from trim to trim. -> trim at the touch or None"""
            q = ctl.plain.q[tag]
            yield from ctl.swing("Edge", tag, q - np.array([0., *place["back"], 0., 0.]), s.use)
            yield from ctl.swing("Edge", tag, q, s.use)
            yield from ctl.glide("Edge", {tag: goal(u, start)}, press.away)
            at = yield from touch(ctl, tag, press, start, end, {}, label="feel edge")
            tests.append((place["axis"], round(1e3 * u, 2), None if at is None else round(1e3 * at, 2)))
            yield from rise(ctl, tag, ctl.trim[tag][2] + s.high, press.away, label="Edge")
            return at
        # From here on the plan is the pose on the surface at the edge, and the trim says where the hand is.
        ctl.plain = replace(ctl.plain, q={**ctl.plain.q, tag: np.array(place["q"])})
        ctl.trim[tag][:] = goal(s.inside, s.over)
        yield ctl.wait("Edge")
        inside, outside, u = None, None, 0.         # nearest places on either side
        if z is None:
            z = yield from down(s.inside, s.hover, -s.hover)
        here = z
        while z is not None and place["axis"] in self.want:
            yield from ctl.glide("Edge", {tag: goal(u, here + s.high)})
            if (yield from down(u, here + s.above, here - s.below)) is None:
                outside = u
            else:
                inside = u
            if inside is None and u >= s.step:        # far inside, or another height here: a board beside the worktop, another reach
                again = yield from down(s.inside, z + s.high, z - s.high)
                if again is None:
                    break
                moved, here, inside = abs(again - here) > .5 * s.below, again, s.inside
                if moved:                           # what was not felt before says nothing
                    outside, u = None, 0.
                    continue
            if inside is None or outside is None:
                u += s.step if inside is None else -s.step
                if abs(u) > s.most + 1e-9:
                    break
            elif abs(inside - outside) <= 2 * s.fine:
                break
            else:
                u = .5 * (inside + outside)
        yield from ctl.glide("Edge", {tag: goal(s.inside, (z or 0.) + s.over)})
        ctl.plain = replace(ctl.plain, q={**ctl.plain.q, tag: ctl.moved(tag, np.array(place["q"]), ctl.trim[tag], np.zeros(3))[0]})
        ctl.trim[tag][:] = 0.
        return z, None if inside is None or outside is None else .5 * (inside + outside)
