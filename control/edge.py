"""Where the furniture really is: feel for an edge of the supporting surface before the hand goes to the article.

A first build has the whole scene about 10 mm off to one side and 6 mm off in height, and nothing tells the robot before it grasps. The surface that a
fingertip may touch ends somewhere: at the front of the worktop, at its free end, at a side of the draining board. The open hand points
straight down with its pads across that edge, sinks once well inside for the height, and then a few times nearer to the edge and beyond it. Where it meets
the surface it is inside, where it sinks past it is outside. Each time it goes straight down at the speed of control.feel, and it goes along only while
it is clear of the surface. What it finds is the difference between the believed and the felt place in the terms of this arm, its own error
included, and it is kept as a correction of the hands to the end of the run. control/feel.py then looks for the height of the table around the one felt here.

Before each descent the joints come to rest from the same side as they do at the grasp, so that the play of the gears lies the same way there and here.

It takes 10 to 45 s, so it is done only where it is worth it: ``prog.notes["risk"]`` (control/ample.py) says how many of the offsets of a first build the plan does
not stand when nothing is known, the height, or the height and one axis. ``plan`` decides that before the start and finds the places in the believed room; the
part ``Edge`` goes there. No contact with anything but the supporting surface is meant: the net of control/feel.py is always on here, and a hand that points down and moves
through the air ends the run at the first push above ``knock``.

ASSUMED, with the camera: the frame shows the front of the worktop, but not where it ends to the left and right, nor the draining board. Their places in the believed room are measures
of the simulated kitchens (robot/home_room.py). A real one that ends elsewhere would be read as an error of the arm (score/controllers.py, ASSUMES).

One arm only. So of control/gentle.py it meets the slow set-down (the correction stays the same through "Land") and never the step off the rim of a dish.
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

from .core import CHECK, COMPILED, SETUP, Part, search_s
from . import feel
from .feel import TIP, Settings as Touch, lowest, rise, touch

HALF = TIP[0][2]                # m, from the TCP to the side of the fingertips
MARGIN = .004                   # of the arm to its limits, m or rad
PLAY = .018                     # rad that the joints go back and forth again: more than the play of a first build
FIRST = .00125                  # m inside of the believed edge, the first place. Not 0: where nothing is off, half of a fingertip would stand on the very edge,
                                # and once in the simulator that gave a force of 116 kN for a moment (known 121, none, side-last01)
SEEN, TALL = 10000, 1.65         # points on a side panel below which its height is a guess, and the height that it gets then: as robot/side_view.py gives to
                                # one whose end it didn't see. With 1400 to 4100 points the height came out 0.17 to 0.24 m too low, with more it was right
BEND = .02                      # m/s at most that the correction changes with, where the arm can't make all of it:
BENT = .12                      # rad, more than this of a joint for a few mm is close to the end of its reach too
THINKS = 5.                     # s: with less left nothing is searched
MORE = 14000                    # checks that the last place may take beyond ``checks``. The most in 56 plans was 34000 in all
SECONDS = dict(z=12., x=23., y=23., xy=38.)     # what knowing the height, and one axis or both, costs about


@dataclass(frozen=True)
class Settings:
    worth: float = 100.         # s that one more offset out of all is worth. 0: measure all there is, whatever the plan stands. A run that doesn't fail
                                # is worth 150 s, and in p3d-steps about 0.65 of the runs failed that the rating had fail. 135 was tried for camera mug 136
                                # (p3h-fit02, p3h-unseen01): of 50 requests it asked for more in 3, and none of the 3 had an edge in reach that helped
    axes: str = "xy"            # what may be measured, where the room has such an edge
    inside: float = .020        # m behind the believed edge, where the height is felt
    step: float = .007          # m between two places until the edge lies between them, then half of it
    fine: float = .001          # m, the edge is known to so much on either side
    most: float = .021          # m, farthest from the believed edge
    over: float = .016          # m above the believed surface where the hand arrives
    hover: float = .010         # m above it where the first slow descent begins. It ends as far below
    high: float = .003          # m above the felt surface while the hand goes along
    above: float = .0008        # m above it where a further descent begins, and
    below: float = .0007        # m below it where it ends. The height comes out the same within 0.3 mm all over the surface. With 0.0010 a tip that stood
                                # just past the edge caught on it twice (camera 87, 14 and 18 N, side-last01), with this never in 195 runs
    use: float = .55            # share of the joint speeds on the way there
    room: float = .014          # m to everything else that the hand should keep
    checks: int = 20000         # collision checks after which no further place is looked at
    turns: int = 7              # joint goals on the way to a place at most
    limit: float = 100.         # s, more than this can never come together: the scorer's bound (plant/attempts.py)


def edges(w):
    """[(axis, x or y of the edge, direction to the inside, range along it, height)] of the boxes that a fingertip may touch. The ends of the worktop only
    in a room without side panels: beside a panel there is no room for the hand, and the frame of the camera doesn't show where the worktop ends. A partition far out beside the back
    wall (control/see.py, walls) is no panel: ``careful`` fears one behind each end of the worktop already."""
    seen = w.d.get("observed_sides") or ()
    out, panels = [], (w.d.get("skirt") or seen) and not (seen and all(x.get("alone") for x in seen))
    for name in SUPPORTS:
        if name == "basin" or name not in w.names:
            continue
        p, h = w.m.geom_pos[w.m.geom(name).id], w.m.geom_size[w.m.geom(name).id]
        low, high = p - h, p + h
        for axis, at, into in ((0, low[0], 1), *(() if panels and name == "surface" else ((1, low[1], 1), (1, high[1], -1)))):
            out.append((axis, float(at), into, (float(low[1 - axis]), float(high[1 - axis])), float(high[2])))
    return out


def careful(d):
    """The room as the hand should fear it on its way to an edge. The frame of the camera doesn't show how wide the aisle is: a partition may stand right
    behind each end of the worktop. And a side panel that few points show goes on upwards, unless rays that pass above it prove its height (control/see.py, tops). A room that is
    known stays as it is."""
    if d.get("layout") != "observed":
        return d
    more = dict(observed_sides=[dict(x, high=max(x["high"], TALL), height=max(x["height"], TALL)) if x["points"] < SEEN and not x.get("proved") else x
                                for x in d["observed_sides"]]) if d.get("observed_sides") else {}
    return dict(d, aisle=min(d["aisle"], 1.38), **more)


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
        self.s, self.prog, self.most = s, prog, s.checks
        self.w = w = World(dict(prog.c, room=careful(prog.c["room"])), s.room + .006)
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
            if self.p.calls > self.most:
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


def plan(prog, prepare=None, left=np.inf, **settings):
    """Decides before the start whether to measure, what and where, and writes it into the notes of the program for the part below. -> note for the
    record. ``prepare``: as in control.roomy.plan. ``left``: s that the robot may still think."""
    s, risk, checks = Settings(**settings), prog.notes.get("risk"), 0
    names, arms = [x.name for x in prog.segments], next(x.grip for x in prog.segments if x.name == "Grip")
    why = "the program has no way to the article" if "Reach" not in names else "two hands" if len(arms) > 1 else \
        "nobody said how much the plan stands" if risk is None and s.worth else \
        "the plan stands enough" if s.worth and not worth(risk, s, s.axes) else \
        "no time left to think" if left < THINKS else None
    if why:
        return dict(on=False, why=why, risk=risk)
    look, places = Places(prog, s, prog.segments[names.index("Reach")], prepare), []
    look.most = min(s.checks, (left - SETUP) / (COMPILED if look.how == "c" else CHECK) - MORE)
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

    def __init__(self, ctl, press=Touch()):
        """``press``: how the hand touches, the settings of control.feel. The net is on whatever they say."""
        super().__init__(ctl)
        self.press = replace(press, net=True)
        todo = ctl.prog.notes["edge"]
        self.s, self.want, self.places, self.link = Settings(**todo["settings"]), todo["want"], todo["places"], todo["link"]
        self.at = next(x for x in ctl.prog.segments if x.name == "Reach")
        self.log = ctl.log["edge"] = dict(on=True, want=self.want)
        self.fits, self.now = {}, {}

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
            self.goal = np.array([found.get("x", 0.), found.get("y", 0.), z, 0.])
            self.fits = {k: self.fit(k) for k in ctl.arms}
            self.now = {k: self.share(k) for k in ctl.arms}
            log["least"] = {k: x[:, 1:].min(axis=0).round(2).tolist() for k, x in self.fits.items()}
            yield from ctl.glide("Edge", {k: self.goal * self.now[k] for k in ctl.arms})

    def during(self, name, u):
        for k in self.fits:
            new = self.share(k)
            if (new != self.now[k]).any():
                trim = self.ctl.trim[k] + self.goal * (new - self.now[k])
                self.ctl.trim[k][:] = np.where(np.abs(trim) < 1e-9, 0., trim)       # with none at all sideways the arm never runs out of reach
                self.now[k] = new

    def height(self, tag):
        """m, the correction of the height that is in the trim of this hand now."""
        return float(self.goal[2] * self.now[tag][2]) if tag in self.now else 0.

    def share(self, tag):
        t, xy, z = self.fits[tag].T
        now = self.ctl.k * self.ctl.step_s
        xy, z = np.interp(now, t, xy), np.interp(now, t, z)
        return np.array([xy, xy, z, 0.])

    def fit(self, tag):
        """[time, share sideways, share in height]: how much of the correction this arm can make from here to the end. Near the end of its reach the player would
        drop all of it in one tick. So it goes back slowly before that, and stays the same while the hand is at the article and at the goal."""
        ctl, g, i, dt = self.ctl, self.goal[:3], "ab".index(tag), .1
        t = np.arange(self.at.t0, ctl.ticks * ctl.step_s, dt)
        out = np.ones((len(t), 2))
        for n, x in enumerate(t):
            q = np.array(ctl.prog.at(round(float(x), 7))[1][i])

            def can(xy, z):
                new, ok = ctl.kin[tag].nudge(q, g * [xy, xy, z])
                return ok and np.abs(new[1:] - q[1:]).max() < BENT
            out[n, 1] = next(z for z in (1., .5, 0.) if not z or can(0., z))
            out[n, 0] = next(xy for xy in (1., .75, .5, .25, 0.) if not xy or can(xy, out[n, 1]))
        elbow = np.array([ctl.prog.at(round(float(x), 7))[1][i][2] for x in t])
        flips = np.flatnonzero(elbow[1:] * elbow[:-1] <= 0.)                        # the arm goes straight and bends to the other side
        out[flips, 0] = out[flips + 1, 0] = 0.
        near = out.copy()
        out[1:] = np.minimum(out[1:], near[:-1])
        out[:-1] = np.minimum(out[:-1], near[1:])
        rate = dt * BEND / np.maximum(1e-9, [np.hypot(*g[:2]), abs(g[2])])
        names = [ctl.prog.segments[ctl.prog.index(round(float(x), 7))].name for x in t]
        grasp, goal = (np.array([n in group for n in names]) for group in (("Enter", "Grip"), ("Place", "Land", "Release", "Withdraw")))
        for _ in range(9):
            old = out.copy()
            for way in (out, out[::-1]):
                for n in range(1, len(t)):
                    way[n] = np.minimum(way[n], way[n - 1] + rate)
            for s, axes in ((grasp | goal, 0), (grasp, 1), (goal, 1)):              # sideways what the hand misses at the grasp it misses at the goal
                if s.any():                                                         # too: then the article still comes down in the right place
                    out[s, axes] = out[s, axes].min()
            if (old == out).all():
                break
        return np.column_stack([t, out])

    def feel(self, place, z):
        """Generator. -> (height of the surface or None, how far inside of the believed edge the real one is or None)"""
        ctl, s, tag = self.ctl, self.s, place["tag"]
        axis, into = "xy".index(place["axis"]), place["into"]
        press, tests, rest = self.press, self.log.setdefault("tests", []), []

        def goal(u, h):
            g = np.zeros(4)
            g[axis], g[2] = into * u, h
            return g

        def air(speed, *to):
            """Generator: through the air with the hand pointing down. Nothing should be met there."""
            way = ctl.glide("Edge", {tag: goal(*to)}, speed)
            yield from feel.careful(ctl, tag, press, way, self.log, "Edge", "Edge", rest) if press.source == "axial" else way

        def down(u, start, end):
            """Generator: take up the play, then sink from trim to trim. -> trim at the touch or None"""
            q = ctl.plain.q[tag]
            yield from ctl.swing("Edge", tag, q - np.array([0., *place["back"], 0., 0.]), s.use)
            yield from ctl.swing("Edge", tag, q, s.use)
            yield from air(press.away, u, start)
            said = {}
            at = yield from touch(ctl, tag, press, start, end, said, label="feel edge", back="Edge")
            most = self.log.setdefault("most", {})  # over all touches of this run: force felt, and what the net saw of the arm (its bounds: Settings.held and settle)
            most.update({k: round(max(said[k], most.get(k, 0.)), 3) for k in ("felt_N", "held_mm", "early_mm")})
            tests.append((place["axis"], round(1e3 * u, 2), None if at is None else round(1e3 * at, 2)))
            yield from rise(ctl, tag, ctl.trim[tag][2] + s.high, press.away, label="Edge")
            return at
        # From here on the plan is the pose on the surface at the edge, and the trim says where the hand is.
        ctl.plain = replace(ctl.plain, q={**ctl.plain.q, tag: np.array(place["q"])})
        ctl.trim[tag][:] = goal(s.inside, s.over)
        yield ctl.wait("Edge")
        inside, outside, u = None, None, FIRST      # nearest places on either side
        if z is None:
            z = here = yield from down(s.inside, s.hover, -s.hover)
        elif place["axis"] in self.want:            # the second place: other joint values, up to 0.4 mm another height, and the descents at the edge end only 0.7 mm below it
            here = yield from down(s.inside, z + s.high, z - s.high)
        while z is not None and here is not None and place["axis"] in self.want:
            yield from air(.08, u, here + s.high)
            at = yield from down(u, here + s.above, here - s.below)
            if at is None:
                outside = u
            else:
                inside, here = u, at
            if inside is None and u >= s.step:        # far inside, or another height here: a board beside the worktop, another reach
                again = yield from down(s.inside, z + s.high, z - s.high)
                if again is None:
                    break
                here, inside, outside, u = again, s.inside, None, FIRST        # what was not felt before says nothing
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
