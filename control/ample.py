"""Choose among plans the one that stands the most errors, not the first that keeps its distance.

Every distance in the planner counts the same in every direction and at every place. A first build is off by 10 mm in one direction that nobody knows, the
same for the whole scene and for the whole run, and only some of the distances of a plan lie in the way of that. So here a finished program is played, on
paper, in the believed room shifted by ``trials``: how many of these shifts end in a contact is its risk. The usual plan stays when its risk is small. Otherwise
other grasps, stops and end places are asked for in the order of what the hand's pose at the grip and at the goal alone would risk, each goes through the
skill's own check of a whole action, and the program with the smallest risk is taken; the usual one when nothing beats it.

One arm and a free article only. New among the grasps: jaws that open as wide as they can, where the usual ones leave 13 mm on each side of the article.
For a wiping tool that is the only thing tried.
Nothing is sensed and no error is known here. The sizes of the shifts come from error_injection.py's text, as those of control/roomy.py, and the robot stands
still for as long as the search takes (control.core.Think).
"""
from dataclasses import dataclass, replace
from math import cos, pi, sin
from types import SimpleNamespace

import numpy as np

from fable import kin, skills
from fable.plan import WEIGHT, Context, Planner, quat
from fable.world import World, settings

from .core import CHECK, search_s

FAR, LEVEL = .014, .018                 # m sideways: 10 for the scene and 4 for the arm. Along y 8 for the arm if the hand points along the surface: it stretches
                                        # further then, and what its joints are off adds up across it (calculated for 62 plans: 90% within 5 and 8 mm)
HIGH = .008                             # m in height, where nobody feels for the table: 6 and 2 for a level hand
ROUND = 8                               # directions
OPEN = .104                             # m, the widest jaws
STEP = .008                             # m between two looks along a way
UPS = ((0., 0., .068), (0., 0., .095), (-.03, 0., .080))        # m, more ways in and out: a rack or a sink is open at the top
FULL, LOOKS = 12000, 120000             # collision checks that the search may take, and looks of the shifted room: 3 s and 6 s
LOOK = .00005                           # s of robot time per look: many of them are answered at once, 0.022 ms each on this laptop
LEAST, GAIN = 4, 3                      # of 24 offsets: with so many the usual plan stays (38 of 38 such plans of p3d-steps delivered as a
                                        # first build), and another one must stand so many more
ALIKE = 3                               # of one arm, stop and grasp, so that others get their turn
HEADINGS = tuple(pi / 6 * k for k in (0, 1, -1, 2, -2, 3, -3))
WIPES = ("palmbrush", "scrubber")       # another skill plans them, and only their way to the grip is rated
ROUNDS = ("cup", "mug", "shelf", "sink", "rack")
PADS, HOLD = (-.029, .027, .052), .016  # m, the pads from the TCP: along the hand, from and to, and half their width. So much of the article's
                                        # axis must lie between them, or half of what the plan has
SAME = ("cup", "shelf", "sink", "rack") # round and without a handle: any heading at the goal is the same


def ring(pitch):
    """[(x, y)] in ROUND directions: how far sideways a hand of this pitch may be off, m."""
    y = FAR if sin(pitch) > .7 else LEVEL
    return [(FAR * cos(2 * pi * k / ROUND), y * sin(2 * pi * k / ROUND)) for k in range(ROUND)]


def trials(pitch=pi / 2):
    """[(x, y, z)], m: in every direction all of it, higher and lower, and half of it."""
    return [(f * x, f * y, z) for x, y in ring(pitch) for f, z in ((1., HIGH), (1., -HIGH), (.5, 0.))]


def pitch(prog):
    """The hand's at the grip."""
    s = next(x for x in prog.segments if x.name == "Grip")
    return float(kin.forward(prog.arms[prog.primary], s.q0["ab".index(prog.primary)], (s.base0, 0., 0.))[4])


class Shifted:
    """The believed room, article and all, somewhere else than the robot believes. A copy of its own, so that the planner's is left alone."""

    def __init__(self, case, room, prepare=None):
        self.w = w = World(settings(case, room), .004)
        self.p = Planner(w, need=0., own=-1., grasp=.0012, housing=-1.)     # .0012: the scale on which fable.world calls a pad that touches the article 0
        self.how = prepare(SimpleNamespace(p=self.p, w=w)) if prepare else None
        self.fast = getattr(getattr(self.p.line, "__self__", None), "run", None)
        self.room, self.fixed, self.at = room, w.static.copy(), w.m.geom_pos.copy()
        self.home, self.now = w.obj_home.copy(), np.zeros(3)
        self.thin = skills.SUPPORTS if room["dims"][2] < .045 else ()

    def move(self, s):
        self.now = np.array(s, dtype=float)
        self.w.m.geom_pos[self.fixed] = self.at[self.fixed] + self.now

    def clear(self, ctx, q, bases):
        """No contact at any of these joint values?"""
        if self.fast:
            return self.fast(ctx, q, bases, 0., False)[0]
        for a, b in zip(q, bases):
            room, _, fixed = self.p.clearance(ctx.moved(base=float(b)), a, False)
            if not fixed or room < 0.:
                return False
        return True

    def ways(self, prog):
        """[(name, joint values, base positions)] of the segments in which something moves, looked at every STEP."""
        out = []
        for s in prog.segments:
            far = max(np.abs((s.q1 - s.q0) * WEIGHT).max(), abs(s.base1 - s.base0),
                      *(max(np.linalg.norm(b[:3] - a[:3]), .16 * np.abs(kin.wrap(b[3:] - a[3:])).max()) for a, b, _ in s.cart.values()))
            u = np.linspace(0., 1., max(1, int(np.ceil(far / STEP))) + 1)
            base = s.base0 + u * (s.base1 - s.base0)
            out.append((s.name, None if far == 0. else np.stack([s.joints(x, prog.arms, b) for x, b in zip(u, base)]), base))
        return out

    def grown(self, prog, tag):
        """How the article sits in the hand after the grip: in its middle along the closing direction, where the jaws take it, and beside its
        planned place in the other two, because it doesn't move there. -> function of (joint values, base): its pose."""
        i = "ab".index(tag)
        s = next(x for x in prog.segments if x.name == "Grip")
        pose = kin.forward(prog.arms[tag], s.q0[i], (s.base0, 0., 0.))
        R, Ro = kin.hand_axes(pose), rotation(self.home[3:7])
        planned, moved = R.T @ (self.home[:3] - pose[:3]), R.T @ self.now
        return tag, tuple(planned + moved * (1., 0., 1.)), tuple(map(tuple, R.T @ Ro))

    def pinched(self, tcp):
        """How much of the axis of a round article lies between the pads of a hand that closes here, m? Too little lets it slip or turn."""
        R = kin.hand_axes(tcp)
        at = (R.T @ (self.home[:3] + self.now - tcp[:3]))[:, None] + R[2][:, None] * np.arange(0., self.room["dims"][2], .002)
        return .002 * np.count_nonzero((at[0] >= PADS[0]) & (at[0] <= PADS[1]) & (np.abs(at[2]) <= PADS[2]))

    def slips(self, tcp, shifts):
        """[bool] for each shift."""
        if self.room["item"] not in ROUNDS:
            return [False] * len(shifts)
        self.move((0., 0., 0.))
        least, out = min(HOLD, .5 * self.pinched(tcp)), []
        for s in shifts:
            self.move(s)
            out.append(self.pinched(tcp) < least)
        return out

    def hits(self, prog, ways, s, felt=None):
        """The segment in which the program touches something it should not, or doesn't get hold of the article, in the room shifted by s, or None.
        ``felt``: name of the segment from which on the height is right."""
        tag = prog.primary
        i, names = "ab".index(tag), [n for n, _, _ in ways]
        grip, free = names.index("Grip"), names.index("Release")
        right = names.index(felt) - 1 if felt else len(names)       # one earlier: on the way there it is held higher, above any table
        x = prog.segments[grip]
        if self.slips(kin.forward(prog.arms[tag], x.q0[i], (x.base0, 0., 0.)), [(s[0], s[1], s[2] if grip < right else 0.)])[0]:
            return "Grip"
        width = getattr(prog, "width", None)    # a program that wipes has none: there only the way to the grip is looked at
        wide, shut = ((g, .092) if i == 0 else (.092, g) for g in (prog.gap, width))
        order = [*range(grip - 1, -1, -1), *(range(grip + 1, len(names)) if width else ())]     # where it is narrow first
        for n in order:
            name, q, bases = ways[n]
            if q is None or n == free:
                continue
            self.move((s[0], s[1], s[2] if n < right else 0.))
            if n < grip:
                c = Context(gaps=wide, held=tag, graze=self.thin, article=tuple(self.home + np.r_[self.now, 0., 0., 0., 0.]))
            else:
                held = self.grown(prog, tag)
                if n < free:
                    c = Context(gaps=shut, held=tag, closed=True, graze=self.thin, attach=(held,), touching=skills.SUPPORTS if n in (grip + 1, free - 1) else ())
                else:
                    x = prog.segments[free]
                    pose = kin.forward(prog.arms[tag], x.q0[i], (x.base0, 0., 0.))
                    R = kin.hand_axes(pose)
                    c = Context(gaps=wide, held=tag, graze=self.thin, article=tuple(np.r_[pose[:3] + R @ held[1], quat(R @ np.asarray(held[2]))]))
            if not self.clear(c, q, bases):
                return name
        return None

    def risk(self, prog, most=np.inf, felt=None):
        """-> (number of trials that end in a contact, {segment: how many}). Stops counting above ``most``."""
        n, where, ways = 0, {}, self.ways(prog)
        for s in trials(pitch(prog)):
            name = self.hits(prog, ways, s, felt)
            if name:
                n, where[name] = n + 1, where.get(name, 0) + 1
                if n > most:
                    break
        return n, where


def wider(case, room, prog, prepare, rule, **options):
    """-> (program, note, Shifted) for a wiping tool: the skill's own plan again with jaws as wide as they go, if that risks less."""
    a, calls = Shifted(case, room, prepare), 0
    n, where = a.risk(prog, felt=rule(prog))
    note = dict(usual=n, where=where, risk=n, of=len(trials()))
    for extra in (.008, 0.) if n > LEAST else ():
        s = skills.make(case, room, **{**options, "extra": extra, "checks": FULL})
        if prepare:
            prepare(s)
        usual = s.tiers
        s.tiers = lambda origin: [[replace(g, label="w" + g.label, open=OPEN) for g in group if g.gap < OPEN - .002] for group in usual(origin)]
        other = s.plan()
        calls += s.p.calls
        if other is not None and other.check["feasible"]:
            m, there = a.risk(other, n - GAIN, rule(other))
            if m <= n - GAIN:
                prog = other
                note.update(risk=m, there=there)
                break
    note["checks"] = calls
    return prog, note, a


def shares(shifted, prog, rule=None):
    """What a measurement could buy: {what is known: share of offsets that still end in a contact}. "" nothing, "z" the height, "x" and "y" the height and one axis."""
    n, _ = shifted.risk(prog, felt=rule)
    ways = shifted.ways(prog)
    bad = [[shifted.hits(prog, ways, (f * x, f * y, 0.), rule) is not None for f in (1., .5)] for x, y in ring(pitch(prog))]
    def share(ks):
        return round(sum(sum(bad[k]) for k in ks) / (2 * len(ks)), 3)
    return {"": round(n / len(trials()), 3), "z": share(range(ROUND)), "x": share((ROUND // 4, 3 * ROUND // 4)), "y": share((0, ROUND // 2))}


def felt(prog, room):
    """Name of the segment from which on a hand that feels for the table (control/feel.py) knows its height, or None."""
    from .feel import FACE, Settings, clearance, lowest
    clear, R = clearance(prog, prog.primary, "Grip")
    near = Settings.near
    if R[2, 0] >= -.85 or clear >= near or room["dims"][2] >= lowest(R) + FACE - .005:
        return None
    return "Enter" if clearance(prog, prog.primary, "Enter")[0] < near else "Grip"


class Choice:
    """Other plans of one skill (fable.skills.PickPlace), and which of them risks least."""

    def __init__(self, case, room, prepare=None, **options):
        self.s = skills.make(case, room, **options)
        self.how = prepare(self.s) if prepare else None
        self.a = Shifted(case, room, prepare)
        self.room, self.log, self.now = room, dict(poses=0, whole=0), None
        self.usual, self.s.offsets = self.s.offsets, self.offsets

    def offsets(self, arm, pose, where, branch, least=0.):
        """The skill's ways in (and with ``least`` its ways out), and straight up. The ones that risk least come first, not the ones that the skill likes best."""
        out = self.usual(arm, pose, where, branch, least=least)
        out += [x for x in (skills.shifted(pose, up) for up in UPS) if np.linalg.norm(x[:3] - pose[:3]) >= least and kin.inverse(arm, x, where, branch)[1] >= 0.]
        if self.now is None or not out:
            return out
        tag, gaps, article = self.now
        a, i, c = self.a, "ab".index(tag), Context(gaps=gaps, held=tag, graze=self.a.thin)
        fixed = np.stack([a.w.stow["a"], a.w.stow["b"]])
        rated = []
        for n, x in enumerate(out):
            u = np.linspace(0., 1., int(np.ceil(np.linalg.norm(x[:3] - pose[:3]) / STEP)) + 1)[1:, None]
            q, _ = kin.inverse(arm, pose + u * (x - pose), where, branch)
            rows = np.repeat(fixed[None], len(q), axis=0)
            rows[:, i], bad = q, 0
            for s in trials(pose[4]):
                a.move(s)
                at = article if least else a.home + np.r_[a.now, 0., 0., 0., 0.]
                bad += not a.clear(replace(c, article=tuple(at)), rows, np.full(len(q), where[0]))
            rated.append((bad, n))
        return [out[n] for _, n in sorted(rated)]

    def grasps(self, origin, goal, theta):
        """The skill's, the roomier ones, and all of them again with jaws as wide as they go. A round article is asked for from every side."""
        s, d = self.s, self.room
        usual = skills.round_grasps(d, origin, HEADINGS, s.pad) if d["item"] in SAME else s.usual(origin, goal, theta)
        out = []
        for g in skills.roomier(d, origin, usual):
            out += [replace(g, label="w" + g.label, family="w" + g.family, open=OPEN)] * (g.width + .026 < OPEN - .002) + [g]
        return out

    def poses(self, turn=0., most=24):
        """[(risk of the hand at the grip or at the goal, whichever is larger, their sum, another turn than asked for, number, arm, branch, stop, grasp, goal, turn)],
        the least risk first. The heading at the goal is that of the grip and ``turn``, or any of HEADINGS for a round article.
        Without the poses that alone risk more than ``most``."""
        s, d, out = self.s, self.room, []
        origin = np.array([d["x"] + d["drive"], d["y"], d["z"]])
        goal0, theta = skills.goal_pose(d)
        stow = np.stack([s.w.stow["a"], s.w.stow["b"]])
        same = d["item"] in SAME
        for stop in s.stops():
            base = d["drive"] + stop
            if not s.p.ok(Context(base=base), stow, skills.FLOOR):
                continue
            goals = s.placements(origin, goal0)
            grasps = self.grasps(origin, goals[0], theta + turn)
            tcp = np.stack([g.tcp for g in grasps])
            for tag in "ab":
                for branch in (1, -1):
                    arm, where = s.w.arms[tag], (base, 0., 0.)
                    q, margin = kin.inverse(arm, tcp, where, branch)
                    at = {n: self.quick(tag, grasps[n], q[n], base, None, most) for n in np.flatnonzero(margin >= 0.)}
                    at = {n: v for n, v in at.items() if v is not None}
                    done = {}
                    for n, v in at.items():
                        g = grasps[n]
                        for m, goal in enumerate(goals):
                            for t in [h - g.tcp[3] - theta for h in HEADINGS] if same else [turn]:
                                put = skills.moved_grasp(g.tcp, origin, goal, theta + t)
                                key = (g.family, m, round(float(put[3]), 3)) if same else (n, m)
                                if key not in done:
                                    p, k = kin.inverse(arm, put, where, branch)
                                    done[key] = self.quick(tag, g, p, base, skills.article_pose_at(self.a.w, goal, theta + t), most) if k >= 0. else None
                                if done[key] is not None:
                                    out.append((max(v, done[key]), v + done[key], abs(t - turn) > 1e-6, len(out), tag, branch, stop, g, goal, t))
        self.log["poses"] += len(out)
        return sorted(out, key=lambda x: x[:4])

    def quick(self, tag, g, q, base, article, most):
        """In how many shifts does the still hand touch something, beside the article where it stands (None) or where it goes? None: in more than ``most``, or
        it doesn't even fit where it is believed."""
        a, i, gap = self.a, "ab".index(tag), g.gap
        rows, n = np.stack([[a.w.stow["a"], a.w.stow["b"]]]), 0
        rows[0, i] = q
        c = Context(gaps=(gap, .092) if i == 0 else (.092, gap), held=tag, graze=a.thin)
        shifts = [(0., 0., 0.), *trials(g.tcp[4])]
        slips = a.slips(g.tcp, shifts) if article is None else [False] * len(shifts)
        for s, slip in zip(shifts, slips):
            a.move(s)
            at = a.home + np.r_[a.now, 0., 0., 0., 0.] if article is None else article
            if slip or not a.clear(replace(c, article=tuple(at)), rows, np.array([base])):
                n += 1
                if s == (0., 0., 0.) or n > most or a.p.calls > LOOKS:
                    return None
        return n

    def best(self, prog, rule, least=LEAST):
        """-> (program, note). ``prog``: the usual one. ``rule``: program -> segment from which on its height is felt, or None."""
        s, a, note, d = self.s, self.a, self.log, self.room
        n, where = a.risk(prog, felt=rule(prog))
        note.update(usual=n, where=where, risk=n, of=len(trials()))
        if n > least:
            origin = np.array([d["x"] + d["drive"], d["y"], d["z"]])
            tries = {}
            for x in self.poses(np.radians(prog.notes.get("turn_deg", 0.)), n - GAIN):
                if x[0] > n - GAIN or s.p.calls > FULL or a.p.calls > 1.5 * LOOKS:
                    break
                _, _, _, _, tag, branch, stop, g, goal, turn = x
                key = tag, branch, stop, g.family.lstrip("w"), round(float(g.tcp[3]), 2)
                tries[key] = tries.get(key, 0) + 1
                if tries[key] > ALIKE:
                    continue
                theta = skills.goal_pose(d)[1] + turn
                note["whole"] += 1
                gap = g.gap
                self.now = tag, (gap, .092) if tag == "a" else (.092, gap), skills.article_pose_at(a.w, goal, theta)
                c, parts = s.candidate(tag, branch, stop, g, origin, goal, theta)
                if c is None:
                    continue
                other = s.program((c, dict(parts, turn=turn)))
                if not other.check["feasible"]:
                    continue
                m, there = a.risk(other, n - GAIN, rule(other))
                if m <= n - GAIN:
                    prog, n = other, m
                    note.update(risk=m, there=there, tried=note["whole"])
                    if m <= least:
                        break
        note["checks"] = s.p.calls
        return prog, note


def plan(case, room, prog, prepare=None, choose=True, least=LEAST, feels=True, **options):
    """-> (program, note). ``choose``: look for one that risks less, else only say what the given one risks. ``prepare``: as in control.roomy.plan.
    The risk stands in the notes of the program for control/edge.py."""
    if room["item"] not in (*skills.SINGLE, *WIPES):
        return prog, dict(why="two hands or furniture")
    def rule(p):
        return felt(p, room) if feels else None
    if not choose:
        a, note = Shifted(case, room, prepare), dict(checks=0)
    elif room["item"] in WIPES:
        prog, note, a = wider(case, room, prog, prepare, rule, **options)
    else:
        c = Choice(case, room, prepare, **options)
        prog, note = c.best(prog, rule, least)
        a = c.a
    how = a.how
    prog.notes["risk"] = note["left"] = shares(a, prog, rule(prog))
    note["looks"] = a.p.calls
    note["think_s"] = round(search_s(note["checks"], how, room["item"]) + note["looks"] * (LOOK if how == "c" else CHECK), 2)
    return prog, note


def rotation(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
