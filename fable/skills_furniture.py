"""Opening furniture by its bar handle: a drawer (straight pull) or a hinged cupboard door.

The handle is a constrained path. A drawer bar translates along -x; a cupboard
bar moves on a circle about the hinge while the door turns, so the hand is
rotated rigidly about the hinge axis and keeps its pose relative to the door.
The furniture joint of the planning copy follows the hand along the whole
opening, so the moving front, tray and posts are checked against the robot at
every step, as are the entry, the release and the withdrawal with the
furniture left open. A request is refused when no arm, elbow branch, base stop
and hold keeps the requested clearance floor.

The flat pads hold a round bar by friction alone, so the pull a hold can
transmit is twice the bar friction times the squeeze. The reference program
squeezed 12 N per jaw, which carries a slick bar (friction 0.22) up to about
5 N of drawer resistance. The default here is 24 N per jaw, inside the jaw
drive's own limits (31.5 N law, 36 N and 3 mm spring audits), which doubles that.
"""
from collections import Counter
from dataclasses import dataclass
from math import ceil, cos, degrees, pi, sin

import numpy as np

from robot import home_domain as domain

from . import kin
from .plan import Context, Planner, WEIGHT
from .program import MIN_TIME, SPEED_USE, TAGS, Program, Segment, smooth
from .world import World, settings

DOWN = pi / 2.
HINGE = np.array([.064, -.312])       # hinge axis seen from the bar of a closed door (home_room.articulated)
RADIUS = float(np.hypot(*HINGE))
GATE = dict(drawer=.120, cupboard=float(np.radians(24.)))        # scored opening
TRAVEL = dict(drawer=(.156, .142, .132), cupboard=(.56, .50, .455))  # commanded opening, longest first
FLOOR = .004          # smallest clearance of any accepted motion
STEP = .006           # Cartesian spacing of dense checks
EFFORT = 24.          # squeeze per jaw on the bar (N); the frozen reference used 12 N
EASE = .10            # joint-range and reach margin (rad or m) beyond which a posture is not preferred further
RETREAT = {"back": 0., "back-roll": 1., "back-short": 1.}    # preference cost of a withdrawal, others 2
STAGES = ("stop", "reach", "enter", "pull", "withdraw", "transit")


@dataclass(frozen=True)
class Hold:
    """Hand orientation on the bar. A round bar lets the hand turn about the bar axis only."""
    label: str
    yaw: float = 0.       # hand heading relative to the front normal
    pitch: float = 0.
    roll: float = 0.
    rank: int = 0         # 0 for the square hold of the reference program, 1 for a turned fallback


def turned(pose, centre, angle):
    """Hand pose rotated rigidly about the vertical axis through ``centre``."""
    out = np.array(pose, dtype=float)
    c, s = cos(angle), sin(angle)
    dx, dy = pose[0] - centre[0], pose[1] - centre[1]
    out[0] = centre[0] + c * dx - s * dy
    out[1] = centre[1] + s * dx + c * dy
    out[3] = pose[3] + angle
    return out


def hand_axis(pose):
    return np.array([cos(pose[3]) * cos(pose[4]), sin(pose[3]) * cos(pose[4]), -sin(pose[4])])


class Handle:
    """Bar pose as a function of the furniture joint, in the conventions of the scorer."""

    def __init__(self, d):
        self.kind = d["item"]
        self.origin = np.array([d["x"] + d["drive"], d["y"], d["z"]])
        self.hinge = self.origin[:2] + HINGE

    def pose(self, hold, opening):
        """World TCP pose of a hand holding the bar centre at joint value ``opening``."""
        grip = np.array([*self.origin, hold.yaw, hold.pitch, hold.roll])
        if self.kind == "drawer":
            grip[0] -= opening
            return grip
        return turned(grip, self.hinge, opening)

    def length(self, travel):
        return travel if self.kind == "drawer" else travel * RADIUS

    def axis(self, hold, opening):
        """Unit vector along the bar."""
        return np.array([0., 1., 0.]) if self.kind == "drawer" else np.array([0., 0., 1.])


class Swing(Segment):
    """Segment in which one TCP turns rigidly about a vertical axis (a door hinge)."""
    __slots__ = ("arc",)

    def joints(self, s, arms, base):
        q = Segment.joints(self, s, arms, base)
        for tag, (pose0, centre, angle, branch) in self.arc.items():
            i = TAGS.index(tag)
            q[i], _ = kin.inverse(arms[tag], turned(pose0, centre, s * angle), (base, 0., 0.), branch)
            q[i, 3] = self.q0[i, 3] + kin.wrap(q[i, 3] - self.q0[i, 3])
        return q


class Motion(Program):
    """Program with hinge-following segments in addition to joint and straight-line segments."""

    def swing(self, name, seconds, tag, centre, angle, branch, grip="", base=None):
        """Append a segment turning the TCP of ``tag`` by ``angle`` about the vertical axis at ``centre``."""
        i = TAGS.index(tag)
        base1 = self.base if base is None else base
        pose0 = kin.forward(self.arms[tag], self.q[i], (self.base, 0., 0.))
        seg = Swing(name, grip, self.q.copy(), self.q.copy(), {}, self.base, base1)
        seg.arc = {tag: (pose0, np.array(centre, dtype=float), float(angle), int(branch))}
        s = smooth(np.linspace(0., 1., 101))
        bases = self.base + s * (base1 - self.base)
        values = np.stack([seg.joints(x, self.arms, b) for x, b in zip(s, bases)])
        for x, b in zip(s, bases):
            margin = kin.inverse(self.arms[tag], turned(pose0, seg.arc[tag][1], x * angle), (b, 0., 0.), branch)[1]
            self.reach = min(self.reach, float(margin))
        seg.q1[i] = values[-1, i]
        seconds = max(seconds, MIN_TIME, 1.875 * abs(base1 - self.base) / .31)
        rate = np.abs(np.diff(values, axis=0)).max(axis=0) * 100. / (self.velocity * SPEED_USE)
        seconds = max(seconds, float(rate.max()))
        seg.t0 = self.path.t[-1]
        seg.t1 = round(seg.t0 + ceil(100. * seconds) / 100., 5)
        self.segments.append(seg)
        self.path.t.append(seg.t1)
        self.q, self.base = seg.q1.copy(), base1
        return seg

    def recipe(self):
        out = Program.recipe(self)
        for row, s in zip(out, self.segments):
            if isinstance(s, Swing):
                row.append({k: [a.tolist(), c.tolist(), g, int(br)] for k, (a, c, g, br) in s.arc.items()})
        return out


class Furniture:
    """Single-arm opening of a drawer or cupboard door by its bar handle."""

    def __init__(self, case, room, need=.008, margin=.012, seed=0, budget=2500, checks=150000,
                 arms=TAGS, branches=(1, -1), only=None, travels=None, effort=EFFORT):
        """``arms``, ``branches``, ``only`` (labels of holds or withdrawals to keep) and ``travels``
        (commanded openings, preferred first) restrict the search for controlled comparisons;
        the defaults search everything. ``effort`` is the squeeze per jaw in newtons."""
        if not 0. < effort <= 30.:
            raise ValueError("Squeeze outside the range checked against the jaw drive audits")
        self.effort = float(effort)
        self.arms, self.branches, self.only = arms, tuple(branches), only
        self.case = case
        self.room = room
        self.kind = room["item"]
        self.travels = tuple(travels or TRAVEL[self.kind])
        if min(self.travels) <= GATE[self.kind]:
            raise ValueError("A commanded opening must exceed the scored opening")
        self.c = settings(case, room)
        self.w = World(self.c, margin)
        self.p = Planner(self.w, need=need, seed=seed)
        self.h = Handle(room)
        self.budget = budget
        self.limit = checks
        self.log = Counter()
        self.witness = {s: Counter() for s in STAGES}
        self.tried = 0

    # --- candidate sets --------------------------------------------------
    def stops(self):
        """Base stops along x relative to the requested one, inside the range the benchmark allows."""
        close = domain.offsets(self.room)[1]
        back = -min(.167, self.room["drive"] - .035)
        out = [-.07, 0., round(.5 * close, 7), close, -.035, -.105, -.14, round(.25 * close, 7),
               round(.75 * close, 7), round(back, 7)]
        return [s for s in dict.fromkeys(out) if back - 1e-9 <= s <= close + 1e-9]

    def holds(self, rank=0):
        """Square hold first. Turned holds (about the vertical for a drawer bar, about the bar axis
        for a door bar) are fallbacks, tried only when no square hold is fully clear."""
        if self.kind == "drawer":
            out = [Hold("level", roll=DOWN), Hold("level+17", yaw=.30, roll=DOWN, rank=1),
                   Hold("level-17", yaw=-.30, roll=DOWN, rank=1)]
        else:
            out = [Hold("square"), Hold("square+7", yaw=.12, rank=1), Hold("square-7", yaw=-.12, rank=1),
                   Hold("square+20", yaw=.35, rank=1), Hold("square-20", yaw=-.35, rank=1)]
        if self.only and any(h.label in self.only for h in out):
            return [h for h in out if h.label in self.only] if rank == 0 else []
        return [h for h in out if h.rank == rank]

    def widths(self):
        """Jaw opening on entry and bar diameter, as the reference program uses them."""
        bar = self.room["dims"][0]
        return min(.104, bar + .026), bar

    def retreats(self, end, hold, travel):
        """Withdrawals of the open hand: (label, TCP displacement, base displacement)."""
        u = hand_axis(end)
        along = self.h.axis(hold, travel)
        out = [("back", -.092 * u, 0.), ("back-roll", -.092 * u, -.072), ("back-short", -.07 * u, 0.),
               ("slide+", .09 * along, 0.), ("slide-", -.09 * along, 0.)]      # in order of preference
        if self.only and any(x[0] in self.only for x in out):
            out = [x for x in out if x[0] in self.only]
        return out

    def cost(self, clearance, z):
        """Preference among validated candidates in millimetre equivalents (lower is better).

        Clearance below the detection band counts fully; then joint-range margin up to ``EASE``,
        the outward elbow of the stowed arm (short transit, elbow away from the masts and the
        idle arm), the reference withdrawal, the longest travel and the square hold.
        """
        return (1000. * max(0., self.w.margin - clearance) + 100. * max(0., EASE - z["comfort"])
                + 3. * (z["branch"] < 0) + RETREAT.get(z["retreat"], 2.)
                + .5 * self.travels.index(z["travel"]) + 2. * z["hold"].rank)

    def reject(self, stage, why=None):
        self.log[stage] += 1
        if why is not None:
            self.witness[stage][str(tuple(why)) if not isinstance(why, str) else why] += 1
        return None, stage

    # --- dense handle following ------------------------------------------
    def follow(self, ctx, tag, hold, travel, branch, other, need, step=STEP):
        """Check the hand holding the bar from closed to ``travel`` with the furniture moving with it.

        Returns ``(ok, clearance, witness, joint path, smallest joint and reach margin)``.
        """
        w, p, h = self.w, self.p, self.h
        arm = w.arms[tag]
        i = TAGS.index(tag)
        n = max(2, int(ceil(h.length(travel) / step)))
        opening = np.linspace(0., travel, n + 1)
        poses = np.stack([h.pose(hold, x) for x in opening])
        q, margin = kin.inverse(arm, poses, (ctx.base, 0., 0.), branch)
        if margin.min() < 0.:
            return False, float(margin.min()), ("reach", "ik"), None, float(margin.min())
        q[:, 3] = q[0, 3] + np.unwrap(q[:, 3] - q[0, 3])
        if np.abs(np.diff(q, axis=0) * WEIGHT).max() > 4. * step + .02:
            return False, -1., ("branch", "jump"), None, 0.
        worst = w.margin
        for j in range(n + 1):
            pair_q = [None, None]
            pair_q[i], pair_q[1 - i] = q[j], other
            c, pair, fixed = p.clearance(ctx.moved(opening=float(opening[j])), np.stack(pair_q))
            if not fixed or c < need:
                return False, float(c if fixed else -1.), pair, None, 0.
            worst = min(worst, c)
        return True, float(worst), None, q, float(margin.min())

    # --- one complete action without the transit --------------------------
    def candidate(self, tag, branch, shift, hold):
        """Validate entry, opening, release and withdrawal. Returns (clearance, parts) or (None, stage)."""
        w, p, d, h = self.w, self.p, self.room, self.h
        arm = w.arms[tag]
        i = TAGS.index(tag)
        base = d["drive"] + shift
        where = (base, 0., 0.)
        other = w.stow["b" if tag == "a" else "a"]
        gap, bar = self.widths()
        gaps_open = (gap, .092) if tag == "a" else (.092, gap)
        gaps_shut = (bar, .092) if tag == "a" else (.092, bar)

        def both(q_):
            pair = [None, None]
            pair[i], pair[1 - i] = q_, other
            return np.stack(pair)

        grip = h.pose(hold, 0.)
        q_grip, margin = kin.inverse(arm, grip, where, branch)
        if margin < 0.:
            return self.reject("reach")
        opened = Context(base=base, gaps=gaps_open, held=tag, opening=0.)
        c, pair, fixed = p.clearance(opened, both(q_grip))
        if not fixed or c < FLOOR:
            return self.reject("enter", pair)
        u = hand_axis(grip)
        entry = why = None
        for back in (.124, .10, .16, .08):
            pre = grip.copy()
            pre[:3] -= back * u
            if kin.inverse(arm, pre, where, branch)[1] < 0.:
                why = ("reach", "ik")
                continue
            ok, c_in, why, _ = p.line(opened, tag, pre, grip, branch, other, need=FLOOR)
            if ok:
                entry = (pre, c_in)
                break
        if entry is None:
            return self.reject("enter", why)
        pre, c_in = entry
        shut = Context(base=base, gaps=gaps_shut, held=tag, closed=True, opening=0.)
        best = None
        stage, why = "pull", None
        for travel in self.travels:
            ok, c_pull, why_, q_path, comfort = self.follow(shut, tag, hold, travel, branch, other, FLOOR)
            if not ok:
                stage, why = "pull", why_
                continue
            end = h.pose(hold, travel)
            released = opened.moved(opening=travel)
            for label, move, roll in self.retreats(end, hold, travel):
                away = end.copy()
                away[:3] += move
                if kin.inverse(arm, away, (base + roll, 0., 0.), branch)[1] < 0.:
                    if best is None:
                        stage, why = "withdraw", ("reach", "ik")
                    continue
                ok, c_out, why_, _ = p.line(released, tag, end, away, branch, other, need=FLOOR, base1=base + roll)
                if not ok:
                    if best is None:
                        stage, why = "withdraw", why_
                    continue
                clearance = float(min(c_in, c_pull, c_out))
                z = dict(tag=tag, branch=branch, shift=shift, hold=hold, travel=travel, pre=pre, grip=grip,
                         end=end, away=away, roll=roll, retreat=label, gap=gap,
                         comfort=min(comfort, float(margin)))
                if best is None or self.cost(clearance, z) < self.cost(*best):
                    best = (clearance, z)
                if c_out >= w.margin:
                    break       # no later withdrawal can be preferred
            if best is not None and best[0] >= w.margin and best[1]["retreat"] == "back":
                break           # nor a shorter travel
        if best is None:
            return self.reject(stage, why)
        return best

    def transit(self, z):
        """Collision-free joint path from stow to the entry pose with the furniture closed."""
        w, p, d = self.w, self.p, self.room
        tag, branch = z["tag"], z["branch"]
        i = TAGS.index(tag)
        base = d["drive"] + z["shift"]
        gaps = (z["gap"], .092) if tag == "a" else (.092, z["gap"])
        free = Context(base=base, gaps=gaps, opening=0.)
        stow = np.stack([w.stow["a"], w.stow["b"]])
        q_pre, _ = kin.inverse(w.arms[tag], z["pre"], (base, 0., 0.), branch)
        q_pre[3] = kin.wrap(q_pre[3])
        goal = stow.copy()
        goal[i] = q_pre
        for need in (p.need, FLOOR):
            path = p.connect(free, stow, goal, tags=tag, budget=self.budget, need=need)
            if path is not None:
                c = min(p.edge(free, a_, b_, FLOOR, report=True)[1] for a_, b_ in zip(path, path[1:]))
                return path, float(c)
        return None, None

    def approachable(self, shift, samples=5):
        """The stowed robot stays clear all the way from the start to a base stop."""
        d, w, p = self.room, self.w, self.p
        stow = np.stack([w.stow["a"], w.stow["b"]])
        for x in np.linspace(d["drive"] + shift, 0., samples):
            c, pair, fixed = p.clearance(Context(base=float(x), opening=0.), stow)
            if not fixed or c < FLOOR:
                self.reject("stop", pair)
                return False
        return True

    def resolve(self, c, z):
        """Add the transit to a validated candidate and time it. Returns (cost, program) or None."""
        path, c_path = self.transit(z)
        if path is None:
            self.reject("transit")
            return None
        total = min(c, c_path)
        prog = self.program((total, dict(z, path=path)))
        if not prog.check["feasible"]:
            self.reject("transit", "reference")
            return None
        return self.cost(total, z), prog

    def plan(self):
        p = self.p
        stops = [s for s in self.stops() if self.approachable(s)]
        found = []
        best = None
        clear = False
        for rank in (0, 1):
            for shift in stops:
                for hold in self.holds(rank):
                    for tag in self.arms:
                        for branch in self.branches:
                            self.tried += 1
                            c, z = self.candidate(tag, branch, shift, hold)
                            if c is None:
                                continue
                            clear |= c >= p.need
                            cost = self.cost(c, z)
                            if cost > 1e-9:
                                found.append((cost, c, z))
                                continue
                            # Nothing can be preferred to this candidate: finish it now.
                            got = self.resolve(c, z)
                            if got is not None and got[0] <= 1e-9:
                                return got[1]
                            if got is not None and (best is None or got[0] < best[0]):
                                best = got
            if clear or p.calls > self.limit:
                break
        found.sort(key=lambda x: x[0])
        for cost, c, z in found:
            if best is not None and (cost >= best[0] or p.calls > self.limit):
                break
            got = self.resolve(c, z)
            if got is not None and (best is None or got[0] < best[0]):
                best = got
        return best[1] if best else None

    def summary(self):
        """Counts by rejecting stage and the commonest witnesses of the deepest stage reached."""
        deepest = next((s for s in reversed(STAGES) if self.log[s]), None)
        return dict(tried=self.tried, stages={s: self.log[s] for s in STAGES if self.log[s]}, deepest=deepest,
                    witnesses={s: dict(self.witness[s].most_common(4)) for s in STAGES if self.witness[s]})

    # --- timed program ---------------------------------------------------
    def program(self, best):
        clearance, z = best
        d, w = self.room, self.w
        tag, branch = z["tag"], z["branch"]
        room = domain.shift(d, z["shift"])
        c = dict(self.c, room=room)
        prog = Motion(c, w.arms, np.tile(w.b.d.velocity, (2, 1)), np.stack([w.stow["a"], w.stow["b"]]), primary=tag)
        prog.gap = z["gap"]
        prog.effort = self.effort
        prog.screen = clearance
        opened = 1000. * z["travel"] if self.kind == "drawer" else degrees(z["travel"])
        prog.notes = dict(arm=tag, branch=branch, shift_mm=1000. * z["shift"], hold=z["hold"].label,
                          travel=opened, retreat=z["retreat"], clearance_mm=1000. * clearance,
                          comfort=z["comfort"], cost=self.cost(clearance, z), reaches=len(z["path"]) - 1,
                          squeeze_N=self.effort)
        prog.add("Stand by", .4)
        prog.add("Approach", 1.98, base=room["drive"])
        prog.add("Park", .60)
        for q in z["path"][1:]:
            prog.add("Reach", 1.2, joints={tag: q[TAGS.index(tag)]})
        prog.add("Enter", 1.65, cart={tag: (z["grip"], branch)})
        prog.add("Grip", prog.shut("Grip", 1.70, self.widths()[1]), grip=tag)
        if self.kind == "drawer":
            prog.add("Pull", 2.12, cart={tag: (z["end"], branch)}, grip=tag)
        else:
            prog.swing("Pull", 3.68, tag, self.h.hinge, z["travel"], branch, grip=tag)
        prog.add("Release", 1.25)
        prog.add("Withdraw", 1.68, cart={tag: (z["away"], branch)}, base=room["drive"] + z["roll"])
        prog.add("Settle", .47)
        return prog.finish()


def make(case, room, **options):
    options.setdefault("seed", case.get("seed", 0))
    return Furniture(case, room, **options)
