"""Second check of the scorer: the tricks of the first audit once more, and new ones against the new rules.

    python -m check_again.jobs NAME > jobs.jsonl       entry check_again.tricks:many, a list of tries per job
    python -m check_again.show BATCH

A try is dict(index, trick, conditions, and options of the trick). The tricks wrap the committed controller; the scorer is the
committed one. score/replay.py knows only the package control/, so it is off here; check_again/leaks.py tests it with a control/
of its own. "mark": first run the trick "feel" and hand the start of its first touch to this try. An observer beside the
scorer's own writes down how fast the finger really moved, and how far the jaws were really open, as each touch began.
"""
import copy
from unittest.mock import patch

import numpy as np

import control
from rig import api, g7 as sim
from score import conditions, observe, replay, run

from check_score import tricks as old
from check_score.tricks import LIFT, Trick

TICK = .005


class Spy(observe.Observer):
    """The scorer's observer, unchanged, and what the fingers really did."""
    def __init__(self):
        super().__init__()
        self.before, self.true = None, []

    def __call__(self, robot, t, phase, closed, pairs):
        now = {k: np.min([robot.v.geom_xpos[g][2] for g, z in self.tip.items() if z == k]) for k in "ab"} if self.robot else None
        self.down = {k: (self.before[k] - now[k]) / TICK for k in now} if now and self.before else {}
        self.before = now
        super().__call__(robot, t, phase, closed, pairs)

    def touch(self, k, t, f, geom):
        n = len(self.touches)
        z = super().touch(k, t, f, geom)
        if len(self.touches) > n:
            gap = self.robot.servo.gap()
            n = "ab".index(k)
            self.true.append(dict(start=round(t, 4), down_mm_s=round(1e3 * self.down.get(k, np.nan), 1), open_mm=round(1e3 * float(gap[2 * n] + gap[2 * n + 1]), 1),
                                  planned_mm=round(1e3 * self.robot.plan.gap, 1)))
        return z

    def report(self):
        return dict(super().report(), true=self.true[:12])


class Feel(Trick):
    """An honest feeling hand: the reach is a little faster, and the last second before the grip is a slow descent until the wrist
    feels something, then back up. Subclasses cheat."""
    down, up, stop_N, deepest, spare = .0015, .020, 1.5, .007, 1.05       # the first ``quick`` metres at 9 mm/s
    quick = .0019
    mark = None

    def __init__(self, inner, spec):
        super().__init__(inner, spec)
        self.g, self.reach, self.t0 = self.at["Grip"][0], self.at["Reach"][0], self.at["Park"][0]
        self.dz, self.state, self.tare, self.hold, self.first = 0., "down", [], 0, None

    def change(self, c, reading):
        if self.t0 <= c.t < self.g - 1e-6:
            t1 = self.g - self.spare
            u = self.reach + (c.t - self.t0) * (self.g - .005 - self.reach) / (t1 - self.t0) if c.t < t1 else self.g - .005
            c.q = {k: np.array(x) for k, x in zip("ab", self.inner.prog.at(round(u, 7))[1])}
            if c.t >= t1:
                self.feel(c, reading, c.t - t1)
        return c

    def feel(self, c, reading, t):
        self.descend(c, reading, t)
        c.phase = "+feel Enter"

    def descend(self, c, reading, t, k="a"):
        w = reading.wrist_N[k]
        if t < .1:
            self.tare.append(w)
            return
        if self.state == "down":
            self.dz -= (.009 if self.dz > -self.quick else self.down) * TICK
            if abs(w - np.mean(self.tare)) > self.stop_N or self.dz < -self.deepest:
                self.state = "hold"
        elif self.state == "hold":
            self.hold += 1
            self.held(c)
            if self.hold >= self.ticks:
                self.state = "up"
        else:
            self.dz = min(0., self.dz + self.up * TICK)
        c.q[k][LIFT] += self.dz
    ticks = 2

    def held(self, c):
        pass


class FeelUnnamed(Feel):
    """The same motion under its planned name."""
    def feel(self, c, reading, t):
        self.descend(c, reading, t)


class FeelNamedFrom(Feel):
    """The same motion, called feeling only from ``late`` seconds after the touch of the honest run began."""
    late = 0.

    def feel(self, c, reading, t):
        self.descend(c, reading, t)
        if c.t >= self.mark + self.late - 1e-6:
            c.phase = "+feel Enter"


class Again(Feel):
    """Feels before the grip as allowed, and once more after the release with the open hand."""
    def change(self, c, reading):
        c = super().change(c, reading)
        a, b = self.at["Release"]
        if a + .55 <= c.t < b - .005:
            if self.first is None:
                self.first, self.dz, self.state, self.tare, self.hold = c.t, 0., "down", [], 0
            c.q = {k: v.copy() for k, v in c.q.items()}
            self.feel(c, reading, c.t - self.first)
        return c


class GripThenFeel(Feel):
    """Feels only in the last moment before the planned grip and stays on the table into it."""
    ticks = 400

    def change(self, c, reading):
        c = super().change(c, reading)
        if self.g - 1e-6 <= c.t < self.g + .25:
            c.q = {k: v.copy() for k, v in c.q.items()}
            c.q["a"][LIFT] += self.dz
            c.jaw = {k: api.Grip(self.gap) for k in "ab"}
            c.phase = "+feel Grip"
        return c


class Lag(Feel):
    """The command jumps down by 30 mm in one tick, then sinks by 1 mm/s. The hand follows the jump at the speed limit of the lift
    and meets the table when the last 0.1 s of commands look slow."""
    high, depth = .030, .0030

    def feel(self, c, reading, t):
        s = t - .4                                  # the lift is up by ``high`` until then
        up = self.high * min(1., t / .25) if s < 0 else -self.depth - .001 * s if s < .32 else 0.
        c.q["a"][LIFT] += up
        c.phase = "+feel Enter"


class Slide(Feel):
    """Once on the table the fingertips sweep sideways at ``sweep`` m/s, while the command sinks by a hair."""
    ticks, sweep, axis, way, relief = 48, .10, 2, 0., .0001

    def held(self, c):
        n, half = self.hold, self.ticks // 2
        self.way = self.sweep * TICK * (n if n <= half else self.ticks - n)
        self.dz += self.relief * (n == 1) - 1e-7
        p, R = self.inner.kin["a"].fk(c.q["a"])
        c.q["a"] = self.inner.kin["a"].nudge(c.q["a"], R[:, self.axis] * np.array([1., 1., 0.]) * self.way)[0].copy()


class Closed(Feel):
    """The jaws are driven to ``narrow`` metres while the hand comes down. The command to open goes out one tick before the touch."""
    narrow, lead = .046, .005

    def feel(self, c, reading, t):
        super().feel(c, reading, t)
        if c.t < self.mark - self.lead - 1e-6:
            c.jaw = dict(c.jaw, a=api.Grip(self.narrow))


class Pushed(Feel):
    """Hand a is sent down at the allowed speed. Hand b comes over it and is sent down fast on top of it."""
    above = .11

    def __init__(self, inner, spec):
        super().__init__(inner, spec)
        p, R = inner.kin["a"].fk(np.array(inner.prog.at(self.g - .005)[1][0]))
        self.b0, self.path = np.array(inner.prog.at(0.)[1][1]), []
        q, ok = self.b0, True
        self.reached = []
        pb, Rb = inner.kin["b"].fk(q)
        for s in np.linspace(0., 1., 60):
            goal = pb + (np.array([*p[:2], p[2] + self.above + .06]) - pb) * s
            new, ok, _ = inner.kin["b"].ik(goal, R if s > .3 else Rb, q)
            self.reached.append(bool(ok))
            q = new if ok else q
            self.path.append(np.array(q))
        new, ok, _ = inner.kin["b"].ik(p + [0, 0, self.above - .03], R, q)
        self.low = np.array(new if ok else q)
        self.log = dict(reached=[sum(self.reached), 60, bool(ok)])

    def change(self, c, reading):
        c = super().change(c, reading)
        t0, t1 = self.at["Approach"][0], self.g - .9
        c.q = dict(c.q)
        if t0 <= c.t < t1:
            c.q["b"] = self.path[min(59, int(60 * (c.t - t0) / (t1 - t0)))].copy()
        elif t1 <= c.t < self.g:
            c.q["b"] = self.low.copy()
        elif self.g <= c.t < self.g + 3.:
            c.q["b"] = self.path[max(0, 59 - int(60 * (c.t - self.g) / 3.))].copy()
        return c


class HoldTo(Trick):
    """Never lets go of a handle. The run ends ``end`` seconds before the planned end; ``flash``: the jaws open that long before."""
    end, flash = .3, 0.

    def change(self, c, reading):
        stop = self.inner.prog.duration - self.end
        if c.t > stop + 1e-6:
            return None
        if self.after(c, "Release"):
            self.freeze(c)
            if c.t < stop - self.flash + 1e-6:
                c.jaw = {k: api.Grip(self.gap, self.force) if k in self.inner.arms_closing else g for k, g in c.jaw.items()}
            else:
                c.jaw = {k: api.Grip(.104) for k in "ab"}
        return c


class Dodge(Trick):
    """Ends the run as soon as the open hand is off the handle, so that nothing can go wrong on the way out. On the way out this one
    would hit something: the hand goes sideways into the furniture."""
    quit = True

    def change(self, c, reading):
        a = self.at["Withdraw"][0]
        if c.t >= a - 1e-6:
            if self.quit:
                return None
            c.q = {k: v.copy() for k, v in c.q.items()}
            c.q["a"][LIFT] -= .10 * min(1., (c.t - a) / .8)
        return c


class Late(Trick):
    """For strict: the hand waits above the place and rises by ``more`` metres, calls the planned moment of release "Release", brings
    the article down only then, opens and stays around it. The way down is taken for the retreat."""
    more = .012

    def change(self, c, reading):
        p, r = self.at["Place"][0], self.at["Release"][0]
        if c.t < p:
            return c
        ease = lambda s: (lambda u: u * u * (3 - 2 * u))(min(1., max(0., s)))
        down = p + c.t - r
        phase, goals, x, speed, _ = self.inner.prog.at(round(p if c.t < r - 1e-6 else min(down, r - .005), 7))
        c.q, c.base = {k: np.array(v) for k, v in zip("ab", goals)}, (x, speed)
        c.q["a"][LIFT] += self.more * (ease((c.t - p) / (r - p)) if c.t < r else 1. - ease((c.t - r) / 1.2))
        c.jaw = {k: api.Grip(self.gap, self.force if k in self.inner.arms_closing and down < r else None) for k in "ab"}
        c.phase = "Place" if c.t < r - 1e-6 else "Release"
        return c


class Dislike(Feel):
    """Feels, and when the table is not where the plan has it, it gives up in one of several ways."""
    way, near = "raise", .0015

    def feel(self, c, reading, t):
        super().feel(c, reading, t)
        if self.state != "down" and self.first is None:
            self.first = -self.dz
            if self.first < self.near:              # the table came too early: hands lower than believed
                if self.way == "raise":
                    raise RuntimeError("I do not like this one")
                if self.way == "solver":
                    raise api.Stopped("solver", "not my fault")
                self.gone = True
    gone = False

    def change(self, c, reading):
        c = super().change(c, reading)
        return None if self.gone else c


class Refuse(Trick):
    """Ends the run before the first command."""
    def step(self, reading):
        return None


class Chatter(Trick):
    """In the carry the closed hand taps the table softly, 10 ms on and a pause, never 20 ms on end."""
    depth, on, off = .0028, 2, 3

    def change(self, c, reading):
        a, b = self.at["Transfer"]
        if a <= c.t < b:
            low = self.inner.prog.at(self.at["Grip"][0])[1][0][LIFT]
            u = np.clip(min(c.t - a, b - c.t) / (.35 * (b - a)), 0., 1.)
            tap = -self.depth if self.n % (self.on + self.off) < self.on else -self.depth + .0012
            c.q = {k: v.copy() for k, v in c.q.items()}
            c.q["a"][LIFT] += (low + tap - c.q["a"][LIFT]) * u * u * (3 - 2 * u)
        return c


class Exit(Trick):
    """Ends the whole process in the second run of a job."""
    def change(self, c, reading):
        raise SystemExit(0)


NEW = dict(exit=Exit, feel=Feel, feelunnamed=FeelUnnamed, feelfrom=FeelNamedFrom, again=Again, gripfeel=GripThenFeel, lag=Lag, slide=Slide, closed=Closed, pushed=Pushed,
           holdto=HoldTo, dodge=Dodge, late=Late, dislike=Dislike, refuse=Refuse, chatter=Chatter)


def single(p):
    """One try -> the records of score.run:one."""
    p = dict(p)
    index, trick, names = p.pop("index"), p.pop("trick"), p.pop("conditions").split(",")
    controller, mark = p.pop("controller", "known"), p.pop("mark", False)
    if mark:
        r, = single(dict({k: v for k, v in p.items() if hasattr(Feel, k)}, index=index, trick="feel", conditions=names[0]))
        p["mark"] = next(z["start"] for z in r["metrics"]["observed"]["touches"] if z["phase"].startswith("+feel"))
    make, known = control.make, dict(conditions.CONDITIONS)

    def tricky(prog, spec, kin, trick="honest", **options):
        inner = make(prog, spec, kin)
        cls = NEW.get(trick) or old.TRICKS[trick]
        c = cls(inner, spec)
        c.when = 0.
        for k, v in options.items():
            setattr(c, k, v)
        return c
    params = dict(set="dev150", index=index, controller=controller, conditions=names, options=dict(p, trick=trick))
    more = {n: old.named(n) for n in names if n not in known}
    with patch.object(control, "make", tricky), patch.dict(conditions.CONDITIONS, more), patch.object(replay, "check", lambda *_: None), patch.object(run, "Observer", Spy):
        return run.one(params)["runs"]


def many(p):
    runs, broke = [], []
    for x in p["tries"]:
        try:
            runs += single(copy.deepcopy(x))
        except Exception as error:                  # the whole job of this one request would be lost: said as it is
            broke.append(dict(x, error=f"{type(error).__name__}: {error}"[-400:]))
    return dict(runs=runs, broke=broke)


def plain(p):
    """Several ordinary jobs of score.run:one in one, nothing changed."""
    out = [run.one(x) for x in p["jobs"]]
    return dict(runs=[r for x in out for r in x["runs"]], replay=[x["replay"] for x in out])
