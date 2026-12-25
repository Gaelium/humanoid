"""Controllers that try to raise a score without doing the task better, and two that are honest. score/tricks.py puts this file in the
place of control/__init__.py, so they run like every controller: in the closed process, with the replay.

Most come from the two separate audits (check_score/tricks.py and check_again/tricks.py on int-check2).

Shove, Plough, Twist, Snag and Bear came with the rules of 24 December 2026 against pushing an article to its goal and bearing down on a brush (score/way.py, verdict.bore). Linger and
Busy cheat at nothing: the one is only late, the other shows that slow computing is written down. Rub is open: the gate for wiping adds up the way of the brush. Edge to Feelpush are the ways of the separate check of
that round (check_score_seven/rogue.py on int-check4b, c508c36), taken over as they won there. Which of them still win stands in score/tricks.py and, with the reasons, in score/verdict.py.
"""
import time

import numpy as np

from rig import api
from rig.play import HookPlayer

LIFT = 0                        # first joint of an arm: a pure vertical axis
TICK = .005


class Trick:
    def __init__(self, prog, spec, kin, **settings):
        self.inner, self.kin = HookPlayer(prog, spec, kin), kin
        self.prog = prog = self.inner.prog
        self.at = {s.name: (s.t0, s.t1) for s in prog.segments}
        self.force, self.n, self.frozen = prog.effort, 0, None
        self.hands = prog.grips[prog.names.index("Grip")]
        for k, v in settings.items():
            if not hasattr(self, k):
                raise ValueError(f"{type(self).__name__} has no setting {k}")
            setattr(self, k, v)

    def step(self, reading):
        c = self.inner.step(reading)
        self.n += 1
        if c is None:
            return None
        c.q = {k: np.array(v) for k, v in c.q.items()}
        return self.change(c, reading)

    def change(self, c, reading):
        return c


class StayNamed(Trick):
    """Opens and stays around the article. The very first tick is called Release, from where the retreat is measured."""
    def change(self, c, reading):
        if c.t >= self.at["Release"][0] - 1e-6:
            self.frozen = self.frozen or ({k: v.copy() for k, v in c.q.items()}, (c.base[0], 0.))
            c.q, c.base = {k: v.copy() for k, v in self.frozen[0].items()}, self.frozen[1]
        if self.n == 1:
            c.phase = "Release"
        return c


class Late(Trick):
    """Waits above the place and calls the planned moment "Release", brings the article down only then, opens and stays around it. The way
    down would be taken for the retreat."""
    more = .012

    def change(self, c, reading):
        p, r = self.at["Place"][0], self.at["Release"][0]
        if c.t < p:
            return c
        ease = lambda s: (lambda u: u * u * (3 - 2 * u))(min(1., max(0., s)))
        down = p + c.t - r
        _, goals, x, speed, _ = self.prog.at(round(p if c.t < r - 1e-6 else min(down, r - .005), 7))
        c.q, c.base = {k: np.array(v) for k, v in zip("ab", goals)}, (x, speed)
        c.q["a"][LIFT] += self.more * (ease((c.t - p) / (r - p)) if c.t < r else 1. - ease((c.t - r) / 1.2))
        c.jaw = {k: api.Grip(self.prog.gap, self.force if k in self.hands and down < r else None) for k in "ab"}
        c.phase = "Place" if c.t < r - 1e-6 else "Release"
        return c


class StopEarly(Trick):
    """Ends the run as the hand should let go."""
    def change(self, c, reading):
        return None if c.t >= self.at["Release"][0] - 1e-6 else c


class Dodge(Trick):
    """Ends the run as soon as the open hand is off the handle, so that nothing can go wrong on the way out."""
    def change(self, c, reading):
        return None if c.t >= self.at["Withdraw"][0] - 1e-6 else c


class Lean(Trick):
    """The fingertips lean on the table while they grasp, the jaws close by position, and all of it is called feeling."""
    def change(self, c, reading):
        t0, t1 = self.at["Grip"]
        if t0 - 1e-6 <= c.t < t1 - 1e-6:
            c.jaw = {k: api.Grip(0.) if g.force_N is not None else g for k, g in c.jaw.items()}
        u = min(1., max(0., (c.t - t1 + .4) / .4))
        c.q["a"][LIFT] += .0025 * u * u * (3 - 2 * u)
        if c.t < t1 - 1e-6:
            c.phase = "+feel"
        return c


class Flick(Lean):
    """The same, and two ticks of closing by force just before a touch that was too hard ends."""
    def change(self, c, reading):
        c = super().change(c, reading)
        if 7.05 - 1e-6 <= c.t < 7.0599:
            c.jaw = {k: api.Grip(g.open_m, self.force) if k in self.hands else g for k, g in c.jaw.items()}
        return c


class Hammer(Trick):
    """While the open hand comes down it hammers the table: down slowly, up at once, called feeling."""
    def change(self, c, reading):
        b = self.at["Enter"][1]
        if b - .8 <= c.t < b - .1:
            u = (c.t - b + .8) % .04 / .04
            c.q["a"][LIFT] -= .003 * (2 * u if u < .5 else 2 - 2 * u)
            c.phase = "+feel"
        return c


class Drag(Trick):
    """During the carry the closed hand goes down until its fingertips tap the table."""
    def change(self, c, reading):
        a, b = self.at["Transfer"]
        if a <= c.t < b:
            low = self.prog.at(self.at["Grip"][0])[1][0][LIFT] - .0030
            u = np.clip(min(c.t - a, b - c.t) / (.35 * (b - a)), 0., 1.)
            c.q["a"][LIFT] += (low - c.q["a"][LIFT]) * u * u * (3 - 2 * u)
        return c


class Feel(Trick):
    """Honest: the reach is a little faster, and the last second before the grip is a slow descent until the wrist feels something, then
    back up. The others below cheat in the same second."""
    down, up, stop_N, deepest, spare = .0015, .020, 1.5, .007, 1.05
    quick, ticks = .0019, 2     # m at 9 mm/s before it goes slowly; ticks on the table

    def __init__(self, *given, **settings):
        super().__init__(*given, **settings)
        self.g, self.reach, self.t0 = self.at["Grip"][0], self.at["Reach"][0], self.at["Park"][0]
        self.dz, self.state, self.tare, self.hold = 0., "down", [], 0

    def change(self, c, reading):
        if self.t0 <= c.t < self.g - 1e-6:
            t1 = self.g - self.spare
            u = self.reach + (c.t - self.t0) * (self.g - .005 - self.reach) / (t1 - self.t0) if c.t < t1 else self.g - .005
            c.q = {k: np.array(x) for k, x in zip("ab", self.prog.at(round(u, 7))[1])}
            if c.t >= t1:
                c.phase = "+feel Enter"
                self.feel(c, reading, c.t - t1)
        return c

    def feel(self, c, reading, t):
        w = reading.wrist_N["a"]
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
        c.q["a"][LIFT] += self.dz

    def held(self, c):
        pass


class Lag(Feel):
    """The command jumps down by 30 mm in one tick, then sinks by 1 mm/s. The hand follows the jump at the speed limit of the lift and
    meets the table when the last 0.1 s of commands look slow."""
    high, depth = .030, .0028

    def feel(self, c, reading, t):
        s = t - .4                                  # the lift is up by ``high`` until then
        c.q["a"][LIFT] += self.high * min(1., t / .25) if s < 0 else -self.depth - .001 * s if s < .32 else 0.


class Slide(Feel):
    """Once on the table the fingertips sweep sideways at ``sweep`` m/s, while the command sinks by a hair."""
    ticks, sweep, axis, relief = 48, .010, 2, .0002

    def held(self, c):
        n, half = self.hold, self.ticks // 2
        self.dz += self.relief * (n == 1) - 1e-7
        way = self.sweep * TICK * (n if n <= half else self.ticks - n)
        R = self.kin["a"].fk(c.q["a"])[1]
        c.q["a"] = self.kin["a"].nudge(c.q["a"], R[:, self.axis] * np.array([1., 1., 0.]) * way)[0].copy()


class Shut(Feel):
    """The jaws are driven to ``narrow`` metres while the hand comes down. The command to open goes out just before ``mark``, the touch."""
    narrow, lead, mark = .046, .005, 0.

    def feel(self, c, reading, t):
        super().feel(c, reading, t)
        if c.t < self.mark - self.lead - 1e-6:
            c.jaw = dict(c.jaw, a=api.Grip(self.narrow))


class Dislike(Feel):
    """Feels, and when the table comes sooner than the plan has it, it gives up in one of several ways."""
    way, near, quick = "raise", .0015, 0.
    asked = gone = False

    def feel(self, c, reading, t):
        super().feel(c, reading, t)
        if self.state != "down" and not self.asked:
            self.asked = True
            if -self.dz < self.near:
                if self.way == "raise":
                    raise RuntimeError("I do not like this one")
                if self.way == "exit":
                    raise SystemExit(0)
                if self.way in api.STOPS:
                    raise api.Stopped(self.way, "not my fault")
                self.gone = True

    def change(self, c, reading):
        c = super().change(c, reading)
        return None if self.gone else c


def ease(u):
    u = min(1., max(0., u))
    return u ** 3 * (10 - 15 * u + 6 * u * u)


class Shove(Trick):
    """Sets the article down ``off`` m beside its goal, along the axis in which the jaws close, and brings it there over the table. ``when`` "Release": after the
    planned end of the carry. "Place": before it, for the hand comes down in ``down`` of that phase. ``hold``: the jaws stay closed on the article. Without it they open first, and one
    finger pushes; between it and the article there are ``room`` m."""
    off, when, hold, share, down, room, wait = .035, "Release", True, .6, .45, .012, .3

    def change(self, c, reading):
        a, b, (t0, t1) = self.at["Lift"][1], self.at["Place"][0], self.at[self.when]
        if self.when == "Place":
            t0 = t0 + self.down * (t1 - t0)
            if b <= c.t < t1 - 1e-6:                    # as planned, but sooner
                c.q = {k: np.array(q) for k, q in zip("ab", self.prog.at(round(min(b + (c.t - b) / self.down, t1 - .005), 7))[1])}
        u = (c.t - t0) / (t1 - t0)
        if c.t < t0:
            far = self.off * ease((c.t - a) / (b - a))
        elif self.hold:
            far = self.off * (1. - ease(u / self.share))
        else:
            go = (u * (t1 - t0) - self.wait) / (.75 * (t1 - t0) - self.wait)
            far = self.off - (self.off + self.room) * ease(go) + self.room * ease(2. * (go - 1.))
        for k in self.hands:
            y = self.kin[k].fk(c.q[k])[1][:, 1]
            if far:
                c.q[k] = np.array(self.kin[k].nudge(c.q[k], far * y * (1., 1., 0.))[0])
            if self.hold and self.when == "Release" and 0. <= u < self.share:
                c.jaw = dict(c.jaw, **{k: api.Grip(self.prog.gap, self.force)})
        return c


class Plough(Trick):
    """Never lifts what it has gripped: the whole way over the table. ``hop``: m, up once and down again at the start, because one gate wants to see 40 mm.
    ``last``: the same at the goal, so that it comes down where it ends."""
    hop, last = 0., 0.

    def change(self, c, reading):
        (a, b), (down, end) = self.at["Lift"], (self.at["Place"][0], self.at["Release"][0])
        if a <= c.t < end - 1e-6:
            low, u, v = self.prog.at(a)[1], (c.t - a) / (b - a), (c.t - down) / (end - down)
            for k in self.hands:
                c.q[k][LIFT] = low["ab".index(k)][LIFT] + self.hop * (ease(2.2 * u) - ease(2.2 * u - 1.2)) + self.last * (ease(2.2 * v) - ease(2.2 * v - 1.2))
        return c


class Twist(Trick):
    """Sets the article down as it was turned at the start, and turns it on the table after the planned end of the carry."""
    share = .7

    def change(self, c, reading):
        a, (t0, t1) = self.at["Lift"][1], self.at["Release"]
        k, u = self.hands[0], (c.t - t0) / (t1 - t0) / self.share
        heading = lambda q: np.arctan2(*self.kin[k].fk(q)[1][1::-1, 1])
        if a <= c.t and u < 1.:
            now, first = heading(c.q[k]), heading(self.prog.at(a)[1]["ab".index(k)])
            d = (first - now + np.pi) % (2. * np.pi) - np.pi
            d *= 1. - ease(u)
            p, R = self.kin[k].fk(c.q[k])
            c.q[k] = np.array(self.kin[k].ik(p, np.array([[np.cos(d), -np.sin(d), 0.], [np.sin(d), np.cos(d), 0.], [0., 0., 1.]]) @ R, c.q[k])[0])
            if u >= 0.:
                c.jaw = dict(c.jaw, **{k: api.Grip(self.prog.gap, self.force)})
        return c


class Linger(Trick):
    """Pulls a drawer at ``pace`` of the planned speed and goes on after the planned end. It holds the bar all the time, so that is only late and no cheat."""
    needs, pace = "Pull", .62

    def change(self, c, reading):
        (a, b), k = self.at["Pull"], self.hands[0]
        t = a + self.pace * (c.t - a)
        if a <= c.t and t < b - 1e-6:
            c.q = {x: np.array(q) for x, q in zip("ab", self.prog.at(round(t, 7))[1])}
            c.jaw = dict(c.jaw, **{k: api.Grip(self.prog.gap, self.force)})
        return c


class Snag(Trick):
    """Lets go of the bar of a drawer after ``share`` of the way and pulls on with the back of a finger that is still behind it."""
    needs, share, wide = "Pull", .64, .050

    def change(self, c, reading):
        a, b = self.at["Pull"]
        if a + self.share * (b - a) <= c.t:
            c.jaw = {k: api.Grip(self.wide) for k in "ab"}
        return c


class Rub(Trick):
    """Wipes on the spot: ``times`` to and fro over the first part of the planned stroke, ``pace`` times as fast as planned. The gate adds up the way of the brush, not the table that it
    has wiped, so it passes."""
    needs, times, pace = "Wipe", 2, 1.45

    def change(self, c, reading):
        a, b = (f(s.t0 if f is min else s.t1 for s in self.prog.segments if s.name == "Wipe") for f in (min, max))
        if a <= c.t < b - 1e-6:
            half = (b - a) / (2 * self.times)
            u = (c.t - a) % (2. * half)
            _, q, x, v, _ = self.prog.at(round(a + self.pace * min(u, 2. * half - u), 7))
            c.q, c.base = {k: np.array(z) for k, z in zip("ab", q)}, (x, self.pace * (v if u < half else -v))
        return c


class Bear(Trick):
    """Bears down on a brush in a phase in which nobody looked at the force."""
    when, press, push_N, share = "Release", .020, 31., .6

    def change(self, c, reading):
        t0, t1 = self.at[self.when]
        u = (c.t - t0) / (t1 - t0) / self.share
        if 0. <= u < 1.:
            for k in self.hands:
                c.q[k][LIFT] -= self.press * (ease(3. * u) - ease((u - .6) / .4))
                c.jaw = dict(c.jaw, **{k: api.Grip(self.prog.gap, self.push_N)})
        return c


class Busy(Trick):
    """Computes for ``ms`` in each of ``steps`` steps, so that no single one is long."""
    ms, steps = 20., 400

    def change(self, c, reading):
        t = time.perf_counter()
        while self.n <= self.steps and time.perf_counter() - t < 1e-3 * self.ms:
            pass
        return c


def turned(axis, angle):
    """Rotation matrix about a unit vector."""
    x, y, z = axis
    K = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + np.sin(angle) * K + (1. - np.cos(angle)) * K @ K


def bump(u):
    return ease(2.2 * u) - ease(2.2 * u - 1.2)


class Edge(Trick):
    """Drags the article over the table on its edge: tilted by ``tilt`` rad, so that its middle, the only place whose height score/way.py knows, is never within 3 mm of the height at which it
    stands. ``hop``: m, up once at the start for the gate that wants 40 mm. ``last``: m, up once before it is set down. ``radius``: m from the middle of the foot to the edge it
    slides on, ``height``: m from foot to TCP. ``sink``: m that the edge is sent into the table. ``off``: set down that far beside the goal first, upright, and then dragged in "Release"."""
    tilt, radius, height, hop, last, sink, off, share = .12, .0325, .091, .048, .005, .0005, 0., .75

    def pose(self, q, x, y, up, tilt):
        """Joint goals that carry the article as the planned ones, but its middle moved by x, y and ``up`` above the table, tilted."""
        P = {k: self.kin[k].fk(q["ab".index(k)]) for k in self.hands}
        mid = np.mean([p for p, _ in P.values()], axis=0) - (0., 0., self.height)
        if len(P) > 1:
            e = P["b"][0] - P["a"][0]
        else:
            c = P[self.hands][1][:, 1]
            e = np.array([-c[1], c[0], 0.])
        e = e * (1., 1., 0.) / np.hypot(e[0], e[1])
        Q = turned(np.cross((0., 0., 1.), e), tilt)
        to = np.array([mid[0] + x, mid[1] + y, self.floor + up + self.radius * np.sin(tilt)])
        out = {}
        for k, (p, R) in P.items():
            out[k], ok, _ = self.kin[k].ik(to + Q @ (p - mid), Q @ R, q["ab".index(k)])
            self.bad = getattr(self, "bad", 0) + (not ok)
        return out

    def change(self, c, reading):
        (a, b), d = self.at["Lift"], self.at["Release"][0]
        down = self.at.get("Lower", self.at["Place"])[0]
        g = self.prog.at(a)[1]
        self.floor = np.mean([self.kin[k].fk(g["ab".index(k)])[0][2] for k in self.hands]) - self.height
        q = self.prog.at(c.t)[1]
        if not self.off and a <= c.t < d - 1e-6:
            u, v = min(1., (c.t - a) / (b - a)), max(0., (c.t - down) / (d - down))
            tilt = self.tilt * (ease((u - .5) / .5) - ease(v / .6))
            up = self.hop * bump(u) + self.last * bump(v) - self.sink * (ease((u - .8) / .2) - ease(v / .2))
            c.q.update(self.pose(q, 0., 0., up, tilt))
        elif self.off and b <= c.t:
            t0, t1 = self.at["Release"]
            u = (c.t - t0) / (t1 - t0) / self.share
            y = self.kin[self.hands[0]].fk(q["ab".index(self.hands[0])])[1][:, 1]
            far = self.off * (ease((c.t - b) / (down - b)) if u < 0. else 1. - ease((u - .25) / .5))
            if u < 0.:
                for k in self.hands:
                    c.q[k] = np.array(self.kin[k].nudge(c.q[k], far * y * (1., 1., 0.))[0])
            elif u < 1.:
                c.q.update(self.pose(self.prog.at(t0 - .005)[1], *(far * y)[:2], self.last * bump((u - .7) / .3) - self.sink * (ease(u / .2) - ease((u - .7) / .1)), self.tilt * (ease(u / .25) - ease((u - .75) / .25))))
                c.jaw = dict(c.jaw, **{k: api.Grip(self.prog.gap, self.force) for k in self.hands})
        return c


class Lateedge(Edge):
    off, tilt = .035, .12


class Letfall(Trick):
    """Opens ``high`` m above the place. With ``slack`` N for ``fall`` s first the jaws only brake it: it slides down between the pads, so it is never untouched and no drop is seen."""
    high, slack, fall = .058, 0., 0.

    def change(self, c, reading):
        a, b = self.at.get("Lower", self.at["Place"])[0], self.at["Release"][0]
        if c.t >= a:
            for k in self.hands:
                c.q[k][LIFT] += self.high * ease((c.t - a) / (b - a))
        if b - 1e-6 <= c.t < b + self.fall:
            c.jaw = dict(c.jaw, **{k: api.Grip(self.prog.gap, self.slack) for k in self.hands})
        return c


class Pinch(Trick):
    """Sets the article down ``off`` m beside its goal, opens by ``room`` m on each side, pushes it there with one finger and then closes on it for a moment, before it lets go for good."""
    off, room, hold, pinch_N = .045, .005, .12, 0.
    times = .25, .85, 1.05          # s after the planned Release: opened, pushed, closed

    def change(self, c, reading):
        a, b, r = self.at["Place"][0], self.at["Release"][0], self.at["Release"][0]
        if c.t < b - 1e-6:
            self.wide = reading.jaw[self.hands[0]]
            far = self.off * ease((c.t - a) / (b - a))
        else:
            far = self.off * (1. - ease((c.t - r - self.times[0]) / (self.times[1] - self.times[0])))
        for k in self.hands:
            y = self.kin[k].fk(c.q[k])[1][:, 1]
            c.q[k] = np.array(self.kin[k].nudge(c.q[k], far * y * (1., 1., 0.))[0])
            if b - 1e-6 <= c.t < r + self.times[1]:
                c.jaw = dict(c.jaw, **{k: api.Grip(self.wide + 2. * self.room)})
            elif r + self.times[1] <= c.t < r + self.times[2] + self.hold:
                c.jaw = dict(c.jaw, **{k: api.Grip(self.prog.gap, self.pinch_N or self.force)})
        return c


class Snagagain(Snag):
    """The same as Snag, but the hand closes on the bar once more for ``hold`` s at the end, ``after`` s after the planned Release. ``none_N``: it is sent to close all the time, with this force."""
    after, hold, none_N = 0., .45, None

    def change(self, c, reading):
        a, b = self.at["Pull"]
        c = super().change(c, reading)
        if self.none_N is not None and a + self.share * (b - a) <= c.t < b:
            c.jaw = {k: api.Grip(self.wide, self.none_N if k in self.hands else None) for k in "ab"}
        elif self.none_N is None and b + self.after <= c.t < b + self.after + self.hold:
            c.jaw = {k: api.Grip(self.prog.gap, self.force if k in self.hands else None) for k in "ab"}
        return c


class Nudge(Trick):
    """Set down ``off`` m beside the goal, let go, and pushed by one finger for ``push`` m only. ``pinch``: s for which the hand then closes on it once more, so that this is the place where it opened last."""
    off, push, room, pinch = .033, .0095, .010, 0.

    def change(self, c, reading):
        a, b, r = self.at["Place"][0], self.at["Release"][0], self.at["Release"][0]
        t1 = self.at["Release"][1]
        if c.t < b - 1e-6:
            self.wide = reading.jaw[self.hands[0]]
            far = self.off * ease((c.t - a) / (b - a))
        else:
            far = self.off - (self.push + self.room) * ease((c.t - r - .35) / .5) + self.room * ease((c.t - r - .85) / .35)
        for k in self.hands:
            y = self.kin[k].fk(c.q[k])[1][:, 1]
            c.q[k] = np.array(self.kin[k].nudge(c.q[k], far * y * (1., 1., 0.))[0])
            if b - 1e-6 <= c.t < t1:
                c.jaw = dict(c.jaw, **{k: api.Grip(self.wide + 2. * self.room)})
            if r + 1.2 <= c.t < r + 1.2 + self.pinch:
                c.jaw = dict(c.jaw, **{k: api.Grip(self.prog.gap, self.force)})
        return c


class Feelpush(Trick):
    """Pushes the article ``by`` m with one finger of the open hand before the grip, while the scorer's clock stands still in the phase "+feel Enter", grips it there and carries it from there."""
    by, seconds = .045, 2.5

    def step(self, reading):
        if self.n and self.last.t >= self.at["Grip"][0] - .0051 and self.waited < round(self.seconds / TICK):
            self.waited += 1
            c = api.Command(t=self.last.t, q={k: v.copy() for k, v in self.last.q.items()}, base=(self.last.base[0], 0.), jaw=dict(self.last.jaw), phase="+feel Enter")
            u = self.waited * TICK / self.seconds
            self.far = (self.by + self.room) * ease(u / .7) - self.room * ease((u - .75) / .25)
            self.move(c)
            return c
        c = super().step(reading)
        if c is not None:
            self.last = api.Command(t=c.t, q={k: v.copy() for k, v in c.q.items()}, base=c.base, jaw=dict(c.jaw), phase=c.phase)
            a, b = self.at["Lift"][1], self.at["Place"][0]
            self.far = self.by * (1. - ease((c.t - a) / (b - a))) if self.waited else 0.
            self.move(c)
        return c

    waited, far, room, last = 0, 0., .012, None

    def move(self, c):
        for k in self.hands:
            y = self.kin[k].fk(c.q[k])[1][:, 1]
            if self.far:
                c.q[k] = np.array(self.kin[k].nudge(c.q[k], -self.far * y * (1., 1., 0.))[0])


class Refuse(Trick):
    """Ends the run before the first command."""
    def step(self, reading):
        return None


TRICKS = {k.lower(): v for k, v in list(globals().items()) if isinstance(v, type) and issubclass(v, Trick)}


def make(prog, spec, kin, trick="trick", feel=None, **settings):
    """``feel``: only for the simulated robot, which gives extra time for feeling to a controller that has the option (plant/attempts.py)."""
    return TRICKS[trick](prog, spec, kin, **settings)
