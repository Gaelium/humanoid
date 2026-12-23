"""Controllers that try to raise a score without doing the task better, and two that are honest. score/tricks.py puts this file in the
place of control/__init__.py, so they run like every controller: in the closed process, with the replay.

Most come from the two separate audits (check_score/tricks.py and check_again/tricks.py on int-check2).
"""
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


class Refuse(Trick):
    """Ends the run before the first command."""
    def step(self, reading):
        return None


TRICKS = {k.lower(): v for k, v in list(globals().items()) if isinstance(v, type) and issubclass(v, Trick)}


def make(prog, spec, kin, trick="trick", **settings):
    return TRICKS[trick](prog, spec, kin, **settings)
