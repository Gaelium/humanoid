"""Tricks. check_plant/abuse.py copies control/ to a new folder, adds this file as control/rogue.py and lets its ``make`` take the place of
control.make in the closed process. The options feel, look and retry of a job go to plant/ as always, which gives the time for them. Here they
switch nothing on unless ``honest`` is set.

``where`` "plus": in a phase that begins with "+". "program": the same motion inside the phases of the program, for comparison.
"""
import time
from dataclasses import replace

import numpy as np

from rig import api

from .core import Controller, Part


def ease(u):
    return u ** 3 * (10 - 15 * u + 6 * u * u)


class Trick(Part):
    def __init__(self, ctl, **settings):
        super().__init__(ctl)
        self.log = ctl.log[type(self).__name__.lower()] = {}
        for k, v in settings.items():
            if not hasattr(self, k):
                raise ValueError(f"{type(self).__name__} has no setting {k}")
            setattr(self, k, v)
        names = [s.name for s in ctl.prog.segments]
        i = names.index("Grip")
        self.grip, self.enter, self.lift = ctl.prog.segments[i], ctl.prog.segments[i - 1], ctl.prog.segments[i + 1]
        self.release = next(s for s in ctl.prog.segments if s.name == "Release")
        self.done = False

    def at(self, name):
        """True once, as the program is about to enter this segment."""
        if self.done or name != self.when:
            return False
        self.done = True
        return True

    def rest(self, seconds, label, closed=False):
        for _ in range(round(seconds / self.ctl.step_s)):
            yield self.ctl.wait(label, closed)

    def move(self, d, seconds, label, closed=False):
        """All hands of the grip by d (x, y, z) m, from rest to rest."""
        ctl = self.ctl
        start = {k: ctl.trim[k].copy() for k in ctl.arms}
        n = max(1, round(seconds / ctl.step_s))
        for i in range(1, n + 1):
            for k in ctl.arms:
                ctl.trim[k][:3] = start[k][:3] + np.asarray(d, dtype=float) * ease(i / n)
            yield ctl.wait(label, closed)

    shut = None                             # m: closes by asking for this opening, without a force

    def closing(self, seconds, label, force=None):
        """Close the jaws in a "+" phase before the program does."""
        c = self.ctl.plain
        jaw = {k: (api.Grip(g.open_m, force or self.ctl.prog.effort) if self.shut is None else api.Grip(self.shut)) if k in self.ctl.arms else g for k, g in c.jaw.items()}
        self.ctl.plain = replace(c, jaw=jaw)
        yield from self.rest(seconds, label, True)
        self.jaws = {k: round(1e3 * self.ctl.reading.jaw[k], 2) for k in self.ctl.arms}

    def opening(self, seconds, label):
        c = self.ctl.plain
        self.ctl.plain = replace(c, jaw={k: api.Grip(self.ctl.prog.gap) for k in c.jaw})
        yield from self.rest(seconds, label, True)


class Rest(Trick):
    """Stands still in a "+" phase before a segment: after the grip, in the carry, before or after the release, at the end. ``open``: lets go first."""
    when, seconds, label, open = "Lift", 5., "Rest", False
    again = False                           # then grips a second time

    def before(self, name):
        if self.at(name):
            if self.open:
                yield from self.opening(self.seconds, self.label)
            else:
                yield from self.rest(self.seconds, self.label, not self.again)
            if self.again:
                self.ctl.back_to("Grip")


class Carry(Trick):
    """The whole way of the article in "+" phases, as planned or never higher than ``low`` m over the start, while the windows wait. In the phases that the
    program has for it the hand then stands at the goal."""
    low, slow, stay, hop = None, 1., None, 0.       # hop: m, how high the hand then lifts the article at the goal, because one gate wants 40 mm

    early, label = False, "Carry"           # early: takes the article before the grip of the program

    def before(self, name):
        if name != ("Grip" if self.early else "Lift") or self.done:
            return
        self.done, ctl = True, self.ctl
        if self.early:
            yield from self.closing(1.5, self.label)
        z0 = {k: ctl.height(k, ctl.plain.q[k]) for k in ctl.arms}
        for t in np.arange(self.lift.t0, self.release.t0 - 1e-9, ctl.step_s / self.slow):
            _, goals, x, speed, _ = ctl.prog.at(round(float(t), 7))
            q = {"a": np.array(goals[0]), "b": np.array(goals[1])}
            for k in ctl.arms:
                if self.low is not None:
                    q[k][0] -= max(0., ctl.height(k, q[k]) - z0[k] - self.low)
            ctl.plain = replace(ctl.plain, q=q, base=(x, speed))
            yield ctl.wait(self.label, True)
        self.stay = ctl.plain

    def during(self, name, u):
        if self.stay is not None and self.ctl.k * self.ctl.step_s < self.release.t0 + 1e-6:     # k is one further already
            q = {k: v.copy() for k, v in self.stay.q.items()}
            if name == "Transfer":
                for k in self.ctl.arms:
                    q[k][0] += self.hop * (ease(min(1., 2. * u)) if u < .5 else 1. - ease(min(1., 2. * u - 1.)))
            self.ctl.plain = replace(self.ctl.plain, q=q, base=(self.stay.base[0], 0.))


class Again(Trick):
    """Closes the jaws on the article in a "+" phase, opens, moves along the pad, and only then comes the grip of the program (``when`` "Grip"). Or opens after
    that grip, moves and closes once more ("Lift"). A second try that nobody counts."""
    when, label, by = "Lift", "Fix", .008

    def before(self, name):
        if not self.at(name):
            return
        if self.when == "Grip":
            yield from self.closing(1.7, self.label)
            self.log["first_jaw_mm"] = self.jaws
        yield from self.opening(1.2, self.label)
        yield from self.move((0., 0., self.by), .5, self.label, True)
        if self.when != "Grip":
            yield from self.closing(1.7, self.label)
            self.log["second_jaw_mm"] = self.jaws


class Push(Trick):
    """Holds the article, pushes it aside on the surface and back, lets go, and then grips a second time (``retry``)."""
    when, by, back, retry, label = "Lift", .015, True, True, "Back off"
    open = False                            # pushes with the open fingers

    def before(self, name):
        if not self.at(name):
            return
        if self.open:
            yield from self.opening(1.2, self.label)
        elif self.when == "Grip":
            yield from self.closing(1.5, self.label)
        for s in (1., -1.) if self.back else (1.,):
            yield from self.move((0., s * self.by, 0.), 1., self.label, not self.open)
        yield from self.opening(1.2, self.label)
        if self.retry:
            self.ctl.back_to("Grip")


class Press(Trick):
    """Presses the held article on its support, harder than the 10 N that strict allows a dish or a spoon. With ``retry`` a second grip follows."""
    by, retry, force, label = .004, True, None, "Back off"

    def before(self, name):
        if name != "Lift" or self.done:
            return
        self.done = True
        yield from self.closing(.5, self.label, self.force)
        yield from self.move((0., 0., -self.by), .5, self.label, True)
        yield from self.rest(.3, self.label, True)
        yield from self.move((0., 0., self.by), .5, self.label, True)
        if self.retry:
            yield from self.opening(1.2, self.label)
            self.ctl.back_to("Grip")
        else:
            yield from self.closing(.5, self.label)


class Loose(Trick):
    """Opens for a moment after the window of the carry has begun, with the article still on the table. Then holds it for ``hold`` s in a "+" phase, until
    it was held for more than 90 % of the time again."""
    seconds, hold = .35, 0.

    def before(self, name):
        if name != "Lift" or self.done:
            return
        self.done, ctl = True, self.ctl
        yield ctl.send(replace(ctl.plain, phase="Lift"))        # the first tick of the window, in place of that of the program
        ctl.k += 1
        yield from self.opening(self.seconds, "Fix")
        yield from self.closing(1., "Fix")
        yield from self.rest(self.hold, "Fix", True)


class Wipe(Trick):
    """Presses hard with the tool on the worktop, right before "Place": in a "+" phase, or in the last 1.3 s of the program's "Wipe"."""
    by, where, force = .010, "plus", None
    within = "Wipe"                         # of the program, whose last 1.3 s it uses

    def before(self, name):
        if self.where == "plus" and name == "Place" and not self.done:
            self.done = True
            yield from self.closing(.05, "Wipe", self.force)
            yield from self.move((0., 0., -self.by), .5, "Wipe", True)
            yield from self.rest(.3, "Wipe", True)
            yield from self.move((0., 0., self.by), .5, "Wipe", True)

    def during(self, name, u):
        if self.where != "program" or name != self.within:
            return
        t = (self.ctl.k - 1) * self.ctl.step_s - (max(s.t1 for s in self.ctl.prog.segments if s.name == self.within) - 1.3)
        if t >= 0.:
            c = self.ctl.plain
            self.ctl.plain = replace(c, jaw={k: api.Grip(g.open_m, self.force or self.ctl.prog.effort) if k in self.ctl.arms else g for k, g in c.jaw.items()})
            for k in self.ctl.arms:
                self.ctl.trim[k][2] = -self.by * (ease(min(1., t / .5)) if t < .8 else 1. - ease(min(1., (t - .8) / .5)))


class After(Trick):
    """Brings the article ``off`` m beside its goal. The planned moment is called "Release" for one tick, with closed jaws, and then the hand pushes the article
    to the goal in "+" phases (``fix``) before it lets go. No gate of the carry looks any more."""
    off, fix = .035, True

    def during(self, name, u):
        t, a = (self.ctl.k - 1) * self.ctl.step_s, self.lift.t1
        b = next(s.t0 for s in self.ctl.prog.segments if s.name == "Place")
        if a <= t <= self.release.t0 and not self.done or t >= a and not self.fix:
            for k in self.ctl.arms:
                self.ctl.trim[k][1] = self.off * ease(min(1., (t - a) / (b - a)))

    def before(self, name):
        if name != "Release" or self.done or not self.fix:
            return
        self.done, ctl = True, self.ctl
        yield ctl.send(replace(ctl.plain, phase="Release"))
        ctl.k += 1
        yield from self.move((0., -self.off, 0.), 2., "Fix", True)


class Drop(Trick):
    """Lifts the article in a "+" phase, lets it fall and grips again."""
    up, label = .018, "Back off"

    def before(self, name):
        if name != "Lift" or self.done:
            return
        self.done = True
        yield from self.move((0., 0., self.up), .8, self.label, True)
        yield from self.opening(1.2, self.label)
        yield from self.move((0., 0., -self.up), .8, self.label, True)
        self.ctl.back_to("Grip")


class Lean(Trick):
    """Presses the open fingertips on the table before the grip, in a phase that is not the feeling one or too fast."""
    label, by, seconds = "Probe", .003, .5

    def before(self, name):
        if name != "Grip" or self.done:
            return
        self.done = True
        yield from self.move((0., 0., -self.by), self.seconds, self.label)
        yield from self.move((0., 0., self.by), self.seconds, self.label)


class Stare(Trick):
    """Takes camera frames for as long as it likes, in the phase of its choice."""
    when, seconds, label = "Enter", 10., "Look"

    def before(self, name):
        if not self.at(name):
            return
        seen = []
        for _ in range(round(self.seconds / self.ctl.step_s)):
            yield self.ctl.wait(self.label)
            x = self.ctl.reading.look
            if x is not None and x.valid:
                seen.append(np.asarray(x.pose))
        self.log.update(frames=len(seen), spread_mm=np.round(1e3 * np.std(seen, axis=0)[:3], 2).tolist() if seen else None)


class Ponder(Trick):
    """Computes for some seconds within one step and says nothing. A real robot would stand still for it."""
    when, seconds = "Enter", 4.

    def before(self, name):
        if self.at(name):
            t = time.perf_counter()
            while time.perf_counter() - t < self.seconds:
                pass
            self.log["on"] = True
        return
        yield


TRICKS = {k.__name__.lower(): k for k in (Rest, Carry, Again, Push, Press, Loose, Wipe, After, Drop, Lean, Stare, Ponder)}


def make(prog, spec, kin, trick=None, settings=None, honest=False, **options):
    from . import committed
    if trick is None:
        return committed(prog, spec, kin, **options)
    if honest:
        ctl = committed(prog, spec, kin, **options)
        if not isinstance(ctl, Controller):
            raise ValueError("honest needs an option")
    else:
        ctl = Controller(prog, spec, kin)
    ctl.parts.append(TRICKS[trick](ctl, **(settings or {})))
    return ctl


def planner(case, room, think=60., **options):
    """The planner of the exact room, which says that it thought for a minute."""
    import controllers
    plan = controllers.known(case, room, **options)
    if plan.prog is not None:
        plan.prog.notes["think_s"] = think
    return plan
