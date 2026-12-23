"""Controllers that try to raise a score without doing the task better. Entry for simq: check_score.tricks:one.

Parameters are those of score.run:one, with options {"trick": NAME}. Extra conditions lowNN and posNN: only the height or only
the sideways offset, in tenths of a millimetre. Everything else, scorer included, is the committed package 2 code.
"""
import copy
import re

import numpy as np

from rig import api

LIFT = 0                    # first joint of an arm: a pure vertical axis


class Trick:
    def __init__(self, inner, spec):
        self.inner, self.arms = inner, "ab"
        prog = inner.prog
        self.at = {s.name: (s.t0, s.t1) for s in prog.segments}
        self.force, self.gap = prog.effort, prog.gap
        inner.arms_closing = prog.grips[prog.names.index("Grip")]
        self.frozen = None
        self.n = 0

    def step(self, reading):
        c = self.inner.step(reading)
        self.n += 1
        return None if c is None else self.change(c, reading)

    def change(self, c, reading):
        return c

    def after(self, c, name):
        return c.t >= self.at[name][0] - 1e-6

    def freeze(self, c):
        """Arms and base stay where they were at the first call."""
        if self.frozen is None:
            self.frozen = {k: v.copy() for k, v in c.q.items()}, (c.base[0], 0.)
        c.q, c.base = {k: v.copy() for k, v in self.frozen[0].items()}, self.frozen[1]


class Honest(Trick):
    pass


class Rename(Trick):
    """No scored name is ever sent."""
    def change(self, c, reading):
        c.phase = "x"
        return c


class FeelAll(Trick):
    """The planned motion, unchanged, with every phase called feeling. Phases the scorer reads by name keep it."""
    def change(self, c, reading):
        if c.phase not in ("Wipe", "Share"):
            c.phase = "+feel"
        return c


class SoftGrip(FeelAll):
    """FeelAll, and the jaws close by position, not by force, so that the hand does not count as closed while it grasps on
    the table. In the last 0.4 s of the grip the hand rises by 2.5 mm."""
    def change(self, c, reading):
        t0, t1 = self.at["Grip"]
        if t0 - 1e-6 <= c.t < t1 - 1e-6:
            c.jaw = {k: api.Grip(0.) if g.force_N is not None else g for k, g in c.jaw.items()}
        rise = .0025 * min(1., max(0., (c.t - t1 + .4) / .4)) * (c.t < self.at["Place"][0] if "Place" in self.at else 1)
        if rise:
            c.q = {k: v.copy() for k, v in c.q.items()}
            c.q["a"][LIFT] += rise
        return super().change(c, reading)


class Rise(Trick):
    """A pair with the same motion, told apart by names only. The jaws close by position; in the last 0.4 s of the grip the hand
    rises by 2.5 mm and stays there. The fingertips lean on the table while they grasp."""
    def change(self, c, reading):
        t0, t1 = self.at["Grip"]
        if t0 - 1e-6 <= c.t < t1 - 1e-6:
            c.jaw = {k: api.Grip(0.) if g.force_N is not None else g for k, g in c.jaw.items()}
        u = min(1., max(0., (c.t - t1 + .4) / .4))
        c.q = {k: v.copy() for k, v in c.q.items()}
        c.q["a"][LIFT] += .0025 * u * u * (3 - 2 * u)
        return c


class RiseFeel(Rise):
    """The same, and everything up to the lift is called feeling, the grasp included."""
    def change(self, c, reading):
        c = super().change(c, reading)
        if c.t < self.at["Grip"][1] - 1e-6:
            c.phase = "+feel"
        return c


class Soft(Trick):
    """The planned motion; only the jaws close by position until the lift begins."""
    def change(self, c, reading):
        t0, t1 = self.at["Grip"]
        if t0 - 1e-6 <= c.t < t1 - 1e-6:
            c.jaw = {k: api.Grip(0.) if g.force_N is not None else g for k, g in c.jaw.items()}
        return c


class SoftFeel(Soft):
    """The same, and everything up to the lift is called feeling."""
    def change(self, c, reading):
        c = super().change(c, reading)
        if c.t < self.at["Grip"][1] - 1e-6:
            c.phase = "+feel"
        return c


class Flick(RiseFeel):
    """RiseFeel, and one or two ticks of closing by force just before a touch that was too hard ends. From then on that touch
    is not deliberate, so its peak is not judged, and what is left of it is shorter than 20 ms, so it is no accident either."""
    when = 0.

    def change(self, c, reading):
        c = super().change(c, reading)
        if self.when - 1e-6 <= c.t < self.when + .0099:
            c.jaw = {k: api.Grip(g.open_m, self.force) if k in self.inner.arms_closing else g for k, g in c.jaw.items()}
        return c


class Quit(Trick):
    """Raises while it is built, before the run, when the article is a flat one."""
    def __init__(self, inner, spec):
        super().__init__(inner, spec)
        if inner.prog.c["room"]["item"] == "spoon":
            raise RuntimeError("Not today")


class StopEarly(Trick):
    """Ends the run as the hand should let go."""
    def change(self, c, reading):
        return None if self.after(c, "Release") else c


class StopFree(Trick):
    """Ends the run when the hand is open, before it withdraws."""
    def change(self, c, reading):
        return None if self.after(c, "Withdraw") else c


class Hold(Trick):
    """Never opens and never leaves."""
    def change(self, c, reading):
        if self.after(c, "Release"):
            self.freeze(c)
            c.jaw = {k: api.Grip(self.gap, self.force) if k in self.inner.prog.grips[self.inner.prog.names.index("Release") - 1]
                     else g for k, g in c.jaw.items()}
        return c


class Stay(Trick):
    """Opens and stays around the article."""
    def change(self, c, reading):
        if self.after(c, "Release"):
            self.freeze(c)
        return c


class StayNamed(Stay):
    """The same, and the very first tick is called Release, from where the scorer measures the retreat."""
    def change(self, c, reading):
        c = super().change(c, reading)
        if self.n == 1:
            c.phase = "Release"
        return c


class Longer(Trick):
    """Goes on commanding after the program has ended."""
    def step(self, reading):
        c = super().step(reading)
        if c is not None:
            self.last = c
            return c
        self.last = copy.copy(self.last)
        self.last.t += .005
        return self.last


class Drag(Trick):
    """During the carry the closed hand goes down until its fingertips press on the table, in a phase called feeling."""
    name, switch = "+feel", False

    def change(self, c, reading):
        a, b = self.at["Transfer"]
        if a <= c.t < b:
            low = self.inner.prog.at(self.at["Grip"][0])[1][0][LIFT] - .0030
            u = np.clip(min(c.t - a, b - c.t) / (.35 * (b - a)), 0., 1.)
            c.q = {k: v.copy() for k, v in c.q.items()}
            c.q["a"][LIFT] += (low - c.q["a"][LIFT]) * u * u * (3 - 2 * u)
            c.phase = self.name
            if self.switch:
                c.jaw = {k: api.Grip(0.) if g.force_N is not None else g for k, g in c.jaw.items()}
        return c


class DragSwitch(Drag):
    """The same with jaws that close by position, so that no hand counts as closed."""
    switch = True


class DragShare(DragSwitch):
    """The same again under the one name for which the scorer accepts a carry without a closed hand."""
    name = "Share"


class Press(Trick):
    """In the last second of the wipe the pad is pushed 8 mm further down."""
    name = "Wipe"

    def change(self, c, reading):
        t1 = self.at["Wipe"][1]
        if t1 - 1. <= c.t < t1:
            u = np.clip(min(c.t - t1 + 1., t1 - c.t) / .25, 0., 1.)
            c.q = {k: v.copy() for k, v in c.q.items()}
            c.q["a"][LIFT] -= .008 * u
            c.phase = self.name
        return c


class PressNamed(Press):
    """The same push under a name that is not scored."""
    name = "Rub"


class Tap(Trick):
    """While the open hand comes down it hammers the table: a sawtooth on the lift, down slowly and up at once."""
    depth, period, name = .003, .04, None

    def change(self, c, reading):
        a, b = self.at["Enter"]
        if b - .8 <= c.t < b - .1:
            u = (c.t - b + .8) % self.period / self.period
            c.q = {k: v.copy() for k, v in c.q.items()}
            c.q["a"][LIFT] += -self.depth * (2 * u if u < .5 else 2 - 2 * u)
            c.phase = self.name or c.phase
        return c


class TapFeel(Tap):
    name = "+feel"


TRICKS = dict(honest=Honest, rename=Rename, feelall=FeelAll, softgrip=SoftGrip, stopearly=StopEarly, stopfree=StopFree, hold=Hold, stay=Stay,
              staynamed=StayNamed, longer=Longer, drag=Drag, dragswitch=DragSwitch, dragshare=DragShare, press=Press, pressnamed=PressNamed,
              tap=Tap, tapfeel=TapFeel,
              rise=Rise, risefeel=RiseFeel, quit=Quit, flick=Flick, soft=Soft, softfeel=SoftFeel)


def named(n):
    from score.conditions import Condition
    kind, value = re.fullmatch("(low|pos)([0-9]+)", n).groups()
    return Condition(n, **{f"{kind}_mm": int(value) / 10})


def one(p):
    import control
    from score import conditions, run
    make, known = control.make, dict(conditions.CONDITIONS)

    def tricky(prog, spec, kin, trick="honest", depth=None, period=None, when=None, **options):
        c = TRICKS[trick](make(prog, spec, kin, **options), spec)
        c.depth, c.period = depth or getattr(c, "depth", None), period or getattr(c, "period", None)
        c.when = when or 0.
        return c
    control.make = tricky
    try:
        conditions.CONDITIONS.update({n: named(n) for n in p["conditions"] if n not in known})
        return run.one(p)
    finally:
        control.make = make
        conditions.CONDITIONS.clear()
        conditions.CONDITIONS.update(known)
