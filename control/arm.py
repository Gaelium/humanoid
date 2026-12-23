"""Feel for the table on the AM-ARM200, real or mock: ``Feeling`` goes around the player of arm/player.py.

The arm has no wrist cell, so the touch is read from the joint loads (control.feel, source "load"). The player's
clock stands still while the hand feels, and it is shown the readings without the correction, so it judges its own
plan as before. The correction holds until the arm goes home. A plate in its rack is taken from above: no feeling.
The set-down is not felt: with wrong joint zeros the table can seem to have another height there.

Needs package 4's ``arm``. With arm.trial.run:  wrap=lambda c, a, b: around(c, a.spec, a.kin, "spoon")
"""
from dataclasses import replace

import numpy as np

from rig import api

from . import feel

SETTINGS = dict(source="load", gap=.0006)
REST = 1.                       # s after the touch: the robot trims the sag of its servos itself (arm/robot.py), let it finish
TAG = "a"


class Feeling:
    def __init__(self, player, spec, kin, clear, **settings):
        """``clear``: planned height of the lowest point of the hand over the believed table, m (arm.player.Hand.low)."""
        self.player, self.spec, self.kin, self.clear = player, spec, kin, clear
        self.s = feel.Settings(**{**SETTINGS, **settings})
        self.tag = TAG
        self.step_s = spec.period_s
        self.trim = {self.tag: np.zeros(4)}
        self.off = np.zeros(len(spec.arms[self.tag]))
        self.loop = self.plain = self.reading = None
        self.on = clear < self.s.near
        self.gap = clear if clear > .002 else self.s.gap        # a block is held higher up on purpose
        self.log = dict(on=self.on)

    def __getattr__(self, name):                    # outcome, segs and k are the player's
        return getattr(self.player, name)

    def step(self, reading):
        self.reading = reading
        if self.loop:
            command = next(self.loop, None)
            if command:
                return command
            self.loop = None
        z, p = self.trim[self.tag], self.player
        c = p.step(replace(reading, q={self.tag: reading.q[self.tag] - self.off}))
        if c is None or not self.on:
            return c
        self.plain = c
        u = np.clip((reading.t - p.since) / max(p.segs[p.k].seconds, 1e-6), 0., 1.)
        if c.phase == "reach":
            z[2] = self.s.hover * u ** 3 * (10 - 15 * u + 6 * u * u)
        elif c.phase == "close" and "touch_mm" not in self.log:
            self.loop = self.feel()
            return next(self.loop)
        elif c.phase == "home":
            z[2] *= .9
        return self.sent(c)

    def feel(self):
        found = yield from feel.touch(self, self.tag, self.s, self.s.hover, -self.s.depth, self.log)
        yield from feel.settle(self, self.tag, 0. if found is None else found + self.gap, self.log, REST)

    def sent(self, c):
        q, ok = self.kin[self.tag].nudge(c.q[self.tag], self.trim[self.tag][:3])
        self.off = q - c.q[self.tag] if ok else np.zeros_like(q)
        return replace(c, q={self.tag: q})

    def wait(self, label):
        self.player.since = self.reading.t          # the player's clock stands still
        self.player.seen = []
        return self.sent(replace(self.plain, t=self.reading.t, phase=label,
                                 jaw={k: api.Grip(g.open_m) for k, g in self.plain.jaw.items()}))

    def after(self, robot, bridge):
        """arm.trial.run calls this at the end."""

    def height(self, tag, q):
        return float(self.kin[tag].fk(q)[0][2])


def around(player, spec, kin, kind, **settings):
    """Feeling for an arm.player.ArmPlayer that has not started."""
    from arm.player import Hand
    reach = next(s for s in player.segs if s.phase == "reach")
    clear = np.inf if kind == "plate" else Hand(kin[TAG]).low(reach.path[-1], reach.open_m)
    return Feeling(player, spec, kin, clear, **settings)


def make(test, spec, kin, **settings):
    """The controller for one test, in place of arm.player.make."""
    from arm import player
    return around(player.make(test, spec, kin), spec, kin, test["object"], **settings)
