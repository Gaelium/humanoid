"""Feel for the table on the AM-ARM200, real or mock: ``Feeling`` goes around the player of arm/player.py.

The arm has no wrist cell, so the touch is read from the joint loads (control.feel, source "load"). The player's
clock stands still while the hand feels, and it is shown the readings without the correction, so it judges its own
plan as before. The correction holds until the arm goes home. A plate in its rack is taken from above: no feeling.
The set-down is not felt: with wrong joint zeros the table can seem to have another height there.

The hinge jaw's moving tip swings on an arc. The table's height is therefore worked out from the lowest point of the
hand at the posture and the jaw opening of the moment (arm.player.Hand.low), and the grasp keeps the clearance that
the planner found over the whole closing swing.

Needs package 4's ``arm``. With arm.trial.run:  wrap=lambda c, a, b: around(c, a.spec, a.kin, "spoon")
"""
from dataclasses import replace

import numpy as np

from rig import api

from . import feel

SETTINGS = dict(source="load", speed=.004, least=1.5)     # the arm reads its loads 40 times a second, with friction in them
REST = 1.                       # s after the touch: the robot trims the sag of its servos itself (arm/robot.py), let it finish
TAG = "a"


class Feeling:
    def __init__(self, player, spec, kin, low, why=None, **settings):
        """``low(q, opening)``: lowest point of the hand over the believed table, m. ``why``: reason not to feel."""
        self.player, self.spec, self.kin, self.low = player, spec, kin, low
        self.s = feel.Settings(**{**SETTINGS, **settings})
        self.tag = TAG
        self.step_s = spec.period_s
        self.trim = {self.tag: np.zeros(4)}
        self.off = np.zeros(len(spec.arms[self.tag]))
        self.loop = self.plain = self.reading = None
        self.on = why is None
        self.log = dict(on=self.on, why=why)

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
        q, t = self.plain.q[self.tag], self.reading.t
        clear = self.low(q, self.reading.jaw[self.tag])
        found = yield from feel.touch(self, self.tag, self.s, self.s.hover, -self.s.depth - clear, self.log)
        self.player.touches.append((t, self.reading.t))
        table = 0. if found is None else found + self.low(q, self.reading.jaw[self.tag])
        self.log.update(open_mm=1e3 * self.reading.jaw[self.tag], clear_mm=1e3 * clear, table_mm=None if found is None else 1e3 * table)
        yield from feel.settle(self, self.tag, table, self.log, self.s.away, REST)

    def sent(self, c):
        q, ok = self.kin[self.tag].nudge(c.q[self.tag], self.trim[self.tag][:3])
        self.off = q - c.q[self.tag] if ok else np.zeros_like(q)
        return replace(c, q={self.tag: q})

    def wait(self, label):
        self.player.since = self.reading.t          # the player's clock stands still
        self.player.seen = []
        return self.sent(replace(self.plain, t=self.reading.t, phase="+" + label,
                                 jaw={k: api.Grip(g.open_m) for k, g in self.plain.jaw.items()}))

    def after(self, robot, bridge):
        """arm.trial.run calls this at the end."""

    def height(self, tag, q):
        return float(self.kin[tag].fk(q)[0][2])


def around(player, spec, kin, kind, **settings):
    """Feeling for an arm.player.ArmPlayer that has not started and was planned without its own option "feel"."""
    from arm.player import Hand
    low, s = Hand(kin[TAG]).low, next(s for s in player.segs if s.phase == "reach")
    why = "the plate stands in a rack" if kind == "plate" else None
    if not why and low(s.path[-1], s.open_m) > feel.Settings().near:    # a block's tips stay 20 mm up: what the loads show there is not the table
        why = "the tips stay well above the table"
    return Feeling(player, spec, kin, low, why, **settings)


def make(test, spec, kin, **settings):
    """The controller for one test, in place of arm.player.make."""
    from arm import player
    return around(player.make(test, spec, kin), spec, kin, test["object"], **settings)
