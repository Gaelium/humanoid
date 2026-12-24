"""Two hands that close on one dish or bin give way sideways until both fingers of each hand press alike.

A hand that comes down beside the middle of the wall meets it with one finger. The squeeze (6 N, 11 N on a bin) is too weak to move
the stiff arm, about 7 N/mm, so the other finger never arrives and the dish slips out at the lift. Here the hand follows the push along its
closing direction, level with the surface, while the jaws close, and keeps the place it found to the end of the run.

It reads the encoders and the joints that report load, nothing else, and takes no extra time. The idea and all numbers are from
study_firstbuild/centre.py on int-check4 (3739540), set there by looking at failed requests 0 to 59 of the development set.
"""
from dataclasses import dataclass

import numpy as np

from .core import Part


@dataclass(frozen=True)
class Settings:
    fast: float = .015          # m/s while a finger pushes with more than ``firm``
    firm: float = 3.            # N
    gain: float = .0012         # m/s per N below that
    least: float = .5           # N, below this the hand stands still
    most: float = .022          # m, largest correction
    tare: float = .20           # s at the end of the way in, where nothing is touched yet
    one: bool = False           # also a hand that takes the article alone


class Centre(Part):
    def __init__(self, ctl, settings=Settings()):
        super().__init__(ctl)
        self.s = settings
        self.on = (len(ctl.arms) == 2 or settings.one) and any(j.reports_load for k in ctl.arms for j in ctl.spec.arms[k])
        self.log = ctl.log["centre"] = dict(on=self.on, why=None if self.on else "one hand" if len(ctl.arms) < 2 and not settings.one else "no joint reports its load",
                                            moved_mm={}, peak_N={})
        self.tare, self.moved = {k: [] for k in ctl.arms}, {k: 0. for k in ctl.arms}

    def before(self, name):
        if name == "Enter":                         # a second attempt starts from the plan again
            self.tare, self.moved = {k: [] for k in self.tare}, {k: 0. for k in self.moved}
        return
        yield

    def aim(self, k, q):
        """3 x n: load fractions of the joints -> force on the fingertips in the room, N."""
        kin, joints = self.ctl.kin[k], self.ctl.spec.arms[k]

        def tip(q):
            p, R = kin.fk(q)
            return p + .015 * R[:, 0]
        w = np.zeros((len(joints), 3))
        for i, j in enumerate(joints):
            if j.reports_load:
                h = 1e-4 * np.eye(len(joints))[i]
                w[i] = -(tip(q + h) - tip(q - h)) / 2e-4 / j.effort
        return np.linalg.pinv(w, rcond=.1)

    def during(self, name, u):
        if not self.on or name not in ("Enter", "Grip"):
            return
        ctl, s = self.ctl, self.s
        for k in ctl.arms:
            load = np.nan_to_num(ctl.reading.load[k])
            if name == "Enter":
                if ctl.left <= s.tare:
                    self.tare[k].append(load)
                continue
            if not self.tare[k]:
                continue
            q = np.array(ctl.reading.q[k], dtype=float)
            side = ctl.kin[k].fk(q)[1][:, 1]
            f = float(side @ (self.aim(k, q) @ (load - np.mean(self.tare[k], axis=0))))
            self.log["peak_N"][k] = round(max(self.log["peak_N"].get(k, 0.), abs(f)), 2)
            v = np.sign(f) * (s.fast if abs(f) > s.firm else s.gain * abs(f) if abs(f) > s.least else 0.)
            step = float(np.clip(self.moved[k] + v * ctl.step_s, -s.most, s.most)) - self.moved[k]
            self.moved[k] += step
            level = side * (1., 1., 0.)             # the height is right by the touch: a slanted jaw must not climb the wall
            ctl.trim[k][:3] += step * level / max(level @ level, .25)
            self.log["moved_mm"][k] = round(1e3 * self.moved[k], 2)
