"""Two hands that close on one dish or bin give way sideways until both fingers of each hand press alike.

A hand that comes down beside the middle of the wall meets it with one finger. The squeeze (6 N, 11 N on a bin) is too weak to move
the stiff arm, about 7 N/mm, so the other finger never arrives and the dish slips out at the lift. Here the hand follows the push along its
closing direction, level with the surface, while the jaws close, and keeps the place it found to the end of the run.

``share`` (off by default) does the same for the hand that takes an article out of the other hand. The article sits in the first hand where the hand met it, a first build up to 10 mm farther in or
out than planned, and that is the closing direction of the second hand. Its one finger then pushes against an article that the first hand holds, its jaws are still open when the first hand
lets go, and the article falls. What it gives way by is right at the goal too: the whole scene is off by it. It stands still again as soon as its jaws are as far closed as the article is wide.

It reads the encoders and the joints that report load, nothing else, and takes no extra time. The idea and all numbers are from
study_firstbuild/centre.py on int-check4 (3739540), set there by looking at failed requests 0 to 59 of the development set.
"""
from collections import deque
from dataclasses import dataclass, replace

import numpy as np

from .core import Part, lever

HELD, STILL, NEARLY = 10, .0002, .003      # the jaws have closed on the article: they moved less than STILL (m) over so many ticks, NEARLY (m) from its believed width


@dataclass(frozen=True)
class Settings:
    fast: float = .015          # m/s while a finger pushes with more than ``firm``
    firm: float = 3.            # N
    gain: float = .0012         # m/s per N below that
    least: float = .5           # N, below this the hand stands still
    most: float = .022          # m, largest correction
    tare: float = .20           # s at the end of the way in, where nothing is touched yet
    share: float = 0.           # m/s, like ``fast`` for the hand that takes over, in "Share". 0: it stands still
    clear: float = 3.5          # N, like ``firm`` for that hand, which stands still below it
    rest: float = 0.            # m. Both hands on a bin stand still once all four fingers have arrived, if the line between them passes its middle by less than this. What the joints still read is the bin
                                # that rubs on the table and the friction of the arms, and the hands followed it with 15 mm/s: a bin that was held already was dragged over the table for 5 mm, and
                                # rattled there with 17 N. One that is held beside its middle needs just that: it braces the hands, and without it the bin turned by 4 degrees in the carry
    thin: float = .020          # m, jaws on the wall of a bin are no wider open than that


class Centre(Part):
    def __init__(self, ctl, settings=Settings()):
        super().__init__(ctl)
        self.s = settings
        taking = next((s for s in ctl.prog.segments if s.name == "Share"), None) if settings.share else None
        self.hands, self.way, self.shut = (ctl.arms, "Enter", "Grip") if taking is None else (taking.grip.strip(ctl.arms), "Receive", "Share")
        many = len(ctl.arms) == 2 or taking is not None
        self.on = many and any(j.reports_load for k in self.hands for j in ctl.spec.arms[k])
        self.log = ctl.log["centre"] = dict(on=self.on, why=None if self.on else "no joint reports its load" if many else "one hand", moved_mm={}, peak_N={})
        if taking is not None:                      # its own friction reads as up to 3 N once it moves: only what is clearly more moves it
            self.s = replace(settings, fast=settings.share, firm=settings.clear, gain=0.)
            n = ctl.prog.notes
            self.wide = ctl.prog.scene["dims"][0 if (n["pick_turn"] + n["rel"]) % 2 else 1]
        self.jaw = []
        self.rests, self.jaws = self.on and self.shut == "Grip" and ctl.prog.c["room"]["item"] == "bin" and lever(ctl.prog) < settings.rest, {k: deque(maxlen=HELD) for k in self.hands}
        self.tare, self.moved = {k: [] for k in self.hands}, {k: 0. for k in self.hands}

    def before(self, name):
        if name == "Enter":                         # a second attempt starts from the plan again
            self.tare, self.moved = {k: [] for k in self.tare}, {k: 0. for k in self.moved}
            self.jaws = {k: deque(maxlen=HELD) for k in self.jaws}
            self.log.pop("rest_s", None)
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
        if not self.on or name not in (self.way, self.shut):
            return
        ctl, s = self.ctl, self.s
        if self.rests and name == self.shut:
            for k, x in self.jaws.items():
                x.append(ctl.reading.jaw[k])
            if "rest_s" in self.log or all(len(x) == HELD and x[-1] < s.thin and abs(x[0] - x[-1]) < STILL for x in self.jaws.values()):
                self.log.setdefault("rest_s", round(ctl.left, 2))
                return
        for k in self.hands:
            load = np.nan_to_num(ctl.reading.load[k])
            if name == self.way:
                if ctl.left <= s.tare:
                    self.tare[k].append(load)
                continue
            if not self.tare[k]:
                continue
            if self.shut == "Share":                # both fingers have arrived: what it still reads is its own friction
                self.jaw.append(ctl.reading.jaw[k])
                if len(self.jaw) > HELD and self.jaw[-1] < self.wide + NEARLY and self.jaw[-HELD] - self.jaw[-1] < STILL:
                    self.log["held_mm"] = round(1e3 * self.jaw[-1], 2)
                    self.tare[k] = []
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
