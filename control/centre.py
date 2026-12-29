"""Two hands that close on one dish or bin give way sideways until both fingers of each hand press alike.

A hand that comes down beside the middle of the wall meets it with one finger. The squeeze (6 N, 11 N on a bin) is too weak to move
the stiff arm, about 7 N/mm, so the other finger never arrives and the dish slips out at the lift. Here the hand follows the push along its
closing direction, level with the surface, while the jaws close, and keeps the place it found to the end of the run.

It reads the encoders and the joints that report load, nothing else, and takes no extra time. The idea and all numbers are from
study_firstbuild/centre.py on int-check4 (3739540), set there by looking at failed requests 0 to 59 of the development set.

``turn``, off by default (study 10): the correction that was found at the grip turns with the dish. See Centre.turned.

``carry``, off by default (study 10): two stiff arms never keep their distance exactly, because the joint zeros of each are off by themselves. On the way with a bowl it changed by 2.4 mm. The hands then push
the dish together or pull at it, that uses up the friction of the pads, and the dish turns or slips out. Hands that lean feel it: along a hand that leans in by 25 degrees the load cell sees 0.4 of
such a push. So from the lift to the tare before the landing both hands move apart or together, each by half, until the sum of the two cells is again what it was when the dish had just been lifted. The sum of
both leaves out what the base does to both alike, and the dish stays where it is between them. Needs a load cell in each hand; one that gives no number, or always the same, leaves it as it is.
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
    turn: bool = False          # what the two hands were moved against each other turns with the dish on the way to the goal
    carry: float = 0.           # m/s per N of push between the hands that carry a dish. 0: off. .0004 is about 3 per second with two arms of 7 N/mm
    free: float = .8            # N of that push which is left alone
    far: float = .006           # m that each hand gives way at most
    lean: float = .2            # share of the push that the cell must see


class Centre(Part):
    def __init__(self, ctl, settings=Settings()):
        super().__init__(ctl)
        self.s = settings
        self.on = len(ctl.arms) == 2 and any(j.reports_load for k in ctl.arms for j in ctl.spec.arms[k])
        self.log = ctl.log["centre"] = dict(on=self.on, why=None if self.on else "one hand" if len(ctl.arms) < 2 else "no joint reports its load",
                                            moved_mm={}, peak_N={})
        self.tare, self.moved = {k: [] for k in ctl.arms}, {k: 0. for k in ctl.arms}
        self.share = settings.carry > 0. and self.on and ctl.spec.wrist_force and ctl.prog.c["room"]["item"] in ("bowl", "plate")
        self.first, self.push, self.given, self.raw = [], 0., 0., []
        self.turns, self.heading = settings.turn and self.on, None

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

    def turned(self, name):
        """What moves the two hands apart from their plan by different amounts was found at the grip, in the terms of the room: where the wall of the dish is, and what each arm is off. The dish then turns on its way,
        by up to 90 degrees, and its wall with it. A correction that stays as it is in the room would then press the hands together or pull them apart, by up to 1.4 times its size. So half the
        difference of both turns with the hands. The mean of both is where the scene is, at the goal as at the start, and stays."""
        ctl = self.ctl
        x = ctl.kin[ctl.arms[0]].fk(ctl.plain.q[ctl.arms[0]])[1][:, 1]             # the axis along which the jaws close is level, or nearly
        now = float(np.arctan2(x[1], x[0]))
        if self.heading is not None and name in ("Lift", "Transfer", "Lower", "Tare", "Place", "Land"):
            a = now - self.heading
            a -= 2. * np.pi * round(a / (2. * np.pi))
            if a:
                one, two = (ctl.trim[k] for k in ctl.arms)
                mean, half = .5 * (one[:2] + two[:2]), .5 * (one[:2] - two[:2])
                half = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]) @ half
                one[:2], two[:2] = mean + half, mean - half
                self.log["turned_deg"] = round(self.log.get("turned_deg", 0.) + float(np.degrees(a)), 3)
                self.log["apart_mm"] = round(2e3 * float(np.hypot(*half)), 2)
        self.heading = now

    def follow(self, name):
        """The hands that carry a dish give way to a push between them."""
        ctl, s, r = self.ctl, self.s, self.ctl.reading
        cells = [r.wrist_N[k] for k in ctl.arms]
        if not r.fresh or any(f is None or not np.isfinite(f) for f in cells):
            return
        self.raw = [*self.raw, cells][-24:]
        if len(self.raw) == 24 and (np.ptp(self.raw, axis=0) == 0.).any():
            self.share = False
            self.log["carry"] = "a cell does not move"
            return
        if name == "Lift":
            if ctl.left <= s.tare:
                self.first.append(sum(cells))
            return
        if len(self.first) < 5:
            return
        at = {k: ctl.kin[k].fk(ctl.plain.q[k]) for k in ctl.arms}
        apart = {k: at[k][0] - at[ctl.arms[1 - i]][0] for i, k in enumerate(ctl.arms)}
        out = {k: v * (1., 1., 0.) / np.linalg.norm(v[:2]) for k, v in apart.items()}
        seen = [float(at[k][1][:, 0] @ out[k]) for k in ctl.arms]       # share of a push outward that lies along the hand: below 0, the hands lean in
        if max(seen) > -s.lean:
            return
        self.push += .15 * ((sum(cells) - np.mean(self.first)) / -sum(seen) - self.push)
        step = s.carry * (self.push - np.clip(self.push, -s.free, s.free)) * ctl.step_s
        step = float(np.clip(self.given + step, -s.far, s.far)) - self.given
        self.given += step
        for k in ctl.arms:
            ctl.trim[k][:3] += step * out[k]
        self.log.update(carry_mm=round(1e3 * self.given, 2), carry_N=round(max(self.log.get("carry_N", 0.), abs(self.push)), 2))

    def during(self, name, u):
        if self.turns:
            self.turned(name)
        if self.share and name in ("Lift", "Transfer", "Lower"):
            self.follow(name)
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
