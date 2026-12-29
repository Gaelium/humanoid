"""A level hand on a round article that lies farther in front than believed: notice it by the closing jaws, open, go in, close again.

Where an article stands deep in an opening the plan holds it with the ends of the pads only: its axis is planned 24 mm in front of the TCP, the pads reach 15 mm and the noses 29. If it stands 7 to 13 mm
farther still, the noses close on its front half, in front of nothing, and squeeze it out of the hand: 3 of 10 such holds among 600 development requests as a first build (study 10).

What the robot can find out by itself: the opening at which jaws should have stopped is the width of the article, which the picture shows to about 1.5 mm. When they pass it by ``past``, both noses slide
along a circle of known size, and the opening g says how far in front of the TCP its middle is: nose + sqrt(R^2 - g^2 / 4). The hand opens, goes in along its own axis by what that is more than planned,
so back to the hold that was planned, and closes again. The correction stays to the end of the run, as all others do.

That takes for true that the room is as far off as the article, because the error lies between camera and arm: the hand goes no farther into the room than planned if so. If the article alone was seen in
the wrong place, by up to ``most``, the hand comes nearer to the wall behind it than the planner allowed. It reads the jaws alone, and a jaw that reports no opening leaves it off. It happens within the
phase "Grip", which the planner switch deeper makes longer by ``seconds`` for such holds and no others (score/controllers.py).
"""
from dataclasses import dataclass, replace

import numpy as np

from fable import kin
from rig import api

from .core import Part

ROUND = ("cup", "mug", "shelf", "sink", "rack")
SHALLOW = .020                  # m that the axis is planned in front of the TCP from which on a hold counts as one with the ends of the pads


@dataclass(frozen=True)
class Settings:
    seconds: float = 2.         # s more for the phase
    past: float = .004          # m that the jaws close beyond the believed width before it is believed. 1.6 are the flats of a cup of 16 panels, 1.7 the picture. With .005 a cup was pushed 1.4 mm farther
    nose: float = .028          # m from the TCP to the edge that touches
    clear: float = .008         # m that the jaws open beyond the width before the hand moves
    speed: float = .040         # m/s on the way in
    most: float = .020          # m
    tries: int = 1


def ahead(prog):
    """How far in front of the TCP the axis of the article is planned at the grip, m, or None where a hold is not of this kind."""
    d, notes = prog.c["room"], prog.notes
    if d["item"] not in ROUND or "arm" not in notes:
        return None
    seg = next(s for s in prog.segments if s.name == "Grip")
    if len(seg.grip) != 1:
        return None
    pose = kin.forward(prog.arms[notes["arm"]], prog.at(seg.t0)[1]["ab".index(notes["arm"])], (prog.at(seg.t0)[2], 0., 0.))
    R = kin.hand_axes(pose)
    if abs(R[2, 0]) > .1:
        return None
    return float((np.array([d["x"] + d["drive"], d["y"], 0.]) - pose[:3])[:2] @ R[:2, 0])


def longer(prog, settings=Settings()):
    """Give the phase "Grip" of a shallow hold more time. The scorer's windows come from the program and move with it. -> m that the axis is in front of the TCP, or None: nothing was changed."""
    x = ahead(prog)
    if x is None or x < SHALLOW:
        return None
    i = [s.name for s in prog.segments].index("Grip")
    prog.segments[i].t1 = round(prog.segments[i].t1 + settings.seconds, 5)
    for s in prog.segments[i + 1:]:
        s.t0, s.t1 = round(s.t0 + settings.seconds, 5), round(s.t1 + settings.seconds, 5)
    prog.path.t[:] = [prog.path.t[0], *(s.t1 for s in prog.segments)]
    prog.notes["deeper"] = dict(ahead=x, **{k: getattr(settings, k) for k in ("seconds", "past")})
    prog.finish()
    return x


class Deeper(Part):
    def __init__(self, ctl, settings=Settings()):
        super().__init__(ctl)
        note = ctl.prog.notes["deeper"]
        self.s, self.tag, self.width, self.ahead = replace(settings, seconds=note["seconds"], past=note["past"]), ctl.arms[0], float(ctl.prog.width), note["ahead"]
        self.way, self.done, self.seen = None, 0, 0
        self.log = ctl.log["deeper"] = dict(on=True, ahead_mm=round(1e3 * self.ahead, 1), width_mm=round(1e3 * self.width, 1), least_mm=None)

    def during(self, name, u):
        if name != "Grip":
            return
        ctl, s, k = self.ctl, self.s, self.tag
        gap = ctl.reading.jaw[k]
        if gap is None or not np.isfinite(gap):
            return
        if self.way is None:
            self.log["least_mm"] = round(1e3 * min(gap, 1e-3 * (self.log["least_mm"] or 1e3)), 1)
            if ctl.reading.fresh:
                self.seen = self.seen + 1 if gap < self.width - s.past else 0
            if self.seen < 2 or self.done >= s.tries or ctl.left < s.seconds:
                return
            far = s.nose + float(np.sqrt(max(0., .25 * (self.width ** 2 - gap ** 2))))
            self.way = min(s.most, far - self.ahead)
            self.done += 1
            self.log.update(found_mm=round(1e3 * far, 1), step_mm=round(1e3 * self.way, 1), at_mm=round(1e3 * gap, 1))
        if self.way > 0.:                           # open, and in once there is room between the pads
            if gap > self.width + s.clear:
                step = min(self.way, s.speed * ctl.step_s)
                ctl.trim[k][:3] += step * ctl.kin[k].fk(ctl.plain.q[k])[1][:, 0] * (1., 1., 0.)
                self.way -= step
            ctl.plain = replace(ctl.plain, jaw={**ctl.plain.jaw, k: api.Grip(ctl.prog.gap)})
        else:
            self.way, self.seen = None, 0
