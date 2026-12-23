"""Correct the hand over the last centimetres from a camera on the wrist (Reading.look).

``Look`` waits for a few frames before the entry, keeps averaging while the hand goes in, and holds the correction to
the end. Limits and the article's believed place come from the program. The simulated camera is plant/camera.py.
"""
from dataclasses import dataclass

import numpy as np

from fable import kin
from rig import api
from robot.home_layout import FURNITURE

from .core import Part

ROUND = ("cup", "shelf", "sink", "rack", "palmbrush", "plate", "bowl")      # their heading is not corrected


@dataclass(frozen=True)
class Settings:
    frames: int = 5             # per hand, before the entry
    patience: float = 1.2       # s to wait for them
    last: float = .8            # share of the entry after which the correction is frozen
    rate: float = .03           # m/s, change of the correction during the entry
    most: tuple = (.025, .15)   # m, rad: a larger correction is not believed
    height: bool = True         # False leaves the height to the feeling part
    fill: bool = False          # beside ``feel``: True corrects the height where that part finds no place to touch (bins, slanted hands).
                                # False leaves the height alone there too, as in the lists queued on 23 December


@dataclass(frozen=True)
class HandLook(api.Look):
    """Reading.look of a robot with a camera on each hand: ``tag`` says whose it is."""
    tag: str = "a"


class Look(Part):
    def __init__(self, ctl, settings=Settings()):
        super().__init__(ctl)
        self.s = settings
        d = ctl.prog.c["room"]
        self.on = d["item"] not in FURNITURE
        self.home = np.array([d["x"] + d["drive"], d["y"], d["z"], d["yaw"]])
        self.use = np.array([1., 1., settings.height, d["item"] not in ROUND])
        self.log = ctl.log["look"] = dict(on=self.on, **({} if self.on else dict(why="furniture is not corrected")))
        self.seen = {k: [] for k in ctl.arms}
        self.newest = -1.

    def take(self):
        """Keep the frame of this reading as an error of the believed place, in the frame of the commands."""
        look, c = self.ctl.reading.look, self.ctl.plain
        if look is None or not look.valid or look.t <= self.newest or getattr(look, "tag", None) not in self.seen:
            return
        self.newest = look.t
        e = np.asarray(look.pose, dtype=float) - self.home
        e[0] -= self.ctl.reading.base[0] - c.base[0]        # the arm is commanded from where the base should stand
        e[3] = kin.wrap(e[3])
        self.seen[look.tag].append(e)

    def goal(self, tag):
        """Mean of the frames near their median, or None when it is too large to believe."""
        e = np.array(self.seen[tag])
        near = np.abs(e - np.median(e, axis=0))[:, :3].max(axis=1) < .006
        d = e[near].mean(axis=0) if near.any() else np.median(e, axis=0)
        if np.linalg.norm(d[:3]) > self.s.most[0]:
            return None
        d[3] = np.clip(d[3], -self.s.most[1], self.s.most[1])
        return d * self.use

    def before(self, name):
        if not self.on or name != "Enter":
            return
        self.seen = {k: [] for k in self.seen}
        for _ in range(round(self.s.patience / self.ctl.step_s)):
            if min(map(len, self.seen.values())) >= self.s.frames:
                break
            yield self.ctl.wait("Look")
            self.take()
        goals = {k: self.goal(k) for k, e in self.seen.items() if len(e) >= 2}
        goals = {k: g + (0., 0., self.ctl.trim[k][2] * (not self.use[2]), 0.) for k, g in goals.items() if g is not None}
        self.log.update(frames={k: len(e) for k, e in self.seen.items()},
                        first_mm={k: np.round(1e3 * g, 2).tolist() for k, g in goals.items()})
        if goals:
            yield from self.ctl.glide("Look", goals)

    def during(self, name, u):
        if not self.on or name != "Enter":
            return
        self.take()
        if u > self.s.last:
            return
        step = self.s.rate * self.ctl.step_s
        for k, e in self.seen.items():
            g = self.goal(k) if len(e) >= 2 else None
            if g is None:
                continue
            d = (g - self.ctl.trim[k]) * self.use
            far = np.linalg.norm(d[:3]) + .1 * abs(d[3])
            self.ctl.trim[k] += d * min(1., step / max(far, 1e-9))
            self.log.setdefault("last_mm", {})[k] = np.round(1e3 * self.ctl.trim[k], 2).tolist()
