"""Correct the hand over the last centimetres from a camera on the wrist.

Robot side: ``Camera`` is a measurement model, not an image. It knows where the article is relative to the hand that
carries it, adds noise, a fixed mounting error, delay and lost frames, and reports the article in the start frame
of the base AS THE ENCODERS OF THAT ARM SEE IT. Joint zero and play are therefore corrected like a wrong map.
Controller side: ``Look`` waits for a few frames before the entry, keeps averaging while the hand goes in, and
holds the correction to the end. Position limits and the article's believed place come from the program.
"""
from collections import deque
from dataclasses import dataclass

import numpy as np

from fable import kin
from rig import api
from robot.home_layout import FURNITURE

from .core import Part

ROUND = ("cup", "shelf", "sink", "rack", "palmbrush", "plate", "bowl")      # their heading is not corrected


@dataclass(frozen=True)
class Lens:
    """Reading model of one wrist camera. Assumed figures, not measurements."""
    noise: float = .0015        # m, one sigma per axis and frame
    turn: float = .02           # rad, one sigma of the heading
    mount: float = .0007        # m, one sigma per axis of an error that stays for the whole run
    delay: float = .050         # s from exposure to the controller
    every: float = .050         # s between frames; two hands take turns
    loss: float = .15           # chance that a frame never arrives
    far: float = .15            # m from the TCP to the edge of the article, beyond that nothing is seen


@dataclass(frozen=True)
class HandLook(api.Look):
    tag: str = "a"


class Camera:
    def __init__(self, lens, tags, seed):
        self.z, self.tags = lens, tags
        self.rng = np.random.default_rng([seed, 5050])
        self.mount = {k: self.rng.normal(0., lens.mount, 3) for k in "ab"}
        self.late = deque()
        self.n = 0

    def frame(self, robot, reading):
        z = self.z
        if reading.t + 1e-9 >= self.n * z.every:
            tag = self.tags[self.n % len(self.tags)]
            self.n += 1
            noise, turn, lost = self.rng.normal(size=3), self.rng.normal(), self.rng.random() < z.loss
            self.late.append((reading.t + z.delay, None if lost else self.shot(robot, reading.t, tag, noise, turn)))
        if self.late and self.late[0][0] <= reading.t + 1e-9:
            return self.late.popleft()[1]
        return None

    def shot(self, robot, t, tag, noise, turn):
        v, d = robot.v, robot.task.d
        i = "ab".index(tag)
        article, hand = v.body("article"), v.site(tag + "tcp")
        gap = article.xpos - hand.xpos
        if np.linalg.norm(gap) - .5 * max(d["dims"][:2]) > self.z.far or robot.servo.gap().reshape(2, 2)[i].sum() < .02:
            return HandLook(t=t, valid=False, tag=tag)
        enc, _ = robot.servo.sensor.position()
        pose = kin.forward(robot.kin[tag].arm, enc[6 * i:6 * i + 6], (robot.servo.sensor.odometry()[0], 0., 0.))
        turned = kin.hand_axes(pose) @ hand.xmat.reshape(3, 3).T    # what the encoders believe against the truth
        at = pose[:3] + turned @ (gap + self.mount[tag] + self.z.noise * noise)
        axis = turned @ article.xmat.reshape(3, 3)[:, 0]
        return HandLook(t=t, valid=True, pose=np.r_[at, np.arctan2(axis[1], axis[0]) + self.z.turn * turn],
                        sigma=np.array([self.z.noise] * 3 + [self.z.turn]), tag=tag)


@dataclass(frozen=True)
class Settings:
    frames: int = 5             # per hand, before the entry
    patience: float = 1.2       # s to wait for them
    last: float = .8            # share of the entry after which the correction is frozen
    rate: float = .03           # m/s, change of the correction during the entry
    most: tuple = (.025, .15)   # m, rad: a larger correction is not believed
    height: bool = True         # False leaves the height to the feeling part


class Look(Part):
    def __init__(self, ctl, settings=Settings()):
        super().__init__(ctl)
        self.s = settings
        d = ctl.prog.c["room"]
        self.on = d["item"] not in FURNITURE
        self.home = np.array([d["x"] + d["drive"], d["y"], d["z"], d["yaw"]])
        self.use = np.array([1., 1., settings.height, d["item"] not in ROUND])
        self.log = ctl.log["look"] = dict(on=self.on)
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
