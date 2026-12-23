"""Measurement model of a wrist camera, robot side of control.look. No image is made.

It knows where the article is relative to the hand that carries it, adds noise, a fixed mounting error, delay and lost
frames, and reports the article in the start frame of the base AS THE ENCODERS OF THAT ARM SEE IT. Joint zero and play
are therefore corrected like a wrong map. All figures are assumptions, not measurements.
"""
from collections import deque
from dataclasses import dataclass

import numpy as np

from fable import kin
from rig import api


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
