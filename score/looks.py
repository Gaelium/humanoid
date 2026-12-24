"""Searches what a camera on the hand hands to the controller: Reading.look (plant/camera.py). Used by score/run.py in every run with look or eye.

``Watch`` stands between the robot and the controller of a run. At every reading it notes where the article really is, as the encoders of each hand
would have it, and for pictures what the camera would see without any error. When a look arrives it has to pass, or the job fails with a Leak:

    fields    nothing but those of control.look.HandLook, each of its plain type
    time      exactly the time of an earlier reading, and exactly the stated delay old. Nothing fits into its last digits
    sigma     the same stated numbers in every frame, or none
    numbers   no hidden value among them (score.leaks.find)
    place     never exact. Over a run the errors must be as large as the stated noise makes them: the sum of their squares may not be smaller
              than chance allows once in a million runs, and neither may their scatter
    picture   whole numbers of depth and nothing else. Every pixel must lie within the stated error of a depth that the true scene has right there or
              next to it, and the pixels must scatter as much as stated

It misses a lot. Of 9 new leaks that a separate check planted in pictures it saw one (int-check4, check_plant_two/leaks.py, 24 December 2026): a number written into the pattern of
holes, the last digits of the depths, the frames that get lost or the memory order of the picture; a camera without its mounting error, or with half the noise; an article seen
through hand and neighbours when it is close to them; a fresh picture with an old time. Each picture would have to be compared with one rebuilt from the recorded draws.
So runs with look or eye are studies and no scores (score/verdict.py, STUDY RUNS).

Nor can it see: an error of the mounting that is smaller than stated but not zero, and knowledge in the code of the controller. The cast of the rays
is written again here on purpose. The figures (delay, noise, place on the hand) are those of plant.camera and control.eye: they are what is stated.
"""
from collections import deque
import copy

import mujoco as mj
import numpy as np
from scipy.stats import chi2

from control.look import HandLook
from fable import kin

from .leaks import Leak, find

RARE = 1e-6
KEEP = 60                       # readings, .3 s


def _fail(what):
    raise Leak("The camera on the hand would tell the controller " + what)


class Watch:
    def __init__(self, player, robot, hidden):
        self.player, self.robot, self.hidden, self.camera = player, robot, hidden, robot.camera
        self.z, self.true, self.clear = robot.camera.z, deque(maxlen=KEEP), {}
        self.rest = {"a": [], "b": []}
        kind = type(robot.camera).__name__
        self.pictures, self.new = kind == "Pictures", kind in ("Pictures", "Rays")
        self.n = self.looks = 0
        self.sigma = self.world = None

    def __getattr__(self, name):                    # log, how, why and the rest are the player's
        return getattr(self.player, name)

    def step(self, reading):
        self.note(reading.t)
        if reading.look is not None:
            self.check(reading, reading.look)
        return self.player.step(reading)

    def note(self, t):
        r, v = self.robot, self.robot.v
        self.true.append(t)
        if t + 1e-9 < self.n * self.z.every:        # no exposure at this reading
            return
        tag = self.camera.tags[self.n % len(self.camera.tags)]
        self.n += 1
        if self.new and not self.camera.awake(r):
            return
        seen = self.see(v.site(tag + "tcp")) if self.new else None
        self.clear[t] = tag, self.true_place(tag), seen
        for old in [k for k in self.clear if k < t - .3]:
            del self.clear[old]

    def true_place(self, tag):
        """x, y, z and heading of the article as the encoders of this hand would have it."""
        r, v, i = self.robot, self.robot.v, "ab".index(tag)
        enc = r.servo.sensor.position()[0][6 * i:6 * i + 6]
        pose = kin.forward(r.kin[tag].arm, enc, (r.servo.sensor.odometry()[0], 0., 0.))
        hand, article = v.site(tag + "tcp"), v.body("article")
        turned = kin.hand_axes(pose) @ hand.xmat.reshape(3, 3).T
        axis = turned @ article.xmat.reshape(3, 3)[:, 0]
        return np.r_[pose[:3] + turned @ (article.xpos - hand.xpos), np.arctan2(axis[1], axis[0])]

    def see(self, hand):
        """-> (depth without any error from the nominal place of the camera, median depth of the article)."""
        o, r = self.camera.o, self.robot
        R = hand.xmat.reshape(3, 3)
        way = o.rays @ o.axes @ R.T
        far = np.linalg.norm(way, axis=1)
        dist, geom = np.empty(len(way)), np.empty(len(way), np.int32)
        if self.world is None:                      # open bounds: with its own ones mj_multiRay leaves out some near things
            self.world = copy.copy(r.m)
            self.world.geom_aabb[:, :3], self.world.geom_aabb[:, 3:] = 0., 1e3
        mj.mj_multiRay(self.world, r.v, hand.xpos + R @ o.lens, np.ascontiguousarray(way / far[:, None]).ravel(), np.array([1, 1, 0, 1, 1, 1], np.uint8), 1, -1, geom, dist, len(way), 2.)
        depth = np.where(geom >= 0, dist / far, np.nan)
        on = np.isin(geom, list(r.task.object))
        return depth.reshape(o.height, o.width), float(np.median(depth[on])) if on.any() else o.near

    def check(self, reading, x):
        self.looks += 1
        if type(x) is not HandLook or set(vars(x)) != {"t", "valid", "pose", "sigma", "image", "tag"} or type(x.valid) is not bool or type(x.t) is not float or x.tag not in ("a", "b"):
            _fail("something that is no plain frame")
        late = round(self.z.delay / .005)
        if len(self.true) <= late or x.t != self.true[-1 - late] or x.t not in self.clear:
            _fail(f"a time that is not exactly {self.z.delay} s old")
        tag, true, clear = self.clear[x.t]
        if x.tag != tag:
            _fail("the wrong hand")
        if not x.valid:
            if x.pose is not None or x.sigma is not None or x.image is not None:
                _fail("more than that nothing was seen")
            return
        if self.pictures:
            if x.pose is not None or x.sigma is not None:
                _fail("a place beside the picture")
            return self.picture(x.image, clear[0])
        if x.image is not None:
            _fail("an image")
        for a in (x.pose, x.sigma):
            if type(a) is not np.ndarray or a.dtype != np.float64 or a.shape != (4,):
                _fail("something that is no plain frame")
        if self.sigma is None:
            self.sigma = self.stated()
        if not np.array_equal(x.sigma, self.sigma):
            _fail("an uncertainty that is not the stated one")
        found = find([x.t, x.pose, x.sigma], self.hidden)
        if found:
            _fail("a hidden value: " + "; ".join(found[:3]))
        e = x.pose - true
        e[3] = kin.wrap(e[3])
        if (np.abs(e) < 1e-7).any():
            _fail("a true place")
        self.rest[tag].append(e / self.least(clear))

    def stated(self):
        z = self.z
        if hasattr(z, "noise"):
            return np.array([z.noise] * 3 + [z.turn])
        from plant.camera import SIGMA
        return SIGMA(z)

    def least(self, clear):
        """What this frame errs by at least, one sigma, from frame to frame. For Rays it grows with the distance of what is seen."""
        z = self.z
        return np.array([z.noise] * 3 + [z.turn]) if clear is None else np.r_[[.9 * clear[1] * min(z.side[1], z.deep[1])] * 3, z.turn[1]]

    def picture(self, image, clear):
        o, z = self.camera.o, self.z
        if type(image) is not np.ndarray or image.dtype != np.uint16 or image.dtype.metadata or image.shape != (o.height, o.width) or image.base is not None and type(image.base) is not np.ndarray:
            _fail("something that is no plain picture")
        got = image > 0
        d = image * o.unit
        if got.any() and (d[got].min() < o.near - o.unit or d[got].max() > o.far + o.unit):
            _fail("a depth that the camera can't measure")
        # The camera is up to 5 sigma of its mounting error off. What it sees moves sideways by some pixels, near things by more, and uncovers what is
        # behind them. So every pixel may show any depth between the smallest and the largest one around it.
        near = np.maximum(np.nan_to_num(clear, nan=9.), .01)
        reach = np.minimum(np.ceil(5. * (z.shift / near + z.swing) * o.rays[-1, 1] ** -1 * .5 * o.height), 24.)
        reach = np.stack([_around(np.where(reach >= k, reach, 0.), k, np.max) for k in np.unique(reach).astype(int)]).max(axis=0)
        low, high = np.full(clear.shape, 9.), np.zeros(clear.shape)
        for k in np.unique(reach).astype(int):
            here = reach == k
            low[here], high[here] = _around(np.nan_to_num(clear, nan=9.), k, np.min)[here], _around(np.nan_to_num(clear, nan=0.), k, np.max)[here]
        room = 5. * z.shift + 5. * 4. * z.grain * d ** 2 + 5. * (z.scale + z.bend) * (1. + 2. * z.lean) * d + .001
        bad = got & ((d < low - room) | (d > high + room))
        if bad.sum() > max(8, .002 * got.sum()):
            _fail(f"{int(bad.sum())} pixels that show nothing of the true scene")
        # Beside each other the errors must differ: a picture without noise is smooth wherever the scene is.
        # One over the depth is a straight line across every flat surface, and its noise is the same everywhere.
        with np.errstate(divide="ignore", invalid="ignore"):
            a, b = ((1. / y)[:, 2:] - 2. * (1. / y)[:, 1:-1] + (1. / y)[:, :-2] for y in (clear, d))
        flat = (np.abs(a) < .1 * z.grain) & got[:, 2:] & got[:, 1:-1] & got[:, :-2]
        if flat.sum() > 200:
            if np.median(np.abs(b[flat])) < .4 * z.grain:
                _fail("a picture without the stated noise")

    def finish(self):
        for tag, e in self.rest.items():
            if e:
                for a in (np.array(e)[:, :3], np.array(e)[:, 3:]):          # the place and the heading, each by itself
                    if (a ** 2).sum() < chi2.ppf(RARE, a.size):
                        _fail(f"places closer to the truth than the noise allows, hand {tag}")
                    if len(a) > 3 and ((a - a.mean(axis=0)) ** 2).sum() < chi2.ppf(RARE, a.size - a.shape[1]):
                        _fail(f"places without the noise that changes from frame to frame, hand {tag}")
        return self.player.finish()


def _around(a, k, best):
    """The smallest or largest value within k pixels, up, down and to the sides."""
    for axis in (0, 1):
        wide = np.pad(a, [(k, k) if n == axis else (0, 0) for n in (0, 1)], mode="edge")
        a = best(np.lib.stride_tricks.sliding_window_view(wide, 2 * k + 1, axis=axis), axis=-1)
    return a
