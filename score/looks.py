"""Searches what the cameras of the robot hand to planner and controller. Used by score/run.py. Two parts: ``Watch`` for the camera on the hand, and ``planned`` and ``Fixed`` for the further frames of the robot's own fixed camera.

THE FIXED CAMERA (option sight and planner switch nearer, plant/frames.py). Since 30 December 2026 every job with one of them goes through this, study or not, and a run that fails it is refused: the job ends with a Leak and counts as
a failure in every condition. Nothing is estimated here. Every frame is made a second time, from the stated camera, the hidden draws (score/conditions.py, stream "camera") and the errors of the run, which score/run.py hands over
and not the robot, and from the state of the simulated world at the exposure. Then it is compared pixel by pixel. The camera is written here once more on purpose: nothing of plant/frames.py or robot/depth.py runs in it.

    planned    what the planner gets: how many frames, and in each every pixel. The first one too, because the mounting error of the later ones is that of the first
    Fixed      what the controller gets while it moves. It stands where plant.frames.Own stands, and between robot and controller, and compares the very bytes that the closed process was sent (closed.Player.readings) with
               those of the reading as the robot measured it, plus a frame made here where one is due. So it holds for every reading after the first command, and for everything that such a reading carries:
                 when      70 ticks of 5 ms after the program began to stand in "+Sight", once in each stop, never else
                 time      of the exposure, 50 ticks after the beginning
                 picture   every pixel, its type, its order in memory
                 the rest  valid true, pose and sigma empty, no further field, and in the reading beside it nothing that differs from what the robot measured
               and that taking the frame leaves the simulated world as it was
    scene      that nothing stands in the scene which tells of the hidden errors but by its place: every shape is that of a world with other errors, and all furniture is moved by the injected offset or not at all. The
               rebuilt frame can't see that, because it shows the same scene

WHAT IT CAN'T SEE. Whether the stated camera is one that could be built: that is a matter of reading plant/frames.py. Three things that it states are not as a real camera would have them.
    MuJoCo's mj_multiRay leaves out some things that stand in the way: about 6 pixels in 100 show what is behind an edge of a partition, the edge of the worktop or the robot's own belt case. The first frame has always
    done so, in every score since the first. In both frames here the same call is used, so this passes. sight doesn't live on it: with frames that see every shape (score.planted:exact, r8-rays-stated and r8-rays-exact,
    14 requests that sight had won, 42 runs each) it delivered as many, 13, 14 and 9 of 14 at mid, firstbuild and firstbuild-turned, and saw the hand as well.
    The first frame was taken before the scene was moved, with the robot where it is. A program that kept the first frame and compared a resting arm in both could read off the injected offset without the joint
    errors. No controller gets the first frame, and none may.
    A lens that is not quite as calibrated, light, edges and shiny things are missing altogether.
Nor does it see five ways beside the picture, each planted and passed unseen by a separate reader (chk7r8b-plant, 30 December 2026). The committed code used none of them (chk7r8b-clean2):
    the reading before the first command: only its type, its fields and an empty look are asked for, so a number in the digits of a wrist force passes
    the state of the robot's own sensors, for example encoders that lose their hidden zero errors at an exposure
    the simulator's model, for example the friction of the article, which ``state`` doesn't hold
    the options of the controller, into which a hidden number could be written
    the request that is handed to the planner, for example the true slip of the base in it
Nor does it see knowledge in the code of the controller, or what a program does with a frame. The four figures of time and noise, STOOD, GIVEN, MOUNTED and so on, are what is stated: whoever changes them in
plant/frames.py changes them here, and until then every run is refused.

THE CAMERA ON THE HAND: Reading.look of plant/camera.py, in every run with look or eye.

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
from dataclasses import fields, replace
import pickle
import time

import mujoco as mj
import numpy as np
from scipy.stats import chi2

from control.look import HandLook
from fable import kin
from rig import api
from robot import home_view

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


# --- the robot's own fixed camera ----------------------------------------------------------------------------------------------------------------------
STOOD, GIVEN = 50, 70                   # ticks of 5 ms in the phase "+Sight" after which the frame is exposed, and after which the controller gets it
MOUNTED, SWUNG = .0015, .0007           # m and rad at most, each way and about each axis, by which the camera sits beside its nominal place
SLIP, TWIST = .0015, .0007              # m each way and rad, one sigma, by which the base is off after the drive farther in
GRAIN, LOST = .0012, .055               # m of noise at 1 m, times .5 + .5 z^2 elsewhere, and the share of lost pixels
CLOSE, FAR, REACH = .28, 3., 3.2        # m between which the camera measures, and how far a ray is followed
FIRST, FRESH, GLOSS, FARTHER = 153, 154, 155, 157       # substreams of the hidden stream "camera"
LEFT = 1000003                          # added to the seed for the camera on the left post (planner switch second)
LOWER = .25                             # m by which the right carriage stands lower with the planner switch lower
HOUSING = "depth_unit", "camera_seat", "riser-1", "riser1"
HANDS = tuple(k + n for k in "ab" for n in ("palm", "carrier", "guide", "lstem", "lpad", "lstrip", "lnose", "rstem", "rpad", "rstrip", "rnose", "pitchl", "pitchr", "yoke", "gearl", "gearr", "spindle"))
LAG = 1e-4, 1e-3                        # m, and m for each m/s or rad/s of the fastest joint, by which the drawn places may lag behind the joints: the stepper leaves them as they were a quarter of a millisecond before


def _odd(what):
    raise Leak("The robot's own camera would tell " + what)


class Eye:
    """The stated camera: its nominal place, the error of its mount, its noise."""

    def __init__(self, seed, nominal=None):
        self.o, self.rng = nominal or home_view.calibration("right"), np.random.default_rng([seed, FIRST])
        self.at = np.array(self.o.eye) + self.rng.uniform(-MOUNTED, MOUNTED, 3)
        way = self.o.rays + np.cross(self.rng.uniform(-SWUNG, SWUNG, 3), self.o.rays)
        self.way = way / np.linalg.norm(way, axis=1, keepdims=True)
        self.along = self.way @ self.o.axes[2]

    def cast(self, m, v, at, way):
        """-> (depth along the axis of the camera, the shape that is seen there) of every pixel"""
        far, geom = np.empty(len(way)), np.empty(len(way), np.int32)
        mj.mj_multiRay(m, v, at, np.ascontiguousarray(way).ravel(), np.array([1, 1, 1, 1, 1, 0], np.uint8), 1, -1, geom, far, len(way), REACH)
        return far * self.along, geom

    def picture(self, z, rng):
        image = np.zeros(z.size, np.uint16)
        got = (z > CLOSE) & (z < FAR) & (rng.random(z.size) > LOST)
        z = z[got]
        image[got] = np.rint((z + rng.normal(size=z.size) * GRAIN * (.5 + .5 * z * z)) * 1000)
        return image.reshape(self.o.height, self.o.width)


def _ride(eye, v, base, start):
    """Where the camera is and looks when the base has moved from ``start`` to where it stands in ``v``."""
    R = v.xmat[base].reshape(3, 3) @ start[1].T
    return v.xpos[base] + R @ (eye.at - start[0]), R


def _stand(v, base):
    return v.xpos[base].copy(), v.xmat[base].reshape(3, 3).copy()


def pixels(got, want):
    """What differs between two pictures, in words, or None."""
    if type(got) is not np.ndarray or got.dtype != np.uint16 or got.dtype.metadata or got.shape != want.shape:
        return "something that is no plain picture"
    odd = got != want
    if not odd.any():
        return None if pickle.dumps(got, 5) == pickle.dumps(want, 5) else "a picture that lies in memory in another way than one from a camera"
    n, holes, off = int(odd.sum()), int((odd & ((got == 0) != (want == 0))).sum()), np.abs(got.astype(int) - want)[odd & (got > 0) & (want > 0)]
    return f"a picture that is not that of the stated camera: {n} of {want.size} pixels differ" + f", {holes} of them lost in one and not in the other" * bool(holes) + (f", the others by {np.median(off):.0f} mm in the middle and {off.max()} at most" if len(off) else "")


def planned(case, room, seed, given, second=False, lower=False, nearer=False):
    """Raises Leak unless ``given``, what a planner gets of its cameras (score.controllers.picture: calibration, image, and so on), shows the true room as the stated cameras do. The calibrations are the business of leaks.camera.
    ``seed``: of the hidden stream "camera". -> how many pictures"""
    from fable import hardware
    from fable.world import settings, stub_plan
    _, m, v, _, _ = hardware.build(settings(case, room), stub_plan())
    if lower:
        v.qpos[m.joint("blift").qposadr[0]] -= LOWER
        mj.mj_forward(m, v)
    eye = Eye(seed)
    want = [eye.picture(eye.cast(m, v, eye.at, eye.way)[0], eye.rng)]
    if second:
        from control import see
        left = Eye(seed + LEFT, see.second())
        want.append(left.picture(left.cast(m, v, left.at, left.way)[0], left.rng))
    if nearer:
        from control import nearer as n
        rng, base = np.random.default_rng([seed, FARTHER]), m.body("base").id
        start, q = _stand(v, base), m.joint("chassis").qposadr[0]
        (x, y), turn = rng.normal(0., SLIP, 2), rng.normal(0., TWIST)
        v.qpos[q:q + 2] += n.way(case["task"], eye.o, want[0]) + x, y
        v.qpos[q + 3:q + 7] = np.cos(.5 * turn), 0., 0., np.sin(.5 * turn)
        mj.mj_forward(m, v)                     # the arms ride with the base, as the camera does: what the robot sees of itself says nothing about the slip
        at, R = _ride(eye, v, base, start)
        want.append(eye.picture(eye.cast(m, v, at, eye.way @ R.T)[0], rng))
    if len(given) != 2 * len(want):
        _odd(f"the planner more than {len(want)} pictures")
    for n, (got, true) in enumerate(zip(given[1::2], want), 1):
        if why := pixels(got, true):
            _odd(f"the planner, in picture {n} of {len(want)}, {why}")
    return len(want)


def scene(m, v, other, errors, others):
    """Raises Leak when something in the simulated world of a run differs from that of a world with other hidden errors, but by the injected offset. ``m``, ``v`` and ``errors`` of the run, ``other`` (m, v) and
    ``others`` of the other world, both as the run begins."""
    n, w = other
    name = lambda i: m.geom(i).name or f"shape {i}"
    if m.ngeom != n.ngeom or any(m.geom(i).name != n.geom(i).name for i in range(m.ngeom)):
        _odd("the controller of a thing that stands in this scene alone")
    d, by, body = v.geom_xpos - w.geom_xpos, errors.shift - others.shift, m.geom_bodyid
    robot, near = m.body_rootid[body] == m.body("base").id, lambda a, b: np.abs(a - b).reshape(m.ngeom, -1).max(axis=1) < 1e-6
    # The robot begins with the joint errors of each world, so of the robot the parts are compared and not the places. What stands on the floor or ends behind the robot is stretched: it gets half of the offset, and its size as much
    half = np.abs(d - .5 * by) < 1e-6
    part = near(m.geom_pos, n.geom_pos) & near(m.geom_quat, n.geom_quat) & near(m.body_pos[body], n.body_pos[body]) & near(m.body_quat[body], n.body_quat[body])
    place = ((np.abs(d) < 1e-6) | (np.abs(d - by) < 1e-6) | half).all(axis=1) & near(v.geom_xmat, w.geom_xmat)
    size = np.abs(m.geom_size - n.geom_size)
    fine = np.where(robot, part & (size < 1e-9).all(axis=1), place & ((size < 1e-9) | half.any(axis=1)[:, None] & (size <= .5 * np.abs(by).max() + 1e-6)).all(axis=1)) \
        & (m.geom_type == n.geom_type) & (m.geom_group == n.geom_group) & near(m.geom_rgba, n.geom_rgba)
    if not fine.all():
        _odd("the controller of the hidden errors by the shape or the place of " + ", ".join(name(i) for i in np.flatnonzero(~fine)[:4]))


class Fixed:
    """One run with the option sight. Takes the place of plant.frames.Own in the robot, which then hands every reading and what became of it through here, and that of the controller in rig.play.run.
    ``seed``: of the hidden stream "camera". ``errors``: conditions.Errors of this run. ``lost``: the share of points that black hands lose (gloss). ``charged``: s that the robot stands for the computing of one look.
    ``planned``: what the record says of the frames before the plan."""

    def __init__(self, player, robot, seed, errors, lost=0., charged=None, planned=None):
        self.player, self.robot, self.own, self.lost, self.charged, self.planned = player, robot, robot.own, lost, charged, planned or {}
        robot.own, m, v = self, robot.m, robot.v
        self.eye, self.fresh, self.dull = Eye(seed), np.random.default_rng([seed, FRESH]), np.random.default_rng([seed, GLOSS])
        named = lambda names: [i for i in (mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, n) for n in names) if i >= 0]
        self.m, self.hands, self.base = copy.copy(m), named(HANDS), m.body("base").id        # the shapes as the run begins
        self.m.geom_group[named(HOUSING)] = 5
        self.start, self.way, self.shift = _stand(v, self.base), self.eye.way, errors.shift
        if errors.condition.turned:             # the first frame showed the article at p, it stands at p + shift, and the camera has only turned about itself and reads its distance wrong
            there = v.xpos[m.body("article").id] - self.eye.at
            far, was = np.linalg.norm(there), np.linalg.norm(there - self.shift)
            self.way = self.way + np.cross(np.cross((there - self.shift) / was, there / far), self.way)
            self.shift = (far - was) * there / far
        self.way = self.way / np.linalg.norm(self.way, axis=1, keepdims=True)
        self.again, self.bits = mj.MjData(self.m), np.empty(mj.mj_stateSize(m, mj.mjtState.mjSTATE_INTEGRATION))
        self.phase = self.want = self.image = None
        self.stood, self.taken, self.looks, self.checked = 0, [], [], 0.

    def __getattr__(self, name):                # log, how, why and the rest are the player's
        return getattr(self.player, name)

    @property
    def looked(self):
        return self.own.looked

    def state(self):
        mj.mj_getState(self.robot.m, self.robot.v, self.bits, mj.mjtState.mjSTATE_INTEGRATION)
        return self.bits.tobytes()

    def frame(self):
        v = self.robot.v
        self.again.qpos[:] = v.qpos
        mj.mj_kinematics(self.m, self.again)
        if np.abs(self.again.geom_xpos - v.geom_xpos).max() > LAG[0] + LAG[1] * np.abs(v.qvel).max():
            _odd("the controller of a world that is not the simulated one: its shapes don't stand where the joints put them")
        at, R = _ride(self.eye, v, self.base, self.start)
        z, geom = self.eye.cast(self.m, v, at + self.shift, self.way @ R.T)
        image = self.eye.picture(z, self.fresh)
        if self.lost:
            image[(np.isin(geom, self.hands) & (self.dull.random(z.size) < self.lost)).reshape(image.shape)] = 0
        return image

    def after(self, robot, command, reading):
        """The robot has measured ``reading``. What goes on to the controller has to be this, or this and the frame that is due."""
        t = time.perf_counter()
        self.stood, look = self.stood + 1 if self.phase == "+Sight" else 0, None
        if self.stood == STOOD:
            self.image = self.frame()
            self.taken.append(reading.t)
        if self.stood == GIVEN:
            look = api.Look(t=float(self.taken[-1]), valid=True, image=self.image)
        self.want = pickle.dumps(reading if look is None else replace(reading, look=look), 5), look is not None
        before = self.state()
        self.checked += time.perf_counter() - t
        out = self.own.after(robot, command, reading)
        t = time.perf_counter()
        if self.state() != before:
            _odd("the controller something by moving the simulated world as it takes a frame")
        if len(self.own.looked) != len(self.taken):
            _odd(f"something by {len(self.own.looked)} exposures where {len(self.taken)} were due")
        self.checked += time.perf_counter() - t
        return out

    def step(self, reading):
        want, self.want, first = self.want, None, not self.player.readings
        if first and (type(reading) is not api.Reading or list(vars(reading)) != [f.name for f in fields(api.Reading)] or reading.look is not None):
            _odd("the controller something before the first command")
        t = time.perf_counter()
        command = self.player.step(reading)
        took = time.perf_counter() - t
        got = self.player.readings[-1]
        if not first and (want is None or got != want[0]):
            _odd("the controller " + (self.why_not(pickle.loads(got), pickle.loads(want[0])) if want else "something that the robot didn't measure"))
        if want and want[1]:
            self.looks.append((self.taken[-1], took))
        self.phase = command.phase if command is not None else None
        return command

    @staticmethod
    def why_not(got, want):
        """What is wrong with a reading, in words."""
        if type(got) is not api.Reading or list(vars(got)) != list(vars(want)):
            return "something in a reading that has no place there"
        rest = [k for k in vars(want) if k != "look" and pickle.dumps(getattr(got, k), 5) != pickle.dumps(getattr(want, k), 5)]
        if rest:
            return f"something by other numbers than those that were measured: {', '.join(rest)}"
        a, b = got.look, want.look
        if a is None or b is None:
            return "something by a frame that doesn't come when one is due" if a is None else "something by a frame when none is due"
        if type(a) is not api.Look or list(vars(a)) != list(vars(b)) or a.pose is not None or a.sigma is not None:
            return "more than a picture and its time"
        if type(a.t) is not float or a.t != b.t:
            return "something by a time that is not that of the exposure"
        if a.valid is not True:
            return "something by the word valid"
        return pixels(a.image, b.image) or "something by the way in which a reading is packed"

    def report(self):
        """For the record, metrics. looks_s: wall time of this computer for the step in which the controller got each frame, the way to the closed process and back included. charged_s: what the robot stood still for it."""
        return dict(frames=dict(self.planned, exposed=[round(t, 3) for t in self.taken], given=len(self.looks), charged_s=self.charged), looks_s=[round(x, 3) for _, x in self.looks], check_s=round(self.checked, 2))
