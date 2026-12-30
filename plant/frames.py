"""The further frames of the robot's own depth camera, world side. Everything simulated. Off by default: without the option sight and without the planner switch nearer nothing here is ever built.

    Own       one more frame while the program runs, for control/sight.py. plant.robot puts it into the scored robot where the option sight is on for the article at hand
    farther   one more frame before the program is planned, from up to 0.30 m farther in, for control/nearer.py. score.controllers.picture asks for it where the planner switch nearer is on

This file is the one place that shapes the two frames, so that a checker can follow every number. The other side, what the controller makes of them, is control/sight.py and control/nearer.py. Since 30 December 2026
score/looks.py makes every frame a second time and refuses a run in which one differs, so whoever changes a figure here changes it there. Both stay studies until the lead takes them out (score/verdict.py, STUDY).

THE CAMERA is the one that took the first frame: a depth camera on the right post, 512 x 384 pixels, focal length 375 pixels, 1.475 m up, looking 36 degrees down (robot/home_view.py, calibration "right"). The
controller knows this nominal calibration and nothing else about it.

WHAT AN IMAGE CONTAINS. Per pixel one whole number of 16 bits: millimetres along the axis of the camera to the first surface that the ray of this pixel meets in the TRUE room, robot, article and all, or 0. No
name, no colour, no place, no uncertainty. The controller gets it as rig.api.Look: t, the moment of the exposure on the clock of its own readings; valid, always true; image. pose and sigma stay empty.

WHERE EACH NUMBER THAT SHAPES IT COMES FROM. "Hidden" is a random stream of score/conditions.py that no controller can know; numbers behind a seed name the substream.
  the scene            the simulator's own bodies at the end of the step in which the frame is taken: hands, arms, article, furniture as they stand then, with play, sag, joint errors and all
  mounting error       up to 1.5 mm each way and .7 mrad about each axis, fixed for the whole request (robot/depth.py, Synthetic): hidden stream "camera", 153. The very draws of the first frame
  the injected error   score/conditions.py moves the whole scene by ``shift`` after the first frame. For the controller that is a camera that is not where its calibration says. So here the same camera moves with the
                       scene, by the same ``shift`` (hidden stream "errors", through Errors.shift): what stood somewhere in the first frame stands there again. This is the case that sight cancels exactly
  or a turned camera   in the conditions firstbuild-turned and mid-turned the same error has another cause: the camera stands where the first frame had it, but is turned about its own place, by just as much as
                       moves the article from where it stands to where the first frame showed it (3 to 10 mrad), and reads its distance wrong by what is left. At the article nothing differs from the case above.
                       A hand that is nearer to the camera than the article is then seen less far off than it is, so sight cancels only a part
  where the base is    the camera rides on the base as that really stands and is turned, not as the wheels report it
  noise                1.2 mm times (.5 + .5 z^2), z in metres, fresh for every pixel and every frame: hidden stream "camera", 154
  lost pixels          5.5% of all, the same stream. And whatever is nearer than .28 m or farther than 3 m
  lost on the hands    ``lost``, 0 unless a job says "gloss" (score/run.py): this share of the pixels that show a hand is lost besides, as on a black or glossy surface: hidden stream "camera", 155, so that no other
                       pixel changes. Every pixel by itself; a real glossy hand would rather lose whole patches, or show wrong depths
  its own housing      the camera, its seat and its post are left out (control/sight.py, MOUNT): the lens sits inside of its box, and it can't see that
  when                 the robot has to stand in the phase "+Sight" for STILL seconds, then the frame is exposed, and DELAY seconds later it is in the reading. One frame for every stop, none without

THE FIRST FRAME IS NONE TO COMPARE WITH. It was taken before the injected error, with the camera where it stands in the simulator, and the frames of the run are taken with the error. So the floor and the robot's own resting
arm stand elsewhere in them than in the first one, by just the hidden offset, where on a robot with a camera that is really off they would stand still. No controller gets the first frame, and nothing that is worked out from it may be
handed over but the room that the planner believes (the separate reader of 30 December 2026, and score/looks.py).

WHAT IS NOT SIMULATED: wrong depths at edges, in corners and on shiny things, warm-up, light, a lens that is not quite as calibrated, a depth that is off as a whole or by patches, a picture that comes late or in part, and a camera or post that shakes or bends. The base stops
almost exactly where it is sent (off by 1.5 mm at most in r8-looks2 and r8-variants, with .2 mm of slip at the wheels): an error of a real base sight can't see, because camera and hands ride on it.

FOR THE FRAME FROM FARTHER IN: the same camera with the same mounting error, moved by what control/nearer.py asks for after the first frame, on the base with the arms; the base has slipped meanwhile by about 1.5 mm each way and .7 mrad (one
sigma), which nobody is told; noise and lost pixels are fresh: all of it hidden stream "camera", 157. The arms are folded as in the first frame. The drive itself is not simulated. The frame is taken before
any condition is known, as the first one is, so moved and turned cameras plan from the same two frames. A camera that is really turned would show things a little elsewhere from farther in, by about the turn times
the way, 3 mm at most.
"""
from dataclasses import replace

import mujoco as mj
import numpy as np

from control.sight import HAND, MOUNT
from rig import api
from robot import depth, home_view

STILL, DELAY = .25, .10     # s that the robot stands before the exposure, and from there to the controller
FRESH, GLOSS, FARTHER = 154, 155, 157       # substreams of the hidden stream "camera". Its 153 is the mounting error, robot/depth.py
SLIP, TWIST = .0015, .0007                  # m each way and rad, one sigma, by which the base is off after the drive in


class Own(depth.Synthetic):
    """Belongs to one plant.attempts.Robot, which calls ``after`` with every reading. ``seed``: of the hidden stream "camera". ``shift``: m, by which the whole scene was moved, conditions.Errors.shift.
    ``turned``: put that down to a turned camera. ``lost``: share of the pixels on the hands that are lost."""

    def __init__(self, seed, shift, turned=False, lost=0.):
        super().__init__(home_view.calibration("right"), seed)
        if not 0. <= lost < 1.:
            raise ValueError("The share of points that the hands lose is from 0 to below 1")
        self.shift, self.new, self.dull = np.asarray(shift, dtype=float), np.random.default_rng([seed, FRESH]), np.random.default_rng([seed, GLOSS])
        self.moved, self.turned, self.lost, self.w = self.shift, bool(turned), float(lost), np.zeros(3)
        self.stood, self.image, self.t, self.looked = 0, None, 0., []

    def begin(self, robot):
        """As the run begins, before the first step."""
        b = robot.v.body("base")
        self.start, self.base = (b.xpos.copy(), b.xmat.reshape(3, 3).copy()), b.id
        self.mount, self.hands = ([i for i in (mj.mj_name2id(robot.m, mj.mjtObj.mjOBJ_GEOM, n) for n in names) if i >= 0] for names in (MOUNT, [k + n for k in "ab" for n in HAND]))
        if self.turned:                             # the article stands at p + shift, and the first frame showed it at p
            there = robot.task.item.xpos - self.origin
            seen = there - self.shift
            far, was = np.linalg.norm(there), np.linalg.norm(seen)
            self.w, self.shift = np.cross(seen / was, there / far), (far - was) * there / far

    def frame(self, robot):
        m, v = robot.m, robot.v
        x0, _ = self.start
        x, R = v.xpos[self.base], v.xmat[self.base].reshape(3, 3) @ self.start[1].T
        rays = self.vec + np.cross(self.w, self.vec)
        eye, way = x + R @ (self.origin - x0) + self.shift, np.ascontiguousarray(rays / np.linalg.norm(rays, axis=1, keepdims=True) @ R.T)
        group = m.geom_group.copy()
        m.geom_group[self.mount] = 5
        try:
            n = self.cam.width * self.cam.height
            far, geom, image = np.empty(n), np.empty(n, np.int32), np.zeros(n, np.uint16)
            mj.mj_multiRay(m, v, eye, way.ravel(), np.array([1, 1, 1, 1, 1, 0], np.uint8), 1, -1, geom, far, n, 3.2)
        finally:
            m.geom_group[:] = group
        z = far * self.cos
        good = (z > .28) & (z < 3.) & (self.new.random(n) > self.drop)
        image[good] = np.rint((z[good] + self.new.normal(size=int(good.sum())) * self.noise * (.5 + .5 * z[good] ** 2)) * 1000)
        if self.lost:
            image[np.isin(geom, self.hands) & (self.dull.random(n) < self.lost)] = 0
        return image.reshape(self.cam.height, self.cam.width)

    def after(self, robot, command, reading):
        """-> the reading as it leaves the robot: with the frame, where one is due."""
        self.stood = self.stood + 1 if command.phase == "+Sight" else 0
        if self.stood == round(STILL / .005):
            self.image, self.t = self.frame(robot), reading.t
            self.looked.append(dict(t=round(reading.t, 3), true_mm=self.true(robot)))
        if self.stood == round((STILL + DELAY) / .005):
            return replace(reading, look=api.Look(t=float(self.t), valid=True, image=self.image))
        return reading

    def true(self, robot):
        """For the record alone, metrics.sight: what this look should have found. {hand: mm from where the sent joints put it to where it is, in the terms of the first frame}"""
        c, out = robot.sent, {}
        for k in "ab":
            p = robot.kin[k].fk(c.q[k])[0] + (c.base[0] if c.base else 0., 0., 0.)
            out[k] = np.round(1e3 * (robot.v.site(k + "tcp").xpos - self.moved - p), 2).tolist()
        return out


def farther(m, v, calibration, seed, d):
    """The image of the first camera from ``d`` m farther in. Moves the base in ``v`` there, slip and turn included, and the camera rides on it like the arms: they show in the picture where they showed in the first one. Until
    30 December 2026 the camera slipped alone, and a robot that compared its own folded arms in the two pictures could have read off by how much (tests/test_score_looks.py)."""
    sensor, rng = depth.Synthetic(calibration, seed), np.random.default_rng([seed, FARTHER])
    (x, y), turn = rng.normal(0., SLIP, 2), rng.normal(0., TWIST)
    b, q = v.body("base"), m.joint("chassis").qposadr[0]
    p, R = b.xpos.copy(), b.xmat.reshape(3, 3).copy()
    v.qpos[q:q + 2] += d + x, y
    v.qpos[q + 3:q + 7] = np.cos(.5 * turn), 0., 0., np.sin(.5 * turn)
    mj.mj_forward(m, v)
    R = b.xmat.reshape(3, 3) @ R.T
    sensor.rng, sensor.origin, sensor.vec = rng, b.xpos + R @ (sensor.origin - p), np.ascontiguousarray(sensor.vec @ R.T)
    return sensor.read(m, v)
