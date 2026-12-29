"""World side of control/sight.py: the robot's own depth camera takes one more frame when the controller stands still for it. A study entry around score.run:one. From int-study7 (study7/sight.py, 0fef687).

    python -m simq submit --batch NAME --track pkg3 --entry study17.sight:one --jobs jobs.jsonl --priority 25      (jobs with "options": {"sight": true, ...}, "study": true; python -m study17.jobs)

The injected offset moves the scene after the first frame. For the controller this is a camera that is not where its calibration says, so the same camera is moved with the scene here: what it saw in the
first frame it would see in the same place again. It rides on the base as that really stands, has the mounting error of the first frame and new noise, and sees hands, arms, article and furniture as they
really are. Its housing is left out, as it can't see that. The frame leaves DELAY after the exposure. NOT CHECKED by score/looks.py, which knows the cameras on the hands only.

"world": {"turned": true} in a job puts the same error down to another cause: the camera stands where the robot thinks but is turned, by as much as moves the article to where the first frame showed it (and
reads its distance wrong by the rest). Then a hand that is nearer to the camera than the article is seen less far off than it is, and only a look beside the article measures the whole error.

runs[n]["sight"]: what every look should have found, from the simulator. The controller gets nothing of it.
"""
from dataclasses import replace
from unittest.mock import patch

import mujoco as mj
import numpy as np

from control.sight import MOUNT
from rig import api
from robot import depth, home_view

STILL, DELAY = .25, .10     # s that the robot stands before the exposure, and from there to the controller


class Again(depth.Synthetic):
    def __init__(self, seed, shift, turned=False):
        super().__init__(home_view.calibration("right"), seed)
        self.shift, self.new, self.start = np.asarray(shift, dtype=float), np.random.default_rng([seed, 154]), None
        self.turned, self.w = turned, np.zeros(3)

    def begin(self, robot):
        b = robot.v.body("base")
        self.start = b.xpos.copy(), b.xmat.reshape(3, 3).copy()
        self.base = b.id
        if self.turned:                             # the article stands at p + shift, and the first frame showed it at p
            there = robot.task.item.xpos - self.origin
            seen = there - self.shift
            far, was = np.linalg.norm(there), np.linalg.norm(seen)
            self.w, self.shift = np.cross(seen / was, there / far), (far - was) * there / far

    def frame(self, robot):
        m, v = robot.m, robot.v
        x0, R0 = self.start
        x, R = v.xpos[self.base], v.xmat[self.base].reshape(3, 3) @ R0.T
        rays = self.vec + np.cross(self.w, self.vec)
        eye, way = x + R @ (self.origin - x0) + self.shift, np.ascontiguousarray(rays / np.linalg.norm(rays, axis=1, keepdims=True) @ R.T)
        group = m.geom_group.copy()
        for n in MOUNT:
            i = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, n)
            if i >= 0:
                m.geom_group[i] = 5
        try:
            n = self.cam.width * self.cam.height
            far, geom, image = np.empty(n), np.empty(n, np.int32), np.zeros(n, np.uint16)
            mj.mj_multiRay(m, v, eye, way.ravel(), np.array([1, 1, 1, 1, 1, 0], np.uint8), 1, -1, geom, far, n, 3.2)
        finally:
            m.geom_group[:] = group
        z = far * self.cos
        good = (z > .28) & (z < 3.) & (self.new.random(n) > self.drop)
        image[good] = np.rint((z[good] + self.new.normal(size=int(good.sum())) * self.noise * (.5 + .5 * z[good] ** 2)) * 1000)
        return image.reshape(self.cam.height, self.cam.width)


def give(robot, seed, shift, **world):
    """Lets this robot hand the frame over in Reading.look."""
    eye, step = Again(seed, shift, **world), robot.step
    eye.begin(robot)
    state, robot.looked = dict(stood=0, frame=None, t=0.), []

    def true():
        """{hand: mm from where the sent joints put it to where it is, in the terms of the first frame}"""
        c, out = robot.sent, {}
        for k in "ab":
            p = robot.kin[k].fk(c.q[k])[0] + (c.base[0] if c.base else 0., 0., 0.)
            out[k] = np.round(1e3 * (robot.v.site(k + "tcp").xpos - shift - p), 2).tolist()
        return out

    def stepped(command):
        reading = step(command)
        state["stood"] = state["stood"] + 1 if command.phase == "+Sight" else 0
        if state["stood"] == round(STILL / .005):
            state.update(frame=eye.frame(robot), t=reading.t)
            robot.looked.append(dict(t=round(reading.t, 3), true_mm=true()))
        if state["stood"] == round((STILL + DELAY) / .005):
            return replace(reading, look=api.Look(t=float(state["t"]), valid=True, image=state["frame"]))
        return reading
    robot.step = stepped
    return robot


def one(p):
    from score import conditions, run, sets
    p = dict(p)
    world, made = p.pop("world", {}), []
    if not p.get("options", {}).get("sight"):
        return run.one(p)
    request, salt = sets.request(p["set"], p["index"], p.get("claim")), sets.salt(p["set"], p.get("claim"))
    seed, build, builder = conditions.hidden(salt, request, "camera"), run.build, conditions.builder

    def noted(errors, room, true_room):
        maker = builder(errors, room, true_room)

        def makes(c, plan):
            return maker(c, plan)
        makes.shift = errors.shift
        return makes

    def built(prog, c, options, **kw):
        made.append(give(build(prog, c, options, **kw), seed, kw["build"].shift, **world))
        return made[-1]
    with patch.object(run, "build", built), patch.object(conditions, "builder", noted):
        out = run.one(p)
    ran = [x for x in made if x.i]                  # the decoy of the leak check is built and never steps
    for r in out["runs"]:
        if r["executed"] and r["metrics"].get("broke") is None:
            r["sight"] = ran[r["metrics"]["order"]].looked
    return out
