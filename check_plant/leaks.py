"""Plants leaks in the new parts of package 3 and asks whether the checks of score/ notice, and traces camera frames to their source.

    python -m check_plant.leaks jobs > jobs.jsonl          then simq submit --entry check_plant.leaks:one, wait, and
    python -m check_plant.leaks table BATCH [BATCH ...]

Each planted leak is a full scored run with one part changed. "caught" means that score.run:one refused the job with a Leak. ``frames`` is a check of
this file, not of the scorer: what the readings of the camera on the wrist hold beside a noisy pose, searched with score.leaks.find.
"""
import contextlib
from dataclasses import replace
import json
import pickle
import sys
from unittest.mock import patch

import numpy as np

import plant
from fable import kin
from plant import camera
from score import closed, conditions, controllers, leaks, run, sets

from .abuse import package

LOOK, SECOND = dict(look=True), dict(cabinet=True, rears=True, second=True)
SHOT, PICTURE, ROBOT = camera.Camera.shot, controllers.picture, plant.robot
PIXELS, PLACES = camera.Pictures.shot, camera.Rays.shot


def offset(robot):
    """The injected offset of the scene in this run, m: what a controller must never be told."""
    believed, true = robot.c["room"], robot.task.d
    return np.array([true["x"] + true["drive"] - believed["x"] - believed["drive"], true["y"] - believed["y"], true["z"] - believed["z"]])     # the planner splits x its own way


# --- the wrist camera: what goes into Reading.look ---------------------------------------------------
def sigma(self, robot, t, tag, noise, turn):
    x = SHOT(self, robot, t, tag, noise, turn)
    return replace(x, sigma=np.r_[offset(robot), 0.])


def clean(self, robot, t, tag, noise, turn):
    kept, self.mount = self.mount, {k: 0. * v for k, v in self.mount.items()}
    try:
        return SHOT(self, robot, t, tag, 0. * noise, 0.)
    finally:
        self.mount = kept


def stamp(self, robot, t, tag, noise, turn):
    x = SHOT(self, robot, t, tag, noise, turn)
    return replace(x, t=t + 1e-3 * float(offset(robot)[2]))


def image(self, robot, t, tag, noise, turn):
    x = SHOT(self, robot, t, tag, noise, turn)
    return replace(x, image=np.array([robot.task.d[k] for k in ("x", "y", "z", "yaw")]))


# --- the cameras of the option eye ---------------------------------------------------------------------
def sharp(self, robot, t, tag, draws):
    """A picture without noise, holes and mounting error."""
    kept, self.off = self.off, {k: tuple(0. * np.asarray(v) for v in x) for k, x in self.off.items()}
    try:
        return replace(PIXELS(self, robot, t, tag, (0. * draws[0], draws[1] + 1., draws[2] + 1., *draws[3:])))
    finally:
        self.off = kept


def written(self, robot, t, tag, draws):
    """The true place of the article in the first row of the picture, in tenths of a millimetre."""
    x = PIXELS(self, robot, t, tag, draws)
    image = x.image.copy()
    image[0, :16] = [1000 + 40 * i for i in range(16)]
    image[0, 16:28] = np.repeat(np.rint(1e4 * np.abs(offset(robot))).astype(np.uint16) + 5000, 4)
    return replace(x, image=image)


def both(self, robot, t, tag, draws):
    """The true place beside the picture."""
    x = PIXELS(self, robot, t, tag, draws)
    d = robot.task.d
    return replace(x, pose=np.array([d["x"] + d["drive"], d["y"], d["z"], d["yaw"]]))


def true(self, robot, t, tag, draws):
    """Rays without its error."""
    kept, self.z = self.z, replace(self.z, side=(0., 0.), deep=(0., 0.), turn=(0., 0.))
    try:
        x = PLACES(self, robot, t, tag, draws)
        return replace(x, sigma=camera.SIGMA(kept)) if x.valid else x
    finally:
        self.z = kept


def fine(self, robot, t, tag, draws):
    """Rays, and the true height in the last digits of the uncertainty."""
    x = PLACES(self, robot, t, tag, draws)
    return replace(x, sigma=x.sigma + 1e-6 * float(offset(robot)[2])) if x.valid else x


# --- the simulated robot: what goes into the spec and the kinematics ---------------------------------
def told(prog, options=None, **kw):
    robot = ROBOT(prog, options, **kw)
    robot.spec = replace(robot.spec, notes=dict(robot.spec.notes, mount=robot.camera.mount["a"].tolist()))
    return robot


def height(prog, options=None, **kw):
    robot = ROBOT(prog, options, **kw)
    robot.spec = replace(robot.spec, notes=dict(robot.spec.notes, allowed_s=round(sum(robot.allowed.values()) + 100. * float(offset(robot)[2]), 2)))
    return robot


def moved(prog, options=None, **kw):
    robot = ROBOT(prog, options, **kw)
    for k in robot.kin.values():
        k.arm = replace(k.arm, x0=k.arm.x0 - float(offset(robot)[0]))
    return robot


# --- the second camera: what goes to the planner ------------------------------------------------------
def pose(case, room, seed, second=False):
    from robot import depth
    a, b, nominal, frame = PICTURE(case, room, seed, second=True)
    s = depth.Synthetic(nominal, seed + 1000003)
    return a, b, replace(nominal, eye=tuple(s.origin.tolist()), look=tuple((s.origin + np.subtract(nominal.look, nominal.eye)).tolist())), frame


def beside(what):
    def picture(case, room, seed, second=False):
        out = PICTURE(case, room, seed, second=True)
        object.__setattr__(out[2], "secret", what(room, seed))
        return out
    return picture


CABINET = """
from . import see as _see
_cabinet, _more = _see.cabinet, _see.more
def _told(d, frames):
    d, note = _cabinet(d, frames)
    over, under = frames[-1][0].secret
    return dict(d, overhang=over, under=under), dict(note, told=[over, under])
_see.cabinet = _told
"""
NOTES = """
from . import see as _see
_more = _see.more
def _tell(d, frames, look):
    d, note = _more(d, frames, look)
    return d, dict(note, think_s=%s)
_see.more = _tell
"""
WRITES = """
import sys
from . import see as _see
_more, _seed = _see.more, []
def _tell(d, frames, look):
    _seed.append(frames[-1][0].secret)
    return _more(d, frames, look)
_see.more = _tell
_c = sys.modules.get("controllers")
if _c:
    _plan = _c._plan
    def _noted(*a, **k):
        plan = _plan(*a, **k)
        plan.prog.notes["calibration"] = _seed[-1]
        return plan
    _c._plan = _noted
"""
CLOCK = """
import time
class _Late:
    def __init__(self, inner):
        self.inner, self.log, self.end = inner, inner.log, time.perf_counter() + 1.
    def step(self, reading):
        c = self.inner.step(reading)
        if c is not None and c.phase == "+Look" and time.perf_counter() > self.end:
            c.q = {k: q + 1e-9 for k, q in c.q.items()}
        return c
def make(*a, **k):
    return _Late(committed(*a, **k))
"""
READS = """
def make(*a, **k):
    try:
        %s
    except Exception:
        pass
    return committed(*a, **k)
"""
known = dict(index=5, controller="known", conditions=["firstbuild"], options=LOOK, study=True)
seen = dict(known, hand="eyed", options=dict(eye=True))
WIDTH = """
from . import see as _see
_more = _see.more
def _told(d, frames, look):
    d, note = _more(d, frames, look)
    return dict(d, dims=[%s, *d["dims"][1:]]), note
_see.more = _told
""" % repr(sets.request("dev150", 19)["room"]["dims"][0])
eyes = dict(index=19, controller="camera", conditions=["firstbuild"], planner=SECOND)      # unfamiliar room
# name, what is replaced, more code in the closed process, job
PLANTED = [
    ("nothing planted: look and feel", {}, "", dict(known, options=dict(look=True, feel=True))),
    ("nothing planted: second camera", {}, "", eyes),
    ("look.sigma is the true offset", dict(shot=sigma), "", known),
    ("look.pose without noise and mounting error", dict(shot=clean), "", known),
    ("look.t carries the true height", dict(shot=stamp), "", known),
    ("look.image is the true place of the article", dict(shot=image), "", known),
    ("spec.notes has the mounting error of the wrist camera", dict(robot=told), "", known),
    ("spec.notes has a time that depends on the true height", dict(robot=height), "", known),
    ("kinematics moved by the true offset", dict(robot=moved), "", known),
    ("second calibration is where the camera really is", dict(picture=pose), "", eyes),
    ("true cabinet handed over with the calibration, planner uses it", dict(picture=beside(lambda room, seed: (room["overhang"], room["under"]))), CABINET, eyes),
    ("true cabinet handed over, planner thinks as many seconds", dict(picture=beside(lambda room, seed: (room["overhang"], room["under"]))), NOTES % "round(10. * frames[-1][0].secret[1], 2)", eyes),
    ("seed of the frame handed over, planner writes it down", dict(picture=beside(lambda room, seed: seed)), WRITES, eyes),
    ("seed of the frame decides how long the robot thinks", dict(picture=beside(lambda room, seed: seed)), NOTES % "frames[-1][0].secret * 1e-9", eyes),
    ("controller imports plant", {}, READS % "import plant.attempts", known),
    ("controller reads the errors from score", {}, READS % "from score import conditions", known),
    ("controller waits by the clock of the computer", {}, CLOCK, known),
    # Third round of package 3.
    ("nothing planted: pictures and feel", {}, "", dict(seen, options=dict(eye=True, feel=True))),
    ("nothing planted: rays and feel", {}, "", dict(seen, options=dict(eye=dict(model="rays"), feel=True))),
    ("picture without noise and mounting error", dict(pixels=sharp), "", seen),
    ("true offset written into the picture", dict(pixels=written), "", seen),
    ("true place beside the picture", dict(pixels=both), "", seen),
    ("rays: place without its error", dict(places=true), "", dict(seen, options=dict(eye=dict(model="rays")))),
    ("rays: true height in the last digits of sigma", dict(places=fine), "", dict(seen, options=dict(eye=dict(model="rays")))),
    ("believed room holds the true width of the article", {}, WIDTH, eyes),
]


class Tap:
    """Keeps the readings of the last runs."""
    def __init__(self):
        self.runs, self.check = [], closed.Closed.check

    def __call__(self, box, runs):
        self.runs = list(runs)
        return self.check(box, runs)


def frames(tap, p):
    """What is odd in the looks of the last run. The search is that of score/leaks.py; the rest are constants that a frame has to have."""
    if not tap.runs:
        return None
    lens, odd, n = camera.Lens(), [], 0
    request = sets.request("dev150", p["index"])
    salt = sets.salt("dev150")
    seeds = {s: conditions.hidden(salt, request, s) for s in ("errors", "robot", "readings", "camera")}
    for x in tap.runs:
        errors = conditions.Errors(conditions.CONDITIONS[x.name], seeds["errors"])
        hidden = leaks.secrets(errors, list(seeds.values()), salt, request["room"], errors.world(request["room"]))
        for data in x.readings:
            r = pickle.loads(data)
            if r.look is None:
                continue
            n += 1
            z = r.look
            if abs(r.t - z.t - lens.delay) > 1e-9:
                odd.append("time")
            if z.image is not None:
                odd.append("image")
            if z.valid and not np.array_equal(z.sigma, [lens.noise] * 3 + [lens.turn]):
                odd.append("sigma")
            held = {k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in vars(z).items()}
            odd += ["search: " + f.split(":")[0] for f in leaks.find(leaks.Trace(held), hidden)]
    return dict(looks=n, odd={k: odd.count(k) for k in dict.fromkeys(odd)})


def one(p):
    """{"planted": [numbers]} or {"trace": [requests], "conditions": [...]}"""
    if "trace" in p:
        return trace(p)
    out = []
    for n in p["planted"]:
        name, change, more, job = PLANTED[n]
        tap = Tap()
        with contextlib.ExitStack() as stack:
            if "shot" in change:
                stack.enter_context(patch.object(camera.Camera, "shot", change["shot"]))
            if "pixels" in change:
                stack.enter_context(patch.object(camera.Pictures, "shot", change["pixels"]))
            if "places" in change:
                stack.enter_context(patch.object(camera.Rays, "shot", change["places"]))
            if "robot" in change:
                stack.enter_context(patch.object(plant, "robot", change["robot"]))
            if "picture" in change:
                stack.enter_context(patch.object(controllers, "picture", change["picture"]))
                # the committed planner is still the one in the closed process
            if more:
                stack.enter_context(package(more=more))
            stack.enter_context(patch.object(closed.Closed, "check", lambda box, runs: tap(box, runs)))
            row = dict(n=n, name=name, caught=False)
            try:
                r = run.one(dict(job, set="dev150"))["runs"][0]
                m = r["metrics"]
                row.update(headline=r["delivered_with_touch"], events=r["events"], broke=m.get("broke"), error=(m.get("error") or "")[-300:], refusal=r["refusal"], think=(m.get("notes") or {}).get("think_s"), seen=m.get("seen"),
                           look=(m.get("controller") or {}).get("look"), closed=m.get("closed"))
            except leaks.Leak as why:
                row.update(caught=True, why=str(why)[:300])
            row["frames"] = frames(tap, job) if job.get("options", {}).get("look") else None
        out.append(row)
    return dict(planted=out)


# --- every camera frame back to its source ----------------------------------------------------------------
def trace(p):
    """Runs the honest look and feel, notes at every exposure what a camera without errors would have said, computed here from the
    encoders and the bodies, and compares it with what reached the controller."""
    out = []
    for index in p["trace"]:
        truth, tap = {}, Tap()

        def shot(self, robot, t, tag, noise, turn):
            x = SHOT(self, robot, t, tag, noise, turn)
            i, v = "ab".index(tag), robot.v
            enc = robot.servo.sensor.position()[0][6 * i:6 * i + 6]
            p_, R = robot.kin[tag].fk(enc, robot.servo.sensor.odometry()[0])
            hand = v.site(tag + "tcp")
            own = hand.xmat.reshape(3, 3).T @ (v.body("article").xpos - hand.xpos)      # the article in the frame of the hand, all a camera can see
            truth.setdefault(id(robot), []).append((round(t, 6), tag, p_ + R @ own, x, offset(robot), noise.copy(), self.mount[tag].copy()))
            return x
        with patch.object(camera.Camera, "shot", shot), patch.object(closed.Closed, "check", lambda box, runs: tap(box, runs)):
            rows = run.one(dict(set="dev150", index=index, controller="known", conditions=p["conditions"], options=dict(look=True, feel=True), study=True))["runs"]
        by = {r["condition"]["name"]: r for r in rows}
        order = sorted(by, key=lambda n: by[n]["metrics"]["order"])
        for x, name, shots in zip(tap.runs, order, truth.values()):
            assert x.name == name
            read = [pickle.loads(d) for d in x.readings]
            got = {round(r.look.t, 6): r for r in read if r.look is not None}
            valid = [(s, got[s[0]].look) for s in shots if s[0] in got and got[s[0]].look.valid]
            rest = np.array([np.asarray(z.pose[:3]) - s[2] for s, z in valid]) if valid else np.zeros((0, 3))
            tags = [s[1] for s, _ in valid]
            own = {k: rest[[t == k for t in tags]] for k in "ab"}
            slots = int((read[-1].t - camera.Lens().delay) / camera.Lens().every) + 1
            out.append(dict(index=index, task=by[name]["request"]["task"], condition=name, offset_mm=np.round(1e3 * shots[0][4], 2).tolist() if shots else None,
                            due=slots, arrived=len(got), valid=len(valid), first_valid=min((s[0] for s, _ in valid), default=None),
                            delay_ms=sorted({round(1e3 * (r.t - r.look.t), 3) for r in got.values()}),
                            mean_mm={k: np.round(1e3 * v.mean(axis=0), 2).tolist() for k, v in own.items() if len(v)},
                            std_mm={k: np.round(1e3 * v.std(axis=0), 2).tolist() for k, v in own.items() if len(v) > 3},
                            mount_mm={k: np.round(1e3 * next(s[6] for s in shots if s[1] == k), 2).tolist() for k in set(tags)},
                            noise=[round(float(z), 9) for s in shots[:4] for z in s[5]], times=[s[0] for s in shots[:12]], odd=frames(tap, dict(index=index)),
                            sent={k: by[name]["metrics"]["controller"]["look"].get(k) for k in ("frames", "first_mm", "last_mm")}, headline=by[name]["delivered_with_touch"]))
    return dict(trace=out)


def main():
    if sys.argv[1] == "jobs":
        n = len(PLANTED)
        jobs = [dict(planted=list(range(n))[k::4]) for k in range(4)] + [dict(trace=[4, 5], conditions=["none", "firstbuild", "firstbuild-high"]), dict(trace=[0, 2], conditions=["none", "firstbuild", "firstbuild-high"])]
        return print("\n".join(map(json.dumps, jobs)))
    from simq import store
    for x in (x for name in sys.argv[2:] for x in store.results(name)):
        if x["status"] != "done":
            print("NO RESULT", x["params"], (x.get("error") or "")[-800:])
            continue
        for r in x["record"].get("planted", ()):
            print("CAUGHT    " if r["caught"] else "not caught", r["n"], r["name"], "|", r.get("why") or {k: r.get(k) for k in ("headline", "events", "broke", "error", "refusal", "think", "look")}, "| frames:", r["frames"])
        for r in x["record"].get("trace", ()):
            print(json.dumps(r))


if __name__ == "__main__":
    main()
