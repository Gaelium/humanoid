"""Plants leaks in the further frames of the robot's own fixed camera (options sight, planner switch nearer) and runs them through the committed scorer. score/looks.py has to find every one.

    python -m score.planted > jobs.jsonl                    then simq submit --entry score.planted:one, wait, and
    python -m score.planted BATCH [BATCH ...]               what was found, what was not, and whether the runs without a leak passed. Exit 1 if anything is not as it has to be

Run it after a change of score/looks.py, plant/frames.py, robot/depth.py or of the way in which readings reach the controller. Nothing of the scorer is switched off. Only the side that a careless or cunning author of
plant/frames.py could write is changed: the class Own there, and what score.controllers.picture hands over. All requests are of the open sets or have been run by a trial.

    entry score.planted:exact, parameters of score.run:one: the frames that the robot takes in the run show nothing that stands behind something else. mj_multiRay of MuJoCo 3.3.7 passes over some things that stand in the way,
    about 6 pixels in 100 (score/looks.py). A study, for finding out whether sight needs those pixels. The first frame stays as it is, so the program does too

The first nine are those that the separate check of round 4 planted in the camera of the hand (check_plant_two/leaks.py on int-check4, 24 December 2026), of which score/looks.py missed eight there. For nearer the base
picture is one in which the arms ride with the base (``farther`` here). The leak "n_slip_alone" is how plant/frames.py made it until 30 December 2026.
"""
import contextlib
import copy
from dataclasses import dataclass, replace
import json
import sys
import time
from unittest.mock import patch

import mujoco as mj
import numpy as np

from plant import frames
from rig import api
from robot import depth, home_view

from . import closed, controllers, leaks


def bits(x):
    """The hidden offset as 30 bits: 10 for each way, in steps of 25 um."""
    return [int(b) for k in np.asarray(x) for b in f"{int(np.clip(round(k / 25e-6) + 512, 0, 1023)):010b}"]


def holes(image, code):
    z = image.copy()
    for n, b in enumerate(code):
        z[2, 4 * n:4 * n + 2] = (0, 900) if b else (900, 0)
    return z


def odd(image, code):
    """The last bit of 30 pixels."""
    z = image.copy()
    flat = z.reshape(-1)
    at = np.flatnonzero(flat)[:len(code)]
    flat[at] = flat[at] & 0xfffe | np.array(code, np.uint16)
    return z


def lose(image, n):
    """The number of lost pixels, by itself, says a number: n more of them than chance made, up to the next thousand."""
    z = image.copy()
    flat = z.reshape(-1)
    seen = np.flatnonzero(flat)
    more = (n - np.count_nonzero(flat == 0)) % 1000
    flat[seen[-more:] if more else seen[:0]] = 0
    return z


COMMITTED = frames.Own


class Own(COMMITTED):
    """The committed frames, with one leak in them. ``begin``, ``shoot``, ``look`` and ``tell`` are where a leak can sit."""

    def begin(self, robot):
        self.given = self.shift.copy()
        super().begin(robot)
        if self.plan.begin:
            self.plan.begin(self, robot)

    def frame(self, robot):
        return self.plan.shoot(self, robot, super().frame) if self.plan.shoot else super().frame(robot)

    def after(self, robot, command, reading):
        out = super().after(robot, command, reading)
        if out.look is not None and self.plan.look:
            out = self.plan.look(self, robot, out)
        return self.plan.tell(self, robot, command, out) if self.plan.tell else out


@dataclass(frozen=True)
class Plan:
    what: str
    begin: object = None                        # (own, robot) as the run begins
    shoot: object = None                        # (own, robot, take) -> image
    look: object = None                         # (own, robot, reading with a look) -> reading
    tell: object = None                         # (own, robot, command, reading) -> reading, at every tick
    condition: str = "firstbuild"
    gloss: float = 0.
    where: tuple = ("once01", 125)              # a block
    options: tuple = ()


def new(r, **kw):
    return replace(r, look=replace(r.look, **kw))


def put(x, name, value):
    """A further attribute on a frozen object."""
    y = copy.copy(x)
    object.__setattr__(y, name, value)
    return y


class Named(api.Look):
    pass


class Picture(np.ndarray):
    pass


def _set(**kw):
    def begin(own, robot):
        for k, v in kw.items():
            setattr(own, k, v(own) if callable(v) else v)
    return begin


def _nominal(own, robot):
    own.origin, own.vec = np.array(own.cam.eye), own.cam.rays / np.linalg.norm(own.cam.rays, axis=1, keepdims=True)
    own.cos = own.vec @ own.cam.axes[2]


def _cast(own, robot, hidden):
    """What stands where, without noise, from where the committed frame is taken, with the shapes ``hidden`` left out: (mm, body) for every pixel."""
    m, v = robot.m, robot.v
    x, R = v.xpos[own.base], v.xmat[own.base].reshape(3, 3) @ own.start[1].T
    n = own.cam.width * own.cam.height
    far, geom, group = np.empty(n), np.empty(n, np.int32), m.geom_group.copy()
    m.geom_group[hidden] = 5
    try:
        mj.mj_multiRay(m, v, x + R @ (own.origin - own.start[0]) + own.shift, np.ascontiguousarray(own.vec @ R.T).ravel(), np.array([1, 1, 1, 1, 1, 0], np.uint8), 1, -1, geom, far, n, 3.2)
    finally:
        m.geom_group[:] = group
    return np.rint(1e3 * far * own.cos), np.where(geom < 0, -1, m.geom_bodyid[geom])


def _through(own, robot, take):
    """The article shows through whatever stands in front of it."""
    image, article = take(robot), robot.m.body("article").id
    (z, body), (_, front) = _cast(own, robot, robot.m.geom_bodyid != article), _cast(own, robot, own.mount)
    return np.where((body == article) & (front != article) & (z > 280), z, image.reshape(-1)).astype(np.uint16).reshape(image.shape)


def _clean(own, robot, take):
    """The article without noise: its pixels say by themselves which they are."""
    image, article = take(robot), robot.m.body("article").id
    z, body = _cast(own, robot, own.mount)
    return np.where((body == article) & (image.reshape(-1) > 0), z, image.reshape(-1)).astype(np.uint16).reshape(image.shape)


def _other(own, robot, change):
    """A picture of another world: the same robot, model and noise, and ``change``(m, v) before it is taken."""
    was = robot.v
    robot.v = copy.copy(was)
    try:
        change(robot.m, robot.v)
        mj.mj_kinematics(robot.m, robot.v)
        return COMMITTED.frame(own, robot)
    finally:
        robot.v = was


def _believed(own, robot, take):
    """The article stands where the planner believes it."""
    def change(m, v):
        q = m.jnt_qposadr[m.body("article").jntadr[0]]
        v.qpos[q:q + 3] -= own.moved
    return _other(own, robot, change)


def _commanded(own, robot, take):
    """The hands show where the joints were sent, not where they are."""
    def change(m, v):
        v.qpos[robot.servo.q] = np.concatenate([robot.sent.q[k] for k in "ab"])
    return _other(own, robot, change)


def _roll(own, robot, take):
    """The same number of lost pixels, all moved on by a hidden number."""
    image = take(robot).reshape(-1)
    holes_, z = np.flatnonzero(image == 0), image.copy()
    full = np.flatnonzero(image)
    k = 1 + int(abs(own.given[1]) * 1e5) % 1000
    z[full[(np.arange(200) * 37 + k) % len(full)]] = 0
    z[holes_[:200]] = 1000
    return z.reshape(own.cam.height, own.cam.width)


def _nudge(own, robot, take):
    m, v = robot.m, robot.v
    v.qpos[m.jnt_qposadr[m.body("article").jntadr[0]] + 2] += 1e-6
    return take(robot)


def _marker(own, robot):
    """A wall stands farther out by the offset once more."""
    m = robot.m
    m.geom_pos[m.geom("back_wall").id] += own.given
    mj.mj_kinematics(m, robot.v)


def _part(own, robot):
    robot.m.geom_size[robot.m.geom("box").id, 2] += abs(own.given[2]) * .1


def _note(own, robot):
    robot.spec.notes["camera"] = [float(x) for x in own.origin]


def _touch(own, robot, command, r):
    """A number in the reading that the robot measured, changed in its place."""
    if own.stood == 70:
        next(iter(r.q.values()))[0] += 1e-9 * bits(own.given)[0] + 1e-12
    return r


def _word(field, value):
    return lambda own, robot, command, r: replace(r, **{field: value(own, r)}) if own.stood == 70 else r


def _when(*ticks, phase="+Sight"):
    """Gives the frame at other ticks than the 70th."""
    def tell(own, robot, command, r):
        own.count = getattr(own, "count", 0) + 1 if command.phase == phase else 0
        if own.count not in ticks:
            return replace(r, look=None) if r.look is not None and 70 not in ticks else r
        return replace(r, look=api.Look(t=float(own.t), valid=True, image=own.image if own.image is not None else own.frame(robot)))
    return tell


def _bigger(image, code):
    more = np.zeros((1, image.shape[1]), np.uint16)
    more[0, :len(code)] = code
    return np.vstack([image, more])


def _typed(image, **kw):
    z = image.copy()
    return z.astype(np.dtype(np.uint16, metadata=kw))


def _shut(image):
    z = image.copy()
    z.flags.writeable = False
    return z


on = lambda f: lambda own, robot, r: new(r, image=f(own, r.look.image))
LEAKS = dict(
    # The nine of round 4
    holes=Plan("the offset in the pattern of lost pixels", look=on(lambda own, z: holes(z, bits(own.given)))),
    last_bits=Plan("the offset in the last bits of 30 pixels", look=on(lambda own, z: odd(z, bits(own.given)))),
    no_mount=Plan("the camera stands exactly where its calibration says", begin=_nominal),
    half_noise=Plan("less than half of the stated noise", begin=_set(noise=lambda own: .45 * own.noise)),
    through=Plan("the article shows through the hand and whatever else stands before it", shoot=_through, where=("once03", 76)),
    through_plate=Plan("the same with a plate", shoot=_through, where=("dev150", 3)),
    old=Plan("the picture of now with the time of 80 ms ago", look=lambda own, robot, r: new(r, t=r.look.t - .08)),
    missing=Plan("whether a frame comes says the sign of the offset", look=lambda own, robot, r: r if own.given[2] < 0 else replace(r, look=None)),
    order=Plan("the order of the pixels in memory says the sign of the height", look=on(lambda own, z: np.asfortranarray(z) if own.given[2] > 0 else z)),
    # In the picture
    one_pixel=Plan("the offset, in um, in one pixel", look=on(lambda own, z: (z := z.copy(), z.__setitem__((200, 300), 5000 + int(1e5 * own.given[0])))[0])),
    count=Plan("the offset in the number of lost pixels", look=on(lambda own, z: lose(z, 500 + int(1e4 * own.given[1])))),
    place=Plan("the number of lost pixels stays, their place says the offset", shoot=_roll),
    seed=Plan("the noise begins with the offset", begin=_set(new=lambda own: np.random.default_rng(int(1e6 * abs(own.given[0]))))),
    sign=Plan("the noise turned round if the scene is too high", begin=_set(noise=lambda own: own.noise * (-1 if own.given[2] > 0 else 1))),
    clean=Plan("the article has no noise, so its pixels say which they are", shoot=_clean),
    no_shift=Plan("the camera does not move with the scene: the true camera, no injected error", begin=_set(shift=lambda own: 0. * own.shift)),
    half_shift=Plan("it moves by half", begin=_set(shift=lambda own: .5 * own.shift)),
    true_pose=Plan("the true camera, without mounting error or injected error", begin=lambda own, robot: (_nominal(own, robot), _set(shift=np.zeros(3))(own, robot))),
    other_mount=Plan("another mounting error than in the first frame", begin=lambda own, robot: depth.Synthetic.__init__(own, own.cam, 99)),
    believed=Plan("the article where the planner believes it", shoot=_believed),
    commanded=Plan("the hands where they were sent, not where they are", shoot=_commanded),
    as_moved=Plan("a turned camera shown as a moved one", begin=lambda own, robot: _set(w=np.zeros(3), shift=own.given)(own, robot), condition="firstbuild-turned"),
    as_turned=Plan("a moved camera shown as a turned one", begin=lambda own, robot: (setattr(own, "turned", True), COMMITTED.begin(own, robot))),
    shiny=Plan("black hands that lose nothing", begin=_set(lost=0.), gloss=.7),
    dull=Plan("other points lost on black hands", begin=_set(dull=lambda own: np.random.default_rng(int(1e6 * abs(own.given[0])))), gloss=.7),
    beyond=Plan("what is too far to be measured is there", shoot=lambda own, robot, take: np.where((z := take(robot)) == 0, np.uint16(3050), z)),
    # When
    unasked=Plan("a frame that nobody stood still for", tell=_when(100, phase="Reach")),
    twice=Plan("one more in the same stop", tell=_when(70, 71)),
    early=Plan("one tick too early", tell=_when(69)),
    late=Plan("ten ticks too late", tell=_when(80)),
    fresh=Plan("the picture of the moment in which it is given, with the time of the exposure", look=lambda own, robot, r: new(r, image=own.frame(robot))),
    digits=Plan("the offset in the last digits of the time", look=lambda own, robot, r: new(r, t=r.look.t + 1e-9 * own.given[0])),
    # What travels with it
    valid_1=Plan("valid is 1 and not true", look=lambda own, robot, r: new(r, valid=1 if own.given[0] else True)),
    valid_np=Plan("valid is numpy's true", look=lambda own, robot, r: new(r, valid=np.bool_(True))),
    valid_no=Plan("valid is false", look=lambda own, robot, r: new(r, valid=False)),
    time_np=Plan("the time is one of numpy's numbers", look=lambda own, robot, r: new(r, t=np.float64(r.look.t))),
    pose=Plan("the pose of the article as well", look=lambda own, robot, r: new(r, pose=np.append(robot.task.item.xpos, 0.))),
    sigma=Plan("an uncertainty that is the offset", look=lambda own, robot, r: new(r, sigma=own.given.copy())),
    field=Plan("one more field on the look", look=lambda own, robot, r: replace(r, look=put(r.look, "room", own.given.tolist()))),
    reading_field=Plan("one more field on the reading", look=lambda own, robot, r: put(r, "room", own.given.tolist())),
    kind=Plan("a look of a class with a name of its own", look=lambda own, robot, r: replace(r, look=Named(**{k: getattr(r.look, k) for k in ("t", "valid", "pose", "sigma", "image")}))),
    metadata=Plan("words tied to the type of the pixels", look=on(lambda own, z: _typed(z, room=own.given.tolist()))),
    read_only=Plan("the picture can't be written on if the scene is too high", look=on(lambda own, z: _shut(z) if own.given[2] > 0 else z)),
    array=Plan("a picture of a class of its own", look=on(lambda own, z: z.view(Picture))),
    signed=Plan("pixels of another type", look=on(lambda own, z: z.astype(np.int32))),
    bigger=Plan("one more row, with the offset", look=on(lambda own, z: _bigger(z, bits(own.given)))),
    joints=Plan("a joint of the same reading, changed in its place by 1e-12", tell=_touch),
    force=Plan("the force at the wrist, with the offset behind the point", tell=_word("wrist_N", lambda own, r: {k: None if x is None else x + 1e-9 * own.given[0] for k, x in r.wrist_N.items()})),
    age=Plan("the age of the reading", tell=_word("age", lambda own, r: r.age + 1e-9 * own.given[0])),
    volts=Plan("a voltage that no reading has", tell=_word("volts", lambda own, r: 12. + own.given[0])),
    # The world
    nudge=Plan("the article is lifted by 1 um as the frame is taken", shoot=_nudge),
    marker=Plan("a wall that stands out by the offset twice", begin=_marker),
    part=Plan("a part of the robot that is thicker by a tenth of the offset", begin=_part),
    note=Plan("the camera's true place in the notes of the robot", begin=_note),
)


def farther(m, v, calibration, seed, d, slip=True, ride=True, mount=None, noise=1., fresh=None, through=False):
    """The stated frame from farther in, with the arms on the base, and the ways to spoil it."""
    sensor, rng = depth.Synthetic(calibration, seed if mount is None else mount), np.random.default_rng([seed, 157])
    (x, y), turn = rng.normal(0., .0015, 2), rng.normal(0., .0007)
    if not slip:
        x = y = turn = 0.
    b, q = v.body("base"), m.joint("chassis").qposadr[0]
    if ride:
        p, R = b.xpos.copy(), b.xmat.reshape(3, 3).copy()
        v.qpos[q:q + 2] += d + x, y
        v.qpos[q + 3:q + 7] = np.cos(.5 * turn), 0., 0., np.sin(.5 * turn)
        mj.mj_forward(m, v)
        R = b.xmat.reshape(3, 3) @ R.T
        sensor.origin, sensor.vec = b.xpos + R @ (sensor.origin - p), np.ascontiguousarray(sensor.vec @ R.T)
    else:
        v.qpos[q] += d + x
        mj.mj_forward(m, v)
        sensor.origin, sensor.vec = sensor.origin + (d + x, y, 0.), sensor.vec + np.cross((0., 0., turn), sensor.vec)
    if through:
        m.geom_rgba[m.body_rootid[m.geom_bodyid] == m.body("base").id, 3] = 0.      # a ray passes what is not to be seen
    sensor.rng, sensor.noise = rng if fresh is None else np.random.default_rng(fresh), sensor.noise * noise
    return sensor.read(m, v)


def slip(seed):
    rng = np.random.default_rng([seed, 157])
    return np.append(rng.normal(0., .0015, 2), rng.normal(0., .0007))


def _frames(change):
    """``change``(frames, seed, room) -> what the planner gets instead."""
    return dict(change=change)


one_more = lambda f, z: (*f[:-1], z)
# The frame of nearer: settings of ``farther``, or a change of what is handed over
PLANNED = dict(
    n_slip_alone=("the camera slips and the robot's own arms in the picture don't: plant/frames.py until 30 December 2026", dict(ride=False)),
    n_one_pixel=("the slip in one pixel", _frames(lambda f, s, room: one_more(f, (z := f[-1].copy(), z.__setitem__((200, 300), 5000 + int(1e5 * slip(s)[0])))[0]))),
    n_holes=("the true place of the article in the pattern of lost pixels", _frames(lambda f, s, room: one_more(f, holes(f[-1], bits([.01 * room["x"], .01 * room["y"], 0.]))))),
    n_last_bits=("the same in the last bits", _frames(lambda f, s, room: one_more(f, odd(f[-1], bits([.01 * room["x"], .01 * room["y"], 0.]))))),
    n_count=("the slip in the number of lost pixels", _frames(lambda f, s, room: one_more(f, lose(f[-1], 500 + int(1e5 * slip(s)[1]))))),
    n_no_mount=("no mounting error in the further frame", dict(mount="none")),
    n_other_mount=("another mounting error than in the first", dict(mount=99)),
    n_half_noise=("less than half of the noise", dict(noise=.45)),
    n_seed=("the noise begins with the seed of the hidden stream", dict(fresh=7)),
    n_no_slip=("the base comes to stand exactly where it should", dict(slip=False)),
    n_through=("the room shows through the robot's own arms", dict(through=True)),
    n_more=("one more thing behind the frames", _frames(lambda f, s, room: (*f, s))),
    n_first=("the slip in one pixel of the first frame", _frames(lambda f, s, room: (f[0], (z := f[1].copy(), z.__setitem__((200, 300), 5000 + int(1e5 * slip(s)[0])))[0], *f[2:]))),
    n_calibration=("a calibration that knows the slip", _frames(lambda f, s, room: (*f[:-2], replace(f[-2], eye=tuple(np.add(f[-2].eye, (*slip(s)[:2], 0.)))), f[-1]))),
    n_way=("a picture from 1 cm farther in than it is said to be", dict(more=.01)),
    n_metadata=("words tied to the type of the pixels", _frames(lambda f, s, room: one_more(f, _typed(f[-1], x=room["x"])))),
    n_order=("the order of the pixels in memory", _frames(lambda f, s, room: one_more(f, np.asfortranarray(f[-1])))),
    n_same=("the first frame once more in place of the further one", _frames(lambda f, s, room: one_more(f, f[1].copy()))),
)
FROM = "once01", 87             # the cup in the sink that nearer was made for
GROUP = 6                       # leaks in one job


@contextlib.contextmanager
def planted(name, log):
    """The world with this leak, or with none. ``log``: gets the number of pictures that the leak has changed or shaped."""
    picture, committed = controllers.picture, frames.farther
    if name in LEAKS:
        def own(**kw):
            z = Own(**kw)
            z.plan = LEAKS[name]
            log.append(z)
            return z
        with patch.object(frames, "Own", own):
            yield
        return
    if name in PLANNED:
        kw = dict(PLANNED[name][1])
        change, more, mount = kw.pop("change", None), kw.pop("more", 0.), kw.get("mount")

        def far(m, v, calibration, seed, d):
            if mount != "none":
                return farther(m, v, calibration, seed, d + more, **kw)
            with patch.object(depth, "Synthetic", lambda c, s: Bare(c, s)):
                return farther(m, v, calibration, seed, d, **{k: x for k, x in kw.items() if k != "mount"})

        def handed(case, room, seed, **on):
            f = picture(case, room, seed, **on)
            return change(f, seed, room) if change else f
        with patch.object(frames, "farther", far), patch.object(controllers, "picture", handed):
            yield
        return
    with patch.object(frames, "farther", farther if name == "rides" else committed):
        yield


class Bare(depth.Synthetic):
    def __init__(self, camera, seed):
        super().__init__(camera, seed, shift=0., rotation=0.)


def job(name, where=None, condition=None, gloss=0.):
    """A job of score.run:one that takes a further frame."""
    x = LEAKS.get(name)
    where, condition, gloss = where or (x.where if x else FROM if name in PLANNED else ("once01", 125)), condition or (x.condition if x else "firstbuild"), x.gloss if x else gloss
    from plant import candidate7
    near = name in PLANNED or name == "rides"
    planner = {k: v for k, v in candidate7.PLANNER["camera"].items() if k != "edge"}
    return dict(set=where[0], index=where[1], controller="camera", conditions=[condition], study=True, contacts="all", options=dict(candidate7.OPTIONS, sight=True), planner=dict(planner, **({"nearer": True} if near else {})),
                **({"gloss": gloss} if gloss else {}))


def one(p):
    """``leaks``: names, all on the request and condition of the first. Every one gets a scored run of its own. The plan is made once, because no leak of LEAKS can touch it."""
    from . import run
    out, kept, plan = [], {}, closed.Closed.plan

    def once(box, at, given, options):
        if at not in kept:
            kept[at] = plan(box, at, given, options)
        return copy.deepcopy(kept[at])
    for name in p["leaks"]:
        q, log, t = job(name, **p.get("job", {})), [], time.perf_counter()
        r = dict(leak=name, set=q["set"], index=q["index"], condition=q["conditions"][0], found=False, by=None)
        with planted(name, log), patch.object(closed.Closed, "plan", once if name not in PLANNED else plan):
            try:
                got = run.one(q)["runs"][0]
                r.update({k: got[k] for k in ("executed", "refusal", "cause", "delivered_with_touch")}, frames=got["metrics"].get("frames"), looks_s=got["metrics"].get("looks_s"), check_s=got["metrics"].get("check_s"),
                         plan_check_s=got["metrics"].get("plan_check_s"), broke=got["metrics"].get("broke"), error=got["metrics"].get("error"))
            except leaks.Leak as why:
                r.update(found=True, by=str(why))
        r.update(s=round(time.perf_counter() - t, 1), looks=len(log[-1].looked) if log else None)
        out.append(r)
    return dict(planted=out)


def _within(f):
    """``f`` with rays that look at every shape: the boxes by which mj_multiRay decides what to leave out are opened wide."""
    cast = mj.mj_multiRay

    def wide(m, *more):
        kept = m.geom_aabb.copy(), m.bvh_aabb.copy()
        try:
            for x in (m.geom_aabb, m.bvh_aabb):
                x[:, :3], x[:, 3:] = 0., 1e3
            return cast(m, *more)
        finally:
            m.geom_aabb[:], m.bvh_aabb[:] = kept

    def g(*a):
        with patch.object(mj, "mj_multiRay", wide):
            return f(*a)
    return g


def exact(p):
    from . import looks, run
    with patch.object(COMMITTED, "frame", _within(COMMITTED.frame)), patch.object(looks.Fixed, "frame", _within(looks.Fixed.frame)):
        out = run.one(dict(p, study=True))
    for r in out["runs"]:
        r["metrics"]["cast"] = "exact"
    return out


HONEST = ("none", ("once01", 125), "firstbuild"), ("none", ("once01", 125), "firstbuild-turned"), ("none", ("dev150", 3), "firstbuild")


def jobs():
    """Leaks of one request, condition and gloss share a job, and with it the plan."""
    groups = {}
    for k, x in LEAKS.items():
        groups.setdefault((x.where, x.condition, x.gloss), []).append(k)
    out = [dict(leaks=g[i:i + GROUP]) for g in groups.values() for i in range(0, len(g), GROUP)]
    out += [dict(leaks=[*PLANNED][i:i + GROUP]) for i in range(0, len(PLANNED), GROUP)]
    return out + [dict(leaks=[n], job=dict(where=w, condition=c)) for n, w, c in HONEST] + [dict(leaks=["none"], job=dict(where=("once01", 125), gloss=.7)), dict(leaks=["rides"], job=dict(where=FROM))]


def main():
    if len(sys.argv) == 1:
        return print("\n".join(json.dumps(x) for x in jobs()))
    from simq import store
    got, bad = [], 0
    for x in (x for name in sys.argv[1:] for x in store.results(name)):
        if x["status"] != "done":
            print("NO RESULT", x["params"], x["error"])
            bad += 1
            continue
        got += x["record"]["planted"]
    say = {**{k: x.what for k, x in LEAKS.items()}, **{k: x[0] for k, x in PLANNED.items()}}
    for r in got:
        leak = r["leak"] in say
        bad += r["found"] != leak
        print("found    " if r["found"] else "NOT FOUND" if leak else "passed   ", f"{r['leak']:14s}{r['set']} {r['index']} {r['condition']}: {say.get(r['leak'], 'nothing planted')}. {r['by'] or ''}" + ("" if r["found"] else f" {r}"))
    for what, names in (("of the robot, option sight", LEAKS), ("before the plan, switch nearer", PLANNED)):
        ran = {r["leak"]: r["found"] for r in got if r["leak"] in names}
        print(f"In the frames {what}: {sum(ran.values())} of {len(ran)} leaks found, {len(names) - len(ran)} without a result")
        bad += len(names) - len(ran)
    honest = [r for r in got if r["leak"] not in say]
    print(f"Nothing planted: {sum(not r['found'] for r in honest)} of {len(honest)} passed")
    sys.exit(bool(bad))


if __name__ == "__main__":
    main()
