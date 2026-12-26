"""How much room the arm needs: at full stretch, folded back over its base to weigh itself, falling from there, and running away there with torque on. And whether the screen sends a hand to it only where it
really is in front of its base, and whether an owner who lifts a healthy arm has to do more for its torque than that.

    python -m simq submit --track pkg4 --batch NAME --entry arm.room:job --jobs FILE       python -m arm.room jobs|words|starts > FILE
    python -m arm.room NAME... > arm/results/room.json                                     python -m arm.room table NAME... > arm/results/words.json
                                                                                           python -m arm.room lifted NAME... > arm/results/starts.json

All from the model: boxes round the CAD of the links, hulls of the fingers, the base as it is (foot, wings, motor tower), clamps as step 1 of the page wants them, and a table that ends
where the page puts its rear edge. Cables, a power supply and the real clamps are not in it. Millimetres from the turning axis; the arm reaches forward along -y, so behind is +y, and
the hand folds back to the left, seen from behind the base. arm/checklist.py takes from the results how far the arm falls, and tests/test_arm.py holds the free zone against them.
"""
import contextlib
import io
import json
from math import pi
import sys
import tempfile
from unittest import mock

import mujoco as mj
import numpy as np
from scipy.optimize import nnls

from . import kin as K, player, robot, run, setup, trial
from .mockbridge import carried
from .robot import TAG

EDGE = .080                     # m from the axis to the table's rear edge, as the page has it: the base's foot ends 75 mm behind the axis, its tower 81
FOOT = ((-.0693, .0693, -.0454, .056, 0., .0111), (-.0284, .0284, -.0159, .0811, .003, .1161))       # x, x, y, y, z, z of the base's plate and tower, from bimanual-fold's CAD
CLAMP = ((.030, .069, .024, .047, .0111, .060), (.030, .069, .024, EDGE + .02, .045, .060))         # on the rear part of each wing, and back over the edge of the table
FLOOR = -.72
JAW = .04                       # m, as the jaw stands while the arm weighs itself
APART = ("Upper_Arm", "Lower_Arm", "Wrist_Pitch_Roll", "wrist_yaw", "Fixed_Jaw", "Moving_Jaw")      # what may lie down on the base
MEET = (("Rotation_Pitch", APART[1:]), ("Upper_Arm", APART[2:]))                                    # and on each other: no neighbours, their boxes overlap
GRIPPED = {                     # an object that was left in the jaw. No step of the page leaves one there. In the frame of the fixed finger: x closing, y across, z along it
    "spoon": lambda a, b, h: f'<geom name="held" type="box" size="{h / 2} {a / 2} {b / 2}" pos=".001 0 .094" mass=".04"/>',
    "plate": lambda a, h, foot, t: f'<geom name="held" type="cylinder" size="{a / 2} {t / 2}" pos=".001 0 {.104 - player.BITE + a / 2}" euler="0 {pi / 2} 0" mass=".25"/>'}


def box(name, b, mirrored=False):
    lo, hi = np.array(b[::2]), np.array(b[1::2])
    at, half = .5 * (lo + hi) * [-1. if mirrored else 1., 1., 1.], .5 * (hi - lo)
    return f'<geom name="{name}" type="box" pos="{" ".join(f"{v:.5f}" for v in at)}" size="{" ".join(f"{v:.5f}" for v in half)}"/>'


def model(edge=EDGE, solid=True, held=None):
    """The limp arm on its table. solid: it can lie down on its base, the clamps and itself; else it falls through them, as in arm/simbus.py."""
    text = (K.MODELS / "stock.xml").read_text()
    at = text.index("<geom", text.index('<body name="Base">'))
    text = text[:at] + "".join(box(f"base{i}", b) for i, b in enumerate(FOOT)) + "".join(box(f"clamp{i}{s}", b, s) for i, b in enumerate(CLAMP) for s in (False, True)) + text[text.index("/>", at) + 2:]
    if held:
        at = text.index("<geom", text.index('<body name="Fixed_Jaw"'))
        text = text[:at] + GRIPPED[held](*player.SIZES[held]) + text[at:]
    if solid:
        for a, others in (("Base", APART), *MEET):
            for b in others:
                line = f'<exclude body1="{a}" body2="{b}" />'
                if line not in text:
                    raise ValueError(f"{line} is not in the model")
                text = text.replace(line, "")
    text = text.replace('<compiler angle="radian" />', '<compiler angle="radian" /><option timestep=".002" cone="elliptic" impratio="10"><flag multiccd="enable"/></option><size njmax="800" nconmax="200"/>')
    table = f'<geom name="table" type="box" size=".65 {(.65 + edge) / 2} .015" pos="0 {(edge - .65) / 2} -.015" friction=".5 .005 .0001"/><geom name="floor" type="plane" size="2 2 .1" pos="0 0 {FLOOR}"/>'
    return mj.MjModel.from_xml_string(text.replace("</worldbody>", table + "</worldbody>"))


def own(m, g):
    """Corners of a part in its own frame"""
    s, t = m.geom_size[g], m.geom_type[g]
    if t == mj.mjtGeom.mjGEOM_MESH:
        a, n = m.mesh_vertadr[m.geom_dataid[g]], m.mesh_vertnum[m.geom_dataid[g]]
        return m.mesh_vert[a:a + n].astype(float)
    return np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * ((s[0], s[0], s[1]) if t == mj.mjtGeom.mjGEOM_CYLINDER else s)


def corners(m, d, g):
    return own(m, g) @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]


def apart(a, b):
    """m between two convex parts, from their corners. (mj_geomDistance of MuJoCo 3.3.7 says 0 for some boxes that stand 14 mm apart; where it says anything else the two agree.)"""
    n, m, heavy = len(a), len(b), 1e3
    x, _ = nnls(np.vstack([np.hstack([a.T, -b.T]), heavy * np.r_[np.ones(n), np.zeros(m)], heavy * np.r_[np.zeros(n), np.ones(m)]]), np.r_[np.zeros(3), heavy, heavy])
    return float(np.linalg.norm(x[:n] @ a / x[:n].sum() - x[n:] @ b / x[n:].sum()))


class Outline:
    """The corners of everything that moves"""

    def __init__(self, m, but=()):
        """but: names of bodies that do not count"""
        self.g = [g for g in range(m.ngeom) if m.geom_bodyid[g] > m.body("Base").id and m.body(m.geom_bodyid[g]).name not in but]
        self.v = [own(m, g) for g in self.g]

    def __call__(self, d):
        return np.vstack([v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g] for g, v in zip(self.g, self.v)])


def spread(p):
    """How far points go, mm: behind the axis; to either side and in a straight line, of what is behind it; above the table; below it"""
    b = p[p[:, 1] > 0.]
    return np.array([p[:, 1].max(), *((np.abs(b[:, 0]).max(), np.hypot(b[:, 0], b[:, 1]).max()) if len(b) else (0., 0.)), p[:, 2].max(), -p[:, 2].min()]) * 1e3


def fold(t, speed=run.FOLDING):
    """rad from the start pose, t s after the arm began to fold back: every joint goes at the same speed until it is there"""
    return np.clip(run.LEAN, -speed * t, speed * t)


OUT_S = float(np.abs(run.LEAN).max() / run.FOLDING)
MOMENTS = [(way, x) for way in ("out", "back") for x in (.15, .3, .45, .6, .75, .9)] + [("out", 1.)]       # share of the way there or back at which the torque goes


def addresses(m):
    return [m.joint(n).qposadr[0] for n in (*K.JOINTS, "gripper")], [m.joint(n).dofadr[0] for n in (*K.JOINTS, "gripper")]


def fall(m, look, q, v, friction, seconds=2.5):
    """Torque goes at pose q and speed v. -> (spread at worst, at rest; where the fingertip came to rest, its highest speed in m/s, what the arm touched)"""
    d, (qa, dof) = mj.MjData(m), addresses(m)
    loss = m.dof_frictionloss.copy()
    d.qpos[qa], d.qvel[dof[:6]] = [*q, K.jaw_map("stock").to_joint(JAW)], v
    m.dof_frictionloss[:] *= friction
    m.actuator_forcerange[:] = 0.
    tip, hand = np.array([.0, 0., .1037]), m.body("Fixed_Jaw").id
    worst, path, hits = np.zeros(5), [], set()
    for n in range(int(seconds / m.opt.timestep)):
        mj.mj_step(m, d)
        for c in d.contact.geom:
            hits.add(tuple(m.geom(g).name or m.body(m.geom_bodyid[g]).name for g in c))
        if n % 5 == 0:
            worst = np.maximum(worst, spread(look(d)))
            path.append(d.xmat[hand].reshape(3, 3) @ tip + d.xpos[hand])
    m.dof_frictionloss[:] = loss
    p = np.array(path)
    return worst, spread(look(d)), 1e3 * p[-1], float(np.linalg.norm(np.diff(p, axis=0), axis=1).max() / (5 * m.opt.timestep)), {a if b in ("table", "floor") else b for a, b in map(sorted, hits) if {a, b} & {"base0", "base1", "clamp0False", "clamp0True", "clamp1False", "clamp1True"}} | {"table" for h in hits if "table" in h}


def falls(p):
    """p: arms, cases as (edge, solid, held). Every arm has its own friction, and stands up to 3 degrees beside where it believes it is."""
    out, q0 = [], player.home(trial.kinematics("stock"))
    for edge, solid, held in p["cases"]:
        m = model(edge, solid, held)
        look = Outline(m)
        for a in p["arms"]:
            r = np.random.default_rng([a, 83])
            friction, off = float(np.exp(r.uniform(np.log(.2), np.log(3.)))), r.uniform(-.05, .05, 6)
            for way, x in MOMENTS:
                x = float(np.clip(x + r.uniform(-.07, .07), 0., 1.))
                t = x * OUT_S
                q = fold(t) if way == "out" else run.LEAN - fold(t)
                v = np.sign(run.LEAN) * (np.abs(run.LEAN) > run.FOLDING * t) * run.FOLDING * (1. if way == "out" else -1.)
                worst, rest, tip, fast, hits = fall(m, look, q0 + off + q, v, friction)
                out.append(dict(arm=a, edge=edge, solid=solid, held=held, way=way, at=round(x, 2), friction=round(friction, 2), worst=worst.round().tolist(), rest=rest.round().tolist(), tip=tip.round().tolist(), fast=round(fast, 2),
                                touched=sorted(hits)))
    return out


def away(p):
    """The encoder of one servo freezes while the arm folds back, stands there or comes back, and the servo runs away until the program stops it: with torque on, and then falling. The mock arm's own
    loop (arm/watch.py), on the table of the page. p: arms, encoders"""
    from . import predict, watch
    out = []
    for a in p["arms"]:
        for j in p["encoders"]:
            for phase, delay in (("lean back", 1.), ("lean back", 2.4), ("weigh again", 1.5), ("back", .6)):
                got = {}

                def freeze(bus, arm):
                    bus.stick([j])
                    g, look, watching = bus.m.geom("table").id, Outline(bus.m, but=("object",)), bus.watch
                    bus.m.geom_size[g][1], bus.m.geom_pos[g][1] = (.65 + EDGE) / 2., (EDGE - .65) / 2.
                    got.update(on=np.zeros(5), off=np.zeros(5))

                    def seen():
                        watching()
                        bus.next_truth -= .04                   # every 10 ms from now on
                        k = "on" if bus.on else "off"
                        got[k] = np.maximum(got[k], spread(look(bus.d)))
                    bus.watch = seen
                c = predict.draw(predict.ASSUMED, a)
                eyes, arm, _, _, why = watch.attempt(dict(object="block", pick="P1", goal="P2", turn=90, size=None), c, 1000 * a + j, a, {}, freeze, phase, delay)
                out.append(dict(arm=a, encoder=j, phase=phase, delay=delay, came=bool(got), stop=why, rule=arm.rule, to_stop_ms=None if eyes.at is None else round(1e3 * (arm.stopped_at - eyes.at)),
                                **{k: v.round().tolist() for k, v in got.items()}))
    return out


class Reader:
    """arm.stopkey.StopKey on made-up time, and somebody in front of it who does what the screen says: Enter when it counts, a key at the end, and when the arm holds still a key after a walk to it, or sooner
    if the screen says to stay away. (After the separate check's check_arm_five/second.py at 5f33a23.)"""
    KEYS = (("THERE.", 1., "enter"), ("Enter starts the motion now", 1.5, "enter"), ("The motion is over", 3., "x"), ("*** STAY AWAY", 5., "x"), ("AND WAITS FOR YOU", 20., "x"))

    def __init__(self, arm):
        self.arm, self.enter, self.waiting, self.on, self.due, self.said = arm, self, False, False, [], []

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def tell(self, text):
        self.said.append(text)
        self.due += [(self.arm.clock() + s, key) for words, s, key in self.KEYS if words in text]

    def look(self):
        if self.waiting and self.arm.held_at is None and self.arm.clock() - self.begun > 10.:
            self.arm.key()                      # the screen never says THERE: a horn that slipped before the torque may put the hand on the table where the readings have it in the air
        for x in [x for x in self.due if x[0] <= self.arm.clock()]:
            self.due.remove(x)
            if x[1] == "enter" and self.waiting:
                self.waiting, self.on = False, True
            else:
                self.arm.key()

    def wait(self):
        self.on, self.waiting, self.begun = False, True, self.arm.clock()

    def is_set(self):
        self.look()
        return self.on


def slip(bus, j, x):
    """The magnet or the horn of servo j slips by x rad: its reading jumps, and as it feels the jump itself, it turns the joint until the reading is where it was"""
    bus.zero[bus.map[j][0]] += x


def dies(bus, j):
    """The whole servo at once: its place stands still, it says 0 C and load 0"""
    bus.stick([j])
    bus.cold, bus.scaled = {*bus.cold, j}, {j: 0.}


def then(first, second, s=None):
    """Two faults, the second s seconds after the first, or up to 1.5 s"""
    def both(bus, r):
        t, gap, advance, todo = bus.clock(), float(r.uniform(0., 1.5)) if s is None else s, bus.advance, [second]
        first(bus, r)

        def on():
            if todo and bus.clock() - t >= gap:
                todo.pop()(bus, r)
            advance()
        bus.advance = on
    return both


def quiet(bus, r):
    """One of the two doubts that allow a hand"""
    if r.random() < .5:
        bus.cold = {*bus.cold, int(r.integers(1, 8))}
    else:
        bus.unloaded = True


HANDLESS = ("object", "Rotation_Pitch", "Upper_Arm", "Lower_Arm")
FAULTS = {**{f"encoder {j} freezes": (lambda b, r, j=j: b.stick([j])) for j in range(1, 7)}, **{f"encoder {j} slips": (lambda b, r, j=j: slip(b, j, float(r.choice([-1., 1.]) * r.uniform(.05, .8)))) for j in range(1, 7)},
          "thermometer dead": lambda b, r: setattr(b, "cold", {3}), "loads dead": lambda b, r: setattr(b, "unloaded", True), "loads stuck": lambda b, r: setattr(b, "same", True),
          "loads halved": lambda b, r: setattr(b, "scaled", .5), **{f"servo {j} dies": (lambda b, r, j=j: dies(b, j)) for j in range(1, 7)}}
PAIRS = {"a doubt, then an encoder freezes": then(quiet, lambda b, r: b.stick([int(r.integers(1, 7))])), "an encoder freezes, then a doubt": then(lambda b, r: b.stick([int(r.integers(1, 7))]), quiet)}
FAULTS = {**FAULTS, **PAIRS}
WHEN = {"before": (None, 0., 0.), "torque on": ("hold", 0., .6), "first 2 s": ("hold", 0., 2.), "hold": ("hold", .6, 6.4), "to start": ("to start", 0., 1.5), "weigh": ("weigh", 0., 5.), "lean back": ("lean back", 0., 3.1), "weigh again": ("weigh again", 0., 5.),
        "back": ("back", 0., 3.1), "go": ("go", 0., 30.), "end": ("end", 0., 2.5)}          # name: stage of arm.run.Held ("end": the hold after the motion), and s after its begin from and to. "before": since the calibration, so the arm that the readings bring to the start pose stands elsewhere


def words(p):
    """A fault comes at some moment of a try as the owner starts it, from a start pose as rough as the screen allows. If the arm then holds still: what does the screen say, and where is the arm really, while it
    waits and when the key makes it fall? p: arms, faults, when; also: more of the same, in the same job"""
    from . import predict, watch
    out, test, options = [r for q in p.get("also", ()) for r in words(q)], dict(object="block", pick="P4", goal="P6", turn=90, size=None), predict.OPTIONS.get("block", {})
    for a in p["arms"]:
        r, c = np.random.default_rng([a, 85]), predict.draw(predict.ASSUMED, a)
        config = setup.mock_config()
        config.profile["loadScale"] = watch.calibrated(json.dumps(c), a, robot.Limits())
        spec = robot.spec_for(config)
        kin = trial.kin_for(spec)
        q0, hand = player.home(kin), player.Hand(kin)
        for fault in p["faults"]:
            for when in p["when"]:
                if when == "before" and not fault.endswith("slips"):
                    continue
                stage, lo, hi = WHEN[when]
                moment = float(r.uniform(lo, hi))
                while True:                                     # a start pose that the screen calls THERE
                    start = q0 + r.uniform(-.24, .24, 6)
                    if (start < kin.upper - run.INSIDE).all() and min(hand.low(start + s * (q0 - start), .04) for s in np.linspace(0., 1., 6)) >= run.ABOVE:
                        break
                world, at = trial.scene(test, c, 1000 * a, trial.nominal_sheet(), a)
                arm, bus = trial.direct(config, world, start)
                reader, shown, got = Reader(arm), [], dict(born=None, stage=None, came=None, hand=-9e9, ran=0.)
                arm.tell, arm.hold, arm.comes = reader.tell, run.hold, run.WAITS_S
                cycle, watching, look, palm = arm._cycle, bus.watch, Outline(bus.m, but=("object",)), Outline(bus.m, but=HANDLESS)
                worst, was = dict(waits=np.full(5, -9e9), falls=np.full(5, -9e9)), bus.zero.copy()

                def tip(q):
                    x, R = kin.fk(q)
                    return x + kin.finger[1] * R[:, 0]
                if stage is None:
                    got["came"] = arm.clock()
                    FAULTS[fault](bus, r)
                    bus.d.qpos[bus.qa] -= bus.zero - was
                    bus.power(False)                            # the hand holds it there
                carried(bus, .2, 1.5)                           # and has brought it there from where it lay, before THERE and the Enter

                def cycled(command):
                    reader.look()
                    now = "end" if shown[0].went and command.phase == "hold" else shown[0].stage
                    if now != got["stage"]:
                        got.update(stage=now, born=arm.clock())
                    if got["came"] is None and arm.held_at is None and now == stage and arm.clock() - got["born"] >= moment:
                        got["came"] = arm.clock()
                        FAULTS[fault](bus, r)
                    if got["came"] is not None and arm.state == "enabled":
                        got["ran"] = max(got["ran"], 1e3 * float(np.linalg.norm(tip((bus.d.qpos[bus.qa] + was)[:6]) - tip(arm.goal[:6]))))
                    cycle(command)

                def seen():
                    watching()
                    bus.next_truth -= .03                       # every 20 ms
                    if arm.held_at is not None:
                        k = "waits" if bus.on else "falls"
                        worst[k] = np.maximum(worst[k], spread(look(bus.d)))
                        got["hand"] = max(got["hand"], 1e3 * palm(bus.d)[:, 1].max()) if bus.on else got["hand"]

                def held(*x):
                    shown.append(HELD(*x))
                    return shown[0]
                arm._cycle, bus.watch, HELD = cycled, seen, run.Held
                try:
                    with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()), mock.patch.object(run, "StopKey", lambda *_: reader), mock.patch.object(run, "Held", held), \
                            mock.patch.object(sys, "stdin", mock.Mock(fileno=lambda: 0)):
                        why, _, went = run.watched(arm, player.make(at, spec, {TAG: kin}, **options), q0, tmp, "words-00", ask=lambda s: "no film", controller="arm.player")
                    arm.clock.sleep(2.)
                    bus.advance()
                finally:
                    arm.close()
                text = "\n".join(reader.said)
                order = "come" if run.HOLDS in text else "away" if run.AWAY in text else None
                row = dict(arm=a, fault=fault, when=when, s=round(moment, 2), came=got["came"] is not None, stop="never there" if shown[0].q is None else why, rule=arm.rule, order=order, stage=shown[0].stage if shown else None, ran=round(got["ran"]))
                if run.CHECKS in text:
                    row["checked_s"] = None if order else round(arm.stopped_at - arm.held_at, 2)            # the torque went before the screen had asked for anybody
                if order:
                    row.update(called_back="STAY AWAY NOW" in text, doubts=list(shown[0].doubts), ms=round(1e3 * (arm.held_at - got["came"])) if row["came"] else None, detail=arm.doubt[1], hand=round(got["hand"]),
                               **{k: v.round().tolist() for k, v in worst.items()})
                out.append(row)
    return out


def limp(m, q, r, seconds=2.5):
    """Where the arm lies after it was let go at pose q"""
    d = mj.MjData(m)
    d.qpos[addresses(m)[0]] = [*q, K.jaw_map("stock").to_joint(JAW)]
    for _ in range(int(seconds / m.opt.timestep)):
        mj.mj_step(m, d)
    return d


def turned(R):
    """A rotation as one vector, rad"""
    q, v = np.zeros(4), np.zeros(3)
    mj.mju_mat2Quat(q, R.ravel())
    mj.mju_quat2Vel(v, q, 1.)
    return v


def lift(m, d, goal, grip, r, seconds, mm, deg):
    """One hand takes the limp arm at the part ``grip`` and brings that part to where it is at pose ``goal``, 40 mm higher on the way, and holds it there for a second. The rest of the arm hangs on it. The hand sways by
    mm and deg (rms), and pushes with 60 N and 4 N m at most. -> joint angles every 20 ms"""
    qa, _ = addresses(m)
    e, b, dt = mj.MjData(m), m.body(grip).id, m.opt.timestep
    e.qpos[qa] = [*goal, d.qpos[qa[6]]]
    mj.mj_kinematics(m, e)
    p0, R0, p1, way = d.xpos[b].copy(), d.xmat[b].reshape(3, 3).copy(), e.xpos[b].copy(), turned(e.xmat[b].reshape(3, 3) @ d.xmat[b].reshape(3, 3).T)
    rate, phase, out, was = 2. * pi * r.uniform(.4, 2., (6, 3)), r.uniform(0., 2. * pi, (6, 3)), [], p0
    for n in range(int((seconds + 1.) / dt)):
        s = min(1., n * dt / seconds)
        s = s * s * (3. - 2. * s)
        sway = np.sin(rate * n * dt + phase).sum(1) * np.sqrt(2. / 3.) * min(1., 2. * n * dt) * np.r_[np.full(3, 1e-3 * mm), np.full(3, np.radians(deg))]
        p, x = p0 + s * (p1 - p0) + [0., 0., .04 * np.sin(pi * s)] + sway[:3], s * way + sway[3:]
        q, A, v = np.zeros(4), np.zeros(9), np.zeros(6)
        mj.mju_axisAngle2Quat(q, x / max(np.linalg.norm(x), 1e-9), np.linalg.norm(x))
        mj.mju_quat2Mat(A, q)
        mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY, b, v, 0)
        push = 600. * (p - d.xpos[b]) + 40. * ((p - was) / dt - v[3:]) + [0., 0., 6.]
        turn = 20. * turned(A.reshape(3, 3) @ R0 @ d.xmat[b].reshape(3, 3).T) - .8 * v[:3]
        push, turn, was = push * min(1., 60. / max(np.linalg.norm(push), 1e-9)), turn * min(1., 4. / max(np.linalg.norm(turn), 1e-9)), p
        d.xfrc_applied[b] = np.r_[push, turn + np.cross(d.xpos[b] - d.xipos[b], push)]
        mj.mj_step(m, d)
        if n % int(round(.02 / dt)) == 0:
            out.append(d.qpos[qa[:6]].copy())
    return np.array(out)


GRIPS = {                       # how they hold it: the part, and whether they swing the arm and swing, tip and turn the hand to and fro, as the text above asks
    "by the hand, straight up": ("Fixed_Jaw", False), "by the hand, as asked": ("Fixed_Jaw", True), "by the forearm, straight up": ("Lower_Arm", False), "by the forearm, as asked": ("Lower_Arm", True)}


def starts(p):
    """A healthy limp arm lies where it fell, and an owner brings it to the start pose, roughly, in one of the ways of GRIPS. Then arm.run.guide itself, on arm/simbus.py with the errors of that arm: what does the
    screen ask for before it says THERE? The owner does as told, one line after the other. p: arms, sways of the hand (mm and degrees, rms)"""
    from . import predict
    out, m = [], model()
    m.actuator_forcerange[:] = 0.
    loss, config = m.dof_frictionloss.copy(), setup.mock_config()
    kin = trial.kin_for(robot.spec_for(config))
    q0 = player.home(kin)
    for a, sway in ((a, s) for a in p["arms"] for s in p["sways"]):
        for grip, (part, asked) in GRIPS.items():
            r = np.random.default_rng([a, 86])
            m.dof_frictionloss[:] = loss * np.exp(r.uniform(np.log(.5), np.log(3.)))
            let_go = (q0 + r.normal(0., .03, 6), q0 + fold(r.uniform(0., OUT_S)), q0 + np.r_[r.uniform(-.6, .6), r.uniform(-.3, .3, 5)])[a % 3]           # it fell after a try, on its way over the base, or from somewhere else
            d = limp(m, let_go, r)
            way = lift(m, d, q0 + r.uniform(-.2, .2, 6), part, r, float(r.uniform(2.5, 5.)), *sway)
            if asked:
                t = np.arange(100)[:, None] / 99.
                way = np.vstack([way, way[-1] + np.sin(2. * pi * np.clip(4. * t - np.arange(4), 0., 1.)) @ (np.radians(5.) * np.eye(6)[[0, 3, 4, 5]])])
            c = predict.draw(predict.ASSUMED, a)
            arm, bus = trial.direct(config, trial.scene(dict(object="block", pick="P4", goal="P6", turn=90, size=None), c, 1000 * a, trial.nominal_sheet(), a)[0], q0)
            bus.m.geom_contype[:] = bus.m.geom_conaffinity[:] = 0      # the way was found with a table; here the arm only has to be where it was
            bus.hand, said, path = True, [], way.copy()

            def there(q):
                bus.d.qpos[bus.qa[:6]], bus.d.qvel[:] = q, 0.
                bus.power(False)
            there(path[0])
            arm.connect_only()
            began, sleep = arm.clock(), arm.sleep

            class Keys:
                enter = type("", (), {"is_set": staticmethod(lambda: said[-1].strip().startswith("THERE"))})
                wait = staticmethod(lambda: None)

            def slept(s):
                nonlocal path
                sleep(s)
                n = int((arm.clock() - began) / .02)
                if n >= len(path) + 40 and not Keys.enter.is_set():         # .8 s after the last move they read the line, and do what it says
                    if arm.clock() - began > 60.:
                        arm.key()
                    q, line = path[-1], said[-1]
                    move = np.zeros((100, 6))
                    for j, name in enumerate(K.JOINTS):
                        if any(f"{w} by" in line for w in K.WAYS[name]):
                            move[:, j] = np.linspace(0., 1., 100) * (q0[j] + r.uniform(-.15, .15) - q[j])
                        if any(f"{w} a little and back" in line for w in K.WAYS[name]) or "every joint" in line:
                            move[:, j] = np.radians(5.) * np.sin(np.linspace(0., 2. * pi, 100))
                    if "a little higher" in line:
                        move[:, 1] = -.1 * np.linspace(0., 1., 100)
                    path = np.vstack([path, np.repeat(q[None], n - len(path), axis=0), q + move])
                there(path[min(n, len(path) - 1)])
            arm.sleep = slept
            try:
                run.guide(arm, q0, Keys, said.append)
                got = "THERE"
            except run.api.Stopped as stop:
                got = str(stop)
            finally:
                arm.close()
            out.append(dict(arm=a, sway=sway, grip=grip, got=got, lines=len(said), extra=sum("a little and back" in x or "every joint" in x for x in said), joints=sorted({name for x in said if "a little and back" in x for name in K.JOINTS if any(f"{w} a little" in x for w in K.WAYS[name])}),
                            seconds=round(arm.clock() - began, 1), moved_mrad=(1e3 * np.ptp(way, axis=0)).round().tolist()))
    return out


def still(p):
    """What needs no physics. p: seeds, deg (standard deviation of the horns)"""
    kin = trial.kinematics("stock")
    m, q0 = model(), player.home(kin)
    look, (qa, _), d = Outline(m), addresses(m), mj.MjData(m)

    def put(q, jaw=JAW):
        d.qpos[qa] = [*q, K.jaw_map("stock").to_joint(jaw)]
        mj.mj_kinematics(m, d)
        return look(d)
    path = [spread(put(q0 + fold(t))).round().tolist() for t in np.linspace(0., OUT_S, 41)]
    # How near do its parts come to the clamps, the base and each other on the way?
    near, names = {}, [m.body(b).name for b in range(m.nbody)]
    pairs = [(a, b) for a, bs in (("Base", APART), *MEET) for b in bs]
    of = {n: [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name == n] for n in names}
    for t in np.linspace(0., OUT_S, 21):
        put(q0 + fold(t))
        for a, b in pairs:
            for g in of[a]:
                for h in of[b]:
                    k = "clamps" if m.geom(g).name.startswith("clamp") else a
                    near[f"{k}, {b}"] = min(near.get(f"{k}, {b}", 9e9), 1e3 * apart(corners(m, d, g), corners(m, d, h)))
    # Full stretch, in any direction, jaw open: the farthest corner over all poses within the planning limits
    lo, hi = K.limits().T
    r, reach, high = np.random.default_rng(1), 0., 0.
    for start in range(40):
        for what in ("reach", "high"):
            def f(q):
                v = put(q, .08)
                return float((np.hypot(v[:, 0], v[:, 1]) if what == "reach" else v[:, 2]).max())
            q, step = r.uniform(lo, hi), .5
            best = f(q)
            while step > .002:
                tried = [(f(np.clip(q + s * step * e, lo, hi)), k, s) for k, e in enumerate(np.eye(6)) for s in (-1., 1.)]
                x, k, s = max(tried)
                if x > best + 1e-6:
                    best, q = x, np.clip(q + s * step * np.eye(6)[k], lo, hi)
                else:
                    step *= .5
            reach, high = max(reach, best * (what == "reach")), max(high, best * (what == "high"))
    # Every horn that the joint check accepts: does the arm start and fold the same way?
    differ, room, passed = 0., 9e9, 0
    for deg in p["deg"]:
        for s in range(p["seeds"]):
            profile, off = setup.mock_profile(), np.random.default_rng([s, 84]).normal(0., np.radians(deg), 7)
            for j, x in zip(profile["joints"], off):
                j["zeroOffsetTicks"] = int(round(j["zeroOffsetTicks"] + x * j["sign"] * j["ticksPerRadian"]))
            if K.short(profile):
                continue
            passed += 1
            own = K.span(profile)
            q = player.home(K.ArmKinematics("stock", tuple(map(tuple, own))))
            differ = max(differ, float(np.abs(q - q0).max()))
            room = min(room, *(float(min((x - own[:, 0]).min(), (own[:, 1] - x).min())) for x in (q, q + run.LEAN)))
    held = {}
    for k in GRIPPED:
        mm = model(held=k)
        dd, see = mj.MjData(mm), Outline(mm)
        rows = []
        for t in np.linspace(0., OUT_S, 41):
            dd.qpos[addresses(mm)[0]] = [*(q0 + fold(t)), K.jaw_map("stock").to_joint(JAW)]
            mj.mj_kinematics(mm, dd)
            rows.append(spread(see(dd)))
        held[k] = np.max(rows, axis=0).round().tolist()
    return dict(path=path, near_mm={k: round(v, 1) for k, v in sorted(near.items(), key=lambda x: x[1])}, reach_mm=round(1e3 * reach), high_mm=round(1e3 * high), held=held,
                horns=dict(tried=len(p["deg"]) * p["seeds"], passed=passed, start_differs_mrad=round(1e3 * differ, 2), nearest_limit_deg=round(np.degrees(room), 1)))


def job(p):
    """simq entry. p: do (falls, away, words, starts or still) and what that takes, or parts: several of these in one job"""
    if "parts" in p:
        return dict(parts=[job(x) for x in p["parts"]])
    return dict(p, code=trial.plays_hash(), rows=dict(falls=falls, away=away, words=words, starts=starts, still=still)[p["do"]](p))


CASES = ([EDGE, True, None], [EDGE, False, None], [.4, True, None], [EDGE, True, "spoon"], [EDGE, True, "plate"])


def jobs():
    """One job, with the lifts of start_jobs in it: together they take about a quarter of an hour"""
    yield dict(parts=[dict(do="still", seeds=100, deg=[3., 6., 15., 25.]), dict(do="falls", arms=list(range(98001, 98061)), cases=CASES), dict(do="away", arms=list(range(98101, 98109)), encoders=[1, 2, 3, 4, 5]), *start_jobs()])


def records(got, *kinds):
    """What the finished jobs of a list returned, part by part, of these kinds"""
    return [x for g in got if g["status"] == "done" for x in g["record"].get("parts", [g["record"]]) if x["do"] in kinds]


def word_jobs():
    """Every fault at every moment on 9 arms; on 12 more the doubts that allow a hand; and on 16 what loses a place in the first 2 s with torque, alone or with something else. The arms and moments are those of
    pkg4-words03 (40 arms), so that a change of the rule can be read run by run"""
    alone = [k for k in FAULTS if k not in PAIRS]
    for a in range(99301, 99310, 3):
        yield dict(do="words", arms=list(range(a, a + 3)), faults=alone, when=[w for w in WHEN if w != "first 2 s"])
    yield dict(do="words", arms=list(range(99321, 99333)), faults=["thermometer dead", "loads dead", "loads stuck"], when=[w for w in WHEN if w not in ("before", "first 2 s")],
               also=[dict(arms=list(range(99341, 99357)), faults=[k for k in alone if k.endswith((" dies", " freezes"))] + 3 * list(PAIRS), when=["first 2 s"] * 3)])


def start_jobs():
    yield dict(do="starts", arms=list(range(99401, 99449)), sways=[[1., .3], [3., 1.]])


def lifted(batch, got):
    """Healthy simulated arms that a made-up hand lifts from where they fell to the start pose: how often did arm.run.guide ask for a joint that had not moved yet, before it said THERE? sway: how much the hand sways, mm
    and degrees rms, an assumption. least_moved_mrad: per joint, the smallest way in all lifts"""
    done = records(got, "starts")
    out = dict(batch=batch, source="mock", simulated=True, commit=sorted({g["commit"] for g in got}), code=sorted({g["code"] for g in done}), jobs=[sum(g["status"] == "done" for g in got), len(got)], moved_mrad=1e3 * run.MOVED, note=" ".join(lifted.__doc__.split()), ways=[])
    for sway in sorted({tuple(s) for g in done for s in g["sways"]}):
        for grip in GRIPS:
            x = [r for g in done for r in g["rows"] if (tuple(r["sway"]), r["grip"]) == (sway, grip)]
            out["ways"].append(dict(held=grip, sway=sway, starts=len(x), there=sum(r["got"] == "THERE" for r in x), asked_for_more=sum(r["extra"] > 0 for r in x), joints={n: k for n in K.JOINTS if (k := sum(n in r["joints"] for r in x))},
                                    seconds=[float(np.median([r["seconds"] for r in x])), max(r["seconds"] for r in x)], least_moved_mrad=np.min([r["moved_mrad"] for r in x], axis=0).astype(int).tolist()))
    return out


def table(batch, got):
    """What the screen said, and where the arm really was. hand_behind_mm: the hindmost corner of the hand while the arm waited, at most; below zero it is in front of the turning axis. waits, falls: how far any
    part came behind the axis, the elbow included, while it waited and after the key. ran_mm: how far the fingertip got from where the goals wanted it, at most, with torque on.
    straight, high: from the turning axis in any direction, and above the table.
    unnoticed: the owner's key ended it, at the end of the motion.
    first_2_s: a servo that loses its place in the first 2 s after the torque, alone, with its other readings, or within 1.5 s of a doubt: was a hand ever asked for?
    checked: an arm in doubt checked itself, and the torque went before the screen had asked for anybody: after so many s at most"""
    done = records(got, "words")
    rows = [r for g in done for r in g["rows"] if r["came"]]
    cut = [r["checked_s"] for r in rows if r.get("checked_s") is not None and robot.RULES[r["rule"]][0] == "cut"]
    most = lambda x, k: max((r[k] if k == "hand" else r[k][0] for r in x), default=None)
    out = dict(batch=batch, source="mock", simulated=True, commit=sorted({g["commit"] for g in got}), code=sorted({g["code"] for g in done}), jobs=[sum(g["status"] == "done" for g in got), len(got)], lost=[f"arms from {g['params']['arms'][0]}: {str(g.get('error')).strip()}" for g in got if g["status"] != "done"], arms=len({r["arm"] for r in rows}), faults=len(rows), ran_mm={k: max(r["ran"] for r in rows if r["fault"] == k) for k in FAULTS if any(r["fault"] == k for r in rows)},
               note=" ".join(table.__doc__.split()), orders={}, by_rule={}, by_fault={}, first_2_s={}, checked=dict(runs=len(cut), longest_s=max(cut, default=None)))
    for name, faults in (("one encoder", "freezes"), ("a whole servo", "dies")):
        x = [r for r in rows if r["when"] == "first 2 s" and r["fault"] not in PAIRS and r["fault"].endswith(faults)]
        out["first_2_s"][name] = {k: sum(r["order"] == o for r in x) for k, o in (("cut", None), ("away", "away"), ("come", "come"))}
    for name in PAIRS:
        out["first_2_s"][name] = {k: sum(r["order"] == o for r in rows if r["fault"] == name) for k, o in (("cut", None), ("away", "away"), ("come", "come"))}
    for order in ("come", "away"):
        x = [r for r in rows if r["order"] == order]
        out["orders"][order] = dict(runs=len(x), called_back=sum(r["called_back"] for r in x), hand_behind_mm=most(x, "hand"), waits_mm=most(x, "waits"), falls_mm=most(x, "falls"), straight_mm=max((r[k][2] for r in x for k in ("waits", "falls")), default=None),
                                    high_mm=max((r[k][3] for r in x for k in ("waits", "falls")), default=None), hand_really_behind=sum(r["hand"] > 0 for r in x))
        for rule in sorted({r["rule"] if r["rule"] in robot.RULES and robot.RULES[r["rule"]][0] == "hold" else r["doubts"][0] for r in x}):
            y = [r for r in x if r["doubts"][0] == rule]
            out["by_rule"].setdefault(rule, {})[order] = dict(runs=len(y), hand_behind_mm=most(y, "hand"), falls_mm=most(y, "falls"), after={k: sum(r["fault"] == k for r in y) for k in FAULTS if any(r["fault"] == k for r in y)})
    for fault in FAULTS:
        for when in WHEN:
            x = [r for r in rows if (r["fault"], r["when"]) == (fault, when)]
            if x:
                out["by_fault"].setdefault(fault, {})[when] = dict(came=len(x), never_there=sum(r["stop"] == "never there" for r in x), cut=sum(r["order"] is None and r["rule"] not in (None, "key") for r in x), unnoticed=sum(r["order"] is None and r["rule"] in (None, "key") and r["stop"] != "never there" for r in x),
                                                                  **{o: sum(r["order"] == o for r in x) for o in ("come", "away")}, really_behind=sum(r["order"] is not None and r["hand"] > 0 for r in x))
    return out


NAMES = ("behind", "aside", "straight", "above", "below")


def summary(batch, got):
    done = records(got, "falls", "away", "still")
    rows = lambda do: [r for g in done if g["do"] == do for r in g["rows"]]
    still_, = (g["rows"] for g in done if g["do"] == "still")
    most = lambda x: dict(zip(NAMES, map(int, np.max(x, axis=0)))) if len(x) else None
    out = dict(batch=batch, source="mock", simulated=True, commit=sorted({g["commit"] for g in got}), code=sorted({g["code"] for g in done}), jobs=[sum(g["status"] == "done" for g in got), len(got)], edge_mm=round(1e3 * EDGE),
               note="mm from the turning axis, any part of the arm: farthest behind it; to a side, and in a straight line, of what is behind it; above the table; below it.",
               reach_mm=still_["reach_mm"], high_mm=still_["high_mm"], horns=still_["horns"], fold=dict(most(still_["path"]), with_object={k: dict(zip(NAMES, v)) for k, v in still_["held"].items()}), near_mm=still_["near_mm"], falls={}, away={})
    for case in CASES:
        x = [r for r in rows("falls") if [r["edge"], r["solid"], r["held"]] == case]
        back = [r for r in x if r["tip"][1] > 0.]
        name = f"table ends {1e3 * case[0]:.0f} mm behind, " + ("the arm can lie on its base" if case[1] else "it falls through its base") + (f", {case[2]} in the jaw" if case[2] else "")
        out["falls"][name] = dict(falls=len(x), backwards=len(back), worst=most([r["worst"] for r in x]), at_rest=most([r["rest"] for r in x]), fingertip_behind_at_rest=int(max(r["tip"][1] for r in x)), fastest_m_s=max(r["fast"] for r in x),
                                  touched={k: sum(k in r["touched"] for r in x) for k in sorted({t for r in x for t in r["touched"]})},
                                  backwards_by_moment={f"{w} {lo:.1f} to {lo + .2:.1f}": [sum(r["tip"][1] > 0. for r in y), len(y)] for w in ("out", "back") for lo in (0., .2, .4, .6, .8) if (y := [r for r in x if r["way"] == w and lo <= r["at"] < lo + .2 + 1e-9 * (lo > .7) + (lo > .7)])})
    x = [r for r in rows("away") if r["came"]]
    for j in sorted({r["encoder"] for r in x}):
        y = [r for r in x if r["encoder"] == j]
        out["away"][f"encoder {j}"] = dict(runs=len(y), stopped=sum(r["rule"] is not None for r in y), with_torque=most([r["on"] for r in y]), falling=most([r["off"] for r in y]), to_stop_ms=[int(np.median([r["to_stop_ms"] for r in y])), max(r["to_stop_ms"] for r in y)])
    return out


if __name__ == "__main__":
    lists, tables = dict(jobs=jobs, words=word_jobs, starts=start_jobs), dict(table=table, lifted=lifted)
    if len(sys.argv) == 2 and sys.argv[1] in lists:
        print("\n".join(json.dumps(j) for j in lists[sys.argv[1]]()))
    elif len(sys.argv) > 1 and sys.argv[-1] not in tables:
        from simq import store
        what, names = (tables[sys.argv[1]], sys.argv[2:]) if sys.argv[1] in tables else (summary, sys.argv[1:])
        print(json.dumps(what(names, [g for b in names for g in store.results(b)]), indent=1))
    else:
        raise SystemExit(__doc__)
