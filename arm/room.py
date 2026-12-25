"""How much room the arm needs: at full stretch, folded back over its base to weigh itself, falling from there, and running away there with torque on. And whether the screen sends a hand to it only where it
really is in front of its base.

    python -m simq submit --track pkg4 --batch NAME --entry arm.room:job --jobs FILE       python -m arm.room jobs|words > FILE
    python -m arm.room NAME... > arm/results/room.json                                     python -m arm.room table NAME... > arm/results/words.json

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


HANDLESS = ("object", "Rotation_Pitch", "Upper_Arm", "Lower_Arm")
FAULTS = {**{f"encoder {j} freezes": (lambda b, r, j=j: b.stick([j])) for j in range(1, 7)}, **{f"encoder {j} slips": (lambda b, r, j=j: slip(b, j, float(r.choice([-1., 1.]) * r.uniform(.05, .8)))) for j in range(1, 7)},
          "thermometer dead": lambda b, r: setattr(b, "cold", {3}), "loads dead": lambda b, r: setattr(b, "unloaded", True), "loads stuck": lambda b, r: setattr(b, "same", True),
          "loads halved": lambda b, r: setattr(b, "scaled", .5)}
WHEN = {"before": (None, 0., 0.), "torque on": ("hold", 0., .6), "hold": ("hold", .6, 6.4), "to start": ("to start", 0., 1.5), "weigh": ("weigh", 0., 5.), "lean back": ("lean back", 0., 3.1), "weigh again": ("weigh again", 0., 5.),
        "back": ("back", 0., 3.1), "go": ("go", 0., 30.), "end": ("end", 0., 2.5)}          # name: stage of arm.run.Held ("end": the hold after the motion), and s after its begin from and to. "before": since the calibration, so the arm that the readings bring to the start pose stands elsewhere


def words(p):
    """A fault comes at some moment of a try as the owner starts it, from a start pose as rough as the screen allows. If the arm then holds still: what does the screen say, and where is the arm really, while it
    waits and when the key makes it fall? p: arms, faults, when"""
    from . import predict, watch
    out, test, options = [], dict(object="block", pick="P4", goal="P6", turn=90, size=None), predict.OPTIONS.get("block", {})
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
                if order:
                    row.update(called_back="STAY AWAY NOW" in text, doubts=list(shown[0].doubts), ms=round(1e3 * (arm.held_at - got["came"])) if row["came"] else None, detail=arm.doubt[1], hand=round(got["hand"]),
                               **{k: v.round().tolist() for k, v in worst.items()})
                out.append(row)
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
    """simq entry. p: do (falls, away, words or still) and what that takes"""
    return dict(p, code=trial.plays_hash(), rows=dict(falls=falls, away=away, words=words, still=still)[p["do"]](p))


CASES = ([EDGE, True, None], [EDGE, False, None], [.4, True, None], [EDGE, True, "spoon"], [EDGE, True, "plate"])


def jobs():
    yield dict(do="still", seeds=100, deg=[3., 6., 15., 25.])
    for a in (98001, 98021, 98041):
        yield dict(do="falls", arms=list(range(a, a + 20)), cases=CASES)
    for a in (98101, 98105):
        yield dict(do="away", arms=list(range(a, a + 4)), encoders=[1, 2, 3, 4, 5])


def word_jobs():
    """Every fault at every moment on 18 new arms, and 16 more for the encoders that freeze in the first 0.6 s with torque. (In pkg4-words01, at c7de257, three of the first six jobs hung in the made-up owner's
    loop, on an arm that never got to the start pose; the three that ended are kept, the others are here once more.)"""
    for arms in (range(99104, 99107), range(99107, 99110), range(99116, 99119), (*range(99101, 99104), *range(99110, 99116))):
        yield dict(do="words", arms=list(arms), faults=list(FAULTS), when=list(WHEN))
    yield dict(do="words", arms=list(range(99201, 99217)), faults=[k for k in FAULTS if k.endswith("freezes")], when=["torque on"] * 5)


def table(batch, got):
    """What the screen said, and where the arm really was. hand_behind_mm: the hindmost corner of the hand while the arm waited, at most; below zero it is in front of the turning axis. waits, falls: how far any
    part came behind the axis, the elbow included, while it waited and after the key. ran_mm: how far the fingertip got from where the goals wanted it, at most, with torque on.
    straight, high: from the turning axis in any direction, and above the table.
    unnoticed: the owner's key ended it, at the end of the motion"""
    done = [g["record"] for g in got if g["status"] == "done"]
    rows = [r for g in done for r in g["rows"] if r["came"]]
    most = lambda x, k: max((r[k] if k == "hand" else r[k][0] for r in x), default=None)
    out = dict(batch=batch, source="mock", simulated=True, commit=sorted({g["commit"] for g in got}), code=sorted({g["code"] for g in done}), jobs=[len(done), len(got)], lost=[f"arms from {g['params']['arms'][0]}: {str(g.get('error')).strip()}" for g in got if g["status"] != "done"], arms=len({r["arm"] for r in rows}), faults=len(rows), ran_mm={k: max(r["ran"] for r in rows if r["fault"] == k) for k in FAULTS if any(r["fault"] == k for r in rows)},
               note=" ".join(table.__doc__.split()), orders={}, by_rule={}, by_fault={})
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
    done = [g["record"] for g in got if g["status"] == "done"]
    rows = lambda do: [r for g in done if g["do"] == do for r in g["rows"]]
    still_, = (g["rows"] for g in done if g["do"] == "still")
    most = lambda x: dict(zip(NAMES, map(int, np.max(x, axis=0)))) if len(x) else None
    out = dict(batch=batch, source="mock", simulated=True, commit=sorted({g["commit"] for g in got}), code=sorted({g["code"] for g in done}), jobs=[len(done), len(got)], edge_mm=round(1e3 * EDGE),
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
    if sys.argv[1:] in (["jobs"], ["words"]):
        print("\n".join(json.dumps(j) for j in (jobs if sys.argv[1] == "jobs" else word_jobs)()))
    elif len(sys.argv) > 1 and sys.argv[1:] != ["table"]:
        from simq import store
        what, names = (table, sys.argv[2:]) if sys.argv[1] == "table" else (summary, sys.argv[1:])
        print(json.dumps(what(names, [g for b in names for g in store.results(b)]), indent=1))
    else:
        raise SystemExit(__doc__)
