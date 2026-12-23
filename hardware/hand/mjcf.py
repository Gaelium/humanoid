"""The MuJoCo hand, from params.py for shape and manifest.json for mass. Runs in the simulator's Python.

  edit(doc, "slim", "a")   put a hand on an arm of the G7 robot (an edit for fable.hardware.VARIANTS)
  with installed(): ...    the variants below by name, for fable.g7, rig and score, with the drive and the lock below
  bench(b, tag, ...)       one free-standing hand on three driven slides, for grip.py

Geom names stay: pad, strip, nose, stem on each finger, carrier (guide on the arm with the floating jaw centre) and palm. The
planner reads the pad width from them. pad is the fixed heel, x 126 to 163.5. Then 3.5 mm of nothing, then the toe: strip and nose,
x 167 to 184. With the toe spring they sit on a child body <finger>tip with one slide <finger>give along the reach axis: 0 at rest,
-3 mm pushed in. Not in the model: the 3 mm shoulder behind the toe (y 4 to 10.4) and the screw heads. The palm keeps the outer box
of the simulated robot, 0.5 mm larger than the part.

Toe spring: "lock" is the real part as calculated. A squeeze clamps the toe in its guide: Lock sets the dry friction of the slide to
params.lock_share times the normal force on the toe, every 5 ms. "ideal" has a free slide and "off" a rigid toe: the two bounds.

Jaw drive: the same in the bench and on the robot. robot/series.py has a soft spring between motor and fingers, which this hand has not.
Here the coupling is the estimated stiffness of tubes and fingers (params.K_DRIVE) with the play of the gear, and the motor friction grows
by the calculated loss of the guides (params.drive_loss at the toe, 2.07 newtons of rack force for one of grip). The motor cannot give more
than its rated torque for long, so a jaw holds FORCE = 19.4 N and not the 31.5 N of the old robot. Closing is the way both close.

Contact friction. In the home scenes the article has contact priority 1, so MuJoCo takes friction from the article
alone and ignores what the pads say. That stays the rule: every earlier result used it. A cap that grips better
or worse than the printed finger is a factor on the article's own friction, applied to strip and nose only:

    mu(toe, article) = factor * mu(article)          mu(heel, article) = mu(article)

With factor 1, the default, nothing is written and models are unchanged. Otherwise pairs() writes one explicit
contact pair per toe geom and article geom. No factor has been measured. Fingers against supports are not touched.
"""
import contextlib
from dataclasses import replace
import functools
import json
from math import sqrt
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from robot import cad_load, series
from robot.machine import DARK, METAL, ORANGE, vec

from . import params as P

HERE = Path(__file__).resolve().parent
PAD = 'condim="4" friction=".85 .004 .0001" mass="0"'
FORCE = P.grip_force(series.RATED / series.STALL)       # N per jaw at the toe that the servo can hold for long, 19.4
PEAK = P.grip_force(series.LIMIT / series.STALL)        # at the simulated robot's torque limit, 23.8
SPRINGS = ("off", "ideal", "lock")
DRIVE = dict(plant="m1", spring="hand", force=FORCE, opening=.021, speed=.015, scale_um=25)
series.SPRINGS.setdefault("hand", series.Coupling(1e3 * P.K_DRIVE, 1e3 * P.K_DRIVE, play=5e-4 * (P.GEAR_PLAY + .07), drag=30.))


@functools.lru_cache(maxsize=1)
def manifest():
    data = json.loads((HERE / "manifest.json").read_text())
    if data["params_sha256"] != P.sha():
        raise ValueError("manifest.json was made from other parameters: run hardware.hand.export again")
    return data


def boxes(hand):
    """name: (low corner, high corner) of the +y finger when closed and of the frame, mm."""
    h = P.HANDS[hand]
    return dict(pad=((P.HEEL, 0., -h.heel / 2.), (P.HEEL_END, h.root, h.heel / 2.)),
                strip=((P.CAP, 0., -P.TOE_WIDTH / 2.), (P.FLAT_END, P.TOE_THICK, P.TOE_WIDTH / 2.)),
                stem=((P.LEG[0], P.SKIN, -25.5), (P.HEEL, h.root, 25.5)),
                carrier=((88., -P.half(h), -P.SPAN), (P.FRONT, P.half(h) + P.KEEPER, P.SPAN)))


def shape(hand, name, sign=1):
    """type, pos and size of one collision geom in metres."""
    if name == "nose":
        r = P.TOE_THICK / 2.
        return dict(type="cylinder", pos=vec(np.array([P.FLAT_END, sign * r, 0.]) * 1e-3), size=vec(np.array([r, P.TOE_WIDTH / 2.]) * 1e-3))
    lo, hi = (np.array(x) * 1e-3 for x in boxes(hand)[name])
    mid = .5 * (lo + hi) * [1., sign, 1.]
    return dict(type="box", pos=vec(mid), size=vec(.5 * (hi - lo)))


def body(hand, key):
    b = manifest()["hands"][hand]["bodies"][key]
    return b["g"], np.array(b["mm"]), np.array(b["g_mm2"])


def housing(doc, tag):
    """Palm with both roll drives of a hand of this folder, as parts for robot/cad_load.combine. None for any other hand. For a body
    whose roll drive sits in the arm (bodies/model.py unhouse)."""
    mark = doc.find(f".//geom[@name='{tag}palm']").get("user")
    return [body(sorted(P.HANDS)[int(mark) - 1], "palm")] if mark else None


def geom(name, color, extra="", **where):
    return ET.fromstring(f'<geom name="{name}" rgba="{color}" {extra}/>' if not where else
                         f'<geom name="{name}" {" ".join(f"{k}=" + chr(34) + v + chr(34) for k, v in where.items())} rgba="{color}" {extra}/>')


def fill(node, hand, stem, spring):
    """Geoms, masses and the toe of one finger body. ``stem`` is tag plus l or r."""
    side, sign = stem[1], 1 if stem[1] == "l" else -1
    node.append(geom(stem + "stem", DARK, 'mass="0"', **shape(hand, "stem", sign)))
    node.append(geom(stem + "pad", ORANGE, PAD, **shape(hand, "pad", sign)))
    toe = [geom(stem + n, ORANGE, PAD, **shape(hand, n, sign)) for n in ("strip", "nose")]
    if spring == "off":
        cad_load.inertia(node, cad_load.combine([body(hand, side), body(hand, side + "tip")]))
        node.extend(toe)
        return
    cad_load.inertia(node, body(hand, side))
    mass = body(hand, side + "tip")[0] * 1e-3
    k = 1000. * P.K_TIP
    child = ET.SubElement(node, "body", name=stem + "tip")
    lock = dict(user=f"{P.lock_share():.10g}") if spring == "lock" else {}
    ET.SubElement(child, "joint", **lock, name=stem + "give", type="slide", axis="1 0 0", range=f"{-1e-3 * P.GIVE} {1e-3 * P.OUT}",
                  stiffness=f"{k:.10g}", damping=f"{.3 * sqrt(k * mass):.6g}", solreflimit=".002 1", solreffriction=".002 1")
    cad_load.inertia(child, body(hand, side + "tip"))
    child.extend(toe)


def edit(doc, hand, tags="ab", spring="lock", palm=None):
    """Replace the hands of a compiled G7 machine. The palm with its two roll drives stays at 160 mm, because the
    drives need it. ``palm`` (full width in mm) is only for what-if studies of a wrist that does not exist."""
    if spring not in SPRINGS or hand not in P.HANDS:
        raise ValueError(f"Unknown hand {hand} or spring {spring}")
    if spring == "lock" and not Lock.active:
        raise ValueError("Without installed() nobody would update the friction of a locking toe")
    for tag in tags:
        wrist = doc.find(f".//body[@name='{tag}wrist']")
        guide = doc.find(f".//geom[@name='{tag}guide']")
        frame = guide if guide is not None else doc.find(f".//geom[@name='{tag}carrier']")
        for k, v in shape(hand, "carrier").items():
            frame.set(k, v)
        case = doc.find(f".//geom[@name='{tag}palm']")
        case.set("user", str(1 + sorted(P.HANDS).index(hand)))         # for ``housing``
        roll, frame = [body(hand, "palm")], [body(hand, "fixed")]
        if doc.find(f".//body[@name='{tag}rotor']") is not None:       # robot/series.py gives the rotor 5 g of its own
            frame.append((-5., np.array([97., 0., 0.]), -np.diag([250., 200., 200.])))
        if palm:
            size = case.get("size").split()
            case.set("size", " ".join((size[0], f"{.0005 * palm:.10g}", size[2])))
        sled = doc.find(f".//body[@name='{tag}sled']")
        for node, parts in ((wrist, roll if sled is not None else roll + frame), (sled, frame)):
            if node is not None:
                node.remove(node.find("inertial"))
                cad_load.inertia(node, cad_load.combine(parts))
        for side in "lr":
            stem = tag + side
            node = doc.find(f".//body[@name='{stem}finger']")
            for child in [c for c in node if c.tag in ("geom", "inertial", "body")]:
                node.remove(child)
            node.find("joint").set("range", f"0 {.0005 * P.HANDS[hand].opening:.10g}")
            fill(node, hand, stem, spring)


def variants():
    """Edits for fable.hardware.VARIANTS. hand_pair is Fable's flatmixed with the hands of this folder. The toe locks as calculated;
    _free and _rigid are the bounds."""
    from fable.hardware import flat_forearm
    put = lambda *a, **k: functools.partial(edit, hand=a[0], tags=a[1], **k)
    pair = lambda spring="lock": (put("slim", "a", spring=spring), put("broad", "b", spring=spring))
    out = {"hand_broad": (put("broad", "ab"),), "hand_slim": (put("slim", "ab"),), "hand_pair": (flat_forearm, *pair()),
           "hand_pair_tube": pair(), "hand_pair_palm132": (flat_forearm, put("slim", "a", palm=132.), put("broad", "b"))}
    for name, spring in (("free", "ideal"), ("rigid", "off")):
        out["hand_pair_" + name] = flat_forearm, *pair(spring)
        out["hand_pair_tube_" + name] = pair(spring)
    return out


class Closing:
    """The hand's own way to close, between a program's force command and the motor. The programs open a hand 13 mm wider than the article on each
    side and then command the grip force at once, which hits it with up to 15 mm/s. Here: 9 mm at up to 15 mm/s, then about 6 mm/s with 7 N of
    push until the fingers stop, then the force rises to the one asked for in 0.2 s. All of it fits in the 1.7 s that the planner allows for
    a grip. It uses only the opening that the servo reports."""
    AHEAD, QUICK, SLOW, RISE, TICK = .009, 14., 7., .2, .005

    def __init__(self):
        self.path, self.stopped = [], None

    def __call__(self, half_gap, force):
        """N per jaw to command now. Call it every 5 ms while the program asks for ``force``, and make a new one when it lets go."""
        self.path.append(half_gap)
        n, gone = len(self.path), self.path[0] - half_gap
        if self.stopped is None:
            push = self.QUICK if gone < self.AHEAD else self.SLOW   # also for a smaller force: with 5 N the motor only creeps
            if n > 40 and self.path[-9] - half_gap < 5e-5:          # 1.2 mm/s over 40 ms, and not before 0.2 s
                self.stopped = n, push
            return push
        at, push = self.stopped
        return push + (force - push) * min(1., (n - at) * self.TICK / self.RISE)


class Lock:
    """Dry friction of sprung toes from the force that squeezes them. A toe asks for it with the ``user`` value of its slide: the
    share of the normal force on its geoms. Call it once per control tick, 5 ms."""
    active = 0

    def __init__(self, model):
        self.toes = []
        for j in range(model.njnt) if model.nuser_jnt else ():
            if model.jnt_user[j, 0] > 0.:
                geoms = np.flatnonzero(model.geom_bodyid == model.jnt_bodyid[j])
                self.toes.append((model.jnt_dofadr[j], float(model.jnt_user[j, 0]), geoms))
        self.owner = np.full(model.ngeom, -1)
        for n, (_, _, geoms) in enumerate(self.toes):
            self.owner[geoms] = n
        self.force = np.zeros(len(self.toes))

    def __call__(self, model, data):
        if not self.toes:
            return
        self.force[:] = 0.
        pairs, f = self.owner[data.contact.geom], np.zeros(6)
        for i in np.flatnonzero((pairs >= 0).any(1)):
            mj.mj_contactForce(model, data, i, f)
            for n in pairs[i]:
                if n >= 0:
                    self.force[n] += abs(f[0] * self.side(data, i, n))
        for (dof, share, _), force in zip(self.toes, self.force):
            model.dof_frictionloss[dof] = share * force

    def side(self, data, i, n):
        """Share of a contact's normal that presses the toe sideways, across its slide. A push on the end of the toe is no squeeze."""
        body = data.model.geom_bodyid[self.toes[n][2][0]]
        return data.xmat[body].reshape(3, 3)[:, 1] @ data.contact.frame[i, :3]


@contextlib.contextmanager
def losses(on=True):
    """robot/series.py with the guide losses of this hand."""
    kept = series.EFFICIENCY
    series.EFFICIENCY = P.EFFICIENCY / P.drive_loss() if on else P.EFFICIENCY
    try:
        yield
    finally:
        series.EFFICIENCY = kept


@contextlib.contextmanager
def installed():
    """Variants by name in fable.hardware, their jaw drive, and the friction of the toes on every simulated robot that is made
    inside. A robot without one of these hands is not changed. Everything is put back at the end."""
    from fable import hardware
    from rig import g7
    from robot import home_room
    kept, mobile, step, start = dict(hardware.VARIANTS), home_room.mobile, g7.G7Robot.step, g7.G7Robot.__init__
    ours = variants()

    def drive(c, plan):
        if c.get("variant") in ours:
            c = dict(c, series=dict(c["series"], **dict(DRIVE, force=min(FORCE, c["series"].get("force", FORCE)))))
        return mobile(c, plan)

    def make(self, c, *args, **options):
        # Stays until the next robot is made: both steppers read it while they run.
        series.EFFICIENCY = P.EFFICIENCY / (P.drive_loss() if c.get("variant") in ours else 1.)
        start(self, c, *args, **options)
        self.toe_lock, self.closing = Lock(self.m), {t: Closing() for t in "ab"}
        joints = [[self.m.joint(t + k).qposadr[0] for k in "lr"] for t in "ab"]
        self.s_gap = lambda: np.rint(self.v.qpos[joints].sum(1) * 2e4) * 5e-5

    def tick(self, command):
        if self.c.get("variant") in ours:
            jaw, gap = dict(command.jaw), .5 * self.s_gap()
            for n, tag in enumerate("ab"):
                force = jaw[tag].force_N
                if force is None or force <= 0.:
                    self.closing[tag] = Closing()
                else:
                    jaw[tag] = replace(jaw[tag], force_N=self.closing[tag](gap[n], force))
            command = replace(command, jaw=jaw)
        out = step(self, command)
        self.toe_lock(self.m, self.v)
        return out

    Lock.active += 1
    try:
        hardware.VARIANTS.update(ours)
        home_room.mobile, g7.G7Robot.step, g7.G7Robot.__init__ = drive, tick, make
        with losses(False):
            yield
    finally:
        Lock.active -= 1
        home_room.mobile, g7.G7Robot.step, g7.G7Robot.__init__ = mobile, step, start
        hardware.VARIANTS.clear()
        hardware.VARIANTS.update(kept)


def capabilities(hand):
    """What a driver or a RobotSpec may promise for this hand. Calculated, not measured."""
    return dict(max_open_m=1e-3 * P.HANDS[hand].opening, max_force_N=round(PEAK, 1),
                steady_force_N=round(FORCE, 1), max_speed_m_s=.03, tip_span_m=1e-3 * P.TOE_WIDTH,
                tip_give_m=1e-3 * P.GIVE, tip_N_per_m=1000. * P.K_TIP, params_sha256=P.sha())


def pairs(toes, article, mu, factor, solref=".005 1"):
    """Explicit contacts for a cap whose friction is ``factor`` times the article's, twisting included. Empty for factor 1.
    ``solref`` must be the article's own, or the cap would change the stiffness as well. Bench only: no variant uses it."""
    if factor == 1.:
        return []
    f = f"{factor * mu:.10g}"
    return [f'<pair geom1="{a}" geom2="{b}" condim="4" friction="{f} {f} {.003 * factor:.10g} .0001 .0001" solref="{solref}" solimp=".94 .99 .001"/>'
            for a in toes for b in article]


# --- bench -----------------------------------------------------------------------------------------------
ARM = 23000., 500.          # N/m and N s/m of the driven slides, the lift stiffness of the outboard robot
TURN = 900., 30.            # N m/rad and N m s/rad of the wrist pitch


def bench(b, tag, hand, pos, quat, gap, spring="lock"):
    """Adds a hand whose frame origin starts at ``pos`` to a robot.machine.Build: three driven slides, the wrist pitch <tag>turn, and the
    jaw drive of robot/series.py with this hand's numbers. The actuators <tag>l and <tag>r only carry the force command."""
    if b.jaw_series is None:
        b.jaw_series = series.Spec(**DRIVE)
    root = ET.Element("body", name=tag + "hold", pos=vec(pos), gravcomp="1")
    for a, axis in zip("xyz", ("1 0 0", "0 1 0", "0 0 1")):
        ET.SubElement(root, "joint", name=tag + a, type="slide", axis=axis)
    wrist = ET.SubElement(root, "body", name=tag + "wrist", quat=vec(quat), gravcomp="1")
    ET.SubElement(wrist, "joint", name=tag + "turn", type="hinge", axis="0 0 1")
    cad_load.inertia(wrist, cad_load.combine([body(hand, "palm"), body(hand, "fixed"), (-5., np.array([97., 0., 0.]), -np.diag([250., 200., 200.]))]))
    wrist.append(geom(tag + "carrier", METAL, 'mass="0"', **shape(hand, "carrier")))
    rotor = ET.fromstring(series.hub(b, tag, gap))
    rotor.set("gravcomp", "1")
    wrist.append(rotor)
    b.act += [f'<position name="{tag}{a}" joint="{tag}{a}" kp="{ARM[0]}" kv="{ARM[1]}"/>' for a in "xyz"]
    b.act.append(f'<position name="{tag}turn" joint="{tag}turn" kp="{TURN[0]}" kv="{TURN[1]}"/>')
    for side, sign in (("l", 1), ("r", -1)):
        stem = tag + side
        node = ET.SubElement(wrist, "body", name=stem + "finger", gravcomp="1")
        ET.SubElement(node, "joint", name=stem, type="slide", axis=f"0 {sign} 0", range=f"0 {.0005 * P.HANDS[hand].opening:.10g}",
                      damping="18", frictionloss=b.finger_friction)
        fill(node, hand, stem, spring)
        for child in node.findall("body"):
            child.set("gravcomp", "1")
        b.start[stem] = .5 * gap
        b.act.append(f'<motor name="{stem}" joint="{stem}" gear="0" ctrllimited="true" ctrlrange="-36 36"/>')
    ET.SubElement(root, "inertial", mass=".05", pos="0 0 0", diaginertia="1e-5 1e-5 1e-5")
    b.bodies.append(ET.tostring(root, encoding="unicode"))
    b.equalities.append(f'<joint joint1="{tag}l" joint2="{tag}r" polycoef="0 1 0 0 0" solref=".003 1" solimp=".94 .99 .001"/>')
