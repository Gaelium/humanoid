"""Dishwasher service on the inherited whole-cycle model without the outboard door bracket.

The inherited model, dynamics, monitors and gates (``robot/cycle.py``, ``robot/appliance.py``,
``robot/dish.py``, ``robot/monitor.py``) are used unchanged. This module adds

* ``CycleWorld``: a kinematic planning copy of the exact cycle model whose clearance queries
  are the ones of ``fable.world.World`` (``contacts``, ``clearance``, ``housing`` are inherited,
  only the model-specific set-up and ``set`` are written here);
* the door study: which hand poses can keep a two-pad pinch on the door's own rail from shut
  to horizontal (``door_map``) and a planner for the door stages (``DoorPlan``);
* a run-time wrapper (``wrapped`` / ``solve``) that lets ``robot.cycle.solve`` execute a
  reference in which the door stages, the transits and (optionally) the base and the idle arm
  come from this module. What is wrapped is listed in ``WRAPPED``.

Nothing here has been built or run on hardware.
"""
from contextlib import contextmanager
import math

import mujoco as mj
import numpy as np

from robot import appliance as app, cycle, instruments
from robot.machine import DESIGNS
from robot.path import Path

from . import kin
from .world import World

WRAPPED = (
    "robot.cycle.program -> fable.skills_dish.Reference.program: stages rackout, transfer, rackin and "
    "the transits between them are the inherited ones; dooropen, doorclose and the two transits "
    "between the door and the rack are planned here",
    "robot.instruments.loop -> the same servo object, whose drive() is called with the planned base "
    "reference and base feed-forward speed instead of the constant app.BASE, with the idle arm's "
    "pose carried along with the base instead of the constant cycle.PARK, with the open half-gap of "
    "the jaws of this module's stages (16 mm) instead of 32 mm, and, while the rail is picked up "
    "under the open door, with the hand target trimmed along the hand axis by an integral of the "
    "encoder-measured hand position error (Reference.trim)",
)
ORIGINAL_PROGRAM = cycle.program
ORIGINAL_LOOP = instruments.loop
GROUPS = {"door": "panel", "rack": "rack", "dish": "dish"}
HANDLE = {"door": "pull", "rack": "bar", "dish": "ceramic"}
ROBOT_BITS, ENV_BITS = (1, 3), (2, 1)


@contextmanager
def inherited():
    """Run a block with the unwrapped inherited reference (used to build planning copies)."""
    saved = cycle.program, instruments.loop
    cycle.program, instruments.loop = ORIGINAL_PROGRAM, ORIGINAL_LOOP
    try:
        yield
    finally:
        cycle.program, instruments.loop = saved


class CycleWorld(World):
    """Planning copy of ``robot.cycle.build(c)`` with the queries of ``fable.world.World``.

    ``focus(kind)`` names the appliance part the hand works on ("door", "rack", "dish" or None);
    its geoms take the role of the article of ``World`` and its grip geom (rail, bar, plate)
    the role of the handle. Every other appliance part counts as fixed room, and so does the
    door panel itself while the hand works on the rail.
    """

    def __init__(self, c, margin=.012):
        self.c = c
        with inherited():
            b, m, v, xml, plan, duration, source, finish = cycle.build(c)
        self.b, self.m, self.v, self.xml = b, m, v, xml
        self.reference = plan
        self.source, self.finish = np.array(source), np.array(finish)
        self.kind = "cycle"
        self.furniture = False
        self.margin = margin
        self.names = [m.geom(i).name for i in range(m.ngeom)]
        name = self.names
        root = m.body_rootid[m.geom_bodyid]
        self.robot = root == m.body("base").id
        self.floor = m.geom("floor").id
        self.ground = np.array([n in ("caster", "lefttire", "righttire") for n in name])
        self.group = {k: root == m.body(body).id for k, body in GROUPS.items()}
        tips = ("pad", "strip", "nose")
        self.tip = {t: np.array([n[:1] == t and n[1:2] in "lr" and n[2:] in tips for n in name]) for t in "ab"}
        self.finger = {t: np.array([n[:1] == t and n[1:2] in "lr" and n[2:] in (*tips, "stem") for n in name])
                       for t in "ab"}
        parts = ("palm", "carrier", "guide", "spindle")
        self.hand = {t: self.finger[t] | np.array([n[:1] == t and n[1:] in parts for n in name]) for t in "ab"}
        d0 = b.d
        self.q, lo, hi = {}, [], []
        for t in "ab":
            ids = [m.joint(t + a).id for a in kin.AXES]
            self.q[t] = m.jnt_qposadr[ids]
            lo.append(m.jnt_range[ids, 0].copy())
            hi.append(m.jnt_range[ids, 1].copy())
        self.arms = {t: kin.Arm(s, d0.link, d0.shoulder, d0.x0, d0.offset, lo[i], hi[i])
                     for i, (t, s) in enumerate((("a", 1), ("b", -1)))}
        self.pad_q = {t: m.jnt_qposadr[[m.joint(t + s).id for s in "lr"]] for t in "ab"}
        self.weight_q = {t: m.joint(t + "weight").qposadr[0] for t in "ab"} if d0.counter_kg else {}
        self.weight_len = 1.44 if b.low_return else 1.63
        self.base_q = m.joint("chassis").qposadr[0]
        self.base_z = float(v.qpos[self.base_q + 2])
        self.panel_q = m.joint("panel").qposadr[0]
        self.basket_q = m.joint("basket").qposadr[0]
        self.obj_q = m.joint("plate").qposadr[0]
        self.obj_home = v.qpos[self.obj_q:self.obj_q + 7].copy()
        self.open_q = None
        self.home = v.qpos.copy()
        self.stow = {t: v.qpos[self.q[t]].copy() for t in "ab"}
        from robot.bridge import Sweep
        self.sweep = Sweep(b, m, v) if b.sweep else None
        # Planning copy only: appliance parts never collide with each other or with the room, so
        # the collider reports robot pairs and (for a carried plate) article pairs only.
        self.isbox = (m.geom_type == int(mj.mjtGeom.mjGEOM_BOX)) & (m.geom_contype > 0)
        self.collides = m.geom_contype > 0
        self.checks = 0
        self.article = np.zeros(m.ngeom, bool)
        self.handle = np.zeros(m.ngeom, bool)
        self.focus(None)

    def focus(self, kind, carried=False):
        """Select the appliance part that plays the article and rebuild the pair index."""
        m = self.m
        self.kind_focus = kind
        self.article = self.group[kind].copy() if kind else np.zeros(m.ngeom, bool)
        if kind == "door":
            # Only the rail and its two posts are the article: the panel itself is room, so the
            # hand must keep the full room clearance from it (not the 2 mm grasp clearance).
            self.article[m.geom("door").id] = False
        self.handle = np.zeros(m.ngeom, bool)
        if kind:
            self.handle[m.geom(HANDLE[kind]).id] = True
        self.static = ~self.robot & ~self.article
        self.static[self.floor] = False
        robot_like = self.robot | (self.article if carried else False)
        on = self.collides
        m.geom_contype[on & robot_like], m.geom_conaffinity[on & robot_like] = ROBOT_BITS
        m.geom_contype[on & ~robot_like], m.geom_conaffinity[on & ~robot_like] = ENV_BITS
        self._index()

    def _index(self):
        """Detection band and exact box-pair list: the set-up steps of ``World.__init__``
        (kept identical; ``fable/tests/test_dish.py`` compares the two on a household model)."""
        m, v = self.m, self.v
        m.geom_margin[:] = 0.
        m.geom_margin[self.robot] = self.margin
        m.geom_margin[self.article] = self.margin
        for body in range(m.nbody):
            own = m.geom_bodyid == body
            m.body_margin[body] = m.geom_margin[own].max() if own.any() else 0.
        weld = m.body_weldid[m.geom_bodyid]
        up = m.body_weldid[m.body_parentid[weld]]
        first, second = [], []
        boxes = np.flatnonzero(self.isbox)
        for n, g1 in enumerate(boxes):
            for g2 in boxes[n + 1:]:
                if self.static[g1] and self.static[g2]:
                    continue
                w1, w2 = weld[g1], weld[g2]
                if w1 == w2 or (w1 and w2 and (up[g1] == w2 or up[g2] == w1)):
                    continue
                first.append(g1)
                second.append(g2)
        self.box_a, self.box_b = np.array(first, dtype=int), np.array(second, dtype=int)
        self.boxes = boxes
        self.box_size = m.geom_size[boxes].copy()
        index = np.full(m.ngeom, -1)
        index[boxes] = np.arange(len(boxes))
        self.box_i, self.box_j = index[self.box_a], index[self.box_b]
        # Construction neighbours at the reset pose (robot against robot).
        saved = v.qpos.copy()
        v.qpos[:] = self.home
        mj.mj_kinematics(m, v)
        self.builtin = {}
        for g1, g2, dist in self.contacts():
            if self.robot[g1] and self.robot[g2]:
                key = (min(g1, g2), max(g1, g2))
                self.builtin[key] = min(self.builtin.get(key, 1.), float(dist))
        v.qpos[:] = saved
        mj.mj_kinematics(m, v)

    def set(self, qa=None, qb=None, base=(0., 0., 0.), gaps=(.064, .064), article=None, opening=None):
        """Kinematic configuration. ``opening`` is ``(door angle, rack travel)``; ``article`` the
        free pose (7,) of the plate, or None for where it stood at reset."""
        m, v = self.m, self.v
        q = v.qpos
        i = self.base_q
        q[i:i + 3] = base[0], base[1], self.base_z
        q[i + 3:i + 7] = np.cos(.5 * base[2]), 0., 0., np.sin(.5 * base[2])
        for t, value, gap in (("a", qa, gaps[0]), ("b", qb, gaps[1])):
            value = self.stow[t] if value is None else value
            q[self.q[t]] = value
            if self.weight_q:
                q[self.weight_q[t]] = self.weight_len - value[0]
            q[self.pad_q[t]] = .5 * gap
        panel, basket = (0., 0.) if opening is None else opening
        q[self.panel_q], q[self.basket_q] = panel, basket
        q[self.obj_q:self.obj_q + 7] = self.obj_home if article is None else article
        mj.mj_kinematics(m, v)

    def article_pose(self):
        body = self.v.body("dish")
        return body.xpos.copy(), body.xmat.reshape(3, 3).copy()


# --- door geometry ---------------------------------------------------------------------------

def rail(angle):
    """World position of the centre of the door's own rail at a door angle (inherited kinematics)."""
    return app.door_point(angle, np.array([-.075, 0., .534]))


def hold(angle, pitch, shift=0., roll=math.pi / 2, dy=0.):
    """Hand pose that pinches the rail: TCP on the rail centre (moved ``shift`` back along the
    hand axis and ``dy`` along the rail), hand in the door's swing plane at ``pitch``."""
    p = rail(angle)
    axis = np.array([math.cos(pitch), 0., -math.sin(pitch)])
    x, y, z = p - shift * axis
    return np.array([x, y + dy, z, 0., pitch, roll])


def door_map(world, angles, pitches, bases, tag="b", shift=0., gap=.030, roll=math.pi / 2, dy=0., branch=1):
    """Room clearance of the rail pinch for every (door angle, hand pitch): the best over the
    base stops. Returns ``(clear, base, why)`` arrays; ``clear`` is -1 where the pose is out of
    reach or past a joint limit at every base stop, and ``why`` the witness of the best stop."""
    world.focus("door")
    arm = world.arms[tag]
    i = "ab".index(tag)
    clear = np.full((len(angles), len(pitches)), -1.)
    stop = np.full(clear.shape, np.nan)
    why = np.empty(clear.shape, dtype=object)
    for a, angle in enumerate(angles):
        for k, pitch in enumerate(pitches):
            pose = hold(angle, pitch, shift, roll, dy)
            for base in bases:
                q, margin = kin.inverse(arm, pose, (base, 0., 0.), branch)
                if margin < 0.:
                    if why[a, k] is None:
                        why[a, k] = ("reach", round(float(margin), 4))
                    continue
                pair = [None, None]
                pair[i] = q
                gaps = [.064, .064]
                gaps[i] = gap
                world.set(pair[0], pair[1], (base, 0., 0.), tuple(gaps), opening=(angle, 0.))
                room, own, grasp, witness = world.clearance(held=tag, closed=True)
                value = min(room, own - .004 + .008 if own < world.margin else room,
                            grasp - .002 + .008 if grasp < world.margin else room)
                if world.sweep is not None:
                    value = min(value, world.housing() - .006 + .008)
                if value > clear[a, k]:
                    clear[a, k], stop[a, k] = value, base
                    why[a, k] = witness if value == room else (world.own_pair or world.grasp_pair or "housing")
    return clear, stop, why


# --- hardware and reference --------------------------------------------------------------------

# The whole cycle was only ever run on the "belt" and "packed*" machines (lift stop 230 mm,
# shoulders inside the deck). The integrated G7 body ("outboard155": shoulders outboard of the
# deck, lift stop 170 mm, counterweight on the low return) with the remote-yaw forearm is the
# one on which the rail can be followed under the open door. Pads, jaw drive and wrist drives
# stay those of the checkpoint's own cycle set (box pads, direct jaws, ideal wrist servos).
HARDWARE = dict(design="outboard155", low_return=True, remote_yaw=True, stow_down=True, extension=False)
SPEED_USE = np.array([.80, .80, .80, .60, .52, .60])
DESCENT = .090          # m/s commanded lift descent (scored limit .12, checkpoint target .096)
BASE_SPEED = .15        # m/s commanded base speed
DOOR_RATE = .25         # rad/s commanded door rate (scored limit .5)
BACK = .082             # withdrawal along the hand axis (scored: at least 60 mm from the grip)


def setup(c, **changes):
    """The request ``c`` on the bracket-free hardware of this study."""
    return dict(c, **HARDWARE, **changes)


def smooth(s):
    return s ** 3 * (10 - 15 * s + 6 * s * s)


def rail_pose(angle, pitch, shift=0., lift=0.):
    """Hand pose around the rail at a door angle: the TCP sits ``shift`` behind the rail centre
    along the hand axis and ``lift`` above it across the hand (towards the upper pad)."""
    c, s = math.cos(pitch), math.sin(pitch)
    x, y, z = rail(angle) - shift * np.array([c, 0., -s]) + lift * np.array([s, 0., c])
    return np.array([x, y, z, 0., pitch, math.pi / 2])


class Move:
    """One rest-to-rest piece of the working arm (b) and the base.

    ``kind`` "joint": joint values and base interpolate linearly; "pose": the TCP pose
    interpolates linearly at a fixed base; "door": the pose and base are functions of the door
    angle, which interpolates. ``at(s)`` returns joint values (6,) and the base for s in [0, 1].
    """

    def __init__(self, arm, kind, a, b, base0, base1=None, fn=None, label=""):
        self.arm, self.kind, self.a, self.b = arm, kind, a, b
        self.base0, self.base1 = base0, base0 if base1 is None else base1
        self.fn, self.label = fn, label
        self.seconds = 0.
        self.yaw0 = None
        q0, _ = self.at(0.)
        self.yaw0 = q0[3]

    def at(self, s):
        if self.kind == "joint":
            return self.a + s * (self.b - self.a), self.base0 + s * (self.base1 - self.base0)
        if self.kind == "pose":
            pose, base = self.a + s * (self.b - self.a), self.base0
        else:
            pose, base = self.fn(self.a + s * (self.b - self.a))
        q, margin = kin.inverse(self.arm, pose, (base, 0., 0.), 1)
        if margin < 0.:
            raise ValueError(f"{self.label}: out of reach at s={s:.3f} ({margin:.4f})")
        if self.yaw0 is not None:
            q[3] = self.yaw0 + kin.wrap(q[3] - self.yaw0)
        return q, base

    def angle(self, s):
        return self.a + s * (self.b - self.a) if self.kind == "door" else None

    def time(self, velocity, minimum=.4):
        """Shortest duration (s) of the quintic within the joint, descent, base and door limits."""
        s = smooth(np.linspace(0., 1., 201))
        values = [self.at(x) for x in s]
        q = np.stack([v[0] for v in values])
        base = np.array([v[1] for v in values])
        dq = np.diff(q, axis=0) * 200.
        need = [minimum, float((np.abs(dq) / (velocity * SPEED_USE)).max()),
                float((-dq[:, 0]).max() / DESCENT), float(np.abs(np.diff(base)).max() * 200. / BASE_SPEED)]
        if self.kind == "door":
            need.append(abs(self.b - self.a) * 1.875 / DOOR_RATE)
        self.seconds = math.ceil(100. * max(need)) / 100.
        return self.seconds


class Piece:
    """A stage of the reference in the interface ``robot.cycle.solve`` reads from its own
    ``Stage``: ``name``, ``path.t``, ``path.duration``, ``release``, ``goal``, ``asset``,
    ``start``, ``pose(t)`` and ``grip()``; plus the base reference of this module."""

    def __init__(self, name, arm, velocity, tool=None, asset=None, goal=0., half=None):
        self.name, self.arm, self.velocity = name, arm, np.asarray(velocity, float)
        self.tool, self.asset, self.goal, self.half = tool, asset or {}, goal, half
        self.items = []         # (t0, t1, move or None)
        self.marks = {}
        self.start = 0.
        self.release = 0.
        self.t = 0.
        self.last = None        # (q, base) at the end
        self.clear = {}         # label -> (clearance m, witness)
        self.trim = None        # (integrate from, hold from, ramp out from, zero from) stage times

    def add(self, move, minimum=.4):
        h = move.time(self.velocity, minimum)
        self.items.append((self.t, self.t + h, move))
        self.t = round(self.t + h, 6)
        self.last = move.at(1.)
        return self

    def dwell(self, seconds):
        self.items.append((self.t, self.t + seconds, None))
        self.t = round(self.t + seconds, 6)
        return self

    def mark(self, key):
        self.marks[key] = self.t
        return self

    def finish(self):
        from types import SimpleNamespace
        knots = [0., self.marks.get("arrive", self.t), self.marks.get("enter", self.t)]
        knots += [x for x in sorted({round(i[1], 6) for i in self.items}) if x > knots[-1] + 1e-9]
        if len(knots) < 4:
            knots = [0., *np.linspace(self.t / 3, self.t, 3)]
        self.path = SimpleNamespace(t=knots, duration=self.t)
        self.release = self.marks.get("release", 0.)
        return self

    def state(self, u):
        """Joint values, base position and base speed at stage time ``u``."""
        hold = None
        for t0, t1, move in self.items:
            if move is None:
                if u < t1:
                    break
                continue
            if u < t0:
                break
            hold = move
            if u < t1:
                x = (u - t0) / (t1 - t0)
                q, base = move.at(smooth(x))
                ahead = move.at(smooth(min(1., x + 1e-3)))[1]
                return q, base, (ahead - base) / (1e-3 * (t1 - t0))
        if hold is None:
            hold = next(m for _, _, m in self.items if m is not None)
            q, base = hold.at(0.)
        else:
            q, base = hold.at(1.)
        return q, base, 0.

    def pose(self, u):
        q, base, _ = self.state(u)
        return kin.forward(self.arm, q, (base, 0., 0.))

    def base_at(self, u):
        _, base, rate = self.state(u)
        return base, rate

    def grip(self):
        return self.tool


class DoorPlan:
    """Rail pinch from shut to nearly horizontal and back, with the base as an extra axis.

    The hand stays in the door's swing plane with the pads above and below the rail and turns
    about the rail as the door turns under it (the pinch on a round rail is a pivot). Hand pitch
    is a fixed schedule of the door angle; the base stop for each angle is found by a
    bottleneck search over exact clearances (``schedule``). The door is carried to ``top``
    (short of horizontal, where the hand still fits between the lift stop, the wheel and the
    door edge), set down on its stop over the lower pad, and picked up again the same way.
    """
    # The hand keeps one attitude in the door frame (``psi`` between the hand axis and the door
    # normal, about 90 deg: the hand lies along the door with the palm past its free edge), so
    # the pinch is rigid. A hand that turns about the rail while the door turns under it lets
    # the rail creep along the pads: both pad contacts slide in opposite senses, their friction
    # cancels along the hand and any axial load moves the rail (seen as doorclose_drift).
    UNDER = .25             # hand pitch of the open hand under the horizontal door

    def __init__(self, world, shift=.010, half=.016, top=math.radians(86.), hook=.024, need=.005,
                 step=math.radians(2.), bases=None, start=app.BASE, slope=1, psi=math.radians(90.)):
        self.psi = psi
        self.w, self.shift, self.half, self.top, self.hook, self.need = world, shift, half, top, hook, need
        self.arm = world.arms["b"]
        self.rest = half - .014                  # hand axis above the rail centre when it lies on the lower pad
        self.angles = np.arange(0., top + step, step)
        self.angles[-1] = top
        self.bases = np.arange(-.55, start + 1e-9, .0125) if bases is None else bases
        self.start, self.slope = start, slope
        self.out = .048                          # draw-back from under the door (72 mm from the rail)
        self.report = {}
        self.knots = None

    def pitch(self, angle):
        return self.psi - min(angle, self.top)

    def pose(self, angle, shift=None, lift=0.):
        return rail_pose(angle, self.pitch(angle), self.shift if shift is None else shift, lift)

    def base(self, angle):
        return float(np.interp(angle, self.angles, self.knots))

    def carry(self, angle):
        return self.pose(angle), self.base(angle)

    def score(self, pose, base, angle, gap, closed=True, held="b"):
        """Clearance (m) of one hand pose with the door at ``angle``: the room clearance (which
        includes the hand against the door panel), lowered by any shortfall of the fixed limits
        on self clearance (4 mm), hand against rail and posts (2 mm; the pads themselves only
        while ``closed`` is false) and the scored housing gap (6 mm). -1 when out of reach.
        Also returns the limiting pair and the reach margin."""
        w = self.w
        q, margin = kin.inverse(self.arm, pose, (base, 0., 0.), 1)
        if margin < 0.:
            return -1., ("reach", round(float(margin), 4)), margin
        w.set(None, q, (base, 0., 0.), (.064, gap), opening=(angle, 0.))
        room, own, grasp, witness = w.clearance(held=held, closed=closed)
        value, why = room, witness
        for extra, limit, name in ((own, .004, w.own_pair), (grasp, .002, w.grasp_pair)):
            if extra < limit and extra - limit < value:
                value, why = extra - limit, name
        if w.sweep is not None and w.housing() < .006:
            value, why = min(value, w.housing() - .006), ("housing", "housing")
        return float(value), why, margin

    def schedule(self):
        """Base stop per door angle: maximise the smallest clearance along the swing with at
        most ``slope`` grid steps of base travel per angle step, starting at the dock."""
        self.w.focus("door")
        gap = .028 + .002
        table = np.full((len(self.angles), len(self.bases)), -1.)
        for i, angle in enumerate(self.angles):
            pose = self.pose(angle)
            for j, base in enumerate(self.bases):
                value, _, margin = self.score(pose, base, angle, gap)
                # Prefer stops away from the edge of the reachable set.
                table[i, j] = min(value, self.w.margin * min(1., margin / .04)) if value > 0. else -1.
        # The stop at the top must also let the open hand lie under the horizontal door and
        # draw back out from under it.
        under, out = self.under()
        for j, base in enumerate(self.bases):
            for pose in (under, out):
                value, _, _ = self.score(pose, base, app.SWING, 2. * self.half, closed=False)
                table[-1, j] = min(table[-1, j], value)
        self.table = table
        n = len(self.bases)
        j0 = int(np.argmin(np.abs(self.bases - self.start)))
        best = np.full(table.shape, -1.)
        back = np.zeros(table.shape, dtype=int)
        best[0, j0] = table[0, j0]
        for i in range(1, len(self.angles)):
            for j in range(n):
                lo, hi = max(0, j - self.slope), min(n, j + self.slope + 1)
                prior = best[i - 1, lo:hi]
                # Largest bottleneck; among equals the stop that moves the base least.
                order = sorted(range(lo, hi), key=lambda k: (-round(float(prior[k - lo]), 5), abs(k - j)))
                k = order[0]
                best[i, j] = min(best[i - 1, k], table[i, j])
                back[i, j] = k
        end = sorted(range(n), key=lambda k: (-round(float(best[-1, k]), 5), -k))[0]
        if best[-1, end] <= 0.:
            self.knots = None
            return False
        path = [end]
        for i in range(len(self.angles) - 1, 0, -1):
            path.append(back[i, path[-1]])
        knots = self.bases[np.array(path[::-1])]
        # Round the corners of the base schedule (a corner is a step in base speed, which the
        # wheels follow late and the pinch then has to absorb). The ends keep their values and
        # every move is checked again on the rounded schedule.
        kernel = np.array([1., 2., 3., 4., 3., 2., 1.])
        padded = np.concatenate([np.full(3, knots[0]), knots, np.full(3, knots[-1])])
        self.knots = np.convolve(padded, kernel / kernel.sum(), mode="valid")
        self.knots[0], self.knots[-1] = knots[0], knots[-1]
        self.report["grid_bottleneck_mm"] = round(1000. * float(best[-1, end]), 2)
        return True

    def under(self):
        """Open hand under the horizontal door with the lower pad 3 mm below the rail, and the
        same hand drawn back out along its axis."""
        pitch = self.UNDER
        under = rail_pose(app.SWING, pitch, self.hook, self.rest - .003)
        out = under.copy()
        out[:3] -= self.out * np.array([math.cos(pitch), 0., -math.sin(pitch)])
        return under, out

    def check(self, move, angle_of, gap, closed, label, held="b", samples=None):
        """Dense exact clearance of one move; ``angle_of(s)`` is the door angle during it."""
        self.w.focus("door")
        worst, why = self.w.margin, None
        n = samples or max(8, int(math.ceil(np.abs(move.at(1.)[0] - move.at(0.)[0]).max() / .01)))
        for s in np.linspace(0., 1., n + 1):
            q, base = move.at(s)
            pose = kin.forward(self.arm, q, (base, 0., 0.))
            value, pair, _ = self.score(pose, base, angle_of(s), gap, closed, held)
            if value < worst:
                worst, why = value, pair
        self.report[label] = (round(1000. * worst, 2), why)
        return worst

    # --- the two door stages --------------------------------------------------------------
    def hook_pose(self, angle, shift, clear=0.):
        """Open hand around the rail with the lower pad ``clear`` under it."""
        return self.pose(angle, shift, self.rest - clear)

    def centred(self, pose):
        """Door angle and shift at which the rail lies on the axis of a hand at ``pose``."""
        pitch = pose[4]
        u = np.array([math.cos(pitch), 0., -math.sin(pitch)])
        n = np.array([math.sin(pitch), 0., math.cos(pitch)])
        lo, hi = 0., app.SWING
        for _ in range(60):
            mid = .5 * (lo + hi)
            if (rail(mid) - pose[:3]) @ n > 0.:
                lo = mid
            else:
                hi = mid
        angle = .5 * (lo + hi)
        return angle, float((rail(angle) - pose[:3]) @ u)

    def supported(self, pose):
        """Door angle when the rail lies on the lower pad of an open hand at ``pose`` (the door
        cannot pass its stop)."""
        low = np.array(pose, dtype=float)
        low[:3] -= self.rest * np.array([math.sin(pose[4]), 0., math.cos(pose[4])])
        return min(app.SWING, self.centred(low)[0])

    def riding(self, move):
        def angle(s):
            q, base = move.at(s)
            return self.supported(kin.forward(self.arm, q, (base, 0., 0.)))
        return angle

    def open_stage(self, velocity):
        arm, half, gap = self.arm, self.half, 2. * self.half
        stage = Piece("dooropen", arm, velocity, tool="pull", asset=dict(task="dooropen", extension=False),
                      goal=app.SWING, half=half)
        b0 = self.base(0.)
        grip = self.pose(0.)
        stage.add(Move(arm, "pose", self.pose(0., self.shift + .078), grip, b0, label="approach"), 1.0)
        self.check(stage.items[-1][2], lambda s: 0., gap, False, "open approach")
        stage.mark("arrive").dwell(.6).mark("enter")
        swing = Move(arm, "door", 0., self.top, b0, self.base(self.top), fn=self.carry, label="swing")
        stage.add(swing)
        self.check(swing, swing.angle, .030, True, "open swing", samples=int(math.degrees(self.top)) * 2)
        stage.dwell(.3).mark("release").dwell(.6)
        # Jaws open: the rail settles on the lower pad. Slide back to the pad tips, then lower
        # the door onto its stop and draw the hand out under it.
        bt = self.base(self.top)
        rest = self.pose(self.top)
        back = rest.copy()
        back[:3] = self.hook_pose(self.top, self.hook)[:3] - (self.hook_pose(self.top, self.shift)[:3] - rest[:3])
        stage.add(Move(arm, "pose", rest, back, bt, label="slide back"), .8)
        self.check(stage.items[-1][2], self.riding(stage.items[-1][2]), gap, True, "open slide back")
        down, out = self.under()
        lower = Move(arm, "pose", back, down, bt, label="lower")
        stage.add(lower, 1.2)
        self.check(lower, self.riding(lower), gap, True, "open lower")
        stage.add(Move(arm, "pose", down, out, bt, label="withdraw"), 1.1)
        self.check(stage.items[-1][2], lambda s: app.SWING, gap, False, "open withdraw")
        stage.dwell(.6)
        return stage.finish()

    def close_stage(self, velocity):
        arm, half, gap = self.arm, self.half, 2. * self.half
        stage = Piece("doorclose", arm, velocity, tool="pull", asset=dict(task="doorclose", extension=False),
                      goal=0., half=half)
        bt = self.base(self.top)
        under, out = self.under()
        stage.add(Move(arm, "pose", out, under, bt, label="reach under"), 1.1)
        self.check(stage.items[-1][2], lambda s: app.SWING, gap, False, "close reach under")
        lifted = self.hook_pose(self.top, self.hook)
        lift = Move(arm, "pose", under, lifted, bt, label="lift")
        stage.add(lift, 1.2)
        self.check(lift, self.riding(lift), gap, True, "close lift")
        inside = self.hook_pose(self.top, self.shift)
        begin = stage.t
        stage.add(Move(arm, "pose", lifted, inside, bt, label="slide in"), .8)
        self.check(stage.items[-1][2], self.riding(stage.items[-1][2]), gap, True, "close slide in")
        # The rail drags the pad back while the hand slides in under the loaded door, and the
        # arm gives way by millimetres. The hand target is trimmed along the hand axis until the
        # measured hand is where it was planned (``Reference.trim``); once the jaws hold the
        # rail the trim is taken out again, which leaves the hand in place and the arm relaxed.
        stage.dwell(.6).mark("arrive")
        stage.trim = (begin, stage.t, stage.t + .35, stage.t + .65)
        stage.dwell(.8).mark("enter")
        # The closing jaws centre the rail on the hand axis: the door rises to ``first``.
        first, shift = self.centred(inside)
        self.close_from, self.close_shift = first, shift
        start = self.pose(first, shift)
        stage.add(Move(arm, "pose", inside, start, bt, label="settle"), .4)
        self.check(stage.items[-1][2], lambda s: first, .030, True, "close settle")

        def carry(angle):
            return self.pose(angle, shift), bt + (self.base(angle) - bt) * min(1., (first - angle) / .10)

        swing = Move(arm, "door", first, 0., bt, self.base(0.), fn=carry, label="swing")
        stage.add(swing)
        self.check(swing, swing.angle, .030, True, "close swing", samples=int(math.degrees(first)) * 2)
        stage.dwell(.3).mark("release").dwell(.4)
        grip = self.pose(0., shift)
        stage.add(Move(arm, "pose", grip, self.pose(0., shift + BACK), self.base(0.), label="withdraw"), 1.1)
        self.check(stage.items[-1][2], lambda s: 0., gap, False, "close withdraw")
        stage.dwell(.5)
        return stage.finish()


# --- whole reference ---------------------------------------------------------------------------

class Reference:
    """Bracket-free reference for one request: planned door stages and transits around the
    inherited rack and plate stages, and the run-time hooks that let ``robot.cycle.solve`` use it."""

    def __init__(self, c, need=.008, door=None, stages=None, seed=0):
        from .plan import Planner
        self.c = c
        self.only = stages
        self.w = w = CycleWorld(c)
        self.arm = w.arms["b"]
        self.velocity = np.asarray(w.b.d.velocity, float)
        self.door = DoorPlan(w, **(door or {}))
        self.report = self.door.report
        self.feasible = self.door.schedule()
        self.cache = {}
        self.latest = None
        self.need = need
        self.offset = 0.            # current trim of the hand target along the hand axis (m)
        self.trims = []             # largest trim of each pickup (m)
        if not self.feasible:
            self.report["refused"] = "no base schedule keeps the rail pinch clear"
            return
        try:
            self.open = self.door.open_stage(self.velocity)
            self.close = self.door.close_stage(self.velocity)
        except ValueError as error:
            self.feasible = False
            self.report["refused"] = str(error)
            return
        worst = min(v[0] for k, v in self.report.items() if isinstance(v, tuple))
        self.report["door_clearance_mm"] = worst
        if worst < 1000. * self.door.need:
            self.feasible = False
            self.report["refused"] = "door stage clearance below %.1f mm" % (1000. * self.door.need)
        self.p = Planner(w, need=need, housing=.006, seed=seed)
        self.p.low[1, 2] = .05          # the inherited servo solves the outward elbow only

    # --- transits ---------------------------------------------------------------------------
    def joints(self, pose, base):
        q, margin = kin.inverse(self.arm, np.asarray(pose, float), (base, 0., 0.), 1)
        if margin < 0.:
            raise ValueError("transit end out of reach")
        return q

    def transit(self, qa, base_a, qb, base_b, opening, plate, label):
        from .plan import Context
        key = (label, tuple(np.round(qa, 5)), round(base_a, 5), tuple(np.round(qb, 5)), round(base_b, 5))
        if key in self.cache:
            return self.cache[key]
        w, p = self.w, self.p
        w.focus(None)
        idle = w.stow["a"]
        qb = qb.copy()
        qb[3] = qa[3] + kin.wrap(qb[3] - qa[3])

        def both(q):
            return np.stack([idle, q])

        half = self.door.half           # the hand stays narrow next to the door edge

        def ctx(base):
            return Context(base=base, gaps=(.064, 2. * half), opening=opening, article=tuple(plate))

        def slide(q, b0, b1, need):
            return b0 == b1 or p.slide(ctx(b0), both(q), b0, b1, need)[0]

        def attempt(order, need):
            if order == "arm-base":
                path = p.connect(ctx(base_a), both(qa), both(qb), tags="b", need=need)
                if path is not None and slide(qb, base_a, base_b, need):
                    return [("arm", path, base_a), ("base", qb, base_a, base_b)]
            elif order == "base-arm":
                if slide(qa, base_a, base_b, need):
                    path = p.connect(ctx(base_b), both(qa), both(qb), tags="b", need=need)
                    if path is not None:
                        return [("base", qa, base_a, base_b), ("arm", path, base_b)]
            else:
                # Back away from the appliance with the arm still, change the arm in the open,
                # then drive to the other end. ``order`` is the retreat in metres.
                away = min(base_a, base_b) - order
                if slide(qa, base_a, away, need) and slide(qb, away, base_b, need):
                    path = p.connect(ctx(away), both(qa), both(qb), tags="b", need=need)
                    if path is not None:
                        return [("base", qa, base_a, away), ("arm", path, away), ("base", qb, away, base_b)]
            return None

        found = None
        for need in (self.need, .005):
            for order in ("arm-base", "base-arm", .15, .30):
                plan = attempt(order, need)
                if plan:
                    found = (plan, need, order)
                    break
            if found:
                break
        if not found:
            raise ValueError(f"no clear transit: {label}")
        plan, need, order = found
        piece = Piece("transit", self.arm, self.velocity, half=half)
        for item in plan:
            if item[0] == "base":
                if item[2] != item[3]:
                    piece.add(Move(self.arm, "joint", item[1], item[1], item[2], item[3], label=label))
            else:
                for q0, q1 in zip(item[1], item[1][1:]):
                    piece.add(Move(self.arm, "joint", q0[1], q1[1], item[2], label=label))
        if not piece.items:
            piece.dwell(.4)
        piece.finish()
        self.report["transit " + label] = dict(need_mm=1000. * need, order=order, seconds=round(piece.t, 2),
                                               waypoints=sum(len(i[1]) for i in plan if i[0] == "arm"))
        self.cache[key] = piece
        return piece

    def plate(self, where, source, finish, basket):
        """Free pose of the plate for a transit: before or after the transfer."""
        home = self.w.obj_home.copy()
        if where == "before":
            home[0] -= basket if self.c["task"] == "unload" else 0.
            return home
        start = np.array(source, float)
        pose = home.copy()
        pose[:2] = finish[:2]
        pose[2] = finish[2] + (home[2] - start[2])
        if self.c["task"] == "load":
            pose[0] += app.STROKE - basket
        return pose

    # --- the reference program ----------------------------------------------------------------
    def program(self, cmd):
        """Replacement of ``robot.cycle.program``: same return values, same five scored stages."""
        plan, now, source, finish, tray, rack = ORIGINAL_PROGRAM(dict(cmd))
        if self.only:           # development only: the door stages back to back
            stages = [s for s in (self.open, self.close) if s.name in self.only]
            now = 0.
            for s in stages:
                s.start = now
                now += s.path.duration
            self.latest = stages
            return stages, now, source, finish, tray, rack
        main = [s for s in plan if s.name in cycle.STAGES]
        middle = plan[plan.index(main[1]):plan.index(main[3]) + 1]     # rackout .. rackin with their transits
        rackout, rackin = main[1], main[3]
        out = float(rackout.goal) + cmd.get("extra", 0.)
        first = self.joints(rackout.pose(0.), app.BASE)
        last = self.joints(rackin.pose(rackin.path.duration), app.BASE)
        q_open, base_open = self.open.last
        q_close, base_close = self.close.items[0][2].at(0.)
        a = self.transit(q_open, base_open, first, app.BASE, (app.SWING, 0.),
                         self.plate("before", source, finish, 0.), "door to rack")
        b = self.transit(last, app.BASE, q_close, base_close, (app.SWING, 0.),
                         self.plate("after", source, finish, 0.), "rack to door")
        stages = [self.open, a, *middle, b, self.close]
        now = 0.
        for s in stages:
            s.start = now
            now += s.path.duration
        self.latest = stages
        return stages, now, source, finish, tray, rack

    def stage_at(self, t):
        stage = next(s for s in reversed(self.latest) if t + 1e-7 >= s.start)
        return stage, t - stage.start

    def loop(self, b, m, v, c, home=0.):
        """Replacement of ``robot.instruments.loop``: the inherited servo, driven with the planned
        base reference and the idle arm carried along with the base."""
        servo = ORIGINAL_LOOP(b, m, v, c, home=home)
        ref, cls = self, type(servo)

        class Mobile(cls):
            def drive(inner, targets, base_x=0., base_vel=0., close=None, **kw):
                stage, u = ref.stage_at(inner.next)
                if hasattr(stage, "base_at"):
                    base, rate = stage.base_at(u)
                else:
                    base, rate = base_x, base_vel
                idle = np.array(targets[0], dtype=float)
                idle[0] += base - base_x
                work = targets[1]
                if getattr(stage, "trim", None):
                    work = ref.trim(inner, stage, u, np.asarray(work, float))
                half = getattr(stage, "half", None)
                if half and isinstance(close, instruments.Jaws):
                    close = instruments.Jaws(half, close.gain, close.limit, close.force)
                return cls.drive(inner, [idle, work], base, rate, close, **kw)

        servo.__class__ = Mobile
        return servo

    TRIM_GAIN, TRIM_LIMIT = 6., .010     # 1/s, m

    def measured(self, servo):
        """Hand pose from what the controller can read: joint encoders and wheel odometry where
        the servo is instrumented (E, A), otherwise the state (M)."""
        sensor = getattr(servo, "sensor", None)
        if sensor is None:
            q, x = servo.v.qpos[servo.q], float(servo.v.qpos[0])
        else:
            q, x = sensor.position()[0], float(sensor.odometry()[0])
        k = 6 * ["a" if side == 1 else "b" for side in servo.sides].index("b")
        return kin.forward(self.arm, np.asarray(q[k:k + 6], float), (x, 0., 0.))

    def trim(self, servo, stage, u, pose):
        """Hand target with the axial trim of the pickup (see ``DoorPlan.close_stage``)."""
        start, hold, ramp, zero = stage.trim
        if u < start or u >= zero:
            self.offset = 0. if u < start else self.offset
            return pose
        axis = np.array([math.cos(pose[4]), 0., -math.sin(pose[4])])
        if u < hold:
            error = float((self.measured(servo)[:3] - pose[:3]) @ axis)
            self.offset = float(np.clip(self.offset - self.TRIM_GAIN * error / servo.d.rate,
                                        -self.TRIM_LIMIT, self.TRIM_LIMIT))
            self.peak = max(getattr(self, "peak", 0.), abs(self.offset))
        scale = 1. if u < ramp else 1. - smooth((u - ramp) / (zero - ramp))
        out = np.array(pose, dtype=float)
        out[:3] += scale * self.offset * axis
        return out

    @contextmanager
    def installed(self):
        saved = cycle.program, instruments.loop
        cycle.program, instruments.loop = self.program, self.loop
        try:
            yield self
        finally:
            cycle.program, instruments.loop = saved

    def summary(self):
        out = {}
        for k, v in self.report.items():
            out[k] = [v[0], list(v[1]) if v[1] is not None else None] if isinstance(v, tuple) else v
        if self.feasible:
            d = self.door
            out.update(base_travel_m=[round(float(d.knots.min()), 4), round(float(d.knots.max()), 4)],
                       top_deg=round(math.degrees(d.top), 2), shift_mm=1000. * d.shift,
                       open_s=round(self.open.t, 2), close_s=round(self.close.t, 2),
                       close_from_deg=round(math.degrees(d.close_from), 2),
                       trim_mm=round(1000. * getattr(self, "peak", 0.), 2))
        return out


def solve(c, row, capture=None, **options):
    """``robot.cycle.solve`` with the bracket-free reference. ``c`` must already name the
    hardware (see ``setup``). A request the planner refuses is recorded and not executed."""
    ref = Reference(c, **options)
    row["fx"] = ref.summary()
    if not ref.feasible:
        row.update(outcome="fail", cause="reference", events=["refused"], event_s={"refused": 0.}, metrics={})
        return ref
    try:
        with ref.installed():
            cycle.solve(c, row, capture)
    except ValueError as error:
        row.update(outcome="fail", cause="reference", events=["refused"], event_s={"refused": 0.},
                   metrics={}, error=str(error))
    row["fx"] = ref.summary()
    return ref
