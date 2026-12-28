"""Two-hand rim-pinch carries of open vessels and totes (bowl, plate, bin).

Both hands pinch a wall of the article between their pads and carry it as one
rigid body. A hold is a hand pose in the article frame whose pad faces lie in
the tangent plane of the wall: the jaws close along the wall normal and the
hand may be turned inside that plane from "down the wall" (the inherited rim
pinch) to "along the rim" (a level hand that needs little headroom). The
planner enumerates pairs of holds, base stops and elbow branches, validates
the complete closed-chain action densely on the planning copy of the benchmark
model and refuses a request rather than execute a predicted clash.
"""
from collections import Counter, deque
from dataclasses import dataclass
from math import atan2, ceil, cos, hypot, pi, sin

import mujoco as mj
import numpy as np

from robot import home_domain as domain, home_motion as motion

from . import kin
from .plan import Context, Planner, WEIGHT, quat
from .program import MIN_TIME, Program, SPEED_USE, Segment, TAGS, smooth
from .world import World, settings

DOWN = pi / 2.
STAGES = ("reach", "fit", "stop", "enter", "carry", "withdraw", "transit", "reference")


# --- hand frames -------------------------------------------------------------
def angles(u, c):
    """Wrist solutions (yaw, pitch, roll) whose approach axis is ``u`` and closing axis is ``c``.

    ``R = Rz(yaw) Ry(pitch) Rx(roll)`` has two solutions for one frame, (yaw, pitch, roll)
    and (yaw + pi, pi - pitch, roll + pi). Both are returned, the one with the smaller
    absolute pitch first. A vertical hand takes its yaw from the closing axis with roll 0.
    """
    u = np.asarray(u, float) / np.linalg.norm(u)
    c = np.asarray(c, float)
    c = c - (c @ u) * u
    c /= np.linalg.norm(c)
    flat = hypot(u[0], u[1])
    if flat < 1e-9:
        # Down: R = Rz(yaw) Ry(pi/2), closing axis (-sin yaw, cos yaw, 0).
        sign = 1. if u[2] < 0. else -1.
        yaw = atan2(-c[0], c[1])
        return [(yaw, sign * DOWN, 0.)]
    out = []
    for flip in (0, 1):
        yaw = atan2(u[1], u[0]) + flip * pi
        pitch = atan2(-u[2], flat if not flip else -flat)
        ey = np.array([-sin(yaw), cos(yaw), 0.])
        ez = np.array([cos(yaw) * sin(pitch), sin(yaw) * sin(pitch), cos(pitch)])
        out.append((float(kin.wrap(yaw)), float(pitch), float(atan2(c @ ez, c @ ey))))
    return out


def placed(rel, art):
    """World hand pose (6,) of a hold ``rel`` (article frame) for article pose ``art`` = (x, y, z, heading)."""
    rel = np.asarray(rel, float)
    c, s = cos(art[3]), sin(art[3])
    return np.array([art[0] + c * rel[0] - s * rel[1], art[1] + s * rel[0] + c * rel[1], art[2] + rel[2],
                     rel[3] + art[3], rel[4], rel[5]])


# --- holds -------------------------------------------------------------------
@dataclass
class Hold:
    """One hand on a wall of the article, in the article frame (origin on the support, z up)."""
    label: str
    rel: np.ndarray        # hand pose (x, y, z, yaw, pitch, roll) in the article frame
    width: float           # wall thickness between the pads
    enter: tuple           # unit direction (article frame) of the last straight entry move
    normal: np.ndarray     # outward wall normal at the pinch (article frame)
    family: str = ""
    inset: float = 0.      # offset of the hand centre toward the inside of the wall
    depth: float = 0.      # how far the fingers reach below the rim line, measured down the wall


def wall_frame(azimuth, tilt):
    """Radial, tangent, down-slope and outward-normal unit vectors of a wall that leans outward by ``tilt``."""
    r = np.array([cos(azimuth), sin(azimuth), 0.])
    t = np.array([-sin(azimuth), cos(azimuth), 0.])
    s = -sin(tilt) * r - np.array([0., 0., cos(tilt)])
    n = cos(tilt) * r - np.array([0., 0., sin(tilt)])
    return r, t, s, n


def wall_holds(label, point, azimuth, tilt, beta, sigma, along=0., inset=0., width=.008, family=""):
    """Holds whose pad faces lie in the tangent plane of a wall.

    ``point``   a point of the wall mid-surface on the rim line (article frame),
    ``azimuth`` heading of the outward horizontal normal, ``tilt`` outward lean of the wall,
    ``beta``    turn of the hand inside the wall plane: 0 points down the wall, +-pi/2 along the rim,
    ``sigma``   distance of the TCP below the rim line measured down the wall (negative: above),
    ``along``   offset of the TCP along the rim, ``inset`` offset toward the inside of the vessel.
    Both wrist solutions of the frame and both pad-width directions are returned.
    """
    _, t, s, n = wall_frame(azimuth, tilt)
    u = cos(beta) * s + sin(beta) * t
    tcp = np.asarray(point, float) + sigma * s + along * t - inset * n
    # Deepest finger point below the rim: nose corners (29 mm ahead, 32 mm aside) or heel corners (15, 52).
    depth = sigma + max(.029 * cos(beta) + .032 * abs(sin(beta)), .015 * cos(beta) + .052 * abs(sin(beta)))
    out = []
    for k, close in enumerate((n, -n)):
        for j, (yaw, pitch, roll) in enumerate(angles(u, close)):
            out.append(Hold(f"{label}/{'np'[k]}{j}", np.array([*tcp, yaw, pitch, roll]), width, tuple(s), n,
                            family or label, inset, depth))
    return out


# --- exact clearances ---------------------------------------------------------
def box_gap(pa, Ra, ha, pb, Rb, hb):
    """Separating-axis gap of two boxes: a lower bound of their distance when positive
    (exact unless the closest features are a vertex and an edge or two vertices) and the
    exact penetration depth when negative."""
    axes = np.concatenate([Ra.T, Rb.T, np.cross(Ra.T[:, None, :], Rb.T[None, :, :]).reshape(9, 3)])
    size = np.linalg.norm(axes, axis=1)
    keep = size > 1e-6
    axes = axes[keep] / size[keep, None]
    gap = np.abs(axes @ (pb - pa)) - np.abs(axes @ Ra) @ ha - np.abs(axes @ Rb) @ hb
    return float(gap.max())


class ExactWorld(World):
    """Planning copy whose box-against-box clearances are found and measured here.

    The box-box routine of MuJoCo 3.3.7 is not a distance query inside a detection margin.
    Measured on the planning copy of this benchmark (480 configurations of three planned
    actions, 1,556 box pairs truly closer than the 12 mm band): 227 pairs were not reported
    at all (a wrist yoke 0.7 mm under a wall unit among them, which then collided in the
    delayed mode), 343 were reported more than 1 mm wrong (half of the true separation
    unless two faces are parallel, now and then a point tens of millimetres "deep" for boxes
    10 mm apart). Cylinder, capsule and sphere pairs were right except at the edge of the
    band. Here every box pair that MuJoCo itself would test is therefore found with an
    oriented-box broad phase and measured with a separating-axis test, refined by the
    convex distance query.
    """

    def __init__(self, c, margin=.012):
        super().__init__(c, margin)
        m = self.m
        self.box = m.geom_type == mj.mjtGeom.mjGEOM_BOX
        self._segment = np.zeros(6)
        # Box pairs with at least one moving box, under MuJoCo's own body and mask filters.
        weld = m.body_weldid[m.geom_bodyid]
        parent = m.body_weldid[m.body_parentid[weld]]
        moving = self.robot | self.article
        first, second = [], []
        boxes = np.flatnonzero(self.box)
        for i in boxes:
            for j in boxes:
                if j <= i or not (moving[i] or moving[j]) or weld[i] == weld[j]:
                    continue
                if weld[i] and weld[j] and (parent[i] == weld[j] or parent[j] == weld[i]):
                    continue
                if not (m.geom_contype[i] & m.geom_conaffinity[j] or m.geom_contype[j] & m.geom_conaffinity[i]):
                    continue
                first.append(i)
                second.append(j)
        self._first, self._second = np.array(first, dtype=int), np.array(second, dtype=int)
        # Robot boxes that stand inside the band at the reset pose are construction neighbours,
        # as in the base class (which only knows the pairs MuJoCo reported).
        for (g1, g2), gap in self.near_boxes().items():
            if self.robot[g1] and self.robot[g2] and (g1, g2) not in self.builtin:
                self.builtin[(g1, g2)] = gap

    def near_boxes(self):
        """Box pairs (g1 < g2) inside the detection band with their separating-axis gap."""
        m, v = self.m, self.v
        i, j = self._first, self._second
        pos, mat = v.geom_xpos, v.geom_xmat.reshape(-1, 3, 3)
        offset = pos[j] - pos[i]
        # Centre of one box in the frame of the other: distance to that box less the bounding radius.
        local = np.einsum("nij,ni->nj", mat[j], offset)
        far = np.linalg.norm(np.maximum(np.abs(local) - m.geom_size[j], 0.), axis=1) - m.geom_rbound[i]
        keep = np.flatnonzero(far < self.margin)
        i, j, offset = i[keep], j[keep], offset[keep]
        local = np.einsum("nij,ni->nj", mat[i], offset)
        far = np.linalg.norm(np.maximum(np.abs(local) - m.geom_size[i], 0.), axis=1) - m.geom_rbound[j]
        keep = np.flatnonzero(far < self.margin)
        if not len(keep):
            return {}
        i, j, offset = i[keep], j[keep], offset[keep]
        # Fifteen separating axes of every remaining pair at once (rows of the transposes are box axes).
        a, b = mat[i].transpose(0, 2, 1), mat[j].transpose(0, 2, 1)
        axes = np.concatenate([a, b, np.cross(a[:, :, None, :], b[:, None, :, :]).reshape(-1, 9, 3)], axis=1)
        size = np.linalg.norm(axes, axis=2)
        axes = axes / np.maximum(size, 1e-12)[:, :, None]
        gap = (np.abs(np.einsum("nki,ni->nk", axes, offset))
               - np.einsum("nkj,nj->nk", np.abs(np.einsum("nki,nji->nkj", axes, a)), m.geom_size[i])
               - np.einsum("nkj,nj->nk", np.abs(np.einsum("nki,nji->nkj", axes, b)), m.geom_size[j]))
        gap[size <= 1e-6] = -np.inf
        gap = gap.max(axis=1)
        keep = np.flatnonzero(gap < self.margin)
        return {(int(i[k]), int(j[k])): float(gap[k]) for k in keep}

    def exact(self, g1, g2):
        m, v = self.m, self.v
        gap = box_gap(v.geom_xpos[g1], v.geom_xmat[g1].reshape(3, 3), m.geom_size[g1],
                      v.geom_xpos[g2], v.geom_xmat[g2].reshape(3, 3), m.geom_size[g2])
        if gap <= 0. or gap >= self.margin:
            return gap
        # The convex query never returns less than the true distance when it converges;
        # it returns exactly zero when it fails.
        found = mj.mj_geomDistance(m, v, g1, g2, self.margin, self._segment)
        return max(gap, float(found))

    def pairs(self):
        """Unique geom pairs inside the detection band with their signed distance."""
        m, v = self.m, self.v
        mj.mj_collision(m, v)
        self.checks += 1
        # Box pairs come from the broad phase above, the rest from MuJoCo. A positive
        # separating-axis gap is only a lower bound: it is refined when a rule reads it.
        out = {key: (gap if gap <= 0. else None) for key, gap in self.near_boxes().items()}
        geoms, dists = v.contact.geom, v.contact.dist
        for k in range(v.ncon):
            key = (int(geoms[k, 0]), int(geoms[k, 1]))
            if self.box[key[0]] and self.box[key[1]]:
                continue
            dist = float(dists[k])
            if key not in out or dist < out[key]:
                out[key] = dist
        return out

    def clearance(self, held="", touching=(), ignore_article=False, carried=False, closed=False, graze=()):
        """Same categories and rules as ``World.clearance`` on corrected pair distances."""
        from .world import ENTER, GRASP, GRAZE
        room = own = grasp = self.margin
        pair = None
        self.grasp_pair = self.own_pair = None
        names = self.names
        for (g1, g2), dist in self.pairs().items():
            r1, r2 = self.robot[g1], self.robot[g2]
            n1, n2 = names[g1], names[g2]
            if r1 and r2:
                if n1[:1] == n2[:1] and n1[1:2] in "lr" and n2[1:2] in "lr" and n1[1:2] != n2[1:2]:
                    continue
                if (g1, g2) in self.builtin or (g2, g1) in self.builtin:
                    continue
                if dist is None:
                    dist = self.exact(g1, g2)
                if dist < own:
                    own, self.own_pair = dist, (n1, n2)
                continue
            if not (r1 or r2):
                if not carried or ignore_article:
                    continue
                other = g2 if self.article[g1] else g1
                if other == self.floor or names[other] in touching:
                    continue
            else:
                g, o = (g1, g2) if r1 else (g2, g1)
                if o == self.floor and self.ground[g]:
                    continue
                if graze and names[o] in graze:
                    tag = names[g][:1]
                    if tag in held and self.finger[tag][g]:
                        if dist is None:
                            dist = self.exact(g1, g2)
                        if dist + GRASP - GRAZE < grasp:
                            grasp, self.grasp_pair = dist + GRASP - GRAZE, (names[g], names[o])
                        continue
                if self.article[o]:
                    if ignore_article:
                        continue
                    tag = names[g][:1]
                    if tag in held and self.hand[tag][g]:
                        if self.tip[tag][g] and self.handle[o]:
                            if not closed:
                                if dist is None:
                                    dist = self.exact(g1, g2)
                                if dist + GRASP - ENTER < grasp:
                                    grasp, self.grasp_pair = dist + GRASP - ENTER, (names[g], names[o])
                        else:
                            if dist is None:
                                dist = self.exact(g1, g2)
                            if dist < grasp:
                                grasp, self.grasp_pair = dist, (names[g], names[o])
                        continue
            if dist is None:
                dist = self.exact(g1, g2)
            if dist < room:
                room, pair = dist, (n1, n2)
        return room, own, grasp, pair


def lowest(world, ids):
    """Lowest point (world z) of the listed box, cylinder, capsule or sphere geoms in the current configuration."""
    m, v = world.m, world.v
    low = np.inf
    for g in ids:
        R = v.geom_xmat[g].reshape(3, 3)
        size = m.geom_size[g]
        kind = m.geom_type[g]
        if kind == mj.mjtGeom.mjGEOM_BOX:
            reach = np.abs(R[2]) @ size
        elif kind == mj.mjtGeom.mjGEOM_CYLINDER:
            reach = abs(R[2, 2]) * size[1] + size[0] * np.sqrt(max(0., 1. - R[2, 2] ** 2))
        elif kind == mj.mjtGeom.mjGEOM_CAPSULE:
            reach = abs(R[2, 2]) * size[1] + size[0]
        else:
            reach = size[0]
        low = min(low, v.geom_xpos[g][2] - reach)
    return float(low)


def hand_fit(world, tag, hold, heading=0., gap=None, back=.50):
    """Geometry of one open hand at a hold with the article at home, ignoring the room.

    Returns ``(tips, rest, pinch, fingers, body)``: smallest distance of the open finger tips
    to the article, smallest distance of every other part of that arm to the article, whether
    both pads meet the article when the jaws close to just under the wall thickness, and the
    heights of the lowest finger point and of the lowest other hand or wrist point above the
    support plane of the article. The base is slid along x so the pose is in easy reach; only
    hand-to-article geometry is read.
    """
    w = world
    arm = w.arms[tag]
    i = "ab".index(tag)
    home = w.obj_home
    tcp = placed(hold.rel, (home[0], home[1], w.d["z"], heading))
    found = None
    for shift in (back, back - .12, back + .12, back - .22):
        base = (tcp[0] - shift - .155 * cos(tcp[4]) * cos(tcp[3]), 0., 0.)
        for branch in (1, -1):
            q, margin = kin.inverse(arm, tcp, base, branch)
            if margin >= 0.:
                found = q, base
                break
        if found:
            break
    if found is None:
        return -1., -1., False, -1., -1.
    q, base = found
    pair = [w.stow["a"], w.stow["b"]]
    pair[i] = q
    out = []
    # Closed test on the wall centre: the article or the floating jaw centres itself as the pads meet.
    centred = tcp.copy()
    c, s = cos(heading), sin(heading)
    n = hold.normal
    centred[:3] += hold.inset * np.array([c * n[0] - s * n[1], s * n[0] + c * n[1], n[2]])
    q_shut, _ = kin.inverse(arm, centred, base, branch)
    for value, joints in ((hold.width + .018 if gap is None else gap, q), (max(0., hold.width - .0015), q_shut)):
        gaps = [.092, .092]
        gaps[i] = value
        pair[i] = joints
        w.set(pair[0], pair[1], base, tuple(gaps))
        tips, rest = w.margin, w.margin
        sides = set()
        for (g1, g2), dist in w.pairs().items():
            g, o = (g1, g2) if w.robot[g1] else (g2, g1)
            if not (w.robot[g] and w.article[o]) or w.names[g][:1] != tag:
                continue
            if dist is None:
                dist = w.exact(g1, g2)
            if w.tip[tag][g]:
                tips = min(tips, dist)
                if dist < 0.:
                    sides.add(w.names[g][1])
            else:
                rest = min(rest, dist)
        out.append((tips, rest, sides))
    # Heights with the open hand (the wider, lower outline).
    gaps = [.092, .092]
    gaps[i] = hold.width + .018 if gap is None else gap
    pair[i] = q
    w.set(pair[0], pair[1], base, tuple(gaps))
    fingers = np.flatnonzero(w.finger[tag])
    wrist = [g for g in range(w.m.ngeom) if w.robot[g] and w.names[g][:1] == tag and not w.finger[tag][g]
             and w.names[g][1:] in WRIST]
    z = w.d["z"]
    return (out[0][0], min(out[0][1], out[1][1]), out[1][2] == {"l", "r"},
            lowest(w, fingers) - z, lowest(w, wrist) - z)


WRIST = ("palm", "carrier", "guide", "spindle", "trunnion", "gearl", "gearr", "pinionl", "pinionr", "pitchl", "pitchr",
         "yoke")


# --- rigid two-hand segments -------------------------------------------------
class Rigid(Segment):
    """Both hands keep their holds while the article moves on a straight line and turns evenly."""
    __slots__ = ("holds", "art0", "art1")

    def joints(self, s, arms, base):
        q = self.q0 + s * (self.q1 - self.q0)
        art = self.art0 + s * (self.art1 - self.art0)
        for tag, (rel, branch) in self.holds.items():
            i = TAGS.index(tag)
            q[i], _ = kin.inverse(arms[tag], placed(rel, art), (base, 0., 0.), branch)
            q[i, 3] = self.q0[i, 3] + kin.wrap(q[i, 3] - self.q0[i, 3])
        return q


class PairProgram(Program):
    """``fable.program.Program`` with a segment type for an article held by both hands."""

    def carry(self, name, seconds, holds, art0, art1, grip="ab", base=None):
        """Append a rigid carry. ``holds`` maps tag -> (hold pose in the article frame, elbow branch)."""
        art0, art1 = np.asarray(art0, float), np.asarray(art1, float)
        base1 = self.base if base is None else base
        q1 = self.q.copy()
        for tag, (rel, branch) in holds.items():
            i = TAGS.index(tag)
            goal, margin = kin.inverse(self.arms[tag], placed(rel, art1), (base1, 0., 0.), branch)
            goal[3] = self.q[i, 3] + kin.wrap(goal[3] - self.q[i, 3])
            self.reach = min(self.reach, float(margin))
            q1[i] = goal
        seg = Rigid(name, grip, self.q.copy(), q1, {}, self.base, base1)
        seg.holds = {tag: (np.asarray(rel, float), int(branch)) for tag, (rel, branch) in holds.items()}
        seg.art0, seg.art1 = art0, art1
        seconds = max(seconds, MIN_TIME, 1.875 * abs(base1 - self.base) / .31)
        s = np.linspace(0., 1., 101)
        values = np.stack([seg.joints(x, self.arms, self.base + x * (base1 - self.base)) for x in smooth(s)])
        rate = np.abs(np.diff(values, axis=0)).max(axis=(0,)) * 100. / (self.velocity * SPEED_USE)
        seconds = max(seconds, float(rate.max()))
        seg.t0 = self.path.t[-1]
        seg.t1 = round(seg.t0 + ceil(100. * seconds) / 100., 5)
        self.segments.append(seg)
        self.path.t.append(seg.t1)
        self.q, self.base = q1, base1
        return seg

    def recipe(self):
        out = super().recipe()
        for row, seg in zip(out, self.segments):
            if isinstance(seg, Rigid):
                row.append([seg.art0.tolist(), seg.art1.tolist(),
                            {k: [rel.tolist(), br] for k, (rel, br) in seg.holds.items()}])
        return out


# --- late contact at the placement --------------------------------------------
class Landing:
    """Set a dish down on the two wrist force readings instead of dropping it.

    Port of the inherited "landing: wrist" option (``robot.landing.Landing``) to joint goals.
    Only the vertical force at each wrist is read: the sum is tared while the article hovers,
    then sampled at 100 Hz with 0.21 N noise, 0.1 N quantization and a first-order filter (all
    as inherited), and in the delayed execution mode read as many control ticks late as the
    commands travel. Before the release both lift setpoints are trimmed together until the
    support carries ``TARGET`` of the weight. Differences from the inherited constants: twice
    the gain and a wider travel, because the article rides up to 1 mm high or hangs up to
    3.4 mm low in these holds, and the trim is held until the jaws are open.

    Once the support is felt (``TOUCH``) the grip force of the program is eased to ``SOFT``
    before the jaws open. The pads pinch a wall that leans outward: when the lower pads let
    go first, the upper pads push the dish into the support with the vertical part of the
    grip force. Opened from 7.3 N, a 0.51 kg plate struck the support with 10.9 N for 5 ms.
    """
    NOISE, STEP, FILTER, TARGET = .21, .1, .30, 3.
    GAIN = .0008            # m/s per N
    RATES = (-.0025, .004)  # m/s
    UP = .0025              # m
    TOUCH, SOFT, EASE = 1.5, 4.5, 12.   # N, N, N/s
    usual, FIRM = None, .2  # N, the squeeze while the dish stands on something, where ``hold`` is more than that (control/force.py). s, in which it grows with the lift

    def __init__(self, seed, prog, down=.003):
        t, names = prog.path.t, prog.names
        i = names.index("Tare")
        self.begin, self.drop = t[i], t[i + 1]
        self.lift = t[names.index("Lift")]
        self.land = t[names.index("Land")]
        self.release = t[names.index("Release")]
        self.seed = seed
        self.down = down
        self.prog = prog
        self.hold = float(prog.effort)
        self.reset()

    def reset(self):
        self.rng = np.random.default_rng([self.seed, 337])
        self.zero = []
        self.queue = deque()
        self.offset = self.force = 0.
        self.grip = self.hold
        self.next = self.land - .5
        self.last = 0.
        self.log = []

    def __call__(self, t, phase, goals, servo, mon):
        if t < self.last - 1e-9:
            self.reset()        # the same program is executed again in another mode
        self.last = t
        if self.usual is not None and t < self.land - .5:       # back to the usual squeeze while the dish hovers for the tare
            self.grip = self.usual + (self.hold - self.usual) * min(1., max(0., min((t - self.lift) / self.FIRM, (self.drop - t) / (self.drop - self.begin))))
        self.prog.effort = self.grip
        if t < self.begin + .15 or t >= self.release + 1.2:
            return goals
        self.queue.append(float(mon.forces[0][2] + mon.forces[1][2]))
        if len(self.queue) > getattr(servo, "delay", 0) + 1:
            self.queue.popleft()
        if t + 1e-8 < self.drop:
            self.zero.append(self.queue[0])
            return goals
        if t + 1e-8 >= self.next and t < self.release:
            obs = float(np.mean(self.zero)) - self.queue[0] + self.rng.normal(0., self.NOISE)
            self.force += self.FILTER * (round(obs / self.STEP) * self.STEP - self.force)
            rate = min(self.RATES[1], max(self.RATES[0], self.GAIN * (self.force - self.TARGET)))
            self.offset = min(self.UP, max(-self.down, self.offset + rate * .01))
            if self.force >= self.TOUCH:
                self.grip = max(min(self.SOFT, self.hold), self.grip - self.EASE * .01)
            if len(self.log) < 400 and round(100. * (t - self.land + .5)) % 5 == 0:
                self.log.append((round(t, 3), round(self.force, 2), round(1000. * self.offset, 3)))
            self.next += .01
        goals = np.array(goals, dtype=float)
        # Keep the trim while the jaws open (0.7 s), then return to the planned height.
        goals[:, 0] += self.offset * min(1., max(0., (self.release + 1.2 - t) / .5))
        return goals


# --- the skill ----------------------------------------------------------------
NEAR = .0025          # clearance while fingers work next to a support or the article
CARRY = .006          # carried article and holding hands against the room
FLOOR = .004          # smallest transit clearance accepted when nothing better exists
REACH = .004          # distance kept from full extension and from joint bounds (m or rad)
APEX = .049           # unsupported rise shown at some point of every carry (40 mm is scored; the article sags 2-3 mm)
RETREAT = .072        # hand travel after the release (60 mm is scored; 66 mm commanded measured 65 mm)
REACH_SPEED = .40     # fraction of the joint speeds used by the free reach
SUPPORTS = ("surface", "draining_board", "basin")
STEP = .006
FINER = (1, 4)        # path sampling densities tried before a steep joint step counts as a jump
MOMENT = .30          # largest moment (N m) of a dish about the line between two hands on its near side
FORCE_PER_MOMENT = 37.  # grip force (N per N m) of such a pair, never under the nominal force
FORCE_MOST = 11.      # N, the force already used on bins


def turned(vector, heading):
    c, s = cos(heading), sin(heading)
    return np.array([c * vector[0] - s * vector[1], s * vector[0] + c * vector[1], vector[2]])


def article_pose(world, art, art0):
    """Free-joint pose (7,) of the article for frame pose ``art`` given that ``art0`` is its home."""
    home = world.obj_home
    yaw = 2. * atan2(home[6], home[3]) + art[3] - art0[3]
    return np.array([art[0], art[1], art[2] + home[2] - art0[2], cos(.5 * yaw), 0., 0., sin(.5 * yaw)])


class Bimanual:
    """Two-hand acquisition, rigid carry, reorientation and release of a walled article."""

    def __init__(self, case, room, need=.008, margin=.012, seed=0, budget=1500, checks=140000, extra=0., **tune):
        self.case = case
        self.room = d = room
        self.c = settings(case, room)
        self.near, self.carry = NEAR + extra, CARRY + extra     # m, ``extra``: clearance beyond the usual, everywhere (control/roomy.py)
        self.extra = extra
        self.w = ExactWorld(self.c, margin + extra)
        self.p = Planner(self.w, need=need + extra, seed=seed)
        self.p.grasp += extra
        self.budget = budget
        self.limit = checks
        self.tune = tune
        self.log = Counter()
        self.witness = {s: Counter() for s in STAGES}
        self.fit = {}
        self.alone = {}
        self.blocked = set()
        self.place = None       # m, where the base stands while the arms of the present action unfold. None: at the stop. Set by transit (control/unfold.py)
        self.over = None        # with it: the hands' poses before the entry, if they drive in higher than that
        self.moment = {}
        self.tried = 0
        self.kind = k = d["item"]
        point, theta = motion.destination(d)
        # The article frame carries the yaw of the article, also for round dishes: their wall is
        # a ring of flat panels that turns with them (up to 31 degrees in the changed-item cells).
        heading = d["yaw"]
        self.art0 = np.array([d["x"] + d["drive"], d["y"], d["z"], heading])
        self.art1 = np.array([point[0] + d["drive"], point[1], point[2], heading + theta])
        a, b, h, mass = d["dims"]
        if k == "bin":
            self.width = .011
            self.force = tune.get("force", 11.)
            self.rests = {"": tune.get("rest", .0015)}
        else:
            self.width = .008
            self.force = tune.get("force", 6.)
            # Height of the release above the support. A dish held by hands that point down the
            # wall sags 0.5 mm, a bowl held by level hands 1 to 3.4 mm; released from 2.5 mm a
            # 0.58 kg bowl struck the support with 8.6 N, pressed down by 1 mm it loads it by 12 N.
            self.rests = {"down": tune.get("rest", .0015), "": tune.get("rest", .0025)}
        self.gap = self.width + tune.get("open", .026 if k == "bin" else .022)

    # --- candidate sets --------------------------------------------------
    def stops(self):
        close = domain.offsets(self.room)[1]
        return [0., close, round(.5 * close, 7), -.07, -.14]

    def variant(self, holds):
        """The wrist solution inside the joint ranges with the least roll."""
        lo, hi = self.w.arms["a"].lower, self.w.arms["a"].upper
        ok = [h for h in holds if lo[4] + .02 <= h.rel[4] <= hi[4] - .02 and lo[5] + .05 <= h.rel[5] <= hi[5] - .05]
        return min(ok, key=lambda h: (round(abs(h.rel[5]), 3), h.rel[5])) if ok else None

    def families(self):
        """(name, turn inside the wall plane, TCP below the rim) in order of preference."""
        k = self.kind
        if k == "bowl":
            # Hands slanted 45 or 60 degrees inside the wall plane also fit, but only a corner of
            # the pads overlaps the wall: the one executed carry swung the bowl by 11 degrees.
            out = [("down", 0., -.019), ("level", DOWN, -.030)]
            if self.tune.get("slant"):
                out += [("slant60", 1.047, -.033), ("slant45", .785, -.030)]
        elif k == "plate":
            out = [("down", 0., -.019), ("down12", 0., -.012), ("slant30", .524, -.033)]
        else:
            # With more room the carrier stays 8 mm further above the rim: planned 3 mm above it, it lands there when the hands are low.
            out = [("down", 0., .018), ("level", DOWN, self.tune.get("level", -.037 if self.extra else -.029)), ("slant60", 1.047, -.019), ("slant45", .785, -.010)]
        only = self.tune.get("only")
        return [f for f in out if not only or f[0] in only.split(",")]

    def spreads(self):
        """(heading of hand a's wall normal, angle from there to hand b's) in the article frame.

        Opposed walls first (the inherited carry). Then pairs on the half of the rim that faces
        the robot: a rim pinch also resists the moment of an article that hangs beside the line
        between the hands, and the wrists stay nearer the shoulders and out from under a wall
        unit. Measured in mode M on plates: 130 degrees apart tilts a 0.39 kg plate by 1.5
        degrees, 110 degrees apart tilts a 0.45 kg plate by 3.6 degrees and lets it creep 4 mm.
        """
        if self.kind == "bin":
            return [(DOWN, pi)]
        turn = self.art1[3] - self.art0[3]
        # Headings below are meant in the room at the grip: take out the yaw of the dish.
        side = DOWN - self.art0[3]
        out = [(side + x, pi) for x in (-.5 * turn, 0., -turn, .5 * turn - .2, -1.5 * turn, .5 * turn)]
        for half in self.tune.get("near", (1.31, 1.13)):
            # The bisector faces the robot halfway through the turn, at the grip, or at the release.
            out += [(side + DOWN + x - half, 2. * half) for x in (-.5 * turn, 0., -turn)]
        return out

    def pairs(self):
        """Pairs of holds (label, hold a, hold b, rank). Lower ranks are searched first."""
        d = self.room
        a, b, h, _ = d["dims"]
        k = self.kind
        if k == "bin":
            radius, tilt = .5 * b - .0055, 0.
            alongs = (0., -.028, .028)
            facet = 0.
        else:
            r = .5 * a
            fraction = d.get("base_fraction", (.58 if k == "bowl" else .80) if d.get("shape") == "variant"
                             else (.64 if k == "bowl" else .84))
            # The carrier is 164 mm wide: leaning it with the whole slope of a shallow plate
            # drives its lower corner into the support (inherited limit).
            tilt = min(atan2(r * (1. - fraction), h - .004), .775)
            radius = r - .004
            alongs = (0.,)
            # The wall is a ring of flat panels. A hand that points down the wall is 104 mm wide
            # and bridges three of them: it holds at any place of the ring (344 of 344 carries at
            # arbitrary places in batch fxbimanual03), so the middle of a panel is tried first,
            # then the corner and the quarter points: on a 12-panel plate in a corner of a counter
            # the few headings both wrists can reach may lie between two panel middles.
            # A hand along the rim is put across the corner of two panels: the outer pad then
            # meets the corner line and the inner pad both panels, as on a round bowl. On the
            # middle of one flat panel the same hold pressed 12-panel bowls into the support with
            # 9 to 10 N; across the corner 14 of 14 level carries stayed under 5.3 N with at most
            # 1.5 mm of creep (mode M).
            facet = 2. * pi / d.get("facets", 16)
        mid = .5 * (self.art0[3] + self.art1[3])
        out = []
        for name, beta, sigma in self.families():
            inset = 0. if k == "bin" else self.inset(r, beta)
            phases = (.5,) if beta else (0., .5, .25, .75)
            if "phase" in self.tune:
                phases = (self.tune["phase"],)
            choices = [(x, y, z) for x in alongs for y in (phases if facet else (0.,)) for z in self.spreads()]
            for along, phase, (azimuth, apart) in choices:
                pair = []
                family = f"{name}{1000 * along:+.0f}"
                ends = [azimuth, azimuth + apart]
                if facet and self.tune.get("snap", True):
                    ends = [facet * (round(x / facet - phase) + phase) for x in ends]
                spread = np.degrees(ends[1] - ends[0])
                label = f"{family}@{np.degrees(ends[0]):.0f}" + ("" if apart == pi else f"/{spread:.0f}")
                for tag, az in zip("ab", ends):
                    # Point the hand away from the robot at the middle of the carry.
                    _, t, _, _ = wall_frame(az, tilt)
                    sign = 1. if turned(t, mid)[0] >= 0. else -1.
                    point = [radius * cos(az), radius * sin(az), h]
                    if k == "bin":
                        shift = sign * along if beta else along * (1 if tag == "a" else -1)
                    else:
                        # The wide pad reaches from 29 mm behind the TCP to 15 mm ahead of it:
                        # put its middle, not the TCP, on the chosen heading.
                        shift = .007 * sin(beta) * sign
                    pair.append(self.variant(wall_holds(label + tag, point, az, tilt, sign * beta, sigma, shift,
                                                        inset, self.width, family=family)))
                near = apart != pi
                if None in pair or any(label == z[0] for z in out) or (near and spread < 125.):
                    continue
                if k == "bin":
                    rank = (0 if name in ("down", "level") else 1) + (2 if along else 0)
                else:
                    rank = (0 if name.startswith("down") else 2) + near
                    if near:
                        # The dish hangs beside the line between the hands by r cos(spread / 2).
                        moment = 9.81 * d["dims"][3] * r * cos(.5 * np.radians(spread))
                        if moment > self.tune.get("moment", MOMENT):
                            continue
                        self.moment[label] = moment
                out.append((label, pair[0], pair[1], rank))
        # Inside a rank the widest near-side pairs come first (stable for all other pairs).
        out.sort(key=lambda z: (z[3], self.moment.get(z[0], 0.)))
        return out

    def effort(self, label):
        """Grip force of both hands for a pair of holds.

        Hands on opposed walls and level hands keep the nominal force (more made level holds
        worse). Two hands that point down the wall on the near half of a dish must also hold
        its moment about the line between them. Measured in mode M with 6 N: up to 0.26 N m
        the dish drooped at most 3.9 degrees; a 0.79 kg plate with 0.27 N m drooped 5.3 degrees,
        crept 7 mm and struck the support with 14 N at the release (1.0 degree and 1.9 mm with
        10 N); a plate with 0.38 N m still drooped 3.8 degrees with 10 N. The force therefore
        grows with the moment, and pairs over ``MOMENT`` are not used.
        """
        if self.kind == "bin" or not label.startswith("down"):
            return self.force
        return float(min(FORCE_MOST, max(self.force, FORCE_PER_MOMENT * self.moment.get(label, 0.))))

    def inset(self, r, beta=0.):
        """Offset of the hand centre toward the inside of a round vessel.

        A flat pad 64 mm wide bridges the concave inside of the wall, so the wall is thicker
        to the jaws by the sagitta of that chord and the middle of the pinch lies half of it
        inside. The rest is a bias: the arm with the fixed jaw centre was measured 2-3 mm
        outside its reference at the grip. When its inner pad meets the wall first it presses
        the vessel into the support (about 10 N); when the outer pad meets first it unloads it.

        A hand turned along the rim gets 3 mm. More is not available on a 165 mm bowl: the
        jaw rails of two level hands meet over its middle (`acarrier` against `bguide`:
        touching at 6.1 mm, 3.6 mm apart at 4.1 mm, 7.2 mm apart at 2.1 mm). Across a panel
        corner the wall stands another 2 to 4 mm outside the radius used here, which is where
        the rest of the margin of that hold comes from.
        """
        if abs(beta) > .2:
            return self.tune.get("level_inset", .003)
        inner = r - .008
        return .5 * (inner - np.sqrt(inner ** 2 - .032 ** 2)) + self.tune.get("bias", .0025)

    def fits(self, tag, hold):
        key = (hold.label, tag)
        if key not in self.fit:
            tips, rest, pinch, fingers, body = hand_fit(self.w, tag, hold, self.art0[3], self.gap)
            self.p.calls += 3
            self.fit[key] = (bool(tips >= .0008 and rest >= self.p.grasp and pinch
                                  and fingers >= .0005 + self.tune.get("above", 0.)
                                  and body >= self.near), float(fingers))
        return self.fit[key][0]

    def reject(self, stage, why=None):
        self.log[stage] += 1
        if why is not None:
            self.witness[stage][str(tuple(why)) if not isinstance(why, str) else why] += 1
        return None, stage

    # --- dense validation -------------------------------------------------
    def frames(self, poses0, poses1, branches, base):
        """Joint frames (n, 2, 6) of both TCPs moving on straight lines, or (None, reason)."""
        w = self.w
        delta = [np.asarray(b_, float) - np.asarray(a_, float) for a_, b_ in zip(poses0, poses1)]
        for x in delta:
            x[3] = kin.wrap(x[3])
        travel = max(max(np.linalg.norm(x[:3]), .16 * np.abs(x[3:]).max()) for x in delta)
        for fine in FINER:
            n = max(2, int(np.ceil(travel / STEP))) * fine
            s = np.linspace(0., 1., n + 1)[:, None]
            out = np.empty((n + 1, 2, 6))
            for i, tag in enumerate("ab"):
                q, margin = kin.inverse(w.arms[tag], np.asarray(poses0[i], float) + s * delta[i], (base, 0., 0.),
                                        branches[i])
                if margin.min() < REACH:
                    return None, ("reach", tag)
                out[:, i] = q
            frames, why = self.joined(out)
            if frames is not None:
                break
        return frames, why

    def rigid(self, rels, art0, art1, branches, base):
        """Joint frames of both hands keeping their holds while the article moves from art0 to art1."""
        w = self.w
        delta = np.asarray(art1, float) - np.asarray(art0, float)
        travel = max(np.linalg.norm(delta[:3]), .30 * abs(delta[3]))
        for fine in FINER:
            n = max(2, int(np.ceil(travel / STEP))) * fine
            out = np.empty((n + 1, 2, 6))
            for j, s in enumerate(np.linspace(0., 1., n + 1)):
                art = art0 + s * delta
                for i, tag in enumerate("ab"):
                    q, margin = kin.inverse(w.arms[tag], placed(rels[i], art), (base, 0., 0.), branches[i])
                    if margin < REACH:
                        return None, ("reach", tag)
                    out[j, i] = q
            frames, why = self.joined(out)
            if frames is not None:
                break
        return frames, why

    @staticmethod
    def joined(q):
        """Frames without a jump between neighbours, or (None, reason).

        Within 10 mm of full reach the elbow turns 0.1 rad for 6 mm of hand travel: steep but
        continuous. The callers therefore repeat the test on a path sampled ``FINER`` times
        as densely before they call a step a jump of the inverse kinematics; the dense frames
        are then the ones swept for clearance.
        """
        step = np.abs(np.diff(q, axis=0) * WEIGHT).max() if len(q) > 1 else 0.
        if step > 4. * STEP + .02:
            return None, ("branch", "jump")
        return q, None

    def sweep(self, ctx, frames, need):
        """Dense clearance of joint frames. Returns (ok, worst clearance, witness)."""
        p = self.p
        worst = self.w.margin
        n = len(frames)
        # Ends and middle first: failures there are the common ones.
        order = [0, n - 1, n // 2] + [j for j in range(1, n - 1) if j != n // 2]
        for j in dict.fromkeys(order):
            c, pair, fixed = p.clearance(ctx, frames[j])
            if not fixed or c < need:
                return False, float(c if fixed else -1.), pair
            worst = min(worst, c)
        return True, float(worst), None

    # --- carried paths -----------------------------------------------------
    def resting(self, hold):
        """Release height above the support for a hold family."""
        return next(v for k, v in self.rests.items() if hold.family.startswith(k))

    def routes(self, rest):
        """Candidate article paths: lists of (name, article poses)."""
        a0, a1 = self.art0, self.art1
        end = a1 + (0., 0., rest, 0.)
        up = np.array([0., 0., 1., 0.])
        out = []
        for rise in (.054, APEX):
            out.append((f"over{1000 * rise:.0f}", [a0 + rise * up, a1 + rise * up, a1 + .008 * up, end]))
        low = .012
        # Low transfer, then show the unsupported rise where there is headroom: over the
        # destination, or pulled back toward the robot.
        mid = .5 * (a0 + a1)
        for back in (0., .06, .12, .18, .24):
            for anchor, tag in ((a1, "dest"), (mid, "mid")):
                if back == 0. and tag == "mid":
                    continue
                spot = anchor.copy()
                spot[0] -= back
                legs = [a0 + low * up, spot + low * up, spot + APEX * up, spot + low * up]
                if back:
                    legs.append(a1 + low * up)
                legs += [a1 + min(low, .008) * up, end]
                out.append((f"low-{tag}{1000 * back:.0f}", legs))
        return out

    # --- one complete action ---------------------------------------------
    def candidate(self, shift, label, ha, hb, branches):
        """Validate one complete action. Returns (clearance, parts) or (None, stage)."""
        w, p = self.w, self.p
        d = self.room
        base = d["drive"] + shift
        where = (base, 0., 0.)
        a0, a1 = self.art0, self.art1
        holds = (ha, hb)
        rels = [ha.rel, hb.rel]
        rest = self.resting(ha)
        end = a1 + (0., 0., rest, 0.)
        grip = [placed(r, a0) for r in rels]
        put = [placed(r, end) for r in rels]
        for i, tag in enumerate("ab"):
            _, margin = kin.inverse(w.arms[tag], np.stack([grip[i], put[i]]), where, branches[i])
            if margin.min() < REACH:
                return self.reject("reach")
        for tag, h in zip("ab", holds):
            if not self.fits(tag, h):
                return self.reject("fit", h.family)
        q_grip = np.stack([kin.inverse(w.arms[t], grip[i], where, branches[i])[0] for i, t in enumerate("ab")])
        q_put = np.stack([kin.inverse(w.arms[t], put[i], where, branches[i])[0] for i, t in enumerate("ab")])
        thin = SUPPORTS if d["dims"][2] < .045 else ()
        gaps = (self.gap, self.gap)
        shut = (self.width, self.width)
        opened = Context(base=base, gaps=gaps, held="ab", graze=thin)
        placed_pose = tuple(article_pose(w, end, a0))
        released = opened.moved(article=placed_pose)
        c, pair, fixed = p.clearance(opened, q_grip)
        if not fixed or c < self.near:
            return self.reject("enter", pair)
        c, pair, fixed = p.clearance(released, q_put)
        if not fixed or c < self.near:
            return self.reject("withdraw", pair)
        # Entry: straight down the wall from above the rim.
        entry = why = None
        for extra in (.012, .007):
            pre = [shifted_pose(grip[i], -(max(h.depth, 0.) + extra) * turned(np.array(h.enter), a0[3]))
                   for i, h in enumerate(holds)]
            frames, why = self.frames(pre, grip, branches, base)
            if frames is None:
                continue
            ok, c_in, why = self.sweep(opened, frames, self.near)
            if ok:
                entry = pre, frames[0]
                break
        if entry is None:
            return self.reject("enter", why)
        pre, q_pre = entry
        # Carry.
        from .plan import relative
        carry = Context(base=base, gaps=shut, held="ab", closed=True, graze=thin,
                        attach=(relative(w, "a", q_grip[0], base),), touching=SUPPORTS)
        free_carry = carry.moved(touching=())
        route = why = None
        for name, legs in self.routes(rest):
            pts = [a0, *legs]
            c_carry = w.margin
            for n, (u_, v_) in enumerate(zip(pts, pts[1:])):
                ends = n in (0, len(pts) - 2)
                frames, why = self.rigid(rels, u_, v_, branches, base)
                if frames is None:
                    break
                ok, c, why = self.sweep(carry if ends else free_carry, frames, self.near if ends else self.carry)
                if not ok:
                    break
                if not ends:
                    c_carry = min(c_carry, c)
            else:
                route = name, legs, c_carry
                break
            if p.calls > self.limit:
                break
        if route is None:
            return self.reject("carry", why)
        name, legs, c_carry = route
        # Withdrawal: back up the wall, then away until the scored retreat is shown.
        leave = why = None
        for extra in (.012, .007):
            clear = [shifted_pose(put[i], -(max(h.depth, 0.) + extra) * turned(np.array(h.enter), end[3]))
                     for i, h in enumerate(holds)]
            frames, why = self.frames(put, clear, branches, base)
            if frames is None:
                continue
            ok, _, why = self.sweep(released, frames, self.near)
            if not ok:
                continue
            for away in self.retreats(put, clear):
                frames, why = self.frames(clear, away, branches, base)
                if frames is None:
                    continue
                ok, _, why = self.sweep(released, frames, self.near)
                if ok:
                    leave = clear, away
                    break
            if leave:
                break
        if leave is None:
            return self.reject("withdraw", why)
        # Transit from stow with the article resting at home. A second hold of the same kind at
        # the same places of the rim (7 mm higher, say) starts from almost the same posture:
        # the costly search is not repeated where it has just failed.
        free = Context(base=base, gaps=gaps)
        key = (shift, branches, "down" if label.startswith("down") else ha.family, label.split("@")[1])
        if key in self.blocked:
            return self.reject("transit", "as before")
        self.place = self.over = None
        path = self.transit(free, q_pre)
        if path is None:
            self.blocked.add(key)
            return self.reject("transit")
        there = free if self.place is None else free.moved(base=self.place)
        c_path = min(p.edge(there, a_, b_, FLOOR, report=True)[1] for a_, b_ in zip(path, path[1:]))
        clearance = float(min(c_path, c_carry))
        # Lowest finger point above the support at the grip: how far a landing may sink the hands.
        low = min(self.fit[(h.label, tag)][1] for tag, h in zip("ab", holds))
        return clearance, dict(shift=shift, label=label, holds=holds, branches=branches, pre=pre, grip=grip, legs=legs,
                               route=name, put=put, clear=leave[0], away=leave[1], path=path, rest=rest, low=low,
                               unfold=self.place, over=self.over)

    def retreats(self, put, clear):
        """Hand poses after the second withdrawal leg, ``RETREAT`` from the release pose."""
        out = []
        for move in ((0., 0., 1.), (-1., 0., 0.), (-1., 0., 1.)):
            move = np.array(move) / np.linalg.norm(move)
            poses = []
            for a_, b_ in zip(put, clear):
                done = b_[:3] - a_[:3]
                # Smallest step along ``move`` that brings the total displacement to the retreat.
                along = done @ move
                need = -along + np.sqrt(max(0., along ** 2 - done @ done + RETREAT ** 2))
                poses.append(shifted_pose(b_, max(need, .02) * move))
            out.append(poses)
        return out

    def transit(self, free, q_pre):
        p, w = self.p, self.w
        stow = np.stack([w.stow["a"], w.stow["b"]])
        goal = np.array(q_pre)
        for need in (p.need, FLOOR):
            path = p.connect(free, stow, goal, tags="ab", budget=250, need=need)
            if path is not None:
                return path
            # One arm at a time, either order. Pairs of holds share hands: the search for one
            # arm alone is kept, so a hand that cannot get in is not searched for again.
            for first in (0, 1):
                half = stow.copy()
                half[first] = goal[first]
                key = (round(free.base, 5), first, need, tuple(np.round(goal[first], 5)))
                if key not in self.alone:
                    self.alone[key] = p.connect(free, stow, half, tags="ab"[first], budget=self.budget, need=need)
                one = self.alone[key]
                if one is None:
                    continue
                two = p.connect(free, half, goal, tags="ab"[1 - first], budget=self.budget, need=need)
                if two is not None:
                    return one + two[1:]
            if p.calls > self.limit:
                break
        return None

    def plan(self):
        d = self.room
        p = self.p
        stow = np.stack([self.w.stow["a"], self.w.stow["b"]])
        best = None
        pairs = self.pairs()
        ranks = sorted({z[3] for z in pairs})
        stops = [shift for shift in self.stops() if p.ok(Context(base=d["drive"] + shift), stow, FLOOR)]
        self.log["stop"] += len(self.stops()) - len(stops)
        for n, rank in enumerate(ranks):
            # Every rank but the last leaves collision checks for the ranks after it.
            limit = self.limit * (n + 1) // len(ranks)
            for shift in stops:
                for label, ha, hb, _ in (z for z in pairs if z[3] == rank):
                    for branches in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                        if p.calls > limit:
                            break
                        self.tried += 1
                        c, parts = self.candidate(shift, label, ha, hb, branches)
                        if c is None:
                            continue
                        prog = self.program((c, parts))
                        if not prog.check["feasible"]:
                            # Joint range or speed of the timed reference: refuse, never execute.
                            self.reject("reference", f"axis {prog.check['worst_axis']}")
                            continue
                        if best is None or c > best[0]:
                            best = (c, prog)
                        if c >= p.need:
                            return prog
            if best is not None:
                # A valid action of a better rank is not traded for the clearance of a worse hold.
                return best[1]
        return None

    def summary(self):
        """Counts by rejecting stage and the commonest witnesses of the deepest stage reached."""
        deepest = next((s for s in reversed(STAGES) if self.log[s]), None)
        return dict(tried=self.tried, stages={s: self.log[s] for s in STAGES if self.log[s]}, deepest=deepest,
                    witnesses={s: dict(self.witness[s].most_common(4)) for s in STAGES if self.witness[s]})

    def program(self, best):
        clearance, z = best
        d = self.room
        w = self.w
        room = domain.shift(d, z["shift"])
        c = dict(self.c, room=room)
        prog = PairProgram(c, w.arms, np.tile(w.b.d.velocity, (2, 1)), np.stack([w.stow["a"], w.stow["b"]]),
                           primary="a")
        # Both hands hold the article: score the action as the two-hand carry it is.
        prog.scene = dict(room, strategy="normal")
        prog.gap = self.gap
        prog.effort = force = self.effort(z["label"])
        prog.screen = clearance
        prog.width = self.width
        br = z["branches"]
        prog.notes = dict(holds=z["label"], branches=list(br), shift_mm=1000. * z["shift"], route=z["route"],
                          clearance_mm=1000. * clearance, force=force)
        prog.add("Stand by", .4)
        place = z["unfold"]
        prog.add("Approach", 1.98, base=room["drive"] if place is None else place)
        if place is None:
            prog.add("Park", .60)
        # In the delayed mode the joints lag their references by 15 to 40 ms and not all alike:
        # at 80 % of the joint speeds a wrist left its planned 8 mm corridor and touched a
        # wall unit. The free reach therefore runs at 40 %.
        speed = np.tile(w.b.d.velocity, (2, 1))
        for q0, q in zip(z["path"], z["path"][1:]):
            prog.add("Reach", max(1.2, float(np.max(np.abs(q - q0) / speed)) / REACH_SPEED),
                     joints={"a": q[0], "b": q[1]})
        if place is not None:
            prog.add("Advance", 1.2, base=room["drive"])
            prog.add("Park", .60)
            prog.notes["drive_in_mm"] = round(1000. * (room["drive"] - place), 1)
            if z["over"] is not None:
                prog.add("Descend", 1.2, cart={t: (z["over"][i], br[i]) for i, t in enumerate("ab")})
        prog.add("Enter", 1.5, cart={t: (z["grip"][i], br[i]) for i, t in enumerate("ab")})
        prog.add("Grip", prog.shut("Grip", self.tune.get("grip_s", 1.70), self.width), grip="ab")
        rels = {t: (z["holds"][i].rel, br[i]) for i, t in enumerate("ab")}
        pts = [self.art0, *z["legs"]]
        last = len(pts) - 2
        landing = self.kind != "bin" and self.tune.get("landing", True)
        for n, (u_, v_) in enumerate(zip(pts, pts[1:])):
            name = "Lift" if n == 0 else "Place" if n == last else "Lower" if n == last - 1 else "Transfer"
            seconds = 1.55 if n in (0, last - 1) else 1.40 if n == last else 2.27 if len(pts) == 5 else 1.5
            if landing and n == last:
                prog.add("Tare", .40, grip="ab")
            prog.carry(name, seconds, rels, u_, v_)
        if landing:
            prog.add("Land", .88, grip="ab")
        prog.add("Release", 1.25)
        prog.add("Clear", 1.35, cart={t: (z["clear"][i], br[i]) for i, t in enumerate("ab")})
        prog.add("Withdraw", 1.68, cart={t: (z["away"][i], br[i]) for i, t in enumerate("ab")})
        prog.add("Settle", .47)
        prog.finish()
        if landing:
            # The fingers stay at least 0.4 mm above the support however far the trim sinks.
            prog.feedback = Landing(self.case["seed"], prog, down=min(.003, max(0., z["rest"] + z["low"] - .0004)))
        return prog


def shifted_pose(pose, move):
    out = np.array(pose, dtype=float)
    out[:3] += move
    return out


def make(case, room, **options):
    return Bimanual(case, room, seed=case["seed"], **options)
