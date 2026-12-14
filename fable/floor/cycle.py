"""Reference for one complete floor-tool cycle: fetch from the wall, operate, return, let go.

The base reference is a pose of the axle midpoint made of in-place turns and straight lines
(what a differential drive can follow exactly). While the tool is held, both hands are tied
to a virtual tool expressed in the chassis frame: head pivot (x, y), heading of the tube plane,
tube tilt, a withdrawal distance along the hand approach axis and a downward bias. The same
formulas as the inherited station (``robot.stand.Stand.pose``) give the two hand poses.
"""
import math
from dataclasses import dataclass, field

import mujoco as mj
import numpy as np

from fable import exact, kin
from fable.program import SPEED_USE, smooth, smooth_rate
from robot import home_motion as motion

from . import model
from .drive import AXLE, wrap

RATE = 200
# Operating tilt of the tube (rad from vertical, handle to the robot). Inherited: -0.55. With the
# guiding lower hand the tube is a strut from the firm hand, so a push presses the head down by
# 1/tan(tilt) times the push. Flatter would help, but the inherited housing audit (5 mm between
# forearm and hand housings) allows wrist pitch only to about -0.62 rad: 8.1 mm at -0.55, 6.9 mm
# at -0.58, 6.0 mm at -0.60, 3.9 mm at -0.65 (the joint itself travels to -1.005).
OPERATE = -.58
PARK_X, WORK_X = .63, .82  # head pivot ahead of the chassis origin when parked / working (inherited .82 - .19, .82)
APPROACH = .09            # inherited open-hand stand-off along the approach axis
STANDOFF = .35            # the arms unfold this far short of the tool, then the base advances
BACK = .25                # straight retreat from the wall before the first turn with the tool
RELEASE = .045            # the tube is let go this many rad before the wall
EFFORT = 30.              # jaw force of the firm (upper) hand (series drive rating 31.5 N)
# The lower hand only guides: its linked jaws steer the tube sideways, its light squeeze lets the
# tube slide between the pads in the vertical plane. The tool then pivots about the firm upper
# hand against the wrist pitch servo (about 0.26 N/mm at the head) instead of being clamped by
# two stiff lifts (about 46 N/mm), so the head rests on the floor by its own weight.
GUIDE = {"stick": 6., "swiffer": 4.}
# Transport. Stick: carried with its head CARRY above the floor and both hands firm; dragging the
# head through the in-place turns scrubbed it sideways, loaded it to 126 N and pushed the tube
# 11 mm through the firm hand before work began (development run stick_M_6). Mop (CARRY 0): the
# head trails on the floor in the guiding grip; its nearly free, damped swivel lags every turn
# (1.2 rad when carried in the air, development run swiffer_M_7), so the head is raised HOP for a
# second before the first stroke and before it is leaned back, which lets the swivel recentre.
CARRY = {"stick": .012, "swiffer": 0.}
HOP = .025
# After a carry the tube has crept a few millimetres through the firm hands (it hangs in them by
# friction), so the hands sit lower on the tube than the reference assumes and the stiff lifts
# would press the head into the floor (88 N and a wrist-voltage event while leaning it back,
# development run stick_M_7). With the head set down, both hands relax to the guiding force for
# RESEAT seconds: the tube slides to where floor and hands agree, as a person lets a broom settle.
RESEAT = 1.5
# Leaning the tool back upright shortens the vertical reach of a tube that crept by e through the
# hands by e * (1 - cos(operate)): 3 mm for 18 mm. The stick is leaned back with the hands rising
# RELIEF so the stiff lifts do not press it into the floor (84 N in development run stick_M_10);
# a tube that did not creep is let go at most RELIEF above the floor.
RELIEF = {"stick": .003, "swiffer": 0.}
# A strut cannot push a rigid skid up a square edge (the push itself loads the skid), so on the way
# onto the rug the head is carried over the seam: both hands firm, head CLEAR above the rug from
# BEFORE ahead of the front skids to AFTER behind the rear skids. The way back is a step down.
CLEAR, BEFORE, AFTER, RAMP = .004, .06, .04, .04
WEIGH = .008              # the held tool is raised this far once to tare the wrist force sensors
# Segments during which the vertical force regulator trims both lifts (head resting on the floor).
PRESSED = ("weigh_down", "leave_wall", "carry_turn", "carry_drive", "carry_face", "push", "pull",
           "return_turn", "return_drive", "return_face", "to_wall")
OPEN = .046               # half aperture of a fully open hand (reset state)
SPARE = .016              # an open hand around the tube leaves this much on each side
OVERRUN = .03             # head travel beyond each end of the patch
SIDE = .02                # outer lanes overrun the patch sides by this much
V_FREE, V_TOOL, W_FREE, W_TOOL = .25, .20, .70, .55
UPPER, LOWER = "b", "a"   # inherited hand order (swap): arm b holds the upper station


class Refusal(Exception):
    pass


def aperture(q):
    """Half aperture commanded whenever a hand is open. The series jaw closes at 15 mm/s, so the
    hands narrow to the tube diameter plus ``SPARE`` per side while the base approaches."""
    return .5 * model.shape(q)["diameter"] + SPARE


def arms_of(b, m):
    d = b.d
    out = {}
    for tag, side in (("a", 1), ("b", -1)):
        ids = [m.joint(tag + n).id for n in kin.AXES]
        out[tag] = kin.Arm(side, d.link, d.shoulder, d.x0, d.offset, m.jnt_range[ids, 0].copy(), m.jnt_range[ids, 1].copy())
    return out


def hand_poses(tool, p):
    """Chassis-frame poses of the (upper, lower) hand for virtual tool parameters ``p``."""
    x, y, psi, theta, dist, drop = p
    out = []
    for s in model.HANDS[tool]:
        along = s * math.sin(theta) - dist * math.cos(theta)
        out.append([x + along * math.cos(psi), y + along * math.sin(psi),
                    model.NECK + s * math.cos(theta) + dist * math.sin(theta) - drop, psi, theta, 0.])
    return np.array(out)


def tdt(a, b, reverse=None):
    """Turn, straight line, turn between two axle poses. Returns [turn, signed line, turn]."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length < 1e-4:
        return [wrap(b[2] - a[2]), 0., 0.]
    options = []
    for back in (False, True):
        face = math.atan2(dy, dx) + (math.pi if back else 0.)
        t1, t2 = wrap(face - a[2]), wrap(b[2] - face)
        options.append((abs(t1) + abs(t2), [t1, -length if back else length, t2]))
    if reverse is None:
        return min(options, key=lambda z: z[0])[1]
    return options[int(reverse)][1]


@dataclass
class Reference:
    q: dict
    arms: dict
    names: list = field(default_factory=list)
    spans: list = field(default_factory=list)          # (name, t0, t1)
    goals: list = field(default_factory=list)
    base: list = field(default_factory=list)
    ff: list = field(default_factory=list)
    jaw: list = field(default_factory=list)            # per arm (a, b): True when closing with EFFORT
    tool: list = field(default_factory=list)           # virtual tool parameters or None
    reach: float = 1.
    marks: dict = field(default_factory=dict)
    reaches: list = field(default_factory=list)
    firmed: list = field(default_factory=list)         # per tick: the guiding hand squeezes firmly
    carried: bool = False                              # segments appended now are transport (both hands firm)
    loose: bool = False                                # segments appended now re-seat the tube (both hands light)

    # --- construction ----------------------------------------------------------------
    def start(self, pose, joints):
        self.pose = np.array(pose, dtype=float)
        self.joints = np.array(joints, dtype=float).reshape(2, 6)
        self.p = None
        self.closed = (False, False)

    def head_world(self, pose, p):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        x, y = p[0] - AXLE, p[1]
        return pose[0] + c * x - s * y, pose[1] + s * x + c * y

    def seam_lift(self, x):
        """Height of the head pivot above the bare floor at head position ``x``, and whether both
        hands must be firm there. ``seam`` is "over" on the way onto the rug, True otherwise."""
        q, hx = self.q, model.shape(self.q)["hx"]
        if not q["rise"]:
            return 0., False
        if self.seam != "over":
            return q["rise"] * min(1., max(0., .5 + (x - q["seam_x"]) / (2. * hx))), False   # inherited profile
        a, b = q["seam_x"] - hx - BEFORE, q["seam_x"] + hx + AFTER
        step = lambda u: smooth(min(1., max(0., u)))
        up, down = step((x - (a - RAMP)) / RAMP), 1. - step((x - b) / RAMP)
        surface = q["rise"] * step((x - (a - RAMP)) / RAMP)
        return surface + CLEAR * up * down, bool(a - RAMP - .05 < x < b)

    def solve(self, p, pose, last):
        """Joint goals for virtual tool parameters, with the seam profile when ``self.seam``."""
        p = np.array(p, dtype=float)
        self.firm = False
        if self.seam:
            x, _ = self.head_world(pose, p)
            lift, self.firm = self.seam_lift(x)
            p[5] -= lift
        poses = hand_poses(self.q["tool"], p)
        out = last.copy()
        for pose6, tag in zip(poses, (UPPER, LOWER)):
            i = "ab".index(tag)
            g, margin = kin.inverse(self.arms[tag], pose6, (0., 0., 0.), 1)
            g[3] = last[i, 3] + kin.wrap(g[3] - last[i, 3])
            self.reach = min(self.reach, float(margin))
            out[i] = g
        return out

    def seg(self, name, seconds=.4, turn=0., line=0., tool=None, joints=None, closed=None, hold=None, seam=False):
        """Append one segment. ``tool`` = end parameters of the virtual tool (hands follow it),
        ``joints`` = (2, 6) joint goals, otherwise the arms hold."""
        self.seam = seam
        if closed is not None:
            self.closed = closed
        if tool is not None and self.p is None:
            raise ValueError("virtual tool not initialised")
        speeds = [seconds]
        if turn:
            speeds.append(1.875 * abs(turn) / (W_TOOL if any(self.closed) else W_FREE))
        if line:
            speeds.append(1.875 * abs(line) / (V_TOOL if any(self.closed) else V_FREE))
        n = max(2, math.ceil(max(speeds) * RATE))
        for trial in range(6):
            rows, bases, ffs, tools, firms = [], [], [], [], []
            last = self.joints
            p0 = None if self.p is None else np.array(self.p, dtype=float)
            p1 = p0 if tool is None else np.array(tool, dtype=float)
            for k in range(1, n + 1):
                u = k / n
                s, rate = smooth(u), smooth_rate(u) * RATE / n
                pose = self.pose.copy()
                pose[2] = wrap(pose[2] + s * turn)
                pose[0] += s * line * math.cos(self.pose[2])
                pose[1] += s * line * math.sin(self.pose[2])
                if joints is not None:
                    g = self.joints + s * (np.asarray(joints).reshape(2, 6) - self.joints)
                    cur = None
                elif p0 is not None and (tool is not None or seam or hold):
                    cur = p0 + s * (p1 - p0)
                    g = self.solve(cur, pose, last)
                else:
                    g, cur = self.joints, (None if p0 is None else p0.copy())
                firms.append("loose" if self.loose else
                             (bool(getattr(self, "firm", False)) and cur is not None) or self.carried)
                self.firm = False
                rows.append(g)
                bases.append(pose)
                ffs.append((line * rate, turn * rate))
                tools.append(cur)
                last = g
            ratio = float((np.abs(np.diff(np.array([self.joints, *rows]), axis=0)) * RATE / (self.velocity * SPEED_USE)).max())
            if ratio <= 1.:
                break
            n = math.ceil(n * ratio * 1.02)
        t0 = len(self.goals) / RATE
        self.goals.extend(rows)
        self.base.extend(bases)
        self.ff.extend(ffs)
        self.tool.extend(tools)
        self.firmed.extend(firms)
        self.jaw.extend([self.closed] * n)
        self.names.extend([name] * n)
        self.spans.append((name, t0, len(self.goals) / RATE))
        self.reaches.append((name, self.reach))
        self.joints, self.pose = rows[-1], bases[-1]
        if tool is not None:
            self.p = np.array(tool, dtype=float)
        if joints is not None:
            self.p = None
        return self

    def finish(self):
        self.goals = np.array(self.goals).reshape(-1, 12)
        self.base = np.array(self.base)
        self.ff = np.array(self.ff)
        self.duration = len(self.goals) / RATE
        low = np.concatenate([self.arms[k].lower for k in "ab"])
        high = np.concatenate([self.arms[k].upper for k in "ab"])
        margin = np.minimum(self.goals - low, high - self.goals)
        speed = np.abs(np.diff(self.goals, axis=0)) * RATE / np.tile(self.velocity, 2)
        wheel = (np.abs(self.ff[:, 0]) + np.abs(self.ff[:, 1]) * .215) / .085
        self.check = dict(reach_mm=1000. * self.reach, axis_margin=float(margin.min()),
                          worst_axis=int(np.unravel_index(margin.argmin(), margin.shape)[1]),
                          speed_ratio=float(speed.max()), wheel_rad_s=float(wheel.max()), time_s=self.duration)
        self.check["feasible"] = bool(self.reach >= 0. and margin.min() >= 0. and speed.max() <= 1.001 and wheel.max() < 6.5)
        return self

    # --- sampling --------------------------------------------------------------------
    def index(self, t):
        return min(len(self.goals) - 1, max(0, int(round(t * RATE))))

    def phase(self, t):
        return self.names[self.index(t)]

    def span(self, name):
        hits = [(a, b) for n, a, b in self.spans if n == name]
        return (hits[0][0], hits[-1][1]) if hits else None


def lanes(q):
    x0, x1, y0, y1 = model.patch(q)
    width = 2. * model.shape(q)["half"][1]
    count = max(1, math.ceil((y1 - y0 + 2. * SIDE) / width - 1e-9))
    if count == 1:
        return [0.]
    top = .5 * (y1 - y0) + SIDE - .5 * width
    order = np.linspace(top, -top, count)
    return list(order if q["leg_side"] > 0 else order[::-1])


def plan(q, rest, b, m):
    """Reference for the complete cycle, or ``Refusal`` when no kinematically valid one exists.

    ``rest`` is the measured rest state of the tool (``model.tool_state``): scene state is known."""
    arms = arms_of(b, m)
    ref = Reference(q, arms)
    ref.velocity = np.asarray(b.d.velocity, dtype=float)
    tool = q["tool"]
    operate = q.get("operate", OPERATE)
    sh = model.shape(q)
    pivot, heading, lean = rest["pivot"], rest["heading"], rest["lean"]
    if lean < .03 or lean > .35:
        raise Refusal(f"tube lean {lean:.3f} rad outside the graspable range")
    stow = np.stack([kin.inverse(arms[t], pose, (0., 0., 0.), 1)[0] for t, pose in zip("ab", motion.stowed())])
    ref.start((AXLE, 0., 0.), stow)
    u = np.array([math.cos(heading), math.sin(heading)])
    park = np.array([*(pivot[:2] - (PARK_X - AXLE) * u), heading])        # axle pose with the head at PARK_X
    off = np.array([*(park[:2] - STANDOFF * u), heading])
    work = np.array([*(pivot[:2] - (WORK_X - AXLE) * u), heading])       # axle pose with the tube at operate
    clear = np.array([*(work[:2] - BACK * u), heading])
    x0, x1, y0, y1 = model.patch(q)
    half = sh["half"][0]
    stroke = (x1 - x0) - 2. * half + 2. * OVERRUN
    first = np.array([x0 + half - OVERRUN - (WORK_X - AXLE), q["patch_y"], 0.])
    drop = model.DOWN[tool]                      # inherited downward bias (now against the soft pitch axis)
    regulate = bool(q.get("press_gain"))        # optional wrist-force regulator of run.Press (off by default)
    up = -q.get("carry", CARRY[tool])
    hop = bool(q.get("hop", not up))
    ref.marks.update(park=park, work=work, first=first, stroke=stroke, lean=lean, pivot=pivot[:2].copy(), heading=heading)

    ref.seg("settle", .5)
    t1, d, t2 = tdt(ref.pose, off)
    reach0 = (PARK_X, 0., 0., lean, APPROACH, 0.)
    ref.seam = False
    pre = ref.solve(reach0, ref.pose, ref.joints)
    # The arms unfold while the base travels (the lift needs about 9 s for its 0.7 m).
    times = [max(1., 1.875 * abs(t1) / W_FREE), max(1., 1.875 * abs(d) / V_FREE), max(1., 1.875 * abs(t2) / W_FREE)]
    part = np.cumsum(times) / sum(times)
    ref.seg("approach_turn", 1., turn=t1, joints=stow + part[0] * (pre - stow))
    ref.seg("approach_drive", 1., line=d, joints=stow + part[1] * (pre - stow))
    ref.seg("approach_face", 1., turn=t2, joints=pre)
    ref.p = np.array(reach0)
    ref.seg("advance", 1., line=STANDOFF, hold=True)
    ref.seg("reach", 1.2, tool=(PARK_X, 0., 0., lean, 0., 0.))
    ref.seg("pinch", 2., closed=(True, True), hold=True)
    ref.seg("tilt_back", 4.7, line=-(WORK_X - PARK_X), tool=(WORK_X, 0., 0., operate, 0., drop))
    if regulate:
        ref.seg("weigh_up", .8, tool=(WORK_X, 0., 0., operate, 0., -WEIGH))
        ref.seg("weigh", .8, hold=True)
        ref.seg("weigh_down", .8, tool=(WORK_X, 0., 0., operate, 0., drop))
    ref.seg("leave_wall", 1., line=-BACK, hold=True)
    t1, d, t2 = tdt(ref.pose, first)
    lane = lanes(q)
    if up:
        ref.carried = True
        ref.seg("pick_up", .8, tool=(WORK_X, 0., 0., operate, 0., up))
        ref.seg("carry_turn", 1., turn=t1, hold=True).seg("carry_drive", 1., line=d, hold=True)
        ref.seg("carry_face", 1., turn=t2, tool=(WORK_X, lane[0], 0., operate, 0., up))
        ref.seg("set_down", .8, tool=(WORK_X, lane[0], 0., operate, 0., drop), seam=True)
        ref.carried, ref.loose = False, True
        ref.seg("reseat", RESEAT, hold=True, seam=True)
        ref.loose = False
    else:
        ref.seg("carry_turn", 1., turn=t1, hold=True).seg("carry_drive", 1., line=d, hold=True, seam=True)
        ref.seg("carry_face", 1., turn=t2, tool=(WORK_X, lane[0], 0., operate, 0., drop), seam=True)
    if hop:
        ref.seg("hop_up", .8, tool=(WORK_X, lane[0], 0., operate, 0., -HOP), seam=True)
        ref.seg("hop", 1., hold=True, seam=True)
        ref.seg("hop_down", .8, tool=(WORK_X, lane[0], 0., operate, 0., drop), seam=True)
    for j, y in enumerate(lane):
        nxt = lane[j + 1] if j + 1 < len(lane) else 0.
        ref.seg("push", 1., line=stroke, hold=True, seam="over")
        ref.seg("pull", 1., line=-stroke, hold=True, seam=True)
        ref.seg("shift", 1.5, tool=(WORK_X, nxt, 0., operate, 0., drop), seam=True)
    t1, d, t2 = tdt(ref.pose, clear)
    if up:
        ref.carried = True
        ref.seg("pick_up", .8, tool=(WORK_X, 0., 0., operate, 0., up))
        ref.seg("return_turn", 1., turn=t1, hold=True).seg("return_drive", 1., line=d, hold=True)
        ref.seg("return_face", 1., turn=t2, hold=True)
        ref.seg("to_wall", 1., line=BACK, hold=True)
        ref.seg("set_down", .8, tool=(WORK_X, 0., 0., operate, 0., drop))
        ref.carried, ref.loose = False, True
        ref.seg("reseat", RESEAT, hold=True)
        ref.loose = False
    else:
        ref.seg("return_turn", 1., turn=t1, hold=True, seam=True).seg("return_drive", 1., line=d, hold=True)
        ref.seg("return_face", 1., turn=t2, hold=True)
    if hop:
        ref.seg("hop_up", .8, tool=(WORK_X, 0., 0., operate, 0., -HOP))
        ref.seg("to_wall", 1., line=BACK, hold=True)
        ref.seg("hop_down", .8, tool=(WORK_X, 0., 0., operate, 0., drop))
    elif not up:
        ref.seg("to_wall", 1., line=BACK, hold=True)
    relief = -q.get("relief", RELIEF[tool])
    ref.seg("tilt_up", 4.7, line=WORK_X - PARK_X, tool=(PARK_X, 0., 0., lean - RELEASE, 0., relief))
    ref.seg("release", .6, closed=(False, False), hold=True)
    ref.seg("withdraw", 1.2, tool=(PARK_X, 0., 0., lean - RELEASE, APPROACH, relief))
    ref.seg("retreat", 1., line=-STANDOFF, hold=True)
    ref.seg("watch", 5.)
    ref.finish()
    if not ref.check["feasible"]:
        first_bad = next((n for n, r in ref.reaches if r < 0.), None)
        raise Refusal(f"reference infeasible (first unreachable segment: {first_bad}): {ref.check}")
    return ref


class Screen:
    """Kinematic clearance of a reference in the compiled scene (planning copy, never stepped)."""
    FINGER = ("pad", "strip", "nose", "stem")

    def __init__(self, b, m, rest):
        self.m = m
        self.v = mj.MjData(m)
        self.rest = rest
        self.ref_q = None
        name = [m.geom(i).name for i in range(m.ngeom)]
        root = m.body_rootid[m.geom_bodyid]
        self.robot = [i for i in range(m.ngeom) if root[i] == m.body("base").id and m.geom_contype[i]]
        self.tool = [i for i in range(m.ngeom) if root[i] == m.body("head").id]
        self.finger = {i for i in self.robot if name[i][2:] in self.FINGER}
        self.wheels = {m.geom(n).id for n in ("lefttire", "righttire", "caster")}
        self.fixed = [m.geom(n).id for n in ("wall", "leg", "rug") if mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, n) >= 0]
        self.name = name
        self.aabb = {}
        for g in self.fixed:
            size = m.geom_size[g]
            self.aabb[g] = size.copy() if m.geom_type[g] == mj.mjtGeom.mjGEOM_BOX else np.array([size[0], size[0], size[1]])
        self.q = {t: m.jnt_qposadr[[m.joint(t + n).id for n in kin.AXES]] for t in "ab"}
        self.pad = {t: m.jnt_qposadr[[m.joint(t + s).id for s in "lr"]] for t in "ab"}
        self.weight = {t: m.joint(t + "weight").qposadr[0] for t in "ab"}
        self.length = 1.44 if b.low_return else 1.63
        self.floating = m.joint("floating").qposadr[0]
        self.z0 = None

    def set(self, pose, goals, p, held, z):
        m, v = self.m, self.v
        psi = pose[2]
        v.qpos[0:3] = pose[0] - AXLE * math.cos(psi), pose[1] - AXLE * math.sin(psi), z
        v.qpos[3:7] = math.cos(.5 * psi), 0., 0., math.sin(.5 * psi)
        for i, t in enumerate("ab"):
            v.qpos[self.q[t]] = goals[6 * i:6 * i + 6]
            v.qpos[self.weight[t]] = self.length - goals[6 * i]
            v.qpos[self.pad[t]] = aperture(self.ref_q)
        a = self.floating
        if held and p is not None:
            c, s = math.cos(psi), math.sin(psi)
            x, y = p[0], p[1]
            yaw = psi + p[2]
            v.qpos[a:a + 3] = v.qpos[0] + c * x - s * y, v.qpos[1] + s * x + c * y, model.NECK - p[5]
            v.qpos[a + 3:a + 7] = math.cos(.5 * yaw), 0., 0., math.sin(.5 * yaw)
            v.qpos[a + 7], v.qpos[a + 8] = 0., p[3]
        else:
            v.qpos[a:a + 9] = self.rest["qpos"]
        mj.mj_kinematics(m, v)

    def distance(self, i, j, limit):
        """Box pairs in closed form (``mj_geomDistance`` returned a spurious 0 for a pad 34 mm
        from the wall); every other pair by MuJoCo."""
        m, v = self.m, self.v
        # The fixed geoms are axis aligned: bound the moving one by its sphere first.
        if j in self.aabb:
            if (np.abs(v.geom_xpos[i] - v.geom_xpos[j]) - self.aabb[j] - m.geom_rbound[i]).max() > limit:
                return limit
        elif np.linalg.norm(v.geom_xpos[i] - v.geom_xpos[j]) - m.geom_rbound[i] - m.geom_rbound[j] > limit:
            return limit
        if m.geom_type[i] == mj.mjtGeom.mjGEOM_BOX and m.geom_type[j] == mj.mjtGeom.mjGEOM_BOX:
            return float(exact.box_box(v.geom_xpos[i], v.geom_xmat[i].reshape(3, 3), m.geom_size[i],
                                       v.geom_xpos[j], v.geom_xmat[j].reshape(3, 3), m.geom_size[j]))
        return mj.mj_geomDistance(m, v, i, j, limit, None)

    def worst(self, held, walled=True):
        m, v = self.m, self.v
        best, pair = .05, None
        avoid = [g for g in self.fixed if self.name[g] == "leg" or (walled and self.name[g] == "wall")]
        groups = [(self.robot, self.fixed, True), (self.tool, avoid, held)]
        for A, B, on in groups:
            if not on:
                continue
            for i in A:
                for j in B:
                    if self.name[j] == "rug" and i not in self.wheels:
                        continue
                    d = self.distance(i, j, best)
                    if d < best:
                        best, pair = d, (self.name[i], self.name[j])
        for i in self.robot:
            if i in self.finger:
                continue
            for j in self.tool:
                d = self.distance(i, j, best)
                if d < best:
                    best, pair = d, (self.name[i], self.name[j])
        return best, pair

    def run(self, ref, z, every=.1, need=.008):
        """Smallest predicted clearance over the cycle; ``Refusal`` below ``need`` metres."""
        step = max(1, round(every * RATE))
        self.ref_q = ref.q
        t_grip, t_free = ref.span("pinch")[0], ref.span("release")[1]
        t_wall = ref.span("tilt_back")[0] + 1.5, ref.span("tilt_up")[1] - 1.5
        best, where = .05, None
        for k in range(0, len(ref.goals), step):
            t = k / RATE
            held = t_grip <= t < t_free
            self.set(ref.base[k], ref.goals[k], ref.tool[k], held, z)
            d, pair = self.worst(held, t_wall[0] <= t < t_wall[1])
            if d < best:
                best, where = d, (round(t, 2), ref.names[k], *pair)
        ref.check.update(screen_mm=1000. * best, screen_at=where)
        if best < need:
            raise Refusal(f"predicted clearance {1000. * best:.1f} mm at {where}")
        return best
