"""Kinematics of the AM-ARM200 behind ``rig.api.Kinematics``, and the two jaws it may carry.

Frame: the arm's own base. Origin on the table under the pan axis, z up, the arm reaches along -y at
q = 0. The solver is bimanual-fold's (arm/bf/ik.py) with tighter tolerances: theirs, 0.5 mm, is as large as
the 1 mm steps a controller asks for with ``nudge``.
"""
from dataclasses import dataclass
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from rig import api
from .bf.grasp import TCP_FIXED_JAW
from .bf.ik import ARM_JOINTS, ArmIK, IKConfig, load_planning_limits

HERE = Path(__file__).resolve().parent
MODELS = HERE / "models"
JOINTS = ARM_JOINTS
ROLES = ("pan", "shoulder", "elbow", "wrist_pitch", "wrist_yaw", "wrist_roll")
CONFIG = IKConfig(pos_tol=5e-5, rot_tol=5e-4, max_iters=200)
FACE = .007             # m from the TCP to the fixed finger's grip face, against the closing direction


def frame(approach, closing):
    """R as rig.api wants it: columns approach, closing, width."""
    a, c = np.asarray(approach, dtype=float), np.asarray(closing, dtype=float)
    return np.column_stack([a, c, np.cross(a, c)])


def pointing(heading, tilt, roll=0.):
    """Hand pointing along ``heading`` and down by ``tilt`` (pi/2 = straight down). roll 0: the jaws close
    horizontally, across the heading. roll pi/2: they close upwards, fixed finger below."""
    u = np.array([np.cos(heading), np.sin(heading), 0.])
    a = np.cos(tilt) * u - np.sin(tilt) * np.array([0., 0., 1.])
    side = np.array([-u[1], u[0], 0.])
    up = np.cross(side, a)
    up = up if up[2] >= 0. else -up
    return frame(a, np.cos(roll) * side + np.sin(roll) * up)


class ArmKinematics(api.Kinematics):
    def __init__(self, jaw):
        self.model = mj.MjModel.from_xml_path(str(MODELS / f"{jaw}.xml"))
        self.jaw = jaw_map(jaw, self.model)
        self.solver = ArmIK(self.model, "", tcp=TCP_FIXED_JAW, limits=load_planning_limits(), config=CONFIG)
        self.lower, self.upper = self.solver.lo, self.solver.hi

    def fk(self, q, base_x=0.):
        p, F = self.solver.fk(q)
        return p, F[:, [2, 0, 1]]

    def ik(self, p, R, near, base_x=0.):
        """The solution nearest ``near`` if its descent converges, else the first of 31 fixed restarts. A
        restart may be a different arm shape: check how far it is before moving there."""
        r = self.solver.solve(p, np.asarray(R)[:, [1, 2, 0]], near)
        return r.q, r.success, float(min((r.q - self.lower).min(), (self.upper - r.q).min()))

    def nudge(self, q, d, base_x=0.):
        q = np.asarray(q, dtype=float)
        p, F = self.solver.fk(q)
        goal, ok, *_ = self.solver._run(q, p + np.asarray(d, dtype=float), F)
        return (goal.copy(), True) if ok and np.abs(goal - q).max() < .35 else (q.copy(), False)


@dataclass(frozen=True)
class JawMap:
    """Joint value of servo 7 against jaw opening. Every jaw closes as its joint value rises."""
    joint: tuple        # increasing
    opening: tuple      # m, decreasing

    def to_joint(self, opening):
        return float(np.interp(-opening, -np.array(self.opening), self.joint))

    def to_open(self, joint):
        return float(np.interp(joint, self.joint, self.opening))

    def slope(self, joint):
        """Metres of closing per unit of joint value."""
        a, b = np.array(self.joint), np.array(self.opening)
        k = int(np.clip(np.searchsorted(a, joint) - 1, 0, len(a) - 2))
        return float(-(b[k + 1] - b[k]) / (a[k + 1] - a[k]))


def stock_map(model):
    """Hinged jaw: gap between the fixed grip face and the moving jaw's boxes over the last 21 mm of the
    fixed finger (0.083 to 0.104 m along the approach), from the box model. Measure it on the real jaw."""
    d = mj.MjData(model)
    fixed, moving, joint = model.body("Fixed_Jaw").id, model.body("Moving_Jaw").id, model.joint("gripper")
    geoms = [g for g in range(model.ngeom) if model.geom_bodyid[g] == moving]
    angle, gap = np.arange(-1.2, 1.069, .01), []
    for a in angle:
        d.qpos[joint.qposadr[0]] = a
        mj.mj_kinematics(model, d)
        F, o = d.xmat[fixed].reshape(3, 3), d.xpos[fixed]
        best = np.inf
        for g in geoms:                                             # sample the outline, 1 mm apart
            R, s = F.T @ d.geom_xmat[g].reshape(3, 3), model.geom_size[g]
            c = F.T @ (d.geom_xpos[g] - o)
            u = np.linspace(-1., 1., 97)
            for i, j in ((0, 1), (1, 0), (0, 2), (2, 0), (1, 2), (2, 1)):
                k = 3 - i - j
                for e in (-1., 1.):
                    for f in (-1., 0., 1.):
                        x = np.zeros((97, 3))
                        x[:, i], x[:, j], x[:, k] = u * s[i], e * s[j], f * s[k]
                        x = c + x @ R.T
                        x = x[(x[:, 2] >= .083) & (x[:, 2] <= .104)]
                        if len(x):
                            best = min(best, x[:, 0].min())
        gap.append(best + .010)
    gap = np.array(gap)
    keep = np.isfinite(gap) & (gap > 0.) & (gap < .100)
    a, g = angle[keep], np.minimum.accumulate(gap[keep])
    fall = np.r_[True, np.diff(g) < -1e-6]
    a, g = a[fall], g[fall]
    zero = a[-1] + g[-1] * (a[-1] - a[-6]) / (g[-6] - g[-1])
    return JawMap(tuple(map(float, (*a, zero, zero + .4))), tuple(map(float, (*g, 0., -.4 * (g[-6] - g[-1]) / (a[-1] - a[-6])))))


PARALLEL48 = JawMap((0., .052), (.048, -.004))


def jaw_map(jaw, model=None):
    if jaw == "parallel48":
        return PARALLEL48
    return stock_map(model or mj.MjModel.from_xml_path(str(MODELS / "stock.xml")))


def servos():
    """Full-scale torque per joint, N m, from models/servos.json (datasheet priors)."""
    s = json.loads((MODELS / "servos.json").read_text())
    return {j: s["servos"][k]["derived"]["stall_torque_N_m"] for j, k in s["joint_servo_models"].items() if j != "source"}
