"""Kinematics of the AM-ARM200 behind ``rig.api.Kinematics``. The built arm carries its stock hinge jaw; the printed 48 mm
jaw is kept as a finished model that no grasp, prediction or checklist uses.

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
PAN = 1.5
CLOSED = 1.112          # rad where the tips meet. bimanual-fold plans to 1.069 (3.4 mm open); the CAD's stop is at 1.169
# The fixed finger's tip edge from the TCP, along the closing and the approach axis (m), and how far its grip face leans from
# the approach axis (rad): with the hand leaned by this towards the fixed finger the face stands along the approach.
FINGER = {"stock": (-.00696, .01044, .0855), "parallel48": (-.007, .011, 0.)}

# What a rising and a falling joint value does, looking from behind the base along the reaching arm. tests/test_arm.py holds this against the model.
WAYS = {"shoulder_pan": ("swing the whole arm to the right", "swing the whole arm to the left"), "shoulder_lift": ("raise the upper arm", "lower the upper arm"),
        "elbow_flex": ("raise the forearm", "lower the forearm"), "wrist_flex": ("tip the hand down", "tip the hand up"),
        "wrist_yaw_joint": ("swing the hand to the right", "swing the hand to the left"),
        "wrist_roll": ("turn the hand clockwise about its own length", "turn the hand anticlockwise about its own length"), "gripper": ("close the jaw", "open the jaw")}


def frame(approach, closing):
    """R as rig.api wants it: columns approach, closing, width."""
    a, c = np.asarray(approach, dtype=float), np.asarray(closing, dtype=float)
    return np.column_stack([a, c, np.cross(a, c)])


def pointing(heading, tilt, roll=0., lean=0.):
    """Hand pointing along ``heading`` and down by ``tilt`` (pi/2 = straight down). roll 0: the jaws close
    horizontally, across the heading. roll pi/2: they close upwards, fixed finger below. lean: then turned about the
    hinge's direction so that the tips move towards the fixed finger's side."""
    u = np.array([np.cos(heading), np.sin(heading), 0.])
    a = np.cos(tilt) * u - np.sin(tilt) * np.array([0., 0., 1.])
    side = np.array([-u[1], u[0], 0.])
    up = np.cross(side, a)
    up = up if up[2] >= 0. else -up
    c = np.cos(roll) * side + np.sin(roll) * up
    return frame(np.cos(lean) * a - np.sin(lean) * c, np.cos(lean) * c + np.sin(lean) * a)


class ArmKinematics(api.Kinematics):
    def __init__(self, jaw, own=None):
        """own: (6, 2) limits of one built arm, from ``span``; else those of the drawing."""
        self.model = mj.MjModel.from_xml_path(str(MODELS / f"{jaw}.xml"))
        self.jaw, self.finger = jaw_map(jaw), FINGER[jaw]
        self.solver = ArmIK(self.model, "", tcp=TCP_FIXED_JAW, limits=limits() if own is None else np.array(own), config=CONFIG)
        self.lower, self.upper = self.solver.lo, self.solver.hi

    def fk(self, q, base_x=0.):
        p, F = self.solver.fk(q)
        return p, F[:, [2, 0, 1]]

    def ik(self, p, R, near, base_x=0.):
        """The solution nearest ``near`` if its descent converges, else the first of 31 fixed restarts. A
        restart may be a different arm shape: check how far it is before moving there."""
        r = self.solver.solve(p, np.asarray(R)[:, [1, 2, 0]], near)
        return r.q, r.success, float(min((r.q - self.lower).min(), (self.upper - r.q).min()))

    def gravity(self, q, opening=.04):
        """Joint torques that hold the arm still at q, N m, by the model's masses."""
        m, d = self.model, mj.MjData(self.model)
        d.qpos[[m.joint(n).qposadr[0] for n in JOINTS]] = q
        d.qpos[m.joint("gripper").qposadr[0]] = self.jaw.to_joint(opening)
        mj.mj_forward(m, d)
        return d.qfrc_bias[[m.joint(n).dofadr[0] for n in JOINTS]].copy()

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


def stock_map():
    """Hinged jaw: the smaller of the gaps at the tips and 21 mm behind them, from CAD (models/stock_jaw.json), until the
    tips meet. Measure one opening on the real jaw."""
    rows = [r for r in json.loads((MODELS / "stock_jaw.json").read_text())["rows"] if r["joint7_rad"] < CLOSED]
    q, gap = np.array([[r["joint7_rad"], 1e-3 * min(r["tip_gap_mm"], r["gap_21mm_back_mm"])] for r in rows]).T
    end = gap[-1] + (gap[-1] - gap[-2]) / (q[-1] - q[-2]) * (CLOSED - q[-1])
    keep = np.r_[True, np.diff(np.minimum.accumulate(gap)) < 0.]
    return JawMap((*map(float, q[keep]), CLOSED), (*map(float, gap[keep]), float(end)))


def _tips():
    rows = [r for r in json.loads((MODELS / "stock_jaw.json").read_text())["rows"] if r["joint7_rad"] < CLOSED]
    return np.array([[r["joint7_rad"], r["tip_gap_mm"]] for r in rows] + [[CLOSED, 0.]]).T


def tip_gap(joint):
    """Distance of the stock jaw's fingertips in mm at a value of joint 7: what a ruler shows, from CAD."""
    return float(np.interp(joint, *_tips()))


def tip_angle(mm):
    q, gap = _tips()
    return float(np.interp(-mm, -gap, q))


PARALLEL48 = JawMap((0., .052), (.048, -.004))


def jaw_map(jaw):
    return PARALLEL48 if jaw == "parallel48" else stock_map()


def limits():
    """(6, 2) planning limits, rad. Pan stays within 1.5: beyond that the turning link meets the clamps on the base."""
    x = load_planning_limits()
    x[0] = np.clip(x[0], -PAN, PAN)
    return x


# A servo tells its angle on a scale of one turn, 0 to 4095 ticks. How its horn was screwed on decides where that scale ends, and a joint cannot be used
# across the end. SPARE: rad that the goals' trim and the readings' slack need before it. NEED: degrees that the plans for the block and the spoon, the
# touches, the slow motion and the known poses of the joint check use, the wrist roll the shorter way round (tests/test_arm.py holds the plans against it).
TICKS, SPARE = (0, 4095), .05
NEED = dict(shoulder_pan=(-40., 38.), shoulder_lift=(-138., -20.), elbow_flex=(5.5, 139.), wrist_flex=(-27., 83.), wrist_yaw_joint=(-38., 38.), wrist_roll=(-131., 48.))


def scale(joint):
    """(lowest, highest) rad that the servo of this joint of a profile can tell."""
    return tuple(sorted((t - joint["zeroOffsetTicks"]) / (joint["sign"] * joint["ticksPerRadian"]) for t in TICKS))


def _named(profile):
    return {j["jointName"].split("_", 1)[1]: j for j in profile["joints"]}


def span(profile):
    """(6, 2) limits of the arm with this servo profile: those of the drawing, narrowed where a servo's scale ends inside them."""
    x, by = limits(), _named(profile)
    for k, name in enumerate(JOINTS):
        lo, hi = scale(by[name])
        x[k] = max(x[k][0], lo + SPARE), min(x[k][1], hi - SPARE)
    return x


def short(profile):
    """{servo: degrees by which its scale ends inside NEED}. Such an arm can't do the tests."""
    by, out = _named(profile), {}
    for name, (lo, hi) in {**{n: np.radians(v) for n, v in NEED.items()}, "gripper": (0., CLOSED)}.items():
        a, b = scale(by[name])
        miss = max(a + SPARE - lo, hi - b + SPARE)
        if miss > 0.:
            out[by[name]["servoId"]] = round(float(np.degrees(miss)), 1)
    return out


def servos():
    """Full-scale torque per joint, N m, from models/servos.json (datasheet priors)."""
    s = json.loads((MODELS / "servos.json").read_text())
    return {j: s["servos"][k]["derived"]["stall_torque_N_m"] for j, k in s["joint_servo_models"].items() if j != "source"}
