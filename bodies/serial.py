"""Physics of a body whose joints are single bus servos in series (XLeRobot).

The inherited wrist drive, sensor and effort checks are kept. What differs is put in place by ``installed``:

- one ST3215 per joint instead of a geared pair, with the same torque limit per motor and the same fitted losses;
- the gravity term of the joint loop comes from this body's own masses, because every pitch joint carries weight;
- the hand pitch is the sum of three joints, not slot 4, and the axial wrist force is read along the hand;
- there is no lift: a controller that trims slot 0 to feel for a surface gets the same height change from the arm.

Not modelled: the loop rate of their bus, heat, and the flex of printed links. All of these flatter this body.
"""
import contextlib
from dataclasses import replace

import mujoco as mj
import numpy as np

from rig import api, g7 as sim, play
from robot import bus_time, instruments, wrist_load
from robot.pendulum import M1
from robot.rack import NO_LOAD, STALL

from . import arms

try:                            # The compiled stepper notes the inherited functions when it is first loaded, to run in Python where
    from rig import kernel      # one is patched. Loaded inside ``installed``, it would take the patches for the originals.
except ImportError:             # package 1 not merged here
    kernel = None

# A geared pair may give PEAK / 0.6 * EFFICIENCY, because one motor of it can carry 60% of the load. Here one has it all.
TORQUE = wrist_load.PEAK * wrist_load.EFFICIENCY
GAIN = TORQUE * STALL / wrist_load.PEAK             # N m at full voltage, as robot.wrist_drive.install
RATIO = property(lambda plant: np.ones(3))
OWN = dict(ratio=wrist_load.Plant.ratio, home=wrist_load.Plant.home)
LOSSES = dict(armature=M1.inertia, frictionloss=M1.friction, damping=M1.viscous)
_flow, _gravity, _raw, _adjust = wrist_load.flow, instruments.gravity, sim.G7Robot._raw, play.HookPlayer.adjust
_poll = bus_time.Poll.__init__
_model = {}


@contextlib.contextmanager
def reference_gears():
    """The transmission of the reference body, needed while its model is generated."""
    now = {k: wrist_load.Plant.__dict__[k] for k in OWN}
    try:
        for k, value in OWN.items():
            setattr(wrist_load.Plant, k, value)
        yield
    finally:
        for k, value in now.items():
            setattr(wrist_load.Plant, k, value)


def voltage(node):
    """Attributes of a held-voltage servo actuator, in the form robot.wrist_drive expects."""
    node.attrib.update(gainprm=f"{GAIN:.10g}", biastype="affine", biasprm=f"0 0 {-GAIN / NO_LOAD:.10g}", ctrllimited="true",
                       ctrlrange=f"{-wrist_load.ALLOW} {wrist_load.ALLOW}", forcelimited="true",
                       forcerange=f"{-TORQUE:.10g} {TORQUE:.10g}")


def remember(m, names):
    """The nominal model behind the gravity term: the controller knows its own masses, not the article."""
    ids = [m.joint(n).id for n in names]
    _model["now"] = m, mj.MjData(m), m.jnt_qposadr[ids], m.jnt_dofadr[ids], np.zeros(m.nv)


def gravity(d, enc):
    if d.name != "xlerobot":
        return _gravity(d, enc)
    m, v, q, dof, out = _model["now"]
    v.qpos[q] = enc
    mj.mj_kinematics(m, v)
    mj.mj_comPos(m, v)
    mj.mj_comVel(m, v)
    mj.mj_rne(m, v, 0, out)
    return out[dof].copy()


def flow(torque, speed, ratio, share, dt):
    return _flow(torque, speed, ratio, 1., dt)


def poll(self, drive):
    """The bus schedule looks its three slots up by the reference names; the distal joints take those slots in order."""
    names, drive.names = drive.names, [t + k for t in "ab" for k in ("yaw", "pitch", "roll")]
    try:
        _poll(self, drive)
    finally:
        drive.names = names


def hand_pitch(q):
    return q[2] + q[3] + q[4]


def raw(robot):
    out = list(_raw(robot))
    out[3] = np.array([float(f[0]) for f in robot.mon.forces])
    return tuple(out)


def adjust(player, command, reading):
    if player.hook is None:
        return command
    told = replace(reading, q={k: np.r_[q[:4], hand_pitch(q), q[5]] for k, q in reading.q.items()})
    height = {k: float(q[0]) for k, q in command.q.items()}
    out = _adjust(player, command, told)
    for k, q in out.q.items():
        rise, q = q[0] - height[k], np.array(q, dtype=float)
        q[0] = height[k]
        out.q[k] = player.kin[k].nudge(q, (0., 0., rise))[0] if rise else q
    return out


@contextlib.contextmanager
def installed(roles, middle):
    """``middle``: centre of the range of the three distal joints, where their encoders are zeroed."""
    home = property(lambda plant: np.array(middle))
    changes = [(wrist_load.Plant, "ratio", RATIO), (wrist_load.Plant, "home", home), (wrist_load, "flow", flow),
               (bus_time.Poll, "__init__", poll), (instruments, "gravity", gravity), (sim, "ROLES", tuple(roles)), (sim.G7Robot, "_raw", raw),
               (sim.G7Kinematics, "nudge", api.Kinematics.nudge), (play.HookPlayer, "adjust", adjust)]
    old = [(where, name, where.__dict__[name]) for where, name, _ in changes]
    try:
        for where, name, value in changes:
            setattr(where, name, value)
        yield
    finally:
        for where, name, value in old:
            setattr(where, name, value)
        _model.clear()
