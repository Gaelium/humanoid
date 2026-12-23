"""Physics of a body whose joints are single bus servos in series (XLeRobot).

The inherited wrist drive, sensor and effort checks are kept. What differs is put in place by ``installed``:

- one ST3215 per joint instead of a geared pair, with the same torque limit per motor and the same fitted losses;
- the gravity term of the joint loop comes from this body's own masses, because every pitch joint carries weight.

The arm itself (bodies/arms.py Serial5) says that it has no lift and where the hand axis is; rig/g7.py and rig/play.py ask it.

TORQUE, 1.8 N m, is what one servo may give for a moment here. It is 1.8 times the rated .981 N m that it can hold for long, so a
ratio to TORQUE has to be multiplied by 1.8 to compare a load with the rating.

Not modelled: heat, voltage loss and the flex of printed links. All of these flatter this body. Their loop of 30 Hz is a switch, bodies/own.py.
"""
import contextlib

import mujoco as mj
import numpy as np

from robot import bus_time, instruments, wrist_load
from robot.pendulum import M1
from robot.rack import NO_LOAD, STALL

from . import arms

# A geared pair may give PEAK / 0.6 * EFFICIENCY, because one motor of it can carry 60% of the load. Here one has it all.
TORQUE = wrist_load.PEAK * wrist_load.EFFICIENCY
GAIN = TORQUE * STALL / wrist_load.PEAK             # N m at full voltage, as robot.wrist_drive.install
RATIO = property(lambda plant: np.ones(3))
OWN = dict(ratio=wrist_load.Plant.ratio, home=wrist_load.Plant.home)
LOSSES = dict(armature=M1.inertia, frictionloss=M1.friction, damping=M1.viscous)
_flow, _gravity = wrist_load.flow, instruments.gravity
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


@contextlib.contextmanager
def installed(middle):
    """``middle``: centre of the range of the three distal joints, where their encoders are zeroed."""
    home = property(lambda plant: np.array(middle))
    changes = [(wrist_load.Plant, "ratio", RATIO), (wrist_load.Plant, "home", home), (wrist_load, "flow", flow),
               (bus_time.Poll, "__init__", poll), (instruments, "gravity", gravity)]
    old = [(where, name, where.__dict__[name]) for where, name, _ in changes]
    try:
        for where, name, value in changes:
            setattr(where, name, value)
        yield
    finally:
        for where, name, value in old:
            setattr(where, name, value)
        _model.clear()
