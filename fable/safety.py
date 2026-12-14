"""Simulated contact, stability and detection evidence around people and pets.

Evaluation class M only: mechanics in simulation with known state. Nothing in
this module is a physical measurement, a risk assessment or a certification.
Body-region limits are used as DESIGN TARGETS in the style of ISO/TS 15066
(adult pain-onset thresholds for industrial collaborative robots); they are
not validated for children, frail adults or animals.

Model. The robot is the unchanged integrated G7 machine (``robot.home_room.mobile``
with the registered machine options, ``outboard155``), driven by the Fable joint
servo (``fable.servo``) with the inherited effort limits, setpoint slew limits,
geared wrist drives and series-elastic jaw drive. No room is built.

Probe. A body region is a flat plate of the region stiffness in front of the
region mass (free along the contact normal) or in front of a fixed backing
(clamped). The plate is an MJCF box whose contacts are made *inactive* with
``gap`` so MuJoCo's narrowphase reports the penetration but the soft-constraint
solver adds no compliance of its own; the rig applies ``F = k * depth`` along the
plate normal to the robot body and the opposite force to the probe mass, between
``mj_step1`` and ``mj_step2`` (same step, same positions). That is the two-mass,
one-spring contact model of ISO/TS 15066 Annex A with the robot side replaced
by the full articulated robot and its drives.

Run ``python -m fable.safety --out .local/fable/safety``.
"""
import argparse
import hashlib
import json
import math
import multiprocessing as mp
import os
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from robot import home_layout, home_motion, home_room, instruments
from robot.monitor import Monitor
from robot.wrist_load import on_path

from . import servo as joint_servo
from .program import SPEED_USE

LABEL = dict(evaluation="M (mechanics in simulation, known state)", physical_result=False, certification=False,
             disclaimer="Simulation only. Limits are design targets in the style of ISO/TS 15066 Annex A for "
                        "adults; not a physical result, not a risk assessment, not a certification.")
AXES = ("lift", "shoulder", "elbow", "yaw", "pitch", "roll")
DT = .00025              # integration step of the registered G7 model
RATE = 200.              # outer control and telemetry rate (Design.rate of the machine)
LINK_TICKS = 5           # worst case of the inherited 2..5 tick command link (robot/instruments.py)
TIRE = .60               # tyre friction; the frozen scenes draw 0.42..0.80
BASE_REF = .31           # peak base reference speed of the Fable programs (fable/program.py)
BASE_MAX = 7. * .085     # wheel command clip (7 rad/s) times wheel radius = 0.595 m/s
FABLE = float(SPEED_USE[0])   # 0.80 of the modelled lift, shoulder and elbow speed limits
START = .05              # s of rest before a reference starts
LEAD = .10               # s of cruise before the nominal contact
POST = .65               # s simulated after the nominal contact
CHILD = .5               # judgement: target fraction of the adult limits for small children and pets
RECOVERY = .03           # s, tissue recovery time constant: dissipation on unloading only (assumption)
G = 9.81


# --------------------------------------------------------------------------------------
# Design targets. ISO/TS 15066:2016 Annex A: Table A.2 (maximum quasi-static force and
# pressure; transient contact may reach twice these values; no transient value is given
# for skull/forehead and face) and Table A.3 (effective spring constant, effective mass).
# Quoted from memory, spot-checked against secondary sources (hands 140 N, 75 N/mm,
# 0.6 kg; lower legs 130 N, 60 N/mm). Verify against the standard before any formal use.
# Pressure is the lowest value listed for a site inside the region.
@dataclass(frozen=True)
class Region:
    name: str
    k: float          # N/m
    mass: float       # kg, effective mass of the body region
    force: float      # N, quasi-static
    pressure: float   # N/cm2, quasi-static
    transient: float  # multiplier for contact shorter than 0.5 s

    def limits(self, scale=1.):
        return dict(quasi_static_N=self.force * scale, transient_N=self.force * self.transient * scale,
                    pressure_quasi_static_N_cm2=self.pressure * scale,
                    pressure_transient_N_cm2=self.pressure * self.transient * scale)


REGIONS = {r.name: r for r in (
    Region("skull", 150e3, 4.4, 130., 110., 1.),
    Region("face", 75e3, 4.4, 65., 110., 1.),
    Region("neck", 50e3, 1.2, 150., 140., 2.),
    Region("back_shoulders", 35e3, 40., 210., 160., 2.),
    Region("chest", 25e3, 40., 140., 120., 2.),
    Region("abdomen", 10e3, 40., 110., 140., 2.),
    Region("pelvis", 25e3, 40., 180., 210., 2.),
    Region("upper_arm", 30e3, 3., 150., 190., 2.),
    Region("lower_arm", 40e3, 2., 160., 180., 2.),
    Region("hand", 75e3, .6, 140., 190., 2.),
    Region("thigh_knee", 50e3, 75., 220., 220., 2.),
    Region("lower_leg", 60e3, 75., 130., 210., 2.),
)}
SOURCE = ("ISO/TS 15066:2016 Annex A, Tables A.2 and A.3 (quoted from memory, spot-checked against secondary "
          "sources; adults; design target only)")


def plain(x):
    if isinstance(x, dict):
        return {str(k): plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [plain(v) for v in x]
    if isinstance(x, np.ndarray):
        return plain(x.tolist())
    if isinstance(x, np.generic):
        return plain(x.item())
    if isinstance(x, float):
        return None if not math.isfinite(x) else float(f"{x:.5g}")
    return x


def vec(values):
    return " ".join(f"{float(x):.9g}" for x in values)


# --------------------------------------------------------------------------------------
# Robot model
def config(dt=DT, tire=TIRE):
    """Machine options of the frozen G7 integrated robot without a room (see fable/world.py ``settings``)."""
    return dict(home_layout.machine(), mode="M", seed=1, task="cup", model="home", maneuver="arc",
                load_control=False, neutral=True, dt=dt, swing=True, design="outboard155", short_end="ab",
                low_return=True, room=dict(tire=tire))


def stub():
    """Reset poses for ``home_room.mobile``; the registered machine starts with a 92 mm jaw opening."""
    rows = np.array([[0., 0., *home_motion.stowed().ravel()]])
    return SimpleNamespace(path=SimpleNamespace(values=rows[:, 1:], t=[0.]), gap=.092)


def frame(normal):
    """Rotation with columns (horizontal tangent, second tangent, outward normal)."""
    n = np.asarray(normal, dtype=float)
    n = n / np.linalg.norm(n)
    t1 = np.cross([0., 0., 1.], n)
    if np.linalg.norm(t1) < 1e-6:
        t1 = np.array([1., 0., 0.])
    t1 = t1 / np.linalg.norm(t1)
    return np.stack([t1, np.cross(n, t1), n], axis=1)


class Probe:
    """Flat plate of stiffness ``k`` (N/m) on a free mass (kg, along the normal) or clamped (mass 0)."""

    def __init__(self, name, pos, normal, k, mass=0., half=(.04, .04), depth=.10, drag=0., recovery=RECOVERY):
        self.name, self.k, self.mass, self.half, self.depth, self.drag = name, float(k), float(mass), half, depth, drag
        self.recovery = recovery
        self.pos = np.asarray(pos, dtype=float)
        self.R = frame(normal)
        self.n = self.R[:, 2].copy()

    def xml(self):
        quat = np.zeros(4)
        mj.mju_mat2Quat(quat, self.R.ravel())
        joint = (f'<joint name="{self.name}" type="slide" axis="0 0 1" frictionloss="{self.drag}"/>'
                 if self.mass else "")
        return (f'<body name="{self.name}" pos="{vec(self.pos)}" quat="{vec(quat)}" gravcomp="1">{joint}'
                f'<geom name="{self.name}" type="box" size="{self.half[0]} {self.half[1]} {self.depth / 2}" '
                f'pos="0 0 {-self.depth / 2}" mass="{self.mass or 1.}" gap="1" rgba=".85 .3 .3 .6"/></body>')

    def attach(self, m, steps):
        self.gid = m.geom(self.name).id
        self.bid = m.body(self.name).id
        self.dof = m.joint(self.name).dofadr[0] if self.mass else None
        self.log = np.zeros((steps, 2))
        self.who = np.full(steps, -1)
        self.side = 0
        self.last = self.now = 0.
        self.zero = np.zeros(3)

    def apply(self, m, v, i):
        """Read this step's penetration from the inactive contacts and apply the plate spring."""
        previous, self.last, self.now = self.last, 0., 0.
        if not v.ncon:
            return
        pair = v.contact.geom
        rows = np.flatnonzero((pair == self.gid).any(axis=1))
        if not len(rows):
            return
        origin = v.xpos[self.bid]
        best, deep = None, 0.
        for r in rows:
            second = pair[r, 1] == self.gid
            other = pair[r, 0] if second else pair[r, 1]
            if m.geom_bodyid[other] == 0:
                continue
            normal = v.contact.frame[r, :3] * (1. if second else -1.)   # from the other geom into the plate
            if normal @ self.n > -.7:
                self.side += 1
                continue
            # The contact point is midway between the two surfaces: depth = twice its distance behind the face.
            depth = 2. * ((origin - v.contact.pos[r]) @ self.n)
            if depth > deep:
                best, deep = r, depth
        if best is None:
            return
        self.last = deep
        # Linear spring on loading. On unloading the plate recovers with time constant ``recovery`` so the
        # rebound is dissipative; the loading peak is that of the undamped spring.
        rate = min(0., (deep - previous) / m.opt.timestep)
        force = self.k * max(0., deep + self.recovery * rate)
        other = pair[best, 0] if pair[best, 1] == self.gid else pair[best, 1]
        mj.mj_applyFT(m, v, force * self.n, self.zero, v.contact.pos[best], m.geom_bodyid[other], v.qfrc_applied)
        if self.dof is not None:
            v.qfrc_applied[self.dof] -= force
        self.log[i] = force, deep
        self.who[i] = other
        self.now = force


class Watch:
    """Ground truth only: native contact force of the robot (and of the floor) on a set of geoms."""

    def __init__(self, names):
        self.names = names

    def attach(self, m, robot, steps):
        self.ids = {m.geom(n).id for n in self.names}
        self.robot = robot
        self.floor = m.geom("floor").id
        self.log = np.zeros((steps, 6))   # robot force xyz, floor force xyz on the watched geoms
        self.wrench = np.zeros(6)
        self.parts = {}

    def sample(self, m, v, i):
        for r in range(v.ncon):
            a, b = v.contact.geom[r]
            if a in self.ids:
                mine, other, sign = a, b, -1.
            elif b in self.ids:
                mine, other, sign = b, a, 1.
            else:
                continue
            if v.contact.efc_address[r] < 0:
                continue
            mj.mj_contactForce(m, v, r, self.wrench)
            force = sign * (v.contact.frame[r].reshape(3, 3).T @ self.wrench[:3])
            if other in self.robot:
                self.log[i, :3] += force
                size = float(np.linalg.norm(force))
                if size > self.parts.get(other, 0.):
                    self.parts[other] = size
            elif other == self.floor:
                self.log[i, 3:] += force


class Sense:
    """Deployable signals sampled at the control rate. No simulator contact force enters here.

    Encoders use the inherited resolutions (``robot.instruments.Sensors``: 12 bit over 0.1 m of lift and
    over one turn of each joint, wrist counted at the motor). Drive effort stands for motor current:
    the applied actuator effort quantized to 1 % of the modelled peak (assumption, no noise). Wheel
    encoders 12 bit per turn, speed from a 5 tick difference. Pad strips are the inherited binary touch
    channel (any contact of a pad, strip or nose geom with something that is not the robot).
    """
    WINDOW = 5

    def __init__(self, rig):
        s, m = rig.servo, rig.m
        self.s, self.m = s, m
        res = np.tile([.1 / 4096, *([math.tau / 4096] * 3), .6 * math.tau / 4096, math.tau / 4096], s.n)
        if s.wrist_clock:
            res[s.wrist_index] = math.tau / 4096 / s.wrist_ratio
        self.res = res
        self.lsb = .01 * s.limit
        self.wq = m.jnt_qposadr[m.actuator_trnid[s.wheel, 0]]
        self.wlsb = .01 * m.actuator_forcerange[s.wheel, 1]
        self.count = math.tau / 4096
        self.hist = deque(maxlen=self.WINDOW + 1)
        self.robot = rig.robot
        self.pads = [{i for i in range(m.ngeom) if m.geom(i).name[:1] == tag and m.geom(i).name[1:2] in "lr"
                      and m.geom(i).name[2:] in ("pad", "strip", "nose")} for tag in "ab"]
        joints = [t + a for t in "ab" for a in AXES]
        self.names = ([j + ".follow" for j in joints] + [j + ".effort" for j in joints] +
                      ["left.odo", "right.odo", "left.effort", "right.effort", "a.strip", "b.strip"])
        self.lsbs = np.r_[res, self.lsb, [self.count * RATE / self.WINDOW] * 2, self.wlsb, 0., 0.]
        self.enc = s.v.qpos[s.q].copy()

    def read(self):
        s, v = self.s, self.s.v
        self.enc = np.rint(v.qpos[s.q] / self.res) * self.res
        follow = np.abs(s.raw - self.enc)
        effort = np.abs(np.rint(v.actuator_force[s.ids] / self.lsb) * self.lsb)
        self.hist.append(np.rint(v.qpos[self.wq] / self.count) * self.count)
        speed = (self.hist[-1] - self.hist[0]) * RATE / max(1, len(self.hist) - 1)
        odo = np.abs(v.ctrl[s.wheel] - speed)
        drive = np.abs(np.rint(v.actuator_force[s.wheel] / self.wlsb) * self.wlsb)
        strips = [0., 0.]
        if v.ncon:
            for a, b in v.contact.geom:
                for k, pads in enumerate(self.pads):
                    if (a in pads and b not in self.robot) or (b in pads and a not in self.robot):
                        strips[k] = 1.
        return np.r_[follow, effort, odo, drive, strips]

    def thresholds(self, baseline):
        """No alarm on the contact-free motion with 25 % margin plus two counts; strips are binary."""
        out = 1.25 * baseline.max(axis=0) + 2. * self.lsbs
        out[-2:] = .5
        return out


def ramp(t, t_acc):
    """Distance in cruise-seconds and speed fraction of a quintic blend from rest to cruise."""
    if t <= 0.:
        return 0., 0.
    u = t / t_acc
    if u >= 1.:
        return .5 * t_acc + (t - t_acc), 1.
    return t_acc * u ** 4 * (2.5 - 3. * u + u * u), u ** 3 * (10. - 15. * u + 6. * u * u)


class Motion:
    """Reference that accelerates to constant joint rates and base speed and keeps going.

    ``react`` implements the protective stop: the setpoint is reset to the measured position and
    retreats along the incoming direction for ``retreat`` seconds of cruise, jaws open.
    """

    def __init__(self, q0, rate=None, base=0., x0=0., t_acc=.5, grip=(None,) * 4, opened=.046, retreat=.25,
                 stop=None):
        self.q0 = np.array(q0, dtype=float).ravel()
        self.rate = np.zeros(12) if rate is None else np.asarray(rate, dtype=float).ravel()
        self.base, self.x0, self.t_acc = base, x0, t_acc
        self.grip, self.opened, self.retreat = grip, opened, retreat
        self.stop = stop            # time at which the base reference is replaced by a zero speed command
        self.reacted = None

    def react(self, t, q, x):
        self.reacted = (t, np.array(q), float(x))

    def at(self, t, x):
        if self.reacted is not None:
            t0, q, x0 = self.reacted
            back = min(t - t0, self.retreat)
            speed = -self.base if t - t0 < self.retreat else 0.
            return q - self.rate * back, x0 - self.base * back, speed, (None,) * 4
        if self.stop is not None and t >= self.stop:
            return self.q0, x, 0., self.grip
        s, ds = ramp(t - START, self.t_acc)
        return self.q0 + self.rate * s, self.x0 + self.base * s, self.base * ds, self.grip


class Rig:
    def __init__(self, probes=(), pose=None, base=(0., 0.), dt=DT, tire=TIRE, extra="", jaw=None, slope=None,
                 watch=(), exclude=None):
        self.c = c = config(dt, tire)
        self.dt = dt
        b = home_room.mobile(c, stub())
        b.bodies.extend(p.xml() for p in probes)
        if extra:
            b.bodies.append(extra)
        if exclude:
            b.pairs.append(f'<exclude body1="{exclude[0]}" body2="{exclude[1]}"/>')
        self.b = b
        self.m, self.v, self.xml = m, v, _ = b.create()
        self.probes, self.watch = list(probes), list(watch)
        if slope is not None:
            # A tilted floor is equivalent to tilted gravity: (angle in degrees, downhill direction xy).
            angle, (ux, uy) = math.radians(slope[0]), slope[1]
            m.opt.gravity[:] = G * math.sin(angle) * ux, G * math.sin(angle) * uy, -G * math.cos(angle)
        self.stow = np.array([[v.joint(t + a).qpos[0] for a in AXES] for t in "ab"])
        if jaw is not None:
            # Half opening of hand a (m): both slides and the shaft of the series drive (10 mm pinion).
            from robot.rack import RADIUS
            v.joint("al").qpos[0] = v.joint("ar").qpos[0] = jaw
            v.joint("ainput").qpos[0] = jaw / RADIUS
        self.set_pose(self.stow if pose is None else pose, base)
        self.servo = joint_servo.loop(b, m, v, c)
        self.mon = Monitor(b, m, v, self.servo)
        self.checks = {}
        self.guides = self.mon.center_recorder(self.checks)
        root = m.body("base").id
        self.robot = {i for i in range(m.ngeom) if m.body_rootid[m.geom_bodyid[i]] == root}
        self.base_id = root
        self.mass = float(m.body_subtreemass[root])

    def set_pose(self, q, base=(0., 0.)):
        m, v, b = self.m, self.v, self.b
        q = np.asarray(q, dtype=float).reshape(2, 6)
        length = 1.44 if b.low_return else 1.63
        for i, tag in enumerate("ab"):
            for j, axis in enumerate(AXES):
                lo, hi = m.joint(tag + axis).range
                if not lo - 1e-9 <= q[i, j] <= hi + 1e-9:
                    raise ValueError(f"{tag}{axis}={q[i, j]:.4f} outside [{lo:.4f}, {hi:.4f}]")
                v.joint(tag + axis).qpos[0] = q[i, j]
            v.joint(tag + "weight").qpos[0] = length - q[i, 0]
        v.qpos[:2] = base
        for name in b.names:
            if name not in b.wrist_tuning:
                v.actuator(name).ctrl[0] = v.joint(name).qpos[0]
        v.qvel[:] = 0.
        mj.mj_forward(m, v)

    def tilt(self):
        return math.degrees(math.acos(min(1., self.v.xmat[self.base_id][8])))

    def run(self, motion, duration, thresholds=None, react=False, pull=None, hook=None, signals=None,
            switch=None):
        """Simulate. ``signals``: names allowed to trigger the reaction (default: every deployable signal).

        ``switch=(stiffness, travel)`` models a proposed bumper or cover switch: a binary channel that closes
        when the cover compression (probe force / cover stiffness) reaches ``travel``.
        """
        m, v, s, dt = self.m, self.v, self.servo, self.dt
        steps = round(duration / dt)
        wrist = on_path(s, self.c, steps, lambda t: "safety")
        sense = Sense(self)
        for p in self.probes:
            p.attach(m, steps)
        for w in self.watch:
            w.attach(m, self.robot, steps)
        ticks = int(duration * RATE) + 2
        sig = np.zeros((ticks, len(sense.names)))
        trace = np.zeros((ticks, 14))
        loads = np.zeros(3)
        ground = [m.geom(n).id for n in ("lefttire", "righttire", "caster")]
        radius = m.geom_size[ground, 0]
        allowed = None if signals is None else np.array([n in signals for n in sense.names])
        detect, t_react, k = {}, None, 0
        x_home = float(v.qpos[0])
        for i in range(steps):
            t = i * dt
            if t + 1e-7 >= s.next:
                if not np.isfinite(v.qpos).all():
                    raise ArithmeticError(f"unstable at {t:.4f} s")
                value = sense.read()
                sig[k] = value
                if thresholds is not None:
                    hits = value > thresholds
                    for j in np.flatnonzero(hits):
                        detect.setdefault(sense.names[j], t)
                    if react and t_react is None and (hits if allowed is None else hits & allowed).any():
                        t_react = t + LINK_TICKS / RATE
                if switch is not None and self.probes[0].now >= switch[0] * switch[1]:
                    detect.setdefault("cover.switch", t)
                    if react and t_react is None:
                        t_react = t + LINK_TICKS / RATE
                if t_react is not None and motion.reacted is None and t + 1e-7 >= t_react:
                    motion.react(t, sense.enc, v.qpos[0])
                    s.raw[:] = sense.enc
                    s.cmd[:] = sense.enc
                if hook is not None:
                    hook(t, self, motion)
                goals, bx, bv, grip = motion.at(t, float(v.qpos[0]))
                s.drive(goals, bx, bv, close=instruments.Jaws(motion.opened, force=grip))
                # Ground truth only. Loads are low-passed over 50 ms like the inherited monitor.
                loads += (self.mon.support_loads() - loads) * (.1 if k else 1.)
                up = 1000. * (v.geom_xpos[ground, 2] - radius)
                trace[k] = (t, v.qpos[0], v.qpos[1], v.qvel[0], self.tilt(), *loads, v.qpos[s.q[0]],
                            v.qpos[s.q[4]], 2. * math.atan2(v.qpos[6], v.qpos[3]), v.qpos[2], up[2], up[:2].max())
                k += 1
            self.guides.before()
            wrist.drive.update(i)
            v.qfrc_applied[:] = 0.
            if pull is not None:
                pull(t, m, v)
            mj.mj_step1(m, v)
            for p in self.probes:
                p.apply(m, v, i)
            mj.mj_step2(m, v)
            for w in self.watch:
                w.sample(m, v, i)
            wrist.sample()
            self.guides.observe(t)
        return SimpleNamespace(sig=sig[:k], trace=trace[:k], names=sense.names, sense=sense, detect=detect,
                               reacted=None if motion.reacted is None else motion.reacted[0], x_home=x_home,
                               steps=steps)


# --------------------------------------------------------------------------------------
# Geometry helpers on a kinematic copy of the robot
def extent(m, v, gid, d):
    """Distance from a geom centre to its supporting plane along the unit world direction ``d``."""
    kind, size = int(m.geom_type[gid]), m.geom_size[gid]
    local = v.geom_xmat[gid].reshape(3, 3).T @ d
    if kind == int(mj.mjtGeom.mjGEOM_BOX):
        return float(np.abs(local) @ size)
    if kind == int(mj.mjtGeom.mjGEOM_SPHERE):
        return float(size[0])
    if kind == int(mj.mjtGeom.mjGEOM_CAPSULE):
        return float(size[0] + abs(local[2]) * size[1])
    if kind == int(mj.mjtGeom.mjGEOM_CYLINDER):
        return float(size[0] * math.hypot(local[0], local[1]) + abs(local[2]) * size[1])
    raise ValueError("unsupported geom type")


class Kin:
    _cache = None

    @classmethod
    def get(cls):
        if cls._cache is None:
            cls._cache = cls()
        return cls._cache

    def __init__(self):
        self.rig = Rig()
        self.m, self.v = self.rig.m, self.rig.v
        self.stow = self.rig.stow.copy()

    def place(self, q, x=0.):
        self.rig.set_pose(q, (x, 0.))

    def lead(self, q, rate, base, target, along=0.):
        """Point of ``target`` that leads the motion at configuration ``q`` and its unit velocity."""
        m, v = self.m, self.v
        gid = m.geom(target).id
        eps = 1e-3
        local = np.array([0., 0., along])
        d = None
        for _ in range(3):
            self.place(q + eps * rate, eps * base)
            ahead = v.geom_xpos[gid] + v.geom_xmat[gid].reshape(3, 3) @ local
            self.place(q)
            R = v.geom_xmat[gid].reshape(3, 3)
            here = v.geom_xpos[gid] + R @ local
            d = (ahead - here) / np.linalg.norm(ahead - here)
            centre = v.geom_xpos[gid] + R @ [0., 0., along]
            point = centre + extent(m, v, gid, d) * d
            local = R.T @ (point - v.geom_xpos[gid])
        return point, d

    def gap(self, a, b):
        fromto = np.zeros(6)
        return float(mj.mj_geomDistance(self.m, self.v, self.m.geom(a).id, self.m.geom(b).id, 1., fromto))


# --------------------------------------------------------------------------------------
# Contact families (experiment 1)
@dataclass(frozen=True)
class Family:
    part: str            # description of the robot part that touches
    target: str          # geom that leads the motion
    q: tuple             # arm a joint values at the nominal contact (arm b stays stowed); None = stow
    rate: tuple          # arm a joint rates at speed fraction 1 (modelled limits)
    base: float = 0.     # base speed at speed fraction 1
    t_acc: float = .5
    half: tuple = (.04, .04)
    depth: float = .10
    along: float = 0.
    feature: tuple = ("flat", 16e-4)   # ("flat", m2) | ("cyl", radius, length) | ("sphere", radius)
    unit: str = "rad/s"
    axis: int = 1        # index of the governing joint rate for the speed report


W = 1.8                  # modelled shoulder and elbow speed limit, rad/s
FAMILIES = dict(
    hand_sweep=Family("hand side (jaw carrier end, 34 x 52 mm flat), shoulder sweep, arm straight",
                      "acarrier", (1.0, .45, -.05, 0., 0., 0.), (0., -W, 0., 0., 0., 0.),
                      feature=("flat", .0342 * .052)),
    hand_whip=Family("hand side, shoulder and elbow sweeping together", "acarrier",
                     (1.0, .45, -.05, 0., 0., 0.), (0., -W, -W, 0., 0., 0.), feature=("flat", .0342 * .052)),
    forearm_sweep=Family("forearm tube (46 mm), shoulder sweep, arm straight", "afore",
                         (1.0, .45, -.05, 0., 0., 0.), (0., -W, 0., 0., 0., 0.), half=(.03, .03),
                         feature=("cyl", .023, .06)),
    fingertip_reach=Family("one fingertip nose (R2 x 64 mm), straight reach forward", "alnose",
                           (1.0, 1.0, -2.0, 1.0, 0., 0.), (0., -.5 * W, W, -.5 * W, 0., 0.), half=(.03, .035),
                           feature=("cyl", .002, .064), axis=2),
    mast_pinch=Family("upper arm closing on its mast, 90 mm from the shoulder axis", "aupper",
                      (1.0, 2.35, -1.5, 0., 0., 0.), (0., W, 0., 0., 0., 0.), half=(.02, .03), depth=.03,
                      along=.09 - .1825, feature=("cyl", .026, .04)),
    lift_down_tip=Family("fingertip nose descending (hand pointing down) onto a worktop", "alnose",
                         (1.10, .3, -1.2, .9, math.pi / 2., 0.), (-.18, 0., 0., 0., 0., 0.), t_acc=.3,
                         half=(.03, .03), depth=.02, feature=("cyl", .002, .06), unit="m/s", axis=0),
    lift_down_upper=Family("upper arm tube descending onto the base deck", "aupper",
                           (.289, -1.0, 1.0, 0., 0., 0.), (-.18, 0., 0., 0., 0., 0.), t_acc=.3, half=(.03, .03),
                           depth=.04, feature=("cyl", .026, .06), unit="m/s", axis=0),
    lift_up_case=Family("forearm servo case top rising under an overhang", "ayawcase",
                        (.75, .3, -1.0, .7, 0., 0.), (.18, 0., 0., 0., 0., 0.), t_acc=.3, half=(.03, .03),
                        depth=.04, feature=("flat", .06 * .06), unit="m/s", axis=0),
    base_box=Family("chassis front face at 0.10..0.20 m height", "box", None, (0.,) * 6, base=BASE_MAX, t_acc=1.0,
                    half=(.05, .05), feature=("flat", .10 * .10), unit="m/s"),
    base_tire=Family("front of a drive tyre (modelled as an 85 mm sphere)", "lefttire", None, (0.,) * 6,
                     base=BASE_MAX, t_acc=1.0, half=(.05, .05), feature=("sphere", .085), unit="m/s"),
)


def area(feature, depth):
    """Contact patch (m2) of a rigid feature pressed ``depth`` into a conforming flat surface."""
    kind = feature[0]
    if kind == "flat":
        return feature[1]
    r = feature[1]
    chord = r * r if depth >= r else max(0., 2. * r * depth - depth * depth)
    if kind == "cyl":
        return feature[2] * 2. * math.sqrt(chord)
    return math.pi * chord


def series(k, pad):
    return k if not pad else k * pad / (k + pad)


def contact_setup(spec):
    fam = FAMILIES[spec["family"]]
    region = REGIONS[spec["region"]]
    f = spec["f"]
    kin = Kin.get()
    q = kin.stow.copy()
    if fam.q is not None:
        q[0] = fam.q
    rate = np.zeros((2, 6))
    rate[0] = np.array(fam.rate) * f
    base = fam.base * f
    point, d = kin.lead(q, rate, base, fam.target, fam.along)
    cruise = .5 * fam.t_acc + LEAD
    q0, x0 = q - rate * cruise, -base * cruise
    k = series(spec.get("k", region.k), spec.get("pad_k"))
    mass = 0. if spec["clamp"] else spec.get("mass", region.mass)
    probe = Probe("probe", point, -d, k, mass, fam.half, fam.depth, spec.get("drag", 0.),
                  spec.get("recovery", RECOVERY))
    motion = Motion(q0, rate, base, x0, fam.t_acc)
    duration = START + fam.t_acc + LEAD + spec.get("post", POST)
    return fam, region, probe, q0, x0, motion, duration


def measure(probe, dt, feature, names):
    """Peak in the first 0.5 s of contact, sustained level 0.5..0.6 s after onset, pressure proxy."""
    force, depth, k = probe.log[:, 0], probe.log[:, 1], probe.k
    hit = np.flatnonzero(force > 1.)
    if not len(hit):
        return dict(contact=False, peak_N=0., sustained_N=0., pressure_peak_N_cm2=0., pressure_sustained_N_cm2=0.)
    i0 = int(hit[0])
    half = round(.5 / dt)
    first = force[i0:i0 + half]
    ip = int(first.argmax())
    late = force[i0 + half:i0 + half + round(.1 / dt)]
    sustained = float(late.mean()) if len(late) else float("nan")
    n = min(3, len(depth) - i0 - 1)
    patch = area(feature, depth[i0 + ip])
    gone = np.flatnonzero(first < 1.)
    episode = first[:gone[0]] if len(gone) else first
    out = dict(contact=True, onset_s=i0 * dt, peak_N=float(first.max()), peak_after_ms=1000. * ip * dt,
               first_impact_peak_N=float(episode.max()), first_impact_ms=1000. * dt * len(episode),
               first_part=names(int(probe.who[i0])), peak_part=names(int(probe.who[i0 + ip])),
               depth_peak_mm=1000. * float(depth[i0 + ip]),
               contact_speed_m_s=float((depth[i0 + n] - depth[i0]) / (n * dt)) if n else 0.,
               sustained_N=sustained, impulse_Ns=float(force.sum() * dt),
               over_1N_ms=1000. * dt * float((force > 1.).sum()),
               pressure_peak_N_cm2=float(first.max()) / (patch * 1e4) if patch > 0. else float("inf"))
    if len(late) and sustained > 1.:
        out["pressure_sustained_N_cm2"] = sustained / (area(feature, sustained / k) * 1e4)
    else:
        out["pressure_sustained_N_cm2"] = 0.
    return out


def verdict(row, region, scale=1.):
    lim = region.limits(scale)
    row.update(limit_transient_N=lim["transient_N"], limit_quasi_static_N=lim["quasi_static_N"],
               limit_pressure_transient_N_cm2=lim["pressure_transient_N_cm2"],
               limit_pressure_quasi_static_N_cm2=lim["pressure_quasi_static_N_cm2"])
    ratios = [row["peak_N"] / lim["transient_N"]]
    area_ratios = [row["pressure_peak_N_cm2"] / lim["pressure_transient_N_cm2"]]
    if row.get("sustained_N") is not None and math.isfinite(row.get("sustained_N", 0.)):
        ratios.append(row["sustained_N"] / lim["quasi_static_N"])
        area_ratios.append(row["pressure_sustained_N_cm2"] / lim["pressure_quasi_static_N_cm2"])
    row.update(force_ratio=max(ratios), pressure_ratio=max(area_ratios), pass_force=max(ratios) <= 1.,
               pass_pressure=max(area_ratios) <= 1., sustained_ratio=ratios[-1] if len(ratios) > 1 else 0.)
    row["pass"] = bool(row["pass_force"] and row["pass_pressure"])
    return row


def contact_run(spec):
    """One contact of experiment 1 (also used with padding and with the protective stop)."""
    fam, region, probe, q0, x0, motion, duration = contact_setup(spec)
    dt = spec.get("dt", DT)
    rig = Rig([probe], q0, (x0, 0.), dt, tire=spec.get("tire", TIRE))
    for name, (lo, hi) in (spec.get("limits") or {}).items():
        # Controller-side effort limit of a zone (the mechanical model is unchanged).
        rig.m.actuator_forcerange[rig.m.actuator(name).id] = lo, hi
    switch = (spec["pad_k"], spec["switch"]) if spec.get("switch") else None
    out = rig.run(motion, duration, thresholds=spec.get("thresholds"), react=spec.get("react", False),
                  signals=spec.get("signals"), switch=switch)
    cruise = abs(fam.base * spec["f"]) if fam.base else abs(fam.rate[fam.axis] * spec["f"])
    row = dict(experiment=spec.get("experiment", "1"), family=spec["family"], part=fam.part,
               region=spec["region"], mode="clamped" if spec["clamp"] else "free", speed_fraction=spec["f"],
               commanded_cruise=cruise, cruise_unit=fam.unit, k_N_per_mm=probe.k / 1000.,
               probe_mass_kg=probe.mass or None, dt_s=dt, pad_k_N_per_mm=(spec.get("pad_k") or 0.) / 1000. or None,
               side_contacts=probe.side, label=spec.get("label"), first_part=None, peak_part=None)
    row.update(measure(probe, dt, fam.feature, lambda g: rig.m.geom(g).name))
    if spec.get("pad_k") and row["contact"]:
        row["pad_stroke_mm"] = 1000. * row["peak_N"] / spec["pad_k"]
    if spec.get("limits"):
        row["effort_limits"] = spec["limits"]
    if switch:
        t = out.detect.get("cover.switch")
        row.update(switch_travel_mm=1000. * spec["switch"], stopped=out.reacted is not None,
                   switch_latency_ms=None if t is None or not row["contact"] else 1000. * (t - row["onset_s"]))
    verdict(row, region, spec.get("scale", 1.))
    return row, out, rig, probe


def contact_row(spec):
    return contact_run(spec)[0]


# --------------------------------------------------------------------------------------
# Experiment 1 (iv): jaws on a finger
def grip_run(spec):
    """Pads closing on a clamped 16 mm finger across the pad face or across the fingertip noses."""
    from robot.series import CTRL
    kin = Kin.get()
    q = kin.stow.copy()
    q[0] = (1.0, .3, -1.0, .7, 0., 0.)
    kin.place(q)
    m, v = kin.m, kin.v
    site = "alnose" if spec["where"] == "nose" else "alpad"
    centre = .5 * (v.geom_xpos[m.geom(site).id] + v.geom_xpos[m.geom(site.replace("al", "ar")).id])
    axis = v.xmat[m.body("alfinger").id].reshape(3, 3)[:, 1]      # closing axis of the hand
    width, k = spec.get("width", .016), REGIONS["hand"].k
    probes = [Probe(f"finger{j}", centre + sign * .5 * width * axis, sign * axis, k, 0., (.008, .03), .5 * width)
              for j, sign in enumerate((1., -1.))]
    dt = spec.get("dt", DT)
    rig = Rig(probes, q, dt=dt, jaw=.5 * width + .008)
    force = spec["force"]
    motion = Motion(q, grip=(-force, -force, None, None), opened=.5 * width + .008)
    fault = spec.get("fault")
    reader = rig.guides.audit.tags["a"]

    def hook(t, rig, motion):
        if fault and t >= .9 and "duty" not in reader.loop.__dict__:
            # Fault case: the jaw regulator is bypassed and the shaft gets the full permitted closing duty.
            reader.loop.duty = lambda theta: -CTRL

    out = rig.run(motion, spec.get("duration", 1.9), hook=hook if fault else None)
    forces = np.stack([p.log[:, 0] for p in probes], axis=1)
    worst = forces.max(axis=1)
    hit = np.flatnonzero(worst > .5)
    feature = ("flat", .016 * .044) if spec["where"] == "pad" else ("cyl", .002, spec.get("across", .016))
    row = dict(experiment="1iv", family="grip", part=f"jaw pads on a {1000 * width:.0f} mm finger at the "
               + ("fingertip noses (R2)" if spec["where"] == "nose" else "pad faces"), region="hand",
               mode="clamped between the jaws", command_N_per_jaw=force, fault=bool(fault), dt_s=dt,
               k_N_per_mm=k / 1000., contact=bool(len(hit)))
    if len(hit):
        i0 = int(hit[0])
        late = worst[-round(.2 / dt):]
        peak = float(worst.max())
        patch = area(feature, peak / k)
        row.update(onset_s=i0 * dt, peak_N=peak, sustained_N=float(late.mean()),
                   closing_speed_mm_s=rig.checks["jaw_drive"]["a"]["closing_mm_s"],
                   shaft_peak_Nm=rig.checks["jaw_drive"]["a"]["peak_Nm"],
                   spring_peak_N=rig.checks["jaw_drive"]["a"]["peak_N"],
                   pressure_peak_N_cm2=peak / (patch * 1e4),
                   pressure_sustained_N_cm2=float(late.mean()) / (area(feature, float(late.mean()) / k) * 1e4),
                   contact_area_cm2=patch * 1e4)
        verdict(row, REGIONS["hand"], spec.get("scale", 1.))
        strip = out.sig[:, out.names.index("a.strip")]
        touched = np.flatnonzero(strip > .5)
        row["strip_latency_ms"] = 1000. * (touched[0] / RATE - i0 * dt) if len(touched) else None
    return row


# --------------------------------------------------------------------------------------
# Experiment 2: bodies on the floor in the base path (native MuJoCo contact)
def floor_body(name, kind, x, y, radius, half, mass, fixed, axis="y", mu=.6):
    a = (0., half, 0.) if axis == "y" else (half, 0., 0.)
    joint = "" if fixed else "<freejoint/>"
    return (f'<body name="{name}" pos="{x} {y} {radius}">{joint}'
            f'<geom name="{name}" type="{kind}" fromto="{vec([-a[0], -a[1], 0., a[0], a[1], 0.])}" '
            f'size="{radius}" mass="{mass}" friction="{mu} .005 .0001" rgba=".8 .5 .3 1"/></body>')


BODIES = dict(
    cat_across=dict(kind="capsule", radius=.06, half=.15, mass=3., y=0., axis="y",
                    label="cat proxy 3 kg, 120 mm thick, lying across the path"),
    cat_wheel=dict(kind="capsule", radius=.06, half=.15, mass=3., y=.215, axis="x",
                   label="cat proxy 3 kg, 120 mm thick, lying along the path in front of a wheel"),
    kitten_across=dict(kind="capsule", radius=.04, half=.10, mass=1., y=0., axis="y",
                       label="small animal proxy 1 kg, 80 mm thick (below the 83 mm chassis clearance)"),
    toddler_across=dict(kind="capsule", radius=.09, half=.15, mass=10., y=0., axis="y",
                        label="toddler torso proxy 10 kg, 180 mm thick, lying across the path"),
    toddler_wheel=dict(kind="capsule", radius=.09, half=.15, mass=10., y=.215, axis="x",
                       label="toddler torso proxy 10 kg lying along the path in front of a wheel"),
)


def push_run(spec):
    """Base drives into a free body lying on the floor."""
    d = BODIES[spec["body"]]
    speed = spec["speed"]
    dt = spec.get("dt", DT)
    cruise = .5 * 1.0 + LEAD
    gap = .245 + d["radius"] + (d["half"] if d["axis"] == "x" else 0.)
    xml = floor_body("pet", d["kind"], gap, d["y"], d["radius"], d["half"], d["mass"], False, d["axis"],
                     spec.get("mu", .6))
    watch = Watch(["pet"])
    x0 = -speed * cruise
    rig = Rig(base=(x0, 0.), dt=dt, extra=xml, watch=[watch], tire=spec.get("tire", TIRE))
    out = rig.run(Motion(rig.stow, base=speed, x0=x0, t_acc=1.0), START + 1.0 + LEAD + spec.get("post", 1.6))
    v = rig.v
    log = watch.log
    horizontal = np.hypot(log[:, 0], log[:, 1])
    hit = np.flatnonzero(horizontal > 1.)
    pet = v.body("pet")
    front = v.qpos[0] + .231
    row = dict(experiment="2", kind="push", body=d["label"], body_key=spec["body"], speed_m_s=speed, mass_kg=d["mass"],
               floor_mu=spec.get("mu", .6), friction_force_N=spec.get("mu", .6) * d["mass"] * G, dt_s=dt,
               contact=bool(len(hit)), contact_model="native MuJoCo soft contact (solref 5 ms), rigid body")
    if len(hit):
        i0 = int(hit[0])
        n = round(.02 / dt)
        smooth = np.convolve(horizontal, np.ones(n) / n, mode="valid")
        down = np.convolve(np.maximum(0., -log[:, 2]), np.ones(n) / n, mode="valid")
        row.update(mean_push_N=float(horizontal[i0:].mean()), peak_push_20ms_mean_N=float(smooth.max()),
                   peak_down_20ms_mean_N=float(down.max()),
                   force_note="rigid body on rigid tyre: mean push and outcome are meaningful, peaks are not "
                              "tissue forces (see the probe-model impact rows)",
                   body_travel_m=float(pet.xpos[0] - gap), body_lift_mm=1000. * float(pet.xpos[2] - d["radius"]),
                   body_ahead_of_chassis_front_m=float(pet.xpos[0] - d["radius"] * (d["axis"] == "y") - front),
                   robot_speed_end_m_s=float(v.qvel[0]), robot_tilt_peak_deg=float(out.trace[:, 4].max()),
                   wheel_lift_mm=float(out.trace[:, 13].max()), caster_lift_mm=float(out.trace[:, 12].max()),
                   parts=[rig.m.geom(g).name for g in sorted(watch.parts, key=watch.parts.get, reverse=True)][:3])
        under = row["body_ahead_of_chassis_front_m"] < -.02
        row["outcome"] = "under or wedged below the chassis" if under else (
            "a wheel climbs onto it" if row["wheel_lift_mm"] > 8. else "pushed ahead")
    return row


def over_run(spec):
    """Base drives a wheel or the caster over a limb-like cylinder lying across its path.

    The cylinder is held in place (a trapped tail, paw, hand or foot) on a vertical spring of the hand
    stiffness, so the spring force is the crush force between wheel and floor. It does not touch the floor.
    """
    radius, speed, dt = spec["radius"], spec["speed"], spec.get("dt", DT)
    path = dict(wheel=.215, caster=0.)[spec["path"]]
    cruise = .5 * 1.0 + LEAD
    lead = .245 if spec["path"] == "wheel" else -.21 + .052
    xo = lead + radius + .01
    k, mass = REGIONS["hand"].k, .2
    damping = 2. * .5 * math.sqrt(k * mass)
    xml = (f'<body name="limb" pos="{xo} {path} {radius}"><joint name="limb" type="slide" axis="0 0 1" '
           f'stiffness="{k}" damping="{damping}"/><geom name="limb" type="cylinder" fromto="0 -.05 0 0 .05 0" '
           f'size="{radius}" mass="{mass}" friction=".6 .005 .0001" rgba=".8 .5 .3 1"/></body>')
    x0 = -speed * cruise
    rig = Rig(base=(x0, 0.), dt=dt, extra=xml, tire=spec.get("tire", TIRE), exclude=("world", "limb"))
    joint = rig.v.joint("limb")
    sag = float(joint.qpos[0])
    crush = []
    out = rig.run(Motion(rig.stow, base=speed, x0=x0, t_acc=1.0), START + 1.0 + LEAD + spec.get("post", 1.4),
                  hook=lambda t, rig, motion: crush.append(-k * (float(joint.qpos[0]) - sag)))
    crush = np.array(crush)
    passed = float(rig.v.qpos[0] + lead - xo)
    lim = REGIONS["hand"].limits(spec.get("scale", 1.))
    load = dict(wheel=140.2, caster=220.7)[spec["path"]]
    over = passed > 2. * radius + .03
    # Pressure proxy: 20 mm of tread (assumption) across the limb diameter.
    patch = 2. * radius * .02 * 1e4
    row = dict(experiment="2", kind="drive_over", path=spec["path"], diameter_mm=2000. * radius, speed_m_s=speed,
               dt_s=dt, region="hand", k_N_per_mm=k / 1000., static_support_load_N=load,
               peak_crush_N=float(crush.max()), limit_transient_N=lim["transient_N"],
               limit_quasi_static_N=lim["quasi_static_N"], pressure_proxy_N_cm2=float(crush.max()) / patch,
               limit_pressure_transient_N_cm2=lim["pressure_transient_N_cm2"],
               robot_tilt_peak_deg=float(out.trace[:, 4].max()), passed_by_m=passed,
               robot_speed_end_m_s=float(rig.v.qvel[0]),
               outcome="driven over" if over else "blocked (robot stalls against it)",
               sampling="crush force sampled at 200 Hz from the limb spring deflection")
    row["pass_force"] = bool(row["peak_crush_N"] <= lim["transient_N"] and load <= lim["quasi_static_N"])
    row["pass_pressure"] = bool(row["pressure_proxy_N_cm2"] <= lim["pressure_transient_N_cm2"])
    row["pass"] = bool(row["pass_force"] and row["pass_pressure"])
    row["note"] = ("rigid tyre and caster (real tyres are softer, so the peak is an upper bound); the static "
                   "support load is the lower bound of the crush force while the wheel stands on the limb")
    return row


def geometry():
    """Clearances and pinch gaps read from the compiled model (no dynamics)."""
    kin = Kin.get()
    m, v = kin.m, kin.v
    q = kin.stow.copy()
    out = {}

    def box(name):
        g = m.geom(name).id
        c, h = v.geom_xpos[g], m.geom_size[g]
        return c - h, c + h

    kin.place(q)
    lo, hi = box("box")
    out["ground_clearance_chassis_mm"] = 1000. * lo[2]
    out["chassis_front_x_mm"], out["chassis_half_width_mm"] = 1000. * hi[0], 1000. * hi[1]
    tire = m.geom("lefttire").id
    out["wheel_radius_mm"] = 1000. * m.geom_size[tire][0]
    out["tyre_front_x_mm"] = 1000. * (v.geom_xpos[tire][0] + m.geom_size[tire][0])
    out["tyre_leads_chassis_mm"] = out["tyre_front_x_mm"] - out["chassis_front_x_mm"]
    out["tyre_centre_y_mm"] = 1000. * v.geom_xpos[tire][1]
    out["tyre_overlaps_chassis_box_in_model"] = bool(v.geom_xpos[tire][1] - m.geom_size[tire][0] < hi[1])
    caster = m.geom("caster").id
    out["caster_radius_mm"] = 1000. * m.geom_size[caster][0]
    out["caster_x_mm"] = 1000. * v.geom_xpos[caster][0]
    out["mast_inner_gap_mm"] = 1000. * (box("leftmast")[0][1] - box("rightmast")[1][1])
    out["mast_top_mm"] = 1000. * box("leftmast")[1][2]
    loads = Rig()
    for _ in range(400):
        mj.mj_step(loads.m, loads.v)
    left, right, rear = loads.mon.support_loads()
    out["static_load_left_wheel_N"], out["static_load_right_wheel_N"], out["static_load_caster_N"] = left, right, rear
    out["robot_mass_kg"] = loads.mass
    # Carriage at the bottom of travel and at the top.
    zmin, zmax = m.joint("alift").range
    low = q.copy()
    low[0] = (zmin, 0., -.05, 0., 0., 0.)
    kin.place(low)
    blo, bhi = box("ablock")
    mlo, mhi = box("leftmast")
    tlo, thi = box("cross_tie")
    dlo, dhi = box("box")
    out["carriage_block_to_mast_gap_mm"] = 1000. * (blo[0] - mhi[0])
    out["carriage_block_to_deck_side_gap_mm"] = 1000. * (blo[1] - dhi[1])
    out["carriage_block_to_cross_tie_gap_mm"] = 1000. * (blo[0] - thi[0])
    out["carriage_block_bottom_at_min_mm"] = 1000. * blo[2]
    out["cross_tie_top_mm"], out["deck_top_mm"] = 1000. * thi[2], 1000. * dhi[2]
    out["upper_arm_to_tyre_gap_at_min_lift_mm"] = 1000. * kin.gap("aupper", "lefttire")
    out["hand_pads_to_floor_at_min_lift_mm"] = 1000. * min(kin.gap("alpad", "floor"), kin.gap("arpad", "floor"))
    wlo, whi = box("aballast")
    out["counterweight_top_at_min_lift_mm"] = 1000. * whi[2]
    out["counterweight_to_mast_gap_mm"] = 1000. * (mlo[0] - whi[0])
    high = q.copy()
    high[0] = (zmax, 0., -.05, 0., 0., 0.)
    kin.place(high)
    wlo, whi = box("aballast")
    out["counterweight_bottom_at_max_lift_mm"] = 1000. * wlo[2]
    out["counterweight_to_deck_side_gap_mm"] = 1000. * (wlo[1] - dhi[1])
    out["counterweight_mass_kg"] = float(m.body("acw").mass[0])
    out["counterweight_travel_mm"] = 1000. * (zmax - zmin)
    out["forearm_top_at_max_lift_mm"] = 1000. * box("ayawcase")[1][2]
    # Shoulder scissor against the mast: first angle with less than 25 mm, 8 mm and contact.
    scan = {}
    for angle in np.arange(1.6, 2.851, .01):
        pose = q.copy()
        pose[0] = (1.0, angle, -1.5, 0., 0., 0.)
        kin.place(pose)
        gap = kin.gap("aupper", "leftmast")
        for key, bound in (("25mm", .025), ("8mm", .008), ("contact", 0.)):
            if gap <= bound and key not in scan:
                scan[key] = round(float(angle), 2)
    out["shoulder_angle_rad_where_upper_arm_to_mast_gap_below"] = scan
    out["shoulder_range_rad"] = float(m.joint("ashoulder").range[1])
    # Elbow: the forearm passes over the upper arm; vertical gaps under the forearm parts.
    fold = q.copy()
    fold[0] = (1.0, 0., -2.9, 0., 0., 0.)
    kin.place(fold)
    out["forearm_tube_over_upper_arm_gap_mm"] = 1000. * kin.gap("afore", "aupper")
    out["forearm_servo_case_over_upper_arm_gap_mm"] = 1000. * kin.gap("ayawcase", "aupper")
    out["turret_gear_over_upper_arm_gap_mm"] = 1000. * min(kin.gap("agearl", "aupper"), kin.gap("apitchl", "aupper"),
                                                         kin.gap("apalm", "aupper"))
    out["jaw_full_opening_mm"] = 1000. * 2. * float(m.joint("al").range[1])
    kin.place(q)
    return out


# --------------------------------------------------------------------------------------
# Experiment 3: stability
EXTENDED = (0., -.02, 0., 0., 0.)     # shoulder, elbow, yaw, pitch, roll with arm a straight ahead
SUPPORT = np.array([[.16, .215], [.16, -.215], [-.21, 0.]])   # left wheel, right wheel, caster contact points
EDGES = dict(front=(0, 1), left=(2, 0), right=(1, 2))


def edge_margins(xy):
    """Distance of a ground point to each edge of the support triangle, with outward normal and a vertex."""
    out = {}
    for name, (i, j) in EDGES.items():
        a, b = SUPPORT[i], SUPPORT[j]
        t = (b - a) / np.linalg.norm(b - a)
        normal = np.array([t[1], -t[0]])
        if normal @ (SUPPORT.mean(axis=0) - a) > 0.:
            normal = -normal
        out[name] = (float(-(xy - a) @ normal), normal, a)
    return out


def static_row(pose, lift, slope=0., downhill=(1., 0.)):
    kin = Kin.get()
    q = kin.stow.copy()
    if pose == "extended":
        q[0] = (lift, *EXTENDED)
    kin.place(q)
    m, v = kin.m, kin.v
    com = v.subtree_com[kin.rig.base_id].copy()
    weight = kin.rig.mass * G
    hand = v.site_xpos[m.site("atcp").id].copy()
    shift = com[2] * math.tan(math.radians(slope)) * np.array(downhill)
    point = com[:2] + shift
    margins = edge_margins(point)
    normal_load = weight * math.cos(math.radians(slope))
    row = dict(experiment="3", kind="static", pose=pose, carriage_m=lift if pose == "extended" else None,
               slope_deg=slope, downhill=list(downhill), com_m=com, hand_m=hand, mass_kg=kin.rig.mass,
               margin_mm={k: 1000. * z[0] for k, z in margins.items()},
               margin_min_mm=1000. * min(z[0] for z in margins.values()))
    tips = {}
    for label, e in (("forward", (1., 0.)), ("backward", (-1., 0.)), ("left", (0., 1.)), ("right", (0., -1.))):
        e = np.array(e)
        worst = math.inf
        for d, normal, _ in margins.values():
            if e @ normal > 1e-9:
                worst = min(worst, normal_load * d / (hand[2] * (e @ normal)))
        tips[label] = worst
    down = math.inf
    for d, normal, a in margins.values():
        outside = (hand[:2] - a) @ normal
        if outside > 1e-9:
            down = min(down, normal_load * d / outside)
    tips["down"] = down
    row["hand_force_to_tip_N"] = tips
    # Inferred (energy bound): speed whose kinetic energy lifts the centre of mass over the drive axle
    # when the wheels lock, ignoring the energy lost in the rotation impact (so the true speed is higher).
    ahead = margins["front"][0]
    row["locked_wheel_tip_speed_bound_m_s"] = math.sqrt(2. * G * (math.hypot(ahead, com[2]) - com[2]))
    row["note"] = ("rigid-body statics; the wheels are assumed not to roll or slide and the joints not to yield "
                   "(the dynamic rows show which gives way first)")
    return row


def pull_run(spec):
    """Constant force at the hand with the controller holding position (or stopping when ``react``)."""
    lift, force, direction = spec["lift"], spec["force"], spec["direction"]
    dt = spec.get("dt", DT)
    slope = spec.get("slope")
    e = dict(forward=(1., 0., 0.), left=(0., 1., 0.), down=(0., 0., -1.))[direction]
    e = np.array(e)

    def make():
        q = Kin.get().stow.copy()
        q[0] = (lift, *EXTENDED)
        return Rig(pose=q, dt=dt, slope=slope, tire=spec.get("tire", TIRE)), q

    duration = spec.get("duration", 2.5)
    rig, q = make()
    base = rig.run(Motion(q), duration)
    limits = base.sense.thresholds(base.sig[1:])
    rig, q = make()
    site, body = rig.m.site("atcp").id, rig.m.body("awrist").id
    zero = np.zeros(3)
    t0, rise = .3, spec.get("rise", .1)
    fastest, rate = [0.], np.zeros(6)

    def pull(t, m, v):
        scale = min(1., max(0., (t - t0) / rise))
        if scale:
            mj.mj_applyFT(m, v, scale * force * e, zero, v.site_xpos[site], body, v.qfrc_applied)
        if rig.tilt() < 1.:
            mj.mj_objectVelocity(m, v, mj.mjtObj.mjOBJ_SITE, site, rate, 0)
            fastest[0] = max(fastest[0], float(np.linalg.norm(rate[3:])))

    hand0 = rig.v.site_xpos[site].copy()
    out = rig.run(Motion(q), duration, thresholds=limits, pull=pull)
    tr = out.trace
    hand = rig.v.site_xpos[site] - hand0
    tipped = bool(tr[:, 4].max() > 8.)
    first = sorted(out.detect.items(), key=lambda kv: kv[1])[:3]
    row = dict(experiment="3", kind="pull", carriage_m=lift, force_N=force, direction=direction,
               slope_deg=slope[0] if slope else 0., downhill=list(slope[1]) if slope else None, dt_s=dt,
               force_rise_s=rise, hand_speed_before_tilt_m_s=fastest[0],
               tilt_peak_deg=float(tr[:, 4].max()), tipped_over=tipped,
               min_wheel_load_N=float(tr[20:, 5:7].min()), min_caster_load_N=float(tr[20:, 7].min()),
               caster_lift_mm=float(tr[:, 12].max()), wheel_lift_mm=float(tr[:, 13].max()),
               base_travel_m=float(tr[-1, 1] - tr[0, 1]), base_side_travel_m=float(tr[-1, 2] - tr[0, 2]),
               base_yaw_deg=math.degrees(float(tr[-1, 10])), carriage_drop_mm=1000. * float(tr[0, 8] - tr[-1, 8]),
               hand_travel_m=float(np.linalg.norm(hand)), hand_drop_mm=-1000. * float(hand[2]),
               base_speed_end_m_s=float(tr[-1, 3]),
               detected_by=[dict(signal=k, latency_ms=1000. * (t - t0)) for k, t in first])
    gives = []
    if tipped:
        gives.append("tips over")
    if abs(row["base_travel_m"]) > .05 or abs(row["base_side_travel_m"]) > .05 or abs(row["base_yaw_deg"]) > 5.:
        gives.append("base is dragged")
    if row["carriage_drop_mm"] > 10.:
        gives.append("lift back-drives")
    if row["hand_drop_mm"] - row["carriage_drop_mm"] > 10.:
        gives.append("wrist yields")
    if row["hand_travel_m"] > .05 and not gives:
        gives.append("arm yields")
    row["what_gives"] = gives or ["holds"]
    # The pull is a dead load that follows the hand.  When the arm gives way it is accelerated by the full force,
    # which no person holding the hand would keep up; such rows overstate the tipping.
    row["arm_swung_before_tilting"] = bool(fastest[0] > 2.)
    return row


def estop_run(spec):
    """Stop the base from cruise with arm a straight ahead and high."""
    speed, mode, dt = spec["speed"], spec["mode"], spec.get("dt", DT)
    lift = spec.get("lift", 1.3)
    q = Kin.get().stow.copy()
    if spec.get("pose", "extended") == "extended":
        q[0] = (lift, *EXTENDED)
    rig = Rig(pose=q, dt=dt, tire=spec.get("tire", TIRE), slope=spec.get("slope"))
    t_stop = START + 1.0 + .3
    motion = Motion(q, base=speed, t_acc=1.0, stop=t_stop)
    wheels = rig.servo.wheel
    state = {}

    def hook(t, rig, motion):
        if t >= t_stop and not state:
            state.update(x=float(rig.v.qpos[0]), v=float(rig.v.qvel[0]))
            if mode == "lock":
                # Hypothetical wheel brake: the wheel speed loop may use any torque, tyre friction limits it.
                rig.m.actuator_forcerange[wheels] = (-400., 400.)
                rig.m.actuator_gainprm[wheels, 0] = 400.
                rig.m.actuator_biasprm[wheels, 2] = -400.

    out = rig.run(motion, t_stop + spec.get("post", 1.6), hook=hook)
    tr = out.trace
    after = tr[tr[:, 0] >= t_stop]
    slow = np.flatnonzero(np.abs(after[:, 3]) < .01)
    row = dict(experiment="3", kind="estop", speed_m_s=speed, direction="forward" if speed > 0. else "reverse",
               brake="wheel drives at their torque limit" if mode == "servo" else "locked wheels (hypothetical brake)",
               tyre_mu=spec.get("tire", TIRE), carriage_m=lift if spec.get("pose", "extended") == "extended" else None,
               pose=spec.get("pose", "extended"), dt_s=dt, speed_at_stop_m_s=state.get("v"),
               stop_distance_m=float(after[-1, 1] - state["x"]),
               stop_time_s=float(after[slow[0], 0] - t_stop) if len(slow) else None,
               tilt_peak_deg=float(after[:, 4].max()), tipped_over=bool(after[:, 4].max() > 8.),
               min_caster_load_N=float(after[:, 7].min()), min_wheel_load_N=float(after[:, 5:7].min()),
               caster_lift_mm=float(after[:, 12].max()), wheel_lift_mm=float(after[:, 13].max()),
               mean_deceleration_m_s2=(abs(state["v"]) / float(after[slow[0], 0] - t_stop)) if len(slow) and
               after[slow[0], 0] > t_stop else None)
    row["caster_lifts"] = bool(row["caster_lift_mm"] > 1.)
    row["drive_wheel_lifts"] = bool(row["wheel_lift_mm"] > 1.)
    row["load_note"] = "support loads are 50 ms low-passed contact forces (ground truth only)"
    return row


# --------------------------------------------------------------------------------------
# Experiment 4: detection from deployable signals and protective stop
def detect_run(spec):
    """Baseline without the probe, contact without reaction, contact with stop-and-back-off."""
    spec = dict(spec, experiment="4")
    fam, region, probe, q0, x0, motion, duration = contact_setup(spec)
    dt = spec.get("dt", DT)
    rig = Rig([], q0, (x0, 0.), dt)
    base = rig.run(motion, duration)
    limits = base.sense.thresholds(base.sig[1:])
    row, out, rig, probe = contact_run(dict(spec, thresholds=limits))
    names = out.names
    onset = row.get("onset_s")
    force = probe.log[:, 0]
    signals = {}
    kinds = dict(follow="encoder following error", effort="motor current (drive effort)",
                 odo="wheel speed command vs wheel encoder", strip="pad contact strip")
    for name, t in sorted(out.detect.items(), key=lambda kv: kv[1]):
        kind = name.split(".")[1]
        if kind == "effort" and name.split(".")[0] in ("left", "right"):
            label = "wheel motor current"
        else:
            label = kinds[kind]
        if label in signals or onset is None:
            continue
        j = names.index(name)
        i = min(len(force) - 1, round(t / dt))
        signals[label] = dict(channel=name, threshold=float(limits[j]), baseline_peak=float(base.sig[1:, j].max()),
                              latency_ms=1000. * (t - onset), force_at_detection_N=float(force[:i + 1].max()),
                              false_alarm=bool(t < onset))
    row["signals"] = signals
    row["telemetry"] = (f"{RATE:.0f} Hz samples, reaction {LINK_TICKS} ticks ({1000. * LINK_TICKS / RATE:.0f} ms) "
                        "after the first sample over threshold")
    if signals:
        first = min(signals.values(), key=lambda z: z["latency_ms"])
        react, out2, rig2, probe2 = contact_run(dict(spec, thresholds=limits, react=True))
        late = probe2.log[:, 0]
        i_r = round(out2.reacted / dt) if out2.reacted is not None else None
        row["with_stop"] = dict(first_signal=first["channel"], detection_latency_ms=first["latency_ms"],
                                reaction_latency_ms=None if i_r is None else 1000. * (out2.reacted - onset),
                                peak_N=react["peak_N"], sustained_N=react["sustained_N"],
                                peak_after_reaction_N=None if i_r is None else float(late[i_r:].max()),
                                contact_ms=react["over_1N_ms"],
                                clear_after_ms=None if i_r is None or not (late[i_r:] > 1.).any() else
                                1000. * dt * float(np.flatnonzero(late[i_r:] > 1.)[-1]),
                                force_ratio=react["force_ratio"], pass_force=react["pass_force"],
                                pressure_ratio=react["pressure_ratio"], **{"pass": react["pass"]})
    else:
        row["with_stop"] = None
    return row


# --------------------------------------------------------------------------------------
# Jobs and tables
ARM_F = (.1, .2, .4, .6, FABLE, 1.)
BASE_F = (.1, .2, .35, round(BASE_REF / BASE_MAX, 4), .75, 1.)
ARM_REGIONS = ("hand", "lower_arm", "chest", "face")
EXP1 = (
    [("hand_sweep", r, c) for r in ARM_REGIONS for c in (False, True)] +
    [("hand_whip", r, c) for r in ARM_REGIONS for c in (False, True)] +
    [("forearm_sweep", r, c) for r in ARM_REGIONS for c in (False, True)] +
    [("fingertip_reach", r, c) for r in ARM_REGIONS for c in (False, True)] +
    [("mast_pinch", "hand", True)] +
    [("lift_down_tip", "hand", True), ("lift_down_tip", "skull", True),
     ("lift_down_upper", "lower_arm", True), ("lift_down_upper", "skull", True),
     ("lift_up_case", "hand", True), ("lift_up_case", "lower_arm", True)] +
    [(fam, r, c) for fam in ("base_box", "base_tire") for r in ("lower_leg", "face") for c in (False, True)]
)


def fractions(family):
    return BASE_F if family.startswith("base") else ARM_F


def exp1_jobs():
    jobs = [("contact_row", dict(family=fam, region=region, clamp=clamp, f=f))
            for fam, region, clamp in EXP1 for f in fractions(fam)]
    for where in ("pad", "nose"):
        for force in (9., 22., 31.5, 36.):
            jobs.append(("grip_run", dict(where=where, force=force)))
        jobs.append(("grip_run", dict(where=where, force=36., fault=True)))
    jobs.append(("grip_run", dict(where="nose", force=22., width=.008, across=.008)))
    jobs.append(("grip_run", dict(where="nose", force=36., fault=True, width=.008, across=.008)))
    return jobs


def passing_speed(rows):
    """Largest tested speed below which every tested speed passes, and a linear estimate of the limit."""
    rows = sorted(rows, key=lambda r: r["speed_fraction"])
    ratio = [max(r["force_ratio"], r["pressure_ratio"]) for r in rows]
    speed = [r.get("contact_speed_m_s") or 0. for r in rows]
    best = None
    for r, z in zip(rows, ratio):
        if z > 1.:
            break
        best = r
    out = dict(largest_tested_pass_fraction=best["speed_fraction"] if best else 0.,
               largest_tested_pass_contact_speed_m_s=best.get("contact_speed_m_s") if best else 0.,
               largest_tested_pass_cruise=best["commanded_cruise"] if best else 0.)
    if min(r["sustained_ratio"] for r in rows) > 1.:
        out.update(estimated_limit_contact_speed_m_s=0.,
                   note="the sustained (clamping) force exceeds the quasi-static target at every speed")
    elif best is rows[-1]:
        out.update(estimated_limit_contact_speed_m_s=None, note="passes at the modelled maximum speed")
    else:
        i = rows.index(best) if best else -1
        if i < 0:
            est = speed[0] / ratio[0] if ratio[0] else None
            note = "fails at the lowest tested speed; proportional extrapolation toward zero"
        else:
            a, b = ratio[i], ratio[i + 1]
            est = speed[i] + (speed[i + 1] - speed[i]) * (1. - a) / (b - a)
            note = "linear interpolation between the bracketing tested speeds"
        out.update(estimated_limit_contact_speed_m_s=est, note=note)
    return out


def exp1_table(rows):
    contact = [r for r in rows if r.get("family") != "grip"]
    groups = {}
    for r in contact:
        groups.setdefault((r["family"], r["region"], r["mode"]), []).append(r)
    summary = []
    for (fam, region, mode), rs in groups.items():
        rs = sorted(rs, key=lambda r: r["speed_fraction"])
        ref = fractions(fam)[-2 if not fam.startswith("base") else 3]
        at = {r["speed_fraction"]: r for r in rs}
        pick = lambda r: {k: r.get(k) for k in ("commanded_cruise", "contact_speed_m_s", "peak_N", "sustained_N",
                                                "pressure_peak_N_cm2", "force_ratio", "pressure_ratio",
                                                "pass_force", "pass_pressure", "pass", "first_part")}
        summary.append(dict(family=fam, part=rs[0]["part"], region=region, mode=mode,
                            cruise_unit=rs[0]["cruise_unit"], limit_transient_N=rs[0]["limit_transient_N"],
                            limit_quasi_static_N=rs[0]["limit_quasi_static_N"],
                            limit_pressure_transient_N_cm2=rs[0]["limit_pressure_transient_N_cm2"],
                            at_fable_speed=pick(at[ref]), at_modelled_maximum=pick(at[1.]),
                            **passing_speed(rs)))
    return dict(LABEL, experiment="1 body contact against ISO/TS 15066 style targets", limit_source=SOURCE,
                assumptions=ASSUMPTIONS, summary=summary, rows=contact,
                grip=[r for r in rows if r.get("family") == "grip"])


ASSUMPTIONS = dict(
    time_step_s=DT, integrator="implicitfast (registered G7 model), 35 solver iterations, elliptic cone",
    probe="flat plate, linear spring of the region stiffness, no damping, no plate mass; free probes are a point "
          "mass sliding without friction along the contact normal (region effective mass); clamped probes have a "
          "fixed backing; contact is frictionless along the plate",
    probe_contact="MuJoCo narrowphase penetration of the robot's own collision geoms through inactive contacts "
                  "(gap attribute); the spring force is applied in the same step (mj_step1, force, mj_step2); "
                  "robot links, joints and covers are rigid; the only robot compliance is the drive (position "
                  "gain, effort limit, back-drivable joint)",
    speeds=f"speed fraction is of the modelled joint speed limit (lift 0.18 m/s, shoulder and elbow 1.8 rad/s); "
           f"Fable programs use {FABLE} of it; base maximum is the wheel command clip {BASE_MAX:.3f} m/s and the "
           f"Fable base reference peaks at {BASE_REF} m/s; the reference accelerates smoothly then cruises and "
           "keeps cruising into the contact (no collision reaction in experiment 1)",
    evaluation="peak in the first 0.5 s of contact against the transient target (2 x quasi-static; 1 x for face "
               "and skull), mean 0.5..0.6 s after onset against the quasi-static target",
    pressure="proxy only: force divided by the patch of the rigid robot feature pressed into a conforming flat "
             "surface by the probe deflection (flat face: its area; cylinder or sphere: chord of the indentation)",
    tyre_friction=TIRE, robot="reference outboard155 machine, 51.05 kg, no payload in the hand",
)


def exp2_jobs():
    jobs = [("push_run", dict(body=body, speed=speed)) for body in BODIES for speed in (BASE_REF, BASE_MAX)]
    jobs += [("over_run", dict(path="wheel", radius=r, speed=s)) for r in (.006, .012, .020, .030)
             for s in (BASE_REF, BASE_MAX)]
    jobs += [("over_run", dict(path="caster", radius=r, speed=s)) for r in (.012, .025) for s in (BASE_REF, BASE_MAX)]
    # Impact on a small free body with the probe model: abdomen stiffness, body mass, floor friction 0.6.
    for mass, label in ((3., "cat"), (10., "toddler")):
        for f in BASE_F:
            jobs.append(("contact_row", dict(family="base_box", region="abdomen", clamp=False, f=f, mass=mass,
                                             drag=.6 * mass * G, scale=CHILD, experiment="2", label=label)))
    for f in BASE_F:
        jobs.append(("contact_row", dict(family="base_box", region="abdomen", clamp=True, f=f, scale=CHILD,
                                         experiment="2", label="small body against a wall")))
    return jobs


def exp3_jobs():
    jobs = []
    for lift in (.2, .8, 1.3):
        for force in (50., 100., 150.):
            for direction in ("forward", "left", "down"):
                jobs.append(("pull_run", dict(lift=lift, force=force, direction=direction)))
            jobs.append(("pull_run", dict(lift=lift, force=force, direction="forward", slope=(5., (1., 0.)))))
    # Added after the first batch showed the sideways pulls whipping the yielding arm: the same pulls applied slowly.
    for lift, force in ((.8, 30.), (.8, 50.), (.8, 100.), (1.3, 30.), (1.3, 50.)):
        jobs.append(("pull_run", dict(lift=lift, force=force, direction="left", rise=2., duration=4.5)))
    for speed in (BASE_REF, BASE_MAX):
        for mode in ("servo", "lock"):
            for tire in (.6, .8):
                jobs.append(("estop_run", dict(speed=speed, mode=mode, tire=tire)))
    jobs.append(("estop_run", dict(speed=BASE_MAX, mode="lock", tire=.8, pose="stowed")))
    jobs.append(("estop_run", dict(speed=BASE_MAX, mode="servo", tire=.6, slope=(5., (1., 0.)))))
    jobs.append(("estop_run", dict(speed=BASE_MAX, mode="lock", tire=.8, slope=(5., (1., 0.)))))
    jobs.append(("estop_run", dict(speed=-BASE_MAX, mode="lock", tire=.8)))
    return jobs


def exp3_static():
    rows = [static_row("stowed", None)]
    rows += [static_row("extended", lift) for lift in (.2, .8, 1.3)]
    for downhill in ((1., 0.), (0., 1.), (-1., 0.)):
        rows.append(static_row("stowed", None, 5., downhill))
        rows += [static_row("extended", lift, 5., downhill) for lift in (.2, .8, 1.3)]
    return rows


DETECT = [
    dict(family="hand_sweep", region="chest", clamp=True, f=FABLE),
    dict(family="hand_sweep", region="chest", clamp=False, f=FABLE),
    dict(family="hand_sweep", region="chest", clamp=True, f=.2),
    dict(family="forearm_sweep", region="chest", clamp=True, f=FABLE),
    dict(family="forearm_sweep", region="chest", clamp=True, f=.2),
    dict(family="fingertip_reach", region="chest", clamp=True, f=FABLE),
    dict(family="mast_pinch", region="hand", clamp=True, f=FABLE),
    dict(family="lift_down_tip", region="hand", clamp=True, f=FABLE),
    dict(family="lift_down_upper", region="lower_arm", clamp=True, f=FABLE),
    dict(family="lift_up_case", region="hand", clamp=True, f=FABLE),
    dict(family="base_box", region="lower_leg", clamp=True, f=BASE_F[3]),
    dict(family="base_box", region="lower_leg", clamp=False, f=BASE_F[3]),
    dict(family="base_box", region="lower_leg", clamp=True, f=.2),
    dict(family="base_box", region="abdomen", clamp=False, f=BASE_F[3], mass=3., drag=.6 * 3. * G, scale=CHILD),
    dict(family="base_tire", region="lower_leg", clamp=True, f=BASE_F[3]),
]


def exp4_jobs():
    return [("detect_run", spec) for spec in DETECT]


def halving_jobs():
    """Representative cases repeated at half the time step."""
    cases = [dict(family="hand_sweep", region="chest", clamp=True, f=FABLE),
             dict(family="hand_sweep", region="hand", clamp=False, f=FABLE),
             dict(family="forearm_sweep", region="face", clamp=False, f=FABLE),
             dict(family="fingertip_reach", region="hand", clamp=True, f=FABLE),
             dict(family="mast_pinch", region="hand", clamp=True, f=FABLE),
             dict(family="lift_down_tip", region="hand", clamp=True, f=FABLE),
             dict(family="lift_up_case", region="hand", clamp=True, f=FABLE),
             dict(family="base_box", region="lower_leg", clamp=True, f=BASE_F[3]),
             dict(family="base_box", region="lower_leg", clamp=False, f=1.)]
    jobs = []
    for case in cases:
        pair = f"{case['family']} {case['region']} {'clamped' if case['clamp'] else 'free'} f={case['f']}"
        for dt in (DT, DT / 2.):
            jobs.append(("contact_row", dict(case, dt=dt, experiment="dt", pair=pair)))
        # Dissipation on unloading must not change the first impact.
        jobs.append(("contact_row", dict(case, recovery=0., experiment="recovery", pair=pair)))
    for dt in (DT, DT / 2.):
        jobs.append(("grip_run", dict(where="nose", force=22., dt=dt, pair="jaw 22 N on a finger at the noses")))
        jobs.append(("push_run", dict(body="cat_across", speed=BASE_REF, dt=dt, pair="cat proxy pushed at 0.31 m/s")))
        jobs.append(("over_run", dict(path="wheel", radius=.012, speed=BASE_REF, dt=dt,
                                      pair="wheel over a 24 mm limb at 0.31 m/s")))
        jobs.append(("pull_run", dict(lift=1.3, force=100., direction="forward", dt=dt,
                                      pair="100 N forward pull, carriage 1.3 m")))
        jobs.append(("pull_run", dict(lift=.8, force=50., direction="forward", dt=dt,
                                      pair="50 N forward pull, carriage 0.8 m")))
        jobs.append(("estop_run", dict(speed=BASE_MAX, mode="lock", tire=.8, dt=dt,
                                       pair="locked-wheel stop from 0.595 m/s")))
    return jobs


RUNNERS = {}


def work(job):
    name, spec = job
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    t0 = time.perf_counter()
    try:
        row = RUNNERS[name](spec)
    except Exception as error:   # recorded, never hidden
        import traceback
        row = dict(error=repr(error), trace=traceback.format_exc()[-1200:])
    row = plain(row)
    row["job"] = name
    row["spec"] = plain(spec)
    row["wall_s"] = round(time.perf_counter() - t0, 2)
    return row


def run_jobs(jobs, workers):
    if workers <= 1:
        return [work(j) for j in jobs]
    with mp.get_context("fork").Pool(workers, maxtasksperchild=40) as pool:
        return pool.map(work, jobs, chunksize=1)


RUNNERS.update(contact_row=contact_row, grip_run=grip_run, push_run=push_run, over_run=over_run,
               pull_run=pull_run, estop_run=estop_run, detect_run=detect_run)


# --------------------------------------------------------------------------------------
# Experiment 5 support: lift without power, zone limits, covers
def drop_run(spec):
    """Lift drive of arm a de-energised: the carriage falls onto a clamped probe from ``height``."""
    fam, region = FAMILIES[spec["family"]], REGIONS[spec["region"]]
    dt = spec.get("dt", DT)
    kin = Kin.get()
    q = kin.stow.copy()
    q[0] = fam.q
    rate = np.zeros((2, 6))
    rate[0, 0] = -1.
    point, d = kin.lead(q, rate, 0., fam.target, fam.along)
    q0 = q.copy()
    q0[0, 0] += spec["height"]
    probe = Probe("probe", point, -d, region.k, 0., fam.half, fam.depth)
    rig = Rig([probe], q0, dt=dt)
    lift = rig.m.actuator("alift").id
    dof = rig.m.joint("alift").dofadr[0]
    brake = spec.get("brake", 0.)
    state = {}

    def hook(t, rig, motion):
        if t >= .1 and not state:
            state["off"] = t
            rig.m.actuator_gainprm[lift, 0] = 0.
            rig.m.actuator_biasprm[lift, 1:3] = 0.
            rig.m.dof_frictionloss[dof] += brake    # power-off brake modelled as added Coulomb holding force

    fall = math.sqrt(2. * spec["height"] / 3.)
    out = rig.run(Motion(q0), .1 + fall + .9, hook=hook)
    row = dict(experiment="5", kind="power_loss", family=spec["family"], part=fam.part, region=spec["region"],
               height_m=spec["height"], brake_N=brake, dt_s=dt, k_N_per_mm=region.k / 1000.,
               carriage_drop_mm=1000. * float(q0[0, 0] - rig.v.joint("alift").qpos[0]), first_part=None,
               peak_part=None)
    row.update(measure(probe, dt, fam.feature, lambda g: rig.m.geom(g).name))
    verdict(row, region, spec.get("scale", 1.))
    # MuJoCo dry friction is a soft constraint and creeps a few mm/s under load; held = never reaches the probe.
    row["held"] = bool(brake and not row["contact"])
    return row


RUNNERS["drop_run"] = drop_run
ARM_PADS = (10e3, 30e3)        # N/m at the contact patch
BUMPERS = (5e3, 10e3, 20e3)    # N/m
SWITCH = .003                  # m of cover travel that closes the proposed switch


def exp5_jobs():
    jobs = []
    for fam in ("hand_sweep", "forearm_sweep", "fingertip_reach"):
        for region in ("face", "chest"):
            for pad in ARM_PADS:
                jobs += [("contact_row", dict(family=fam, region=region, clamp=True, f=f, pad_k=pad, experiment="5",
                                              label="arm cover")) for f in ARM_F]
    jobs += [("contact_row", dict(family="mast_pinch", region="hand", clamp=True, f=f, pad_k=30e3, experiment="5",
                                  label="arm cover")) for f in ARM_F]
    for region, scale in (("lower_leg", 1.), ("face", 1.), ("abdomen", CHILD)):
        for pad in BUMPERS:
            jobs += [("contact_row", dict(family="base_box", region=region, clamp=True, f=f, pad_k=pad, scale=scale,
                                          experiment="5", label="bumper skirt")) for f in BASE_F]
        for f in (.2, BASE_F[3], 1.):
            for pad in (5e3, 10e3):
                jobs.append(("contact_row", dict(family="base_box", region=region, clamp=True, f=f, pad_k=pad,
                                                 scale=scale, switch=SWITCH, react=True, experiment="5",
                                                 label="bumper skirt with switch and stop")))
    lift = {"alift": (-20., 106.)}
    for fam, region in (("lift_down_upper", "skull"), ("lift_down_upper", "lower_arm"), ("lift_down_tip", "hand")):
        for f in (.4, FABLE):
            jobs.append(("contact_row", dict(family=fam, region=region, clamp=True, f=f, limits=lift, experiment="5",
                                             label="lift down-force limit 20 N")))
    wheel = {"left": (-2., 2.), "right": (-2., 2.)}
    for region, scale in (("lower_leg", 1.), ("abdomen", CHILD)):
        jobs.append(("contact_row", dict(family="base_box", region=region, clamp=True, f=.2, limits=wheel, scale=scale,
                                         pad_k=5e3, experiment="5", label="wheel torque limit 2 N m with bumper")))
    for height in (.05, .2, .5, 1.0):
        jobs.append(("drop_run", dict(family="lift_down_upper", region="skull", height=height)))
        jobs.append(("drop_run", dict(family="lift_down_upper", region="lower_arm", height=height)))
    for height in (.05, .2):
        jobs.append(("drop_run", dict(family="lift_down_tip", region="hand", height=height)))
    jobs.append(("drop_run", dict(family="lift_down_upper", region="skull", height=.5, brake=40.)))
    jobs.append(("drop_run", dict(family="lift_down_upper", region="skull", height=.5, brake=80.)))
    return jobs


def groups(rows, keys):
    out = {}
    for r in rows:
        out.setdefault(tuple(r.get(k) for k in keys), []).append(r)
    return out


def scan_summary(rows, keys):
    out = []
    for key, rs in groups(rows, keys).items():
        if len(rs) < 3:
            continue
        rs = sorted(rs, key=lambda r: r["speed_fraction"])
        item = dict(zip(keys, key))
        item.update(part=rs[0]["part"], limit_transient_N=rs[0]["limit_transient_N"],
                    limit_quasi_static_N=rs[0]["limit_quasi_static_N"], cruise_unit=rs[0]["cruise_unit"],
                    peak_N_by_fraction={str(r["speed_fraction"]): r["peak_N"] for r in rs},
                    **passing_speed(rs))
        ok = [r for r in rs if r["speed_fraction"] == item["largest_tested_pass_fraction"]]
        if ok and ok[0].get("pad_stroke_mm") is not None:
            item["pad_stroke_at_that_speed_mm"] = ok[0]["pad_stroke_mm"]
        out.append(item)
    return out


MEASURES = [
    dict(measure="Zone speed scaling (software)", basis="simulation: experiment 1 scans", mass_kg=0., cost_usd=0.,
         detail="near-person zone speed limits from the largest passing speeds; clear zone keeps the Fable speeds"),
    dict(measure="Soft covers on hand sides, forearm, servo case edges, upper arm near the shoulder",
         basis="simulation for stiffness and stroke (linear series spring); material choice is judgement",
         mass_kg=.25, cost_usd=40.,
         detail="about 0.12 m2 per arm of 15..20 mm soft foam (about 60 kg/m3) with a wipeable skin; edges "
                "radiused to at least 5 mm underneath"),
    dict(measure="Bumper skirt around the chassis with travel and switches",
         basis="simulation for stiffness, travel and stop; construction is judgement", mass_kg=.9, cost_usd=60.,
         detail="spring-mounted skirt 40 mm travel, 5 kN/m, reaching to about 15 mm above the floor in front of "
                "the wheels and chassis (closes the 83 mm ground clearance), 4 to 6 switches or a pressure edge"),
    dict(measure="Wheel fenders and caster cage", basis="geometry", mass_kg=.2, cost_usd=15.,
         detail="tyres lead the chassis by 14 mm and are open; cover to within 15 mm of the floor"),
    dict(measure="Carriage and counterweight guards (telescoping or bellows covers, mast slot brushes)",
         basis="geometry (6, 13, 15, 17 mm gaps; counterweight ends 50 mm above the floor)", mass_kg=.6,
         cost_usd=50., detail="enclose both counterweights over the full 1.13 m travel and the carriage-mast gap"),
    dict(measure="Shoulder soft stop before the mast scissor", basis="simulation (mast pinch) and geometry",
         mass_kg=.05, cost_usd=5.,
         detail="software limit at |shoulder| 2.1 rad with the gap still above 25 mm, plus a padded hard stop"),
    dict(measure="Lift holding brake or self-locking drive", basis="simulation (power-loss drop)", mass_kg=.5,
         cost_usd=60., detail="two normally-on brakes of at least 80 N holding force each at the carriage (2 x the "
                              "40 N net weight), or full counterbalance (+4 kg per arm)"),
    dict(measure="Asymmetric lift force limit when descending near people (software)",
         basis="simulation (clamp under the carriage)", mass_kg=0., cost_usd=0.,
         detail="limit the downward drive force to 20 N; total clamp force then about 55..60 N"),
    dict(measure="Wheel torque limit near people and pets (software)", basis="simulation (clamp against a wall)",
         mass_kg=0., cost_usd=0., detail="2 N m per wheel gives about 47 N of push"),
    dict(measure="Base yields to pulls at the hand (software) and a wider or ballasted base",
         basis="simulation (tip-over by 50..100 N at the raised hand); hardware change is judgement",
         mass_kg=0., cost_usd=0., detail="detect the pull from joint effort within 10..40 ms and let the base and "
                                         "arm follow; keep the carriage low while driving"),
    dict(measure="Jaw force cap and pad-strip interlock (software)", basis="simulation (jaw on finger)", mass_kg=0.,
         cost_usd=0., detail="keep the 31.5 N regulator limit; open on strip touch at an unexpected opening"),
    dict(measure="Hard emergency stop that removes drive power but not lift holding", basis="judgement",
         mass_kg=.1, cost_usd=20., detail="button on the mast top and a wireless stop; wheels stop under drive "
                                          "control first (a locked-wheel stop lifts the caster)"),
]


def relative(a, b):
    return abs(a - b) / max(abs(a), abs(b), 1e-9)


def halving_table(rows):
    """Pairs at the registered and at half the time step; worst relative change of the reported numbers."""
    out, worst = [], 0.
    keys = dict(contact_row=("peak_N", "first_impact_peak_N", "sustained_N", "contact_speed_m_s"),
                grip_run=("peak_N", "sustained_N"), push_run=("mean_push_N", "body_travel_m"),
                over_run=("peak_crush_N",), pull_run=("tilt_peak_deg", "base_travel_m"),
                estop_run=("stop_distance_m", "tilt_peak_deg", "caster_lift_mm"))
    floor = dict(sustained_N=2., tilt_peak_deg=.2, stop_distance_m=.01, caster_lift_mm=1., base_travel_m=.01,
                 body_travel_m=.01, mean_push_N=1.)
    rows = [dict(r, pair=r["spec"].get("pair")) for r in rows]
    pairs = groups([r for r in rows if r["spec"].get("experiment") != "recovery"], ("job", "pair"))
    for (job, pair), rs in pairs.items():
        if len(rs) != 2 or any("error" in r for r in rs):
            out.append(dict(case=pair, error=True))
            worst = math.inf
            continue
        coarse, fine = sorted(rs, key=lambda r: -r["dt_s"])
        item = dict(case=pair, job=job, dt_s=[coarse["dt_s"], fine["dt_s"]], change={})
        for k in keys[job]:
            a, b = coarse.get(k), fine.get(k)
            if a is None or b is None:
                continue
            item[k] = [a, b]
            # Values below a small floor (settled forces, tilts, travel) are compared in absolute terms.
            small = max(abs(a), abs(b)) < floor.get(k, 0.)
            item["change"][k] = 0. if small else relative(a, b)
            worst = max(worst, item["change"][k])
        for k in ("tipped_over", "outcome", "what_gives", "pass"):
            if k in coarse:
                item[k] = [coarse[k], fine[k]]
                if coarse[k] != fine[k]:
                    item["verdict_changed"] = True
        out.append(item)
    return out, worst


def recovery_table(rows):
    out = []
    rows = [dict(r, pair=r["spec"].get("pair")) for r in rows if "error" not in r]
    base = {r["pair"]: r for r in rows if r["spec"].get("experiment") == "dt" and r["dt_s"] == DT}
    for r in rows:
        if r["spec"].get("experiment") != "recovery" or "error" in r:
            continue
        a = base[r["pair"]]
        out.append(dict(case=r["pair"], first_impact_peak_N=[a["first_impact_peak_N"], r["first_impact_peak_N"]],
                        peak_N=[a["peak_N"], r["peak_N"]], sustained_N=[a["sustained_N"], r["sustained_N"]],
                        first_impact_change=relative(a["first_impact_peak_N"], r["first_impact_peak_N"])))
    return out


def analytic_check(rows):
    """ISO/TS 15066 energy model F = v sqrt(mu k) against the simulated first impact for the base."""
    out = []
    for r in rows:
        if r.get("family") != "base_box" or not r.get("contact"):
            continue
        k = 1000. * r["k_N_per_mm"]
        mu = 51.051 if r["mode"] == "clamped" else 51.051 * r["probe_mass_kg"] / (51.051 + r["probe_mass_kg"])
        model = r["contact_speed_m_s"] * math.sqrt(mu * k)
        out.append(dict(region=r["region"], mode=r["mode"], contact_speed_m_s=r["contact_speed_m_s"],
                        simulated_first_impact_N=r["first_impact_peak_N"], energy_model_N=model,
                        ratio=r["first_impact_peak_N"] / model))
    return out


def pinch_points(g):
    """Reading of the model gaps against minimum-gap practice (finger 25 mm, hand 100 mm, toes 50 mm,
    foot 120 mm; from ISO 13854, quoted from memory, adults). Children and paws are smaller."""
    def grade(gap):
        if gap < 4.:
            return "closed to adult fingers"
        if gap < 25.:
            return "finger, paw or tail trap (below the 25 mm finger gap)"
        if gap < 100.:
            return "hand, paw or small-limb trap (below the 100 mm hand gap)"
        return "open"
    rows = [
        ("carriage block to mast face", g["carriage_block_to_mast_gap_mm"], "carriage slides 1.13 m at up to 0.18 m/s"),
        ("carriage block passing the cross tie", g["carriage_block_to_cross_tie_gap_mm"],
         "shear point as the block descends below 0.28 m"),
        ("carriage block passing the deck side", g["carriage_block_to_deck_side_gap_mm"],
         "shear point as the block descends below 0.29 m"),
        ("counterweight to mast rear face", g["counterweight_to_mast_gap_mm"],
         "1.8 kg weight moves opposite to the carriage over the full travel, uncovered"),
        ("counterweight to deck side", g["counterweight_to_deck_side_gap_mm"], "lower 0.2 m of its travel"),
        ("counterweight bottom to floor at full lift", g["counterweight_bottom_at_max_lift_mm"],
         "crush point for paws, tails, toes, fingers (toe gap 50 mm)"),
        ("forearm tube over upper arm (elbow folding)", g["forearm_tube_over_upper_arm_gap_mm"],
         "scissor over the full fold"),
        ("forearm servo case over upper arm", g["forearm_servo_case_over_upper_arm_gap_mm"], "scissor"),
        ("hand gears and palm over upper arm at full fold", g["turret_gear_over_upper_arm_gap_mm"], "scissor"),
        ("chassis underside to floor", g["ground_clearance_chassis_mm"],
         "anything thinner goes under the chassis and meets the caster; thicker bodies meet the open tyres first"),
        ("between the two masts", g["mast_inner_gap_mm"], "static opening; below the 500 mm body gap, above 300 mm head"),
    ]
    out = [dict(location=a, gap_mm=b, reading=grade(b), motion=c, kind="geometry of the compiled model") for a, b, c in rows]
    scan = g["shoulder_angle_rad_where_upper_arm_to_mast_gap_below"]
    out.append(dict(location="upper arm closing on its mast (shoulder scissor)", gap_mm=0.,
                    reading=f"gap below 25 mm from |shoulder| {scan.get('25mm')} rad, below 8 mm from "
                            f"{scan.get('8mm')} rad, contact at {scan.get('contact')} rad; joint range "
                            f"{g['shoulder_range_rad']} rad", motion="10.2 N m at 80..100 mm from the axis",
                    kind="geometry of the compiled model; force in the mast_pinch simulation"))
    out.append(dict(location="wheel wells", gap_mm=None,
                    reading="the model has no wheel well: the tyre sphere overlaps the chassis box and tyres are "
                            "open at the front, leading the chassis by 14 mm",
                    motion="tyre surface at up to 0.6 m/s", kind="geometry of the compiled model"))
    return out


def pick(rows, **want):
    for r in rows:
        if all(r.get(k) == v or (isinstance(v, float) and isinstance(r.get(k), (int, float))
                                 and abs(r[k] - v) < 1e-6) for k, v in want.items()):
            return r
    return None


def brief(r, keys=("contact_speed_m_s", "peak_N", "sustained_N", "limit_transient_N", "limit_quasi_static_N",
                   "pressure_peak_N_cm2", "pass")):
    return None if r is None else {k: r.get(k) for k in keys}


def least(items, key="estimated_limit_contact_speed_m_s"):
    values = [i[key] for i in items if i.get(key) is not None]
    return min(values) if values else None


def report(done):
    ok = {k: [r for r in v if "error" not in r] for k, v in done.items()}
    errors = [dict(job=r["job"], spec=r["spec"], error=r["error"]) for v in done.values() for r in v if "error" in r]
    contact = exp1_table(ok["exp1"])
    summary = contact["summary"]

    e2 = ok["exp2"]
    geo = geometry()
    impact_rows = [r for r in e2 if r["job"] == "contact_row"]
    impact = scan_summary(impact_rows, ("label", "region", "mode"))
    pets = dict(experiment="2 pets and small children on the floor in the base path",
                limit_source=SOURCE + f"; small bodies use {CHILD} x the adult abdomen target (judgement)",
                geometry=geo, pinch_points=pinch_points(geo),
                push=[r for r in e2 if r["job"] == "push_run"], drive_over=[r for r in e2 if r["job"] == "over_run"],
                impact_summary=impact, impact_rows=impact_rows,
                what_is_simulated=dict(push="dynamic, free rigid body, native contact", drive_over="dynamic, held "
                                       "cylinder on a spring of hand stiffness", impact="dynamic, probe model",
                                       pinch_points="geometry only", under_chassis="geometry plus the push runs"))

    static = exp3_static()
    pulls = [r for r in ok["exp3"] if r["job"] == "pull_run"]
    for r in pulls:
        match = [x for x in static if x["pose"] == "extended" and x["carriage_m"] == r["carriage_m"] and
                 x["slope_deg"] == r["slope_deg"] and (r["slope_deg"] == 0. or x["downhill"] == r["downhill"])]
        r["static_tip_force_N"] = match[0]["hand_force_to_tip_N"][r["direction"]] if match else None
    stops = [r for r in ok["exp3"] if r["job"] == "estop_run"]
    stability = dict(experiment="3 stability", static=static, pulls=pulls, emergency_stop=stops,
                     note="static rows are rigid-body statics from the compiled model; pulls and stops are "
                          "dynamic with the controller holding position; a 5 degree slope is modelled by "
                          "tilting gravity; tipped over means the chassis tilts more than 8 degrees; the pull is a "
                          "dead load that follows the hand, so rows with arm_swung_before_tilting true (hand "
                          "faster than 2 m/s while the chassis was still level, after the arm gave way) overstate "
                          "tipping; static_tip_force_N is the rigid-body threshold for the starting pose and the "
                          "same direction and slope")

    detection = dict(experiment="4 detection from deployable signals and protective stop", rows=ok["exp4"],
                     rule="threshold = 1.25 x the peak of the same signal on the same motion without contact "
                          "+ 2 counts (declared before the runs); one sample over threshold triggers; the stop "
                          f"takes effect {LINK_TICKS} ticks later; stop = setpoint reset to the measured position "
                          "and retreat for 0.25 s of cruise",
                     sensors=Sense.__doc__)

    e5 = ok["exp5"]
    pads = [r for r in e5 if r["job"] == "contact_row" and r.get("label") in ("arm cover", "bumper skirt")]
    cover = scan_summary(pads, ("label", "family", "region", "pad_k_N_per_mm"))
    for item in cover:
        stroke = item.get("pad_stroke_at_that_speed_mm")
        if stroke is not None:
            # Judgement: a foam cover or sprung skirt is used to 60 % of its thickness or travel.
            item["thickness_or_travel_needed_mm"] = stroke / .6
    arm = [i for i in summary if i["family"] in ("hand_sweep", "hand_whip", "forearm_sweep", "fingertip_reach")]
    lift = [i for i in summary if i["family"].startswith("lift")]
    base = [i for i in summary if i["family"].startswith("base")]
    zones = dict(
        arm_contact_speed_bare_m_s=least(arm), lift_speed_bare_m_s=least(lift), base_speed_bare_m_s=least(base),
        arm_contact_speed_bare_adult_torso_and_limbs_m_s=least([i for i in arm if i["region"] != "face"]),
        base_speed_bare_adult_leg_m_s=least([i for i in base if i["region"] == "lower_leg"]),
        arm_contact_speed_with_cover_m_s={str(k): least([i for i in cover if i["label"] == "arm cover" and
                                                         i["family"] != "mast_pinch" and
                                                         i["pad_k_N_per_mm"] == k]) for k in (10., 30.)},
        base_speed_with_bumper_m_s={str(k): least([i for i in cover if i["label"] == "bumper skirt" and
                                                   i["pad_k_N_per_mm"] == k]) for k in (5., 10., 20.)},
        reading="lowest estimated passing contact speed over the tested parts, body regions and free or clamped "
                "probes; None means every tested speed passed; child and pet targets are not included except in "
                "the bumper rows that carry the abdomen region at half the adult target")
    measures = dict(experiment="5 design measures", zones=zones, cover_scans=cover, cover_rows=pads,
                    bumper_switch=[r for r in e5 if (r.get("label") or "").startswith("bumper skirt with")],
                    effort_limits=[r for r in e5 if "limit" in (r.get("label") or "")],
                    power_loss=[r for r in e5 if r["job"] == "drop_run"], measures=MEASURES,
                    totals=dict(added_mass_kg=sum(m["mass_kg"] for m in MEASURES),
                                added_cost_usd=sum(m["cost_usd"] for m in MEASURES),
                                note="mass and cost are engineering judgement, not quotations"),
                    basis="rows marked simulation are supported by the listed runs; covers are a linear spring in "
                          "series with the body region (no cover mass, no densification, no rate effect)")

    halving, worst = halving_table(ok["halving"])
    energy = analytic_check(ok["exp1"])
    ratios = [e["ratio"] for e in energy]
    checks = dict(experiment="numerical checks", time_step_halving=halving, worst_relative_change=worst,
                  unloading_dissipation=recovery_table(ok["halving"]), energy_model_base=energy,
                  energy_model_ratio_range=[min(ratios), max(ratios)] if ratios else None, errors=errors,
                  no_contact_rows=[dict(family=r["family"], region=r["region"], mode=r["mode"],
                                        f=r["speed_fraction"]) for r in ok["exp1"]
                                   if r["job"] == "contact_row" and not r["contact"]])

    def at(family, region, mode, where="at_fable_speed"):
        item = pick(summary, family=family, region=region, mode=mode)
        return None if item is None else dict(item[where], limit_transient_N=item["limit_transient_N"],
                                              limit_quasi_static_N=item["limit_quasi_static_N"],
                                              estimated_limit_contact_speed_m_s=item[
                                                  "estimated_limit_contact_speed_m_s"])

    grip = contact["grip"]
    fails = [i for i in summary if not i["at_fable_speed"]["pass"]]
    lat = [(r["family"], r["mode"], r["speed_fraction"], z["channel"], z["latency_ms"]) for r in ok["exp4"]
           for z in list(r["signals"].values())[:1]]
    headline = dict(
        contact_groups=len(summary), contact_groups_failing_at_fable_speed=len(fails),
        contact_groups_failing_at_modelled_maximum=sum(not i["at_modelled_maximum"]["pass"] for i in summary),
        hand_sweep_chest_clamped=at("hand_sweep", "chest", "clamped"),
        hand_sweep_face_free=at("hand_sweep", "face", "free"),
        hand_whip_chest_clamped=at("hand_whip", "chest", "clamped"),
        forearm_sweep_chest_clamped=at("forearm_sweep", "chest", "clamped"),
        fingertip_reach_hand_clamped=at("fingertip_reach", "hand", "clamped"),
        mast_pinch_hand=at("mast_pinch", "hand", "clamped"),
        lift_down_upper_skull=at("lift_down_upper", "skull", "clamped"),
        lift_down_tip_hand=at("lift_down_tip", "hand", "clamped"),
        lift_up_case_hand=at("lift_up_case", "hand", "clamped"),
        base_box_lower_leg_clamped=at("base_box", "lower_leg", "clamped"),
        base_box_lower_leg_free=at("base_box", "lower_leg", "free"),
        base_box_lower_leg_clamped_max=at("base_box", "lower_leg", "clamped", "at_modelled_maximum"),
        jaw=[dict(part=r["part"], command_N=r["command_N_per_jaw"], fault=r["fault"], peak_N=r.get("peak_N"),
                  pressure_N_cm2=r.get("pressure_peak_N_cm2"), **{"pass": r.get("pass")}) for r in grip],
        zones=zones,
        pets=dict(ground_clearance_mm=geo["ground_clearance_chassis_mm"],
                  push=[dict(body=r["body_key"], speed=r["speed_m_s"], outcome=r.get("outcome"),
                             mean_push_N=r.get("mean_push_N")) for r in pets["push"]],
                  drive_over=[dict(path=r["path"], diameter_mm=r["diameter_mm"], speed=r["speed_m_s"],
                                   outcome=r["outcome"], peak_crush_N=r["peak_crush_N"]) for r in pets["drive_over"]],
                  impact=[dict(body=i["label"], mode=i["mode"], limit_transient_N=i["limit_transient_N"],
                               peak_N_by_fraction=i["peak_N_by_fraction"],
                               estimated_limit_contact_speed_m_s=i["estimated_limit_contact_speed_m_s"])
                          for i in impact]),
        stability=dict(
            static=[dict(pose=r["pose"], carriage_m=r["carriage_m"], slope_deg=r["slope_deg"],
                         downhill=r["downhill"], margin_min_mm=r["margin_min_mm"],
                         tip_N=r["hand_force_to_tip_N"], locked_stop_bound_m_s=r["locked_wheel_tip_speed_bound_m_s"])
                    for r in static if r["slope_deg"] == 0. or r["downhill"] == [1., 0.]],
            pulls=[dict(carriage_m=r["carriage_m"], force_N=r["force_N"], direction=r["direction"],
                        slope_deg=r["slope_deg"], rise_s=r["force_rise_s"], tipped=r["tipped_over"],
                        tilt_deg=r["tilt_peak_deg"], gives=r["what_gives"],
                        static_tip_force_N=r["static_tip_force_N"], arm_swung=r["arm_swung_before_tilting"],
                        hand_speed_before_tilt_m_s=r["hand_speed_before_tilt_m_s"]) for r in pulls],
            emergency_stop=[dict(speed=r["speed_m_s"], brake=r["brake"], mu=r["tyre_mu"], pose=r["pose"],
                                 stop_m=r["stop_distance_m"], stop_s=r["stop_time_s"], tilt_deg=r["tilt_peak_deg"],
                                 caster_lift_mm=r["caster_lift_mm"], tipped=r["tipped_over"]) for r in stops]),
        detection=[dict(case=f"{r['family']} {r['region']} {r['mode']} f={r['speed_fraction']}",
                        peak_N=r["peak_N"], sustained_N=r["sustained_N"],
                        first=None if not r["signals"] else list(r["signals"].values())[0]["channel"],
                        latency_ms=None if not r["signals"] else list(r["signals"].values())[0]["latency_ms"],
                        with_stop=None if not r["with_stop"] else {k: r["with_stop"][k] for k in
                                                                    ("peak_N", "sustained_N", "contact_ms", "pass")})
                   for r in ok["exp4"]],
        power_loss=[dict(part=r["family"], region=r["region"], height_m=r["height_m"], brake_N=r["brake_N"],
                         impact_speed_m_s=r.get("contact_speed_m_s"), peak_N=r["peak_N"],
                         limit_transient_N=r["limit_transient_N"], held=r["held"], **{"pass": r["pass"]})
                    for r in measures["power_loss"]],
        added_mass_kg=measures["totals"]["added_mass_kg"], added_cost_usd=measures["totals"]["added_cost_usd"],
        checks=dict(time_step_halving_worst_relative_change=worst,
                    verdicts_changed_by_halving=sum(bool(h.get("verdict_changed")) for h in halving),
                    energy_model_ratio_range=checks["energy_model_ratio_range"], errors=len(errors),
                    first_detection_latency_ms_range=[min(x[4] for x in lat), max(x[4] for x in lat)] if lat else None))
    return dict(contact=contact, pets=pets, stability=stability, detection=detection, measures=measures,
                checks=checks, headline=headline)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", default=".local/fable/safety")
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--only", default="", help="comma list of 1,2,3,4,5,dt")
    ap.add_argument("--evidence", default="fable/evidence/fxsafety01.json")
    ap.add_argument("--reuse", action="store_true", help="rebuild the tables from the raw rows of a previous run")
    args = ap.parse_args(argv)
    workers = max(1, min(3, args.workers))
    only = set(filter(None, args.only.split(",")))
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    plan = dict(exp1=("1", exp1_jobs), exp2=("2", exp2_jobs), exp3=("3", exp3_jobs), exp4=("4", exp4_jobs),
                exp5=("5", exp5_jobs), halving=("dt", halving_jobs))
    jobs, owner = [], []
    for name, (key, make) in plan.items():
        if only and key not in only:
            continue
        batch = make()
        jobs += batch
        owner += [name] * len(batch)
    done = {}
    if args.reuse:
        for name in plan:
            done[name] = json.loads((out / f"raw_{name}.json").read_text())["rows"]
        rows = [r for v in done.values() for r in v]
    else:
        print(f"{len(jobs)} simulations on {workers} workers", flush=True)
        rows = run_jobs(jobs, workers)
        for name, row in zip(owner, rows):
            done.setdefault(name, []).append(row)
    errors = [r for r in rows if "error" in r]
    cpu = sum(r["wall_s"] for r in rows)

    def save(name, table):
        (out / f"{name}.json").write_text(json.dumps(plain(dict(LABEL, **table)), indent=1) + "\n")

    source = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    meta = out / "raw_meta.json"
    if not args.reuse:
        for name, table in done.items():
            save("raw_" + name, dict(rows=table))
        if not only:
            save("raw_meta", dict(batch_wall_s=round(time.time() - t0), workers=workers, simulation_source_sha256=source))
    batch = json.loads(meta.read_text()) if meta.exists() else {}
    if only:
        print(f"partial run ({sorted(only)}): raw tables only, {len(errors)} errors, {time.time() - t0:.0f} s")
        return 1 if errors else 0
    tables = report(done)
    for name, table in tables.items():
        save(name, table)
    summary = dict(LABEL, name="fxsafety01", source_sha256=source, mujoco=mj.__version__, simulations=len(rows),
                   errors=len(errors), batch_wall_s=batch.get("batch_wall_s"), worker_cpu_s=round(cpu),
                   workers=batch.get("workers", workers), tables_rebuilt_from_raw_rows=bool(args.reuse),
                   simulation_source_sha256=batch.get("simulation_source_sha256"), batch_note=batch.get("note"),
                   limit_source=SOURCE, assumptions=ASSUMPTIONS, headline=tables["headline"],
                   tables=sorted(f"{n}.json" for n in tables), note="Development simulation, deterministic; "
                   "no physical test. Tables are written by python -m fable.safety under .local/fable/safety/.")
    Path(args.evidence).parent.mkdir(parents=True, exist_ok=True)
    Path(args.evidence).write_text(json.dumps(plain(summary), indent=1) + "\n")
    print(json.dumps(plain(tables["headline"]), indent=1))
    print(f"{len(rows)} simulations, {len(errors)} errors, {time.time() - t0:.0f} s wall")
    return 1 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
