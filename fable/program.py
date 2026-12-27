"""Timed whole-body programs made of joint-space and Cartesian segments.

A program is a list of named segments. Within a segment each arm either
interpolates joint values (rest to rest) or moves its TCP on a straight world
line with a fixed elbow branch, and the base reference moves along x. The
object exposes the attributes the inherited scorer reads from a reference
program (``names``, ``grips``, ``path.t``, ``duration``, ``scene``, ``c``,
``gap``, ``effort``, ``check``) so ``robot.home.Task`` runs unchanged.
"""
from bisect import bisect_right
from math import ceil
from types import SimpleNamespace

import numpy as np

from robot import home_motion as motion

from . import kin

TAGS = "ab"
# Fraction of each modelled joint speed limit a reference may request. The geared wrist
# motors are voltage limited (79 % PWM): back-EMF at the full modelled pitch speed leaves
# no torque margin, so wrist axes are held to a lower fraction.
SPEED_USE = np.array([.80, .80, .80, .60, .52, .60])
MIN_TIME = .40


def smooth(s):
    return s ** 3 * (10 - 15 * s + 6 * s * s)


def smooth_rate(s):
    return 30 * s * s * (1 - s) ** 2


class Segment:
    __slots__ = ("name", "grip", "t0", "t1", "q0", "q1", "cart", "base0", "base1")

    def __init__(self, name, grip, q0, q1, cart, base0, base1):
        self.name, self.grip = name, grip
        self.q0, self.q1 = q0, q1          # (2, 6) joint values at the ends
        self.cart = cart                    # {tag: (pose0, pose1, branch)} for straight TCP lines
        self.base0, self.base1 = base0, base1
        self.t0 = self.t1 = 0.

    def joints(self, s, arms, base):
        q = self.q0 + s * (self.q1 - self.q0)
        for tag, (p0, p1, branch) in self.cart.items():
            i = TAGS.index(tag)
            delta = p1 - p0
            delta[3] = kin.wrap(delta[3])
            q[i], _ = kin.inverse(arms[tag], p0 + s * delta, (base, 0., 0.), branch)
            # Keep the wrist yaw continuous across the +-pi seam.
            q[i, 3] = self.q0[i, 3] + kin.wrap(q[i, 3] - self.q0[i, 3])
        return q


class Program:
    def __init__(self, c, arms, velocity, stow, primary="a"):
        self.c = c
        self.arms = arms
        self.velocity = np.asarray(velocity, dtype=float)
        self.scene = dict(c["room"], strategy="planned")
        self.primary = primary
        self.segments = []
        self.q = np.array(stow, dtype=float).reshape(2, 6)
        # Shared lift carriage (hardware hypothesis): an arm parked at ``rest`` rides at the
        # lift of the working arm, the same rule as ``fable.world.World.set``.
        self.tie = bool(c.get("tied"))
        self.rest = self.q.copy()
        self.base = 0.
        self.gap = .092
        self.effort = 9.
        self.reach = 1.
        self.screen = None
        self.notes = {}
        # ``home_room.mobile`` resets both arms at the first row's hand poses.
        rows = np.array([[0., 0., *motion.stowed().ravel()]])
        self.path = SimpleNamespace(values=rows[:, 1:], t=[0.])

    # --- construction ----------------------------------------------------
    def shut(self, name, seconds, width):
        """Seconds for the segment ``name`` in which jaws close from ``gap`` to ``width`` and take hold: the usual ``seconds``, or more where the hand needs more. How it
        closes stands in the robot description (c["closing"], from bodies.settings: hardware.hand.mjcf.Closing.times). A hand that says nothing there closes as these programs
        have always reckoned, and keeps their times."""
        own = self.c.get("closing")
        if not own:
            return seconds
        way = max(0., .5 * (self.gap - width))
        quick = min(way, own["quick_m"])
        need = own["start_s"] + quick / own["quick_m_s"] + (way - quick) / own["slow_m_s"] + own["press_s"]
        if need <= seconds:
            return seconds
        self.notes.setdefault("closing_s", {})[name] = [round(float(seconds), 2), round(float(need), 2)]     # for the record: the usual time and the one it gets
        return need

    def add(self, name, seconds=MIN_TIME, joints=None, cart=None, grip="", base=None):
        """Append a segment. ``joints`` maps tag -> goal (6,), ``cart`` maps tag -> (pose1, branch)."""
        q1 = self.q.copy()
        lines = {}
        base1 = self.base if base is None else base
        for tag, goal in (joints or {}).items():
            q1[TAGS.index(tag)] = goal
        for tag, (pose1, branch) in (cart or {}).items():
            i = TAGS.index(tag)
            pose0 = kin.forward(self.arms[tag], self.q[i], (self.base, 0., 0.))
            pose1 = np.asarray(pose1, dtype=float).copy()
            pose1[3] = pose0[3] + kin.wrap(pose1[3] - pose0[3])
            lines[tag] = (pose0, pose1, branch)
            goal, margin = kin.inverse(self.arms[tag], pose1, (base1, 0., 0.), branch)
            goal[3] = self.q[i, 3] + kin.wrap(goal[3] - self.q[i, 3])
            self.reach = min(self.reach, float(margin))
            q1[i] = goal
        seg = Segment(name, grip, self.q.copy(), q1, lines, self.base, base1)
        seconds = max(seconds, MIN_TIME, 1.875 * abs(base1 - self.base) / .31)
        if lines or not np.array_equal(self.q, q1):
            s = np.linspace(0., 1., 101)
            values = np.stack([seg.joints(x, self.arms, self.base + x * (base1 - self.base)) for x in smooth(s)])
            # Peak joint speed of the quintic over the unit interval.
            rate = np.abs(np.diff(values, axis=0)).max(axis=(0,)) * 100. / (self.velocity * SPEED_USE)
            seconds = max(seconds, float(rate.max()))
        seg.t0 = self.path.t[-1]
        seg.t1 = round(seg.t0 + ceil(100. * seconds) / 100., 5)
        self.segments.append(seg)
        self.path.t.append(seg.t1)
        self.q, self.base = q1, base1
        return seg

    def finish(self):
        self.names = [s.name for s in self.segments]
        self.grips = [s.grip for s in self.segments]
        self.duration = self.path.t[-1]
        t = np.arange(round(self.duration * 200) + 1) * .005
        q = np.stack([self.at(x)[1] for x in t])
        low = np.stack([self.arms[k].lower for k in TAGS])
        high = np.stack([self.arms[k].upper for k in TAGS])
        margin = np.minimum(q - low, high - q)
        speed = np.max(np.abs(np.diff(q, axis=0)) / self.velocity * 200., axis=(0, 1))
        ai = np.unravel_index(margin.argmin(), margin.shape)
        self.check = dict(reach_mm=1000. * self.reach, axis_margin=np.min(margin, axis=(0, 1)),
                          worst_axis=int(ai[-1]), worst_s=float(t[ai[0]]), ratios=speed,
                          speed_ratio=float(speed.max()), time_s=self.duration,
                          feasible=bool(self.reach >= 0. and margin.min() >= 0. and speed.max() <= 1.001))
        return self

    # --- sampling --------------------------------------------------------
    def index(self, t):
        return min(len(self.segments) - 1, bisect_right(self.path.t, t) - 1)

    def phase(self, t):
        return self.segments[self.index(t)].name

    def at(self, t):
        """Phase name, joint goals (2, 6), base x reference, base feedforward speed, closed arms."""
        seg = self.segments[self.index(t)]
        h = seg.t1 - seg.t0
        u = min(1., max(0., (t - seg.t0) / h))
        s = smooth(u)
        base = seg.base0 + s * (seg.base1 - seg.base0)
        vel = (seg.base1 - seg.base0) * smooth_rate(u) / h
        q = seg.joints(s, self.arms, base)
        if self.tie:
            parked = np.array_equal(q[0], self.rest[0]), np.array_equal(q[1], self.rest[1])
            if parked[0] != parked[1]:
                follower = 0 if parked[0] else 1
                q[follower, 0] = q[1 - follower, 0]
        return seg.name, q, base, vel, seg.grip

    def recipe(self):
        """Canonical content for hashing the commanded motion."""
        rows = [[s.name, s.grip, s.t0, s.t1, s.q0.tolist(), s.q1.tolist(), s.base0, s.base1,
                 {k: [a.tolist(), b.tolist(), int(br)] for k, (a, b, br) in s.cart.items()}]
                for s in self.segments]
        if self.tie:
            rows.append(["tied", self.rest.tolist()])
        return rows
