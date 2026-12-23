"""Arm kinematics of the bodies whose arm is not the reference one.

Both classes are ``fable.kin.Arm`` with their own closed-form solver, so the planner keeps passing arms around
as before. ``inverse``, ``forward`` and ``elbow`` below send such an arm to its own methods and every other arm
to the original function; ``bodies.using`` puts them in place of the originals while a body is in use.

A pose that cannot be reached comes back with a negative margin, never as an exception. ``why`` names the reason.
"""
from collections import Counter
import contextlib
from dataclasses import dataclass
from typing import ClassVar

import numpy as np

from fable import kin

REASONS = ("pose_unreachable", "heading_unreachable", "joint_limit")
_inverse, _forward, _elbow = kin.inverse, kin.forward, kin.elbow


def solve2(x, y, first, second, sign):
    """Angles of a two-link chain that ends at (x, y), and the distance to the edge of its workspace."""
    r = np.hypot(x, y)
    bend = np.arccos(np.clip((r * r - first ** 2 - second ** 2) / (2. * first * second), -1., 1.))
    turn = np.arctan2(second * np.sin(bend), first + second * np.cos(bend))
    a = np.arctan2(y, x) + sign * turn
    return a, a - sign * bend, np.minimum(first + second - r, r - abs(first - second))


def tightest(q, low, high):
    return np.minimum(q - low, high - q).min(axis=-1)


@dataclass(frozen=True)
class TwoLink(kin.Arm):
    """The reference layout (lift, two level links, three wrist axes) with unequal links. ``link`` is the upper one."""
    fore: float = 0.

    def parts(self, pose, base, branch):
        p = kin.to_base(pose, base)
        yaw, pitch, roll = p[..., 3], p[..., 4], p[..., 5]
        reach = self.offset * np.cos(pitch)
        a1, a2, room = solve2(p[..., 0] - self.x0 - reach * np.cos(yaw),
                              p[..., 1] - self.side * self.shoulder - reach * np.sin(yaw), self.link, self.fore, self.side * branch)
        q = np.stack([p[..., 2] + self.offset * np.sin(pitch), kin.wrap(a1), kin.wrap(a2 - a1), kin.wrap(yaw - a2), pitch,
                      kin.wrap(roll)], axis=-1)
        return q, room, np.full_like(room, np.inf)

    def pose(self, q, base):
        q = np.asarray(q, dtype=float)
        a2 = q[..., 1] + q[..., 2]
        yaw, pitch = a2 + q[..., 3], q[..., 4]
        reach = self.offset * np.cos(pitch)
        x = self.x0 + self.link * np.cos(q[..., 1]) + self.fore * np.cos(a2) + reach * np.cos(yaw)
        y = self.side * self.shoulder + self.link * np.sin(q[..., 1]) + self.fore * np.sin(a2) + reach * np.sin(yaw)
        return kin.to_world(np.stack([x, y, q[..., 0] - self.offset * np.sin(pitch), yaw, pitch, q[..., 5]], axis=-1), base)

    def joint(self, q, base):
        return _elbow(self, q, base)


@dataclass(frozen=True)
class Serial5(kin.Arm):
    """Pan, three parallel pitch axes and roll, at a fixed height. Slot 0 of the joint vector does not move.

    The hand axis always lies in the vertical plane through the pan axis and the hand, so position fixes the
    heading. Only near a vertical hand can the roll axis supply it. The solver keeps the requested position,
    pitch and (as far as roll can) finger direction, and measures what is left: ``slack`` is the largest angle
    between the requested and the real hand axis that counts as reached.

    x0, shoulder  place of the pan axis        height, step  shoulder axis: height, and distance from the pan axis
    link, fore    upper and lower link         offset        wrist pitch axis to the point between the pads
    """
    fore: float = 0.
    height: float = 0.
    step: float = 0.
    slack: float = .10
    roles: ClassVar = ("fixed", "pan", "shoulder", "elbow", "wrist_pitch", "wrist_roll")

    def axial(self, force, q):
        """Force along the hand axis. The wrist cut lies behind the last pitch joint, so its x axis is the hand axis."""
        return float(force[0])

    def heading(self, x, y, base_x=0.):
        """The only heading a level hand can have over world point (x, y)."""
        return np.arctan2(y - self.side * self.shoulder, x - base_x - self.x0)

    def parts(self, pose, base, branch):
        p = kin.to_base(pose, base)
        x, y = p[..., 0] - self.x0, p[..., 1] - self.side * self.shoulder
        pan = np.arctan2(y, x)
        off = kin.wrap(p[..., 3] - pan)
        # (yaw, pitch, roll) and (yaw + pi, pi - pitch, roll + pi) are one hand pose: use the one nearer the pan plane.
        back = np.abs(off) > .5 * np.pi
        off = np.where(back, kin.wrap(off + np.pi), off)
        pitch = np.where(back, np.pi - p[..., 4], p[..., 4])
        roll = np.where(back, p[..., 5] + np.pi, p[..., 5])
        miss = np.arccos(np.clip(np.cos(pitch) ** 2 * np.cos(off) + np.sin(pitch) ** 2, -1., 1.))
        out = np.hypot(x, y) - self.step - self.offset * np.cos(pitch)
        up = p[..., 2] + self.offset * np.sin(pitch) - self.height
        a1, a2, room = solve2(out, up, self.link, self.fore, branch)      # elevations: branch +1 is elbow up
        middle = .5 * (self.lower + self.upper)
        q = np.stack([np.zeros_like(pan), pan, -a1, a1 - a2, pitch + a2, roll - off * np.sin(pitch)], axis=-1)
        q[..., 1:] = middle[1:] + kin.wrap(q[..., 1:] - middle[1:])
        return q, room, self.slack - miss

    def pose(self, q, base):
        q = np.asarray(q, dtype=float)
        a1 = -q[..., 2]
        a2 = a1 - q[..., 3]
        pitch = q[..., 4] - a2
        out = self.step + self.link * np.cos(a1) + self.fore * np.cos(a2) + self.offset * np.cos(pitch)
        z = self.height + self.link * np.sin(a1) + self.fore * np.sin(a2) - self.offset * np.sin(pitch)
        pan = q[..., 1]
        return kin.to_world(np.stack([self.x0 + out * np.cos(pan), self.side * self.shoulder + out * np.sin(pan), z, pan,
                                      pitch, q[..., 5]], axis=-1), base)

    def joint(self, q, base):
        q = np.asarray(q, dtype=float)
        out = self.step + self.link * np.cos(q[..., 2])
        flat = np.stack([self.x0 + out * np.cos(q[..., 1]), self.side * self.shoulder + out * np.sin(q[..., 1]),
                         self.height - self.link * np.sin(q[..., 2]), q[..., 1], 0. * out, 0. * out], axis=-1)
        return kin.to_world(flat, base)[..., :3]


OWN = (TwoLink, Serial5)
_tallies = []


@contextlib.contextmanager
def counting():
    """Counts how the poses asked of five-axis arms fared. Beside the arms, because a controller holds them and may hold no state."""
    _tallies.append(Counter())
    try:
        yield _tallies[-1]
    finally:
        _tallies.pop()


def inverse(arm, pose, base=(0., 0., 0.), branch=1):
    if not isinstance(arm, OWN):
        return _inverse(arm, pose, base, branch)
    q, room, heading = arm.parts(pose, base, branch)
    bounds = tightest(q, arm.lower, arm.upper)
    if isinstance(arm, Serial5):
        reached = room >= 0.
        inside = reached & (tightest(q[..., 1:], arm.lower[1:], arm.upper[1:]) >= 0.)
        bounds = tightest(q[..., 1:], arm.lower[1:], arm.upper[1:])
        for tally in _tallies:
            tally.update(pose_unreachable=int(np.sum(~reached)), joint_limit=int(np.sum(reached & ~inside)),
                         heading_unreachable=int(np.sum(inside & (heading < 0.))), reached=int(np.sum(inside & (heading >= 0.))))
    return q, np.minimum(np.minimum(room, bounds), heading)


def forward(arm, q, base=(0., 0., 0.)):
    return arm.pose(q, base) if isinstance(arm, OWN) else _forward(arm, q, base)


def elbow(arm, q, base=(0., 0., 0.)):
    return arm.joint(q, base) if isinstance(arm, OWN) else _elbow(arm, q, base)


def why(arm, pose, base=(0., 0., 0.)):
    """None when either elbow branch reaches ``pose``, else the mildest reason: heading, then joint limit, then distance."""
    found = []
    for branch in (1, -1):
        if inverse(arm, pose, base, branch)[1] >= 0.:
            return None
        if isinstance(arm, OWN):
            q, room, heading = arm.parts(pose, base, branch)
            slots = slice(1, None) if isinstance(arm, Serial5) else slice(None)
            bounds = tightest(q[..., slots], arm.lower[slots], arm.upper[slots])
        else:                                   # the reference arm: reach first, then its bounds
            q, _ = _inverse(arm, pose, base, branch)
            back = _forward(arm, q, base)
            room = -1. if np.linalg.norm(back[:3] - np.asarray(pose, dtype=float)[:3]) > 1e-9 else 1.
            bounds, heading = tightest(q, arm.lower, arm.upper), 1.
        found.append("pose_unreachable" if room < 0. else "joint_limit" if bounds < 0. else "heading_unreachable")
    return next(r for r in ("heading_unreachable", "joint_limit", "pose_unreachable") if r in found)
