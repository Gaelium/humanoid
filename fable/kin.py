"""Analytic kinematics of the lift + two-link planar arm + yaw/pitch/roll wrist.

Conventions match ``robot.machine.inverse``: a hand pose is
``(x, y, z, yaw, pitch, roll)`` of the TCP in the world frame, the hand axis
is ``Rz(yaw) Ry(pitch) Rx(roll)[:, 0]`` so positive pitch points the fingers
down. Unlike the inherited solver this one accepts an arbitrary planar base
pose and either elbow branch, and it is vectorized.
"""
from dataclasses import dataclass
from math import pi

import numpy as np

AXES = ("lift", "shoulder", "elbow", "yaw", "pitch", "roll")
DOWN = pi / 2.


@dataclass(frozen=True)
class Arm:
    """Geometry of one arm in the base frame. ``side`` is +1 (a, left) or -1 (b, right)."""
    side: int
    link: float       # upper and forearm length
    shoulder: float   # lateral post offset
    x0: float         # longitudinal post offset
    offset: float     # wrist pitch axis to TCP
    lower: np.ndarray  # joint lower bounds (6,)
    upper: np.ndarray  # joint upper bounds (6,)

    @property
    def tag(self):
        return "a" if self.side == 1 else "b"


def wrap(a):
    return (np.asarray(a) + pi) % (2. * pi) - pi


def to_base(pose, base):
    """World hand poses (..., 6) expressed in the frame of planar base pose (x, y, yaw)."""
    pose = np.asarray(pose, dtype=float)
    bx, by, bt = base
    c, s = np.cos(bt), np.sin(bt)
    out = pose.copy()
    dx, dy = pose[..., 0] - bx, pose[..., 1] - by
    out[..., 0] = c * dx + s * dy
    out[..., 1] = -s * dx + c * dy
    out[..., 3] = pose[..., 3] - bt
    return out


def to_world(pose, base):
    pose = np.asarray(pose, dtype=float)
    bx, by, bt = base
    c, s = np.cos(bt), np.sin(bt)
    out = pose.copy()
    out[..., 0] = bx + c * pose[..., 0] - s * pose[..., 1]
    out[..., 1] = by + s * pose[..., 0] + c * pose[..., 1]
    out[..., 3] = pose[..., 3] + bt
    return out


def inverse(arm, pose, base=(0., 0., 0.), branch=1):
    """Joint values (..., 6) and signed feasibility margin for world TCP poses.

    ``branch=+1`` is the inherited outward elbow, ``-1`` the inward elbow.
    The margin is negative when out of reach or beyond a joint bound (m or rad).
    """
    p = to_base(pose, base)
    yaw, pitch, roll = p[..., 3], p[..., 4], p[..., 5]
    reach = arm.offset * np.cos(pitch)
    x = p[..., 0] - arm.x0 - reach * np.cos(yaw)
    y = p[..., 1] - arm.side * arm.shoulder - reach * np.sin(yaw)
    r = np.hypot(x, y)
    alpha = np.arccos(np.clip(r / (2. * arm.link), -1., 1.)) * arm.side * branch
    q1 = np.arctan2(y, x) + alpha
    q2 = -2. * alpha
    q3 = wrap(yaw - q1 - q2)
    q1 = wrap(q1)
    z = p[..., 2] + arm.offset * np.sin(pitch)
    q = np.stack([z, q1, q2, q3, pitch, wrap(roll)], axis=-1)
    domain = np.minimum(2. * arm.link - r, r)
    bounds = np.minimum(q - arm.lower, arm.upper - q).min(axis=-1)
    return q, np.minimum(domain, bounds)


def forward(arm, q, base=(0., 0., 0.)):
    """World TCP pose (..., 6) for joint values (..., 6)."""
    q = np.asarray(q, dtype=float)
    a1 = q[..., 1]
    a2 = a1 + q[..., 2]
    yaw = a2 + q[..., 3]
    pitch = q[..., 4]
    reach = arm.offset * np.cos(pitch)
    x = arm.x0 + arm.link * (np.cos(a1) + np.cos(a2)) + reach * np.cos(yaw)
    y = arm.side * arm.shoulder + arm.link * (np.sin(a1) + np.sin(a2)) + reach * np.sin(yaw)
    z = q[..., 0] - arm.offset * np.sin(pitch)
    local = np.stack([x, y, z, yaw, pitch, q[..., 5]], axis=-1)
    return to_world(local, base)


def elbow(arm, q, base=(0., 0., 0.)):
    """World position of the elbow axis for clearance heuristics."""
    q = np.asarray(q, dtype=float)
    x = arm.x0 + arm.link * np.cos(q[..., 1])
    y = arm.side * arm.shoulder + arm.link * np.sin(q[..., 1])
    bx, by, bt = base
    c, s = np.cos(bt), np.sin(bt)
    return np.stack([bx + c * x - s * y, by + s * x + c * y, q[..., 0]], axis=-1)


def hand_axes(pose):
    """Rotation matrices (..., 3, 3) of hand poses: columns are approach, closing, pad-width axes."""
    pose = np.asarray(pose, dtype=float)
    a, b, c = np.cos(pose[..., 3]), np.cos(pose[..., 4]), np.cos(pose[..., 5])
    x, y, z = np.sin(pose[..., 3]), np.sin(pose[..., 4]), np.sin(pose[..., 5])
    return np.stack([np.stack([a * b, a * y * z - x * c, a * y * c + x * z], axis=-1),
                     np.stack([x * b, x * y * z + a * c, x * y * c - a * z], axis=-1),
                     np.stack([-y, b * z, b * c], axis=-1)], axis=-2)
