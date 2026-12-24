"""Exact signed distances between boxes, and from a geom to the table (bimanual-fold decision 006).

Reduced copy: their two-arm checker is left out. Use these and not mujoco.mj_geomDistance, which returns
a false 0 for some clearly separated box pairs in MuJoCo 3.7.0 (their finding) and in 3.3.7 (our reader's
check: 118 of 5,750 pairs). Overlapping boxes: minus the smallest overlap over the 15 separating axes.
"""

from __future__ import annotations

import math
from typing import Sequence

import mujoco
import numpy as np
from scipy.optimize import lsq_linear

_BOX = mujoco.mjtGeom.mjGEOM_BOX
_MESH = mujoco.mjtGeom.mjGEOM_MESH


# ---------------------------------------------------------------------------
# Exact distances
# ---------------------------------------------------------------------------


def box_box_distance(
    c1: np.ndarray, r1: np.ndarray, s1: np.ndarray, c2: np.ndarray, r2: np.ndarray, s2: np.ndarray
) -> float:
    """Signed distance between two solid boxes (centre, rotation, half-sizes)."""
    a = np.hstack([r1, -r2])
    b = np.asarray(c2, float) - np.asarray(c1, float)
    lo = np.concatenate([-s1, -s2])
    sol = lsq_linear(a, b, bounds=(lo, -lo), method="bvls", tol=1e-14)
    if sol.status < 1:  # 0: iteration limit; -1: no progress. Never seen (decision 006), but this is a safety check.
        raise RuntimeError(f"box-box distance: BVLS did not converge (status {sol.status}: {sol.message})")
    dist = float(np.linalg.norm(a @ sol.x - b))
    if dist > 1e-9:
        return dist
    axes = [r1[:, i] for i in range(3)] + [r2[:, i] for i in range(3)]
    for i in range(3):
        for j in range(3):
            v = np.cross(r1[:, i], r2[:, j])
            n = float(np.linalg.norm(v))
            if n > 1e-9:
                axes.append(v / n)
    overlap = math.inf
    for ax in axes:
        ov = float(np.abs(r1.T @ ax) @ s1 + np.abs(r2.T @ ax) @ s2 - abs(b @ ax))
        overlap = min(overlap, ov)
    return -max(overlap, 0.0)


def joint_levers(model: mujoco.MjModel, data: mujoco.MjData, joints: Sequence[int], geoms: Sequence[int]) -> np.ndarray:
    """Per hinge joint j, an upper bound L_j on |p - anchor_j| over every point p of the given geoms that j moves.

    For a geom g on a body below j, with a_k the anchor of the nearest jointed
    body at or above g's body and a_j ... a_k the anchors of the jointed bodies
    on the path from j down to it:
        L_j(g) = |x_g - a_k| + rbound_g + sum of |a_(i+1) - a_i| along the path,
    and L_j = max over g (0 if j moves none of them). Each term joins two points
    fixed in one body's frame, so L_j does not depend on the configuration.
    Then a straight joint-space move dq displaces every geom point by at most
    sum_j |dq_j| L_j. `data` must hold kinematics (any configuration).
    """
    jset = {int(j) for j in joints}
    for j in jset:
        if model.jnt_type[j] != mujoco.mjtJoint.mjJNT_HINGE:
            raise ValueError(f"joint {j} is not a hinge")
    out = np.zeros(len(joints))
    for g in geoms:
        anchors: list[tuple[int, np.ndarray]] = []  # (joint, anchor) from g's body upward
        b = int(model.geom_bodyid[g])
        while b > 0:
            for j in range(model.body_jntadr[b], model.body_jntadr[b] + model.body_jntnum[b]):
                anchors.append((j, data.xanchor[j].copy()))
            b = int(model.body_parentid[b])
        if not anchors:
            continue
        reach = float(np.linalg.norm(data.geom_xpos[g] - anchors[0][1])) + float(model.geom_rbound[g])
        for i, (j, a) in enumerate(anchors):
            if i > 0:
                reach += float(np.linalg.norm(a - anchors[i - 1][1]))
            if j in jset:
                k = list(joints).index(j)
                out[k] = max(out[k], reach)
    return out


def plane_distance(model: mujoco.MjModel, data: mujoco.MjData, g: int, plane_z: float = 0.0) -> float:
    """Signed distance from geom g to the horizontal plane z = plane_z (lowest point minus plane_z)."""
    c = data.geom_xpos[g]
    r = data.geom_xmat[g].reshape(3, 3)
    s = model.geom_size[g]
    t = model.geom_type[g]
    if t == _BOX:
        low = c[2] - float(np.abs(r[2]) @ s)
    elif t == _MESH:
        mid = model.geom_dataid[g]
        v = model.mesh_vert[model.mesh_vertadr[mid] : model.mesh_vertadr[mid] + model.mesh_vertnum[mid]]
        low = float((c[2] + v @ r[2]).min())
    elif t == mujoco.mjtGeom.mjGEOM_SPHERE:
        low = c[2] - s[0]
    elif t == mujoco.mjtGeom.mjGEOM_CAPSULE:
        low = c[2] - abs(r[2, 2]) * s[1] - s[0]
    elif t == mujoco.mjtGeom.mjGEOM_CYLINDER:
        low = c[2] - abs(r[2, 2]) * s[1] - s[0] * math.sqrt(max(0.0, 1.0 - r[2, 2] ** 2))
    else:
        raise NotImplementedError(f"plane distance for geom type {t}")
    return float(low - plane_z)
