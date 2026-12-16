"""A second, veto-only depth check using local planes. No task or simulator inputs."""
from dataclasses import dataclass

import numpy as np

from robot import depth_pose

from .fusion import motion_check

# All thresholds in metres. A 33 ms interval at 0.20 m/s gives 6.7 mm.
THRESHOLD = .004
SIDE = .20
ROWS, COLS = 5, 7
MINIMUM = 12


@dataclass(frozen=True)
class Status:
    reference: str
    decision: str
    supported: int
    sign: int


def adjacent(shifts):
    """Require two spatially adjacent bins to agree on the direction of motion."""
    if shifts.shape != (ROWS, COLS) or np.isinf(shifts).any():
        raise ValueError("Unexpected panel map")
    for sign in (1, -1):
        active = sign*shifts > THRESHOLD
        if np.any(active[1:] & active[:-1]) or np.any(active[:, 1:] & active[:, :-1]):
            return sign
    return 0


def planes(latest, previous):
    """Use only calibrated depth and local geometry. Ignore edges and grazing views."""
    cam = latest.camera
    if previous.camera != cam:
        raise ValueError("Expected the same camera")
    rays = cam.rays.reshape(cam.height,cam.width,3)[::4, ::4]
    depth = latest.image[::4, ::4]*.001
    old = previous.image[::4, ::4]*.001
    p = rays*depth[...,None] + cam.eye
    u = p[1:-1, 2:]-p[1:-1, :-2]
    v = p[2:, 1:-1]-p[:-2, 1:-1]
    n = np.cross(u, v)
    norm = np.linalg.norm(n, axis=-1)
    x, y, h = np.moveaxis(p[1:-1,1:-1], -1, 0)
    z, before = depth[1:-1,1:-1], old[1:-1,1:-1]
    valid = ((x > .48) & (x < 1.8) & (h > .80) & (h < 1.80) & (np.abs(y) < .70)
             & (z > 0.) & (before > 0.) & (np.abs(z-before) < .040)
             & (norm > 1.e-6) & (np.abs(n[...,0]) >= .80*norm) & (np.abs(n[...,2]) <= .35*norm))
    # A hole or a step spanning any neighbour invalidates the central difference.
    for neighbour in (depth[1:-1, 2:], depth[1:-1,:-2], depth[2:,1:-1], depth[:-2,1:-1]):
        valid &= np.abs(z-neighbour) < .040
    # Point-to-plane displacement divided by the forward component of the
    # local unit normal. No correspondence or segmentation from the model.
    face = n[valid]
    scale = (face*rays[1:-1,1:-1][valid]).sum(axis=1)/face[:,0]
    movement = (before-z)[valid]*scale
    row = np.floor((h[valid]-.8)/SIDE).astype(int).clip(0, ROWS-1)
    col = np.floor((y[valid]+.7)/SIDE).astype(int).clip(0, COLS-1)
    cells = row*COLS+col
    shifts = np.full((ROWS,COLS), np.nan)
    for k in np.flatnonzero(np.bincount(cells) >= MINIMUM):
        shifts.flat[k] = np.median(movement[cells==k])
    return shifts


def check(latest, previous):
    """Never override a refusal to issue an estimate."""
    try:
        motion_check(latest, previous)
        old = "clear"
    except depth_pose.Unseen as error:
        old = str(error)
        if old not in ("no_static_reference", "background_motion"):
            raise
    if old != "clear":
        return Status(old, old, 0, 0)
    shifts = planes(latest, previous)
    sign = adjacent(shifts)
    return Status(old, "background_motion" if sign else old,
                  int(np.count_nonzero(np.isfinite(shifts))), sign)
