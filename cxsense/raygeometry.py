"""Simulator-side primitive optics only. No estimates or camera decisions."""
from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from robot import depth, home_view

from .optics import Frame

GEOMS = ("PLANE", "SPHERE", "CAPSULE", "ELLIPSOID", "CYLINDER", "BOX")
TYPES = {k: int(getattr(mj.mjtGeom, "mjGEOM_"+k)) for k in GEOMS}
PADDING = 1.e-5


def half_size(kind, size):
    """Conservative local enclosure of a finite primitive, in metres."""
    if not np.isin(kind, list(TYPES.values())).all():
        raise ValueError("Unsupported visible geometry")
    local = np.array(size, dtype=np.float64, copy=True)
    if not np.isfinite(local).all() or np.any(local < 0.):
        raise ValueError("Malformed primitive")
    for name in ("CAPSULE", "CYLINDER", "SPHERE"):
        active = kind == TYPES[name]
        radius, h = size[active, :2].T
        local[active, 1] = radius
        if name == "CAPSULE":
            local[active, 2] = radius+h
        elif name == "CYLINDER":
            local[active, 2] = h
        else:
            local[active, 2] = radius
    floor = kind == TYPES["PLANE"]
    if np.any(local[floor, :2] <= 0.) or np.any(local[~floor] <= 0.):
        raise ValueError("Infinite or degenerate primitive")
    local[floor, 2] = 0.
    return local


def boxes(kind, size, pos, rotation):
    local = half_size(kind, size)
    extent = (np.abs(rotation)@local[:, :, None]).squeeze(2)+PADDING
    if not np.isfinite(pos).all() or not np.isfinite(extent).all() or np.max(abs(pos)+extent) > 24.:
        raise ValueError("Unexpected extent for household optics")
    return (pos-extent).astype(np.float32), (pos+extent).astype(np.float32)


def visible(model):
    alpha = model.geom_rgba[:, 3].copy()
    material = model.geom_matid >= 0
    alpha[material] = model.mat_rgba[model.geom_matid[material], 3]
    ids = np.flatnonzero(alpha != 0.).astype(np.int32)
    if not len(ids) or getattr(model, "nflex", 0):
        raise ValueError("Need a rigid, visible scene")
    return ids


def upload_geometry(model, state):
    ids = visible(model)
    kind = np.asarray(model.geom_type[ids], np.int32)
    size = np.asarray(model.geom_size[ids], np.float64)
    pos = np.asarray(state.geom_xpos[ids], np.float64)
    rotation = np.asarray(state.geom_xmat[ids], np.float64).reshape(-1, 3, 3)
    lo, hi = boxes(kind, size, pos, rotation)
    return ids, kind, size, pos, rotation, lo, hi


@dataclass(frozen=True)
class Cast:
    distance: np.ndarray
    geometry: np.ndarray

    def check(self, n, count):
        if (self.distance.shape != (n,) or self.geometry.shape != (n,)
                or self.distance.dtype != np.float64 or self.geometry.dtype != np.int32
                or not np.isfinite(self.distance).all() or np.any(self.geometry < -1)
                or np.any(self.geometry >= count) or np.any((self.distance < 0) != (self.geometry < 0))):
            raise ValueError("Invalid raycast records")


def source(seed, drift=False):
    sensor = depth.Synthetic(home_view.calibration("right"), seed)
    vectors = sensor.vec
    if drift:
        vectors = Rotation.from_euler("xyz", [.10, .25, -.12], degrees=True).apply(vectors)
    return sensor, np.ascontiguousarray(vectors)


def exposure(sensor, distance, seed, slot, profile):
    """The original static optics noise sequence, independent of backend.

    Use full-precision distances. A changed visibility mask can shift all
    subsequent normal draws. Do not restore CPU masks in a GPU rendering.
    """
    if slot not in ("R", "R2") or profile not in ("nominal", "drift", "dusk", "glare"):
        raise ValueError("Unregistered static optical configuration")
    camera = sensor.cam
    z = distance*sensor.cos
    good = (z > .28) & (z < 3.)
    index = int(slot == "R2")
    if index:
        noise_source = np.random.default_rng([seed, 12361])
    else:
        # The original sensor consumed three offset and three rotation draws.
        noise_source = np.random.default_rng([seed, 153])
        noise_source.random(6)
    rng = np.random.default_rng([seed, 13577, index])
    noise, drop = sensor.noise, sensor.drop
    if profile == "dusk":
        static = np.random.default_rng([seed, 6593, 0])
        tiles = (static.random((12, 16)) > .15) & (rng.random((12, 16)) > .20)
        good &= tiles.repeat(32, axis=0).repeat(32, axis=1).ravel()
        noise, drop = .0024, .12
    if profile == "glare":
        y, x = np.indices((camera.height, camera.width))
        band = abs(y-camera.height/2-.52*(x-camera.width/2)) < 26.
        u = rng.random(len(z))
        good &= ~band.ravel() | (u > .70)
        z[good & band.ravel() & (u < .88)] += .035
    good &= noise_source.random(len(z)) > drop
    valid = z[good]
    scale = 1.005 if profile == "drift" else 1.
    values = valid*scale + noise_source.normal(size=len(valid))*noise*(.5+.5*valid*valid)
    image = np.zeros((camera.height, camera.width), np.uint16)
    image.ravel()[good] = np.rint(values*1000.)
    return Frame(camera, image)


def device():
    import os
    if os.environ.get("CX_GPU_GUARDED") != "1":
        raise RuntimeError("Use cx.device for the CUDA renderer")
    from . import raykernels
    return raykernels.Renderer()
