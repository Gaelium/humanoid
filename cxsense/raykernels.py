"""Warp CUDA analytic intersections for the rigid household benchmark."""
import os

if os.environ.get("CX_GPU_GUARDED") != "1":
    raise RuntimeError("The GPU supervisor is required")

import numpy as np
import warp as wp

from .raygeometry import Cast, TYPES, upload_geometry

PLANE = wp.constant(TYPES["PLANE"])
SPHERE = wp.constant(TYPES["SPHERE"])
CAPSULE = wp.constant(TYPES["CAPSULE"])
ELLIPSOID = wp.constant(TYPES["ELLIPSOID"])
CYLINDER = wp.constant(TYPES["CYLINDER"])
BOX = wp.constant(TYPES["BOX"])


@wp.func
def roots(a: wp.float64, b: wp.float64, c: wp.float64):
    # Quadratic a t² + 2 b t + c. Skip tangencies and near-parallel side rays.
    delta = b*b-a*c
    both = wp.vec2d(wp.float64(-1), wp.float64(-1))
    if delta > wp.float64(1.e-15) and a > wp.float64(1.e-15):
        span = wp.sqrt(delta)
        both = wp.vec2d((-b-span)/a, (-b+span)/a)
    return both


@wp.func
def sphere(p: wp.vec3d, d: wp.vec3d, r: wp.float64):
    hits = roots(wp.dot(d, d), wp.dot(p, d), wp.dot(p, p)-r*r)
    if hits[0] >= wp.float64(0):
        return hits[0]
    return hits[1]


@wp.func
def slab(p: wp.vec3d, d: wp.vec3d, s: wp.vec3d):
    entry = wp.float64(-1000)
    leave = wp.float64(1000)
    for axis in range(3):
        if wp.abs(d[axis]) > wp.float64(1.e-15):
            left = (-s[axis]-p[axis])/d[axis]
            right = (s[axis]-p[axis])/d[axis]
            entry = wp.max(entry, wp.min(left, right))
            leave = wp.min(leave, wp.max(left, right))
        elif wp.abs(p[axis]) > s[axis]:
            leave = wp.float64(-1001)
    if leave < entry or leave < wp.float64(0):
        return wp.float64(-1)
    if entry >= wp.float64(0):
        return entry
    return leave


@wp.func
def barrel(p: wp.vec3d, d: wp.vec3d, r: wp.float64, h: wp.float64, rounded: bool):
    side = roots(d[0]*d[0]+d[1]*d[1], p[0]*d[0]+p[1]*d[1], p[0]*p[0]+p[1]*p[1]-r*r)
    closest = wp.float64(-1)
    for j in range(2):
        t = side[j]
        if t >= wp.float64(0) and wp.abs(p[2]+t*d[2]) <= h:
            if closest < wp.float64(0) or t < closest:
                closest = t
        sign = wp.float64(j*2-1)
        z = sign*h
        if rounded:
            q = wp.vec3d(p[0], p[1], p[2]-z)
            cap = roots(wp.dot(d, d), wp.dot(q, d), wp.dot(q, q)-r*r)
            for k in range(2):
                u = cap[k]
                if u >= wp.float64(0) and sign*(p[2]+u*d[2]) >= h:
                    if closest < wp.float64(0) or u < closest:
                        closest = u
        elif wp.abs(d[2]) > wp.float64(1.e-15):
            v = (z-p[2])/d[2]
            x = p[0]+v*d[0]
            y = p[1]+v*d[1]
            if v >= wp.float64(0) and x*x+y*y <= r*r:
                if closest < wp.float64(0) or v < closest:
                    closest = v
    return closest


@wp.func
def intersection(kind: int, p: wp.vec3d, d: wp.vec3d, size: wp.vec3d):
    if kind == BOX:
        return slab(p, d, size)
    if kind == SPHERE:
        return sphere(p, d, size[0])
    if kind == ELLIPSOID:
        return sphere(wp.cw_div(p, size), wp.cw_div(d, size), wp.float64(1))
    if kind == CAPSULE or kind == CYLINDER:
        return barrel(p, d, size[0], size[1], kind == CAPSULE)
    if kind == PLANE and d[2] < wp.float64(-1.e-15):
        z = -p[2]/d[2]
        if z >= wp.float64(0) and wp.abs(p[0]+z*d[0]) <= size[0] and wp.abs(p[1]+z*d[1]) <= size[1]:
            return z
    return wp.float64(-1)


@wp.kernel
def cast_kernel(tree: wp.uint64, ids: wp.array(dtype=int), types: wp.array(dtype=int),
                size: wp.array(dtype=wp.vec3d), centers: wp.array(dtype=wp.vec3d),
                axes: wp.array(dtype=wp.mat33d), eye: wp.vec3d, rays: wp.array(dtype=wp.vec3d),
                distances: wp.array(dtype=wp.float64), labels: wp.array(dtype=int)):
    index = wp.tid()
    direction = rays[index]
    candidates = wp.bvh_query_ray(tree, wp.vec3(eye), wp.vec3(direction))
    key = int(0)
    closest = wp.float64(-1)
    label = int(-1)
    while wp.bvh_query_next(candidates, key):
        inv = wp.transpose(axes[key])
        p = inv @ (eye-centers[key])
        d = inv @ direction
        t = intersection(types[key], p, d, size[key])
        if t >= wp.float64(0) and (closest < wp.float64(0) or t < closest or
                                    (t == closest and ids[key] < label)):
            closest = t
            label = ids[key]
    distances[index] = closest
    labels[index] = label


class Renderer:
    def __init__(self):
        wp.init()
        dev = wp.get_device("cuda:0")
        if not dev.is_cuda:
            raise RuntimeError("CUDA execution required")
        wp.set_device(dev)
        self.device = dev
        self.info = dict(warp=wp.__version__, device=dev.name, arch=int(dev.arch))

    def cast(self, model, state, eye, rays):
        if (rays.ndim != 2 or rays.shape[1] != 3 or np.shape(eye) != (3,)
                or not np.isfinite(eye).all() or not np.isfinite(rays).all()):
            raise ValueError("Expected finite rays with a common origin")
        dev = self.device
        geometry = upload_geometry(model, state)
        kinds = (int, int, wp.vec3d, wp.vec3d, wp.mat33d, wp.vec3, wp.vec3)
        values = [wp.array(np.ascontiguousarray(a), dtype=k, device=dev) for a, k in zip(geometry, kinds, strict=True)]
        tree = wp.Bvh(values[-2], values[-1])
        directions = wp.array(np.ascontiguousarray(rays), dtype=wp.vec3d, device=dev)
        distances = wp.empty(len(rays), dtype=wp.float64, device=dev)
        labels = wp.empty(len(rays), dtype=int, device=dev)
        if any(a.device != dev for a in (*values, directions, distances, labels)):
            raise RuntimeError("Non-CUDA ray buffer")
        wp.launch(cast_kernel, len(rays), inputs=[tree.id, *values[:5], wp.vec3d(*eye), directions, distances, labels],
                  device=dev)
        wp.synchronize_device(dev)
        return Cast(distances.numpy(), labels.numpy())
