"""Disjoint optical test of all six supported primitives under cx.device."""
import time

import mujoco as mj
import numpy as np

from . import optics, raygeometry as geometry


def synthetic():
    scene = """<mujoco><worldbody>
    <geom type="plane" size="4 4 .1"/>
    <geom type="sphere" pos="1 -.6 .83" size=".075"/>
    <geom type="cylinder" pos="1 -.3 .83" size=".079 .16" euler="10 -12 5"/>
    <geom type="capsule" pos="1 .0 .83" size=".071 .17" euler="15 24 3"/>
    <geom type="box" pos="1 .3 .83" size=".09 .085 .14" euler="8 -17 25"/>
    <geom type="ellipsoid" pos="1 .6 .83" size=".06 .095 .13" euler="4 -30 12"/>
    <geom type="sphere" pos=".4 0 1.1" size=".15" rgba="1 1 1 0"/>
    </worldbody></mujoco>"""
    m = mj.MjModel.from_xml_string(scene)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    eye = np.array([0., 0., 1.20])
    y, z = np.meshgrid(np.linspace(-.82, .82, 176), np.linspace(-.97, .12, 96))
    rays = np.stack([np.ones(y.size), y.ravel(), z.ravel()], axis=1)
    rays /= np.linalg.norm(rays, axis=1, keepdims=True)
    return m, d, eye, rays


def check(engine):
    m, d, eye, rays = synthetic()
    reference = geometry.Cast(*optics._cast(m, d, eye, rays))
    result = engine.cast(m, d, eye, rays)
    for item in (result, reference):
        item.check(len(rays), m.ngeom)
    near = [(r.distance > .28) & (r.distance < 3.) for r in (reference, result)]
    if set(reference.geometry[near[0]]) != set(range(6)):
        raise ValueError("Incomplete synthetic fixture")
    maximum = float(np.max(abs(reference.distance[near[0]]-result.distance[near[0]])))
    if (not np.array_equal(*near) or maximum > 1.e-8 or
            not np.array_equal(reference.geometry[near[0]], result.geometry[near[0]])):
        raise ValueError(f"Primitive parity check failed, maximum range deviation {maximum}")
    return dict(rays=len(rays), near=int(near[0].sum()), max_error_m=maximum)


def main():
    t = time.perf_counter()
    engine = geometry.device()
    print("Analytic CUDA raycast", engine.info, check(engine), "elapsed", time.perf_counter()-t, flush=True)


if __name__ == "__main__":
    main()
