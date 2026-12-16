"""Camera stress variants. Pose and time parameters remain inside the renderer."""
from math import cos, sin

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from robot import depth, home_view

from . import optics

# The original moving profile is +0.20 m/s, +10 degrees/s at phase 0.
VARIANTS = {"reverse": (-.20, -10., 0.), "right_turn": (.20, -10., .5*np.pi),
            "back_left": (-.20, 10., 1.5*np.pi), "vibration": (0., 0., .5*np.pi)}


def capture(model, data, seed, slot, profile):
    if profile not in VARIANTS:
        return optics.observe(model, data, seed, slot, profile)
    cam = home_view.calibration("left" if slot == "L" else "right")
    sensor = depth.Synthetic(cam, seed + (13571 if slot == "L" else 0))
    if slot == "R2":
        sensor.rng = np.random.default_rng([seed, 12361])
    offset = (0., -1./30., -.008)[optics.SLOTS.index(slot)]
    z = raster(model, data, sensor, offset, *VARIANTS[profile])
    good = (z > .28) & (z < 3.) & (sensor.rng.random(len(z)) > sensor.drop)
    v = z[good]
    value = v + sensor.rng.normal(size=len(v))*sensor.noise*(.5 + .5*v*v)
    image = np.zeros((cam.height, cam.width), np.uint16)
    image.ravel()[good] = np.rint(value*1000)
    return optics.Frame(cam, image)


def raster(model, data, sensor, offset, speed, turn_deg_s, phase_rad):
    """The cxview01 rolling model with signed motion and vibration phase."""
    cam = sensor.cam
    work = mj.MjData(model)
    work.qpos[:] = data.qpos
    root = work.joint("chassis").qpos
    if not np.allclose(root, [0., 0., 0., 1., 0., 0., 0.]):
        raise ValueError("Expect the chassis at the G8 origin")
    depth_m = np.empty(len(sensor.vec))
    for indices in np.array_split(np.arange(cam.height), 16):
        first, last = indices[0], indices[-1]+1
        sl = slice(first*cam.width, last*cam.width)
        phase = (.5*(first+last)/cam.height)-.5
        t = offset - .040 + .016*phase
        yaw = np.deg2rad(turn_deg_s)*t
        root[0] = speed*t
        root[3:] = [cos(.5*yaw), 0., 0., sin(.5*yaw)]
        mj.mj_forward(model, work)
        rigid = Rotation.from_rotvec([0., 0., yaw])
        eye = root[:3]+rigid.apply(sensor.origin)
        vib = np.deg2rad(.12)*sin(2.*np.pi*44.*t + phase_rad)
        angle = rigid*Rotation.from_rotvec([0., vib, 0.])
        ray = angle.apply(sensor.vec[sl])
        depth_m[sl] = optics._cast(model, work, eye, ray)[0]*sensor.cos[sl]
    return depth_m
