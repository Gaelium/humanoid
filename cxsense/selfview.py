"""Depth veto with optional self-occlusion exclusion and wheel odometry.

No simulated scene, commanded path, true platform transform or article label is an input.
The projected robot is generated once from its nominal kinematic model.
"""
from dataclasses import dataclass
from math import cos, sin
from xml.etree import ElementTree

import mujoco as mj
import numpy as np
from scipy.ndimage import maximum_filter

from robot import home_layout, home_view, machine
from . import depthbench, optics

JOINTS = tuple(t+n for t in "ab" for n in machine.AXES)
GAPS = tuple(t+n for t in "ab" for n in "lr")
METHODS = ("D", "M", "P")
RADIUS = 8
FRAME_MS = 50


@dataclass(frozen=True)
class Packet:
    """Delayed output encoders. Tuple fields isolate the sensor from simulator arrays."""
    measured_ms: int
    joint: tuple
    gap: tuple
    wheels: tuple

    def __post_init__(self):
        if (type(self.measured_ms) is not int or self.measured_ms < 0 or
                not all(type(x) is tuple for x in (self.joint, self.gap, self.wheels)) or
                (len(self.joint), len(self.gap), len(self.wheels)) != (12, 4, 2) or
                not np.isfinite((*self.joint, *self.gap, *self.wheels)).all()):
            raise ValueError("Malformed delayed feedback")


@dataclass(frozen=True)
class Input:
    """Nominal calibration, two observations and their delayed encoder packets."""
    a: optics.Frame
    b: optics.Frame
    first: Packet
    last: Packet
    latest_ms: int

    def valid(self):
        return (self.a.camera == self.b.camera == home_view.calibration("right")
                and self.latest_ms-self.last.measured_ms == FRAME_MS
                and self.last.measured_ms-self.first.measured_ms == FRAME_MS)


def nominal():
    config = dict(task="plate", mode="M", seed=0, camera_mount="right", cell="nominal")
    _, _, _, xml = home_view.initial(config, home_layout.nominal("plate"))
    doc = ElementTree.fromstring(xml)
    world = doc.find("worldbody")
    for item in list(world):
        if item.tag != "body" or item.get("name") != "base":
            world.remove(item)
    standalone = ElementTree.tostring(doc, encoding="unicode")
    m = mj.MjModel.from_xml_string(standalone)
    if (not np.all(m.body_rootid[m.geom_bodyid] == m.body("base").id)
            or any(m.joint(name).id < 0 for name in (*JOINTS, *GAPS))):
        raise ValueError("Expected the stand-alone robot")
    return standalone, m


class Projector:
    """Predict the robot silhouette from old arm encoders in chassis coordinates."""
    def __init__(self, renderer):
        self.xml, self.m = nominal()
        self.v = mj.MjData(self.m)
        self.camera = home_view.calibration("right")
        rays = self.camera.rays
        self.rays = np.ascontiguousarray(rays/np.linalg.norm(rays, axis=1)[:, None])
        self.renderer = renderer

    def mask(self, packet):
        v = self.v
        for name, value in zip((*JOINTS, *GAPS), (*packet.joint, *packet.gap), strict=True):
            v.joint(name).qpos[0] = value
        for side in "ab":
            v.joint(side+"weight").qpos[0] = 1.44-v.joint(side+"lift").qpos[0]
        # No readout of the passive slider, base pose, target or wheel contacts.
        mj.mj_forward(self.m, v)
        cast = self.renderer.cast(self.m, v, np.asarray(self.camera.eye), self.rays)
        hits = (cast.distance >= 0).reshape(self.camera.height, self.camera.width)
        return maximum_filter(hits, size=RADIUS*2+1, mode="constant", cval=False)


def relative(first, last):
    """Constant-curvature odometry for one pair, using only delayed sensor packets."""
    forward = last.wheels[0]-first.wheels[0]
    turn = last.wheels[1]-first.wheels[1]
    if abs(forward) > .04 or abs(turn) > .05:
        return None
    length = forward*np.sinc(.5*turn/np.pi)
    origin = np.array([length*cos(.5*turn), length*sin(.5*turn), 0.])
    rotation = np.array([[cos(turn), -sin(turn), 0.], [sin(turn), cos(turn), 0.], [0., 0., 1.]])
    return origin, rotation


def register(camera, depth, motion):
    """Project the first measured surface into the latest estimated base frame.

    Keep the nearest observed point when several measurements project to one pixel.
    Never infer depth at an unsampled ray.
    """
    origin, rotation = motion
    cloud = (camera.cloud(depth)-origin)@rotation
    xyz = (cloud-camera.eye)@camera.axes.T
    valid = (xyz[:, 2] > .28) & (xyz[:, 2] < 3.)
    x, y, z = xyz[valid].T
    col = np.floor(camera.width*.5+camera.f*x/z).astype(int)
    row = np.floor(camera.height*.5+camera.f*y/z).astype(int)
    valid = (col >= 0) & (col < camera.width) & (row >= 0) & (row < camera.height)
    out = np.full(depth.shape, 65535, dtype=np.uint16)
    np.minimum.at(out, (row[valid], col[valid]), np.rint(1000*z[valid]).astype(np.uint16))
    out[out == 65535] = 0
    return out


def prepare(view, method, projector):
    if method not in METHODS:
        raise ValueError("Unsupported veto")
    if not view.valid():
        return None, "timing_or_calibration"
    if method == "D":
        return (view.a, view.b), ""
    motion = relative(view.first, view.last)
    if motion is None:
        return None, "odometry"
    a, b = projector.mask(view.first), projector.mask(view.last)
    mask = a | b
    earlier = np.where(mask, 0, view.a.image).astype(np.uint16)
    if method == "P":
        earlier = register(view.a.camera, earlier, motion)
        earlier[mask] = 0
    latest = np.where(mask, 0, view.b.image).astype(np.uint16)
    return (optics.Frame(view.a.camera, earlier), optics.Frame(view.b.camera, latest)), ""


def decide(engine, prepared):
    frames, reason = prepared
    if frames is None:
        return dict(result="unknown", reason=reason)
    return depthbench.classify(*engine.compare(*frames))


def attributed(unchanged, changed):
    """Only count an explicit detection when the matched no-event pair passed."""
    return unchanged["result"] == "pass" and changed["result"] == "changed"
