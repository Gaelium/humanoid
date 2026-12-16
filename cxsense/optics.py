"""Simulator-side optical faults. Only nominal calibration and uint16 pixels leave here."""
from contextlib import contextmanager
from dataclasses import dataclass
from hashlib import sha256
from math import cos, sin
from unittest.mock import patch

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from robot import depth, home_view

PROFILES = ("nominal", "dusk", "drift", "moving", "glare", "glass")
GLASS_TASKS = ("cup", "mug", "plate", "bowl", "sink", "rack", "shelf")
SLOTS = ("R", "R2", "L")


@dataclass(frozen=True, slots=True)
class Frame:
    camera: depth.Camera
    image: np.ndarray

    def __post_init__(self):
        c = self.camera
        if self.image.dtype != np.uint16 or self.image.shape != (c.height, c.width):
            raise ValueError("Expected a calibrated uint16 image in millimetres")
        # No shared backing array, simulator-side masks, labels or confidence hints.
        image = np.frombuffer(self.image.tobytes(), np.uint16).reshape(self.image.shape)
        object.__setattr__(self, "image", image)

    @property
    def digest(self):
        return sha256(self.image.astype("<u2").tobytes()).hexdigest()


@contextmanager
def rig(package):
    """Use one plant across frame generation, planning and execution in an isolated worker."""
    if package == "checkpoint":
        yield
        return
    if package not in ("single", "pair"):
        raise ValueError("Unknown camera package")
    original = home_view.mount

    def assembly(view):
        if view != "right":
            raise ValueError("Expected the right reference post")
        # Keep the original 116 g housed mass and enlarge the Mini width to
        # 134.5 mm, including 5 mm lateral guards. Use the original envelope
        # on the second post, where a 90 mm unit fits laterally.
        from xml.etree import ElementTree as ET

        head = ET.fromstring("<assembly>" + original(view) + "</assembly>")
        item = head.find("geom[@name='depth_unit']")
        item.set("size", ".06725 .017 .017")
        assembly = "".join(ET.tostring(x, encoding="unicode") for x in head)
        if package == "pair":
            assembly += (original("left").replace('"camera_seat"', '"camera_seat_l"')
                         .replace('"depth_unit"', '"depth_unit_l"'))
        return assembly

    # home_room.mobile resolves the mount at build time. Do not modify the
    # historical module or patch its camera calibration or scoring paths.
    with patch.object(home_view, "mount", assembly):
        yield


def _cast(model, data, eye, rays, mask=None):
    distance, labels = np.empty(len(rays)), np.empty(len(rays), np.int32)
    extra = (None,) if mj.mj_version() >= 4001000 else ()
    mj.mj_multiRay(model, data, np.ascontiguousarray(eye), np.ascontiguousarray(rays).ravel(),
                   mask, 1, -1, labels, distance, *extra, len(rays), 3.2)
    return distance, labels


def _glass(model, data, sensor, distance, labels, rng):
    # Material intervention in the renderer only. Some pixels see the article,
    # others see no return or the background behind it. Restore group metadata
    # even in the event of a failed recast.
    glass = model.body_rootid[model.geom_bodyid] == model.body("article").id
    hits = np.flatnonzero((labels >= 0) & glass[labels.clip(min=0)])
    draw = rng.random(len(hits))
    distance[hits[draw < .18]] = -1.
    through = hits[(draw >= .18) & (draw < .96)]
    if len(through):
        groups = model.geom_group.copy()
        try:
            model.geom_group[:] = glass
            mask = np.array([1, 0, 1, 1, 1, 1], dtype=np.uint8)
            distance[through] = _cast(model, data, sensor.origin, sensor.vec[through], mask)[0]
        finally:
            model.geom_group[:] = groups


def _moving(model, data, sensor, offset):
    """Band-wise rolling capture ending before the stowed evaluation pose."""
    cam = sensor.cam
    work = mj.MjData(model)
    work.qpos[:] = data.qpos
    root = work.joint("chassis").qpos
    if not np.allclose(root, [0., 0., 0., 1., 0., 0., 0.]):
        raise ValueError("Moving profile assumes the G8 chassis origin")
    depth_m = np.empty(len(sensor.vec))
    for indices in np.array_split(np.arange(cam.height), 16):
        first, last = indices[0], indices[-1] + 1
        sl = slice(first * cam.width, last * cam.width)
        phase = (.5 * (first + last) / cam.height) - .5
        t = offset - .040 + .016 * phase
        yaw = np.deg2rad(10.) * t
        root[0] = .20 * t
        root[3:] = [cos(.5 * yaw), 0., 0., sin(.5 * yaw)]
        mj.mj_forward(model, work)
        rigid = Rotation.from_rotvec([0., 0., yaw])
        eye = root[:3] + rigid.apply(sensor.origin)
        vib = np.deg2rad(.12) * sin(2. * np.pi * 44. * t)
        angle = rigid * Rotation.from_rotvec([0., vib, 0.])
        ray = angle.apply(sensor.vec[sl])
        depth_m[sl] = _cast(model, work, eye, ray)[0] * sensor.cos[sl]
    return depth_m


def observe(model, data, seed, slot, profile):
    """Render one view of the same stowed state for each matched policy.

    Profiles are engineering stress tests. No device performance is inferred
    from the chosen amplitudes or independence of errors.
    """
    if slot not in SLOTS or profile not in PROFILES:
        raise ValueError("Unknown view or optical profile")
    cam = home_view.calibration("left" if slot == "L" else "right")
    index = SLOTS.index(slot)
    # Repeated captures retain extrinsic errors. The opposite post has
    # independent small mounting errors but shares the imposed drift.
    sensor = depth.Synthetic(cam, seed + (13571 if slot == "L" else 0))
    if slot == "R2":
        sensor.rng = np.random.default_rng([seed, 12361])
    if profile == "nominal":
        return Frame(cam, sensor.read(model, data))

    rng = np.random.default_rng([seed, 13577, index])
    noise, dropout, scale = sensor.noise, sensor.drop, 1.
    if profile == "moving":
        offset = (0., -1./30., -.008)[index]
        z = _moving(model, data, sensor, offset)
    else:
        vectors = sensor.vec
        if profile == "drift":
            model_error = Rotation.from_euler("xyz", [.10, .25, -.12], degrees=True)
            vectors = model_error.apply(vectors)
            scale = 1.005
        distance, labels = _cast(model, data, sensor.origin, vectors)
        if profile == "glass":
            _glass(model, data, sensor, distance, labels, rng)
        z = distance * sensor.cos
    good = (z > .28) & (z < 3.)
    if profile == "dusk":
        # Persistent texture holes and a changing low-light component.
        static = np.random.default_rng([seed, 6593, int(slot == "L")])
        tiles = (static.random((12, 16)) > .15) & (rng.random((12, 16)) > .20)
        good &= tiles.repeat(32, axis=0).repeat(32, axis=1).ravel()
        noise, dropout = .0024, .12
    if profile == "glare":
        # A specular band crosses the work area at view-dependent angles.
        y, x = np.indices((cam.height, cam.width))
        slope = -.52 if slot == "L" else .52
        band = np.abs(y - cam.height/2 - slope*(x - cam.width/2)) < 26.
        u = rng.random(len(z))
        good &= ~band.ravel() | (u > .70)
        ghost = good & band.ravel() & (u < .88)
        z[ghost] += .035
    good &= sensor.rng.random(len(z)) > dropout
    v = z[good]
    value = v*scale + sensor.rng.normal(size=len(v))*noise*(.5 + .5*v*v)
    image = np.zeros((cam.height, cam.width), np.uint16)
    image.ravel()[good] = np.rint(value*1000)
    return Frame(cam, image)
