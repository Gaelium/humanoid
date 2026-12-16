"""Camera-only estimator. No scene, random seed, profile, simulator or scorer inputs."""
from dataclasses import dataclass
from math import atan2, cos, pi, sin

import numpy as np

from robot import depth_pose, side_view

# S reproduces the checkpoint's side-aware estimator. All other methods
# share one decision rule, with an optional floor-correction ablation.
METHODS = {"S": ("R",), "R0": ("R",), "R": ("R",), "L": ("L",),
           "RR": ("R", "R2"), "RL": ("R", "L")}


@dataclass(frozen=True)
class _Cloud:
    points: np.ndarray

    def cloud(self, unused):
        return self.points


def level(points, eye):
    """Fit the nominal level floor, if observed. Return a camera-centred similarity."""
    xyz = points[(np.abs(points[:, 2]) < .035) & (points[:, 0] > .25)]
    scale, axes = 1., np.eye(3)
    note = dict(floor_pixels=len(xyz), levelled=False)
    if len(xyz) < 350:
        return scale, axes, note
    x, y, z = xyz.T
    X = np.c_[x-eye[0], y-eye[1], np.ones(len(xyz))]
    use = np.ones(len(xyz), bool)
    for _ in range(3):
        if use.sum() < 350:
            return scale, axes, note
        abc = np.linalg.lstsq(X[use], z[use], rcond=None)[0]
        residual = abs(X @ abc - z)
        use = residual < .006
    if use.sum() < 350 or np.mean(use) < .80:
        return scale, axes, note
    a, b, c = abc
    span = np.sqrt(np.linalg.eigvalsh(np.cov(X[use, :2].T))[0].clip(min=0))
    if span < .07 or np.hypot(a, b) > .012 or np.median(residual) > .003:
        return scale, axes, note
    n = np.array([-a, -b, 1.])
    k = eye[2]*np.linalg.norm(n)/(eye[2]-c)
    if abs(k-1.) > .012:
        return scale, axes, note
    n /= np.linalg.norm(n)
    u = np.array([1., 0., a]) / np.hypot(1., a)
    axes = np.vstack((u, np.cross(n, u), n))
    note.update(levelled=True, scale=float(k), slope=[float(a), float(b)])
    return float(k), axes, note


def clean(image):
    """Keep returns with at least two neighbours within 8 mm. Never fill a hole."""
    d = image.astype(np.int32)
    pad = np.pad(d, 1, constant_values=-100)
    neighbours = np.zeros(d.shape, np.uint8)
    for dx in range(3):
        for dy in range(3):
            if dx != 1 or dy != 1:
                neighbours += np.abs(pad[dy:dy+d.shape[0], dx:dx+d.shape[1]] - d) <= 8
    return np.where(neighbours >= 2, image, 0)


@dataclass(frozen=True)
class View:
    camera: object
    image: np.ndarray
    scale: float
    axes: np.ndarray

    def corrected(self, points):
        eye = np.asarray(self.camera.eye)
        return eye + self.scale * ((points-eye) @ self.axes.T)

    def observed(self, points):
        """True when a valid measured ray reaches at least this optical depth."""
        c = self.camera
        eye = np.asarray(c.eye)
        local = ((points-eye) @ self.axes @ c.axes.T)/self.scale
        z = local[:, 2]
        safe = np.where(z > 0., z, 1.)
        x = np.floor(local[:, 0]*c.f/safe + .5*c.width).astype(int)
        y = np.floor(local[:, 1]*c.f/safe + .5*c.height).astype(int)
        inside = (x >= 0) & (x < c.width) & (y >= 0) & (y < c.height) & (z > .28)
        measured = np.zeros_like(z)
        measured[inside] = self.image[y[inside], x[inside]] * .001
        return inside & (measured > 0.) & (measured >= z-.008)


def prepare(frame, correction):
    image = clean(frame.image)
    points = frame.camera.cloud(image)
    if correction:
        k, axes, note = level(points, frame.camera.eye)
    else:
        k, axes, note = 1., np.eye(3), dict(levelled=False)
    view = View(frame.camera, image, k, axes)
    return view, view.corrected(points), note


def probes(room):
    """A 5 × 5 sample of approach space 20 mm from the target envelope."""
    x = room["x"] + room["drive"]
    y, z = room["y"], room["z"]
    a, b, h = room["dims"][:3]
    s = np.linspace(-.5, .5, 5)
    u, v = np.meshgrid(s, s)
    u, v = u.ravel(), v.ravel()
    if room["item"] in ("drawer", "cupboard"):
        return np.c_[np.full_like(u, x-.5*a-.020), y+b*u, z+h*v]
    xy = np.c_[a*u, b*v] @ depth_pose.rot(room["yaw"]).T + [x, y]
    return np.c_[xy, np.full_like(u, z+h+.020)]


def supported(views, points):
    seen = np.logical_or.reduce([v.observed(points) for v in views])
    corners = seen.reshape(5, 5)[np.ix_([0, 1, 3, 4], [0, 1, 3, 4])]
    quadrants = corners.reshape(2, 2, 2, 2).any(axis=(1, 3))
    return int(seen.sum()), bool(seen.sum() >= 16 and quadrants.all())


def handle(room, points):
    """Resolve a mug's half-turn ambiguity by signed support in its handle band."""
    origin = np.array([room["x"] + room["drive"], room["y"], room["z"]])
    delta = points-origin
    r, h, yaw = .5*room["dims"][0], room["dims"][2], room["yaw"]
    u, v = (delta[:, :2] @ depth_pose.rot(yaw)).T
    use = ((delta[:, 2] > .12*h) & (delta[:, 2] < .90*h)
           & (np.abs(v) < .018) & (np.abs(u) > r+.015) & (np.abs(u) < r+.058))
    positive = int((use & (u > 0)).sum())
    negative = int((use & (u < 0)).sum())
    if max(positive, negative) < max(12, 3*min(positive, negative)):
        raise depth_pose.Unseen("ambiguous_handle")
    if negative > positive:
        yaw += pi
    # Fable's slick-surface friction assumption for the known slip-prone task.
    # Scale nominal mass by measured footprint, without an extra load factor.
    a, b, h, m = room["dims"]
    reference_width = depth_pose.layout.DIMS["mug"][0]
    mass = m * max(1., a/reference_width)**2
    out = dict(room, yaw=atan2(sin(yaw), cos(yaw)), mu=.25,
               material="assumed-slick", dims=[a, b, h, mass])
    return out, [positive, negative]


def estimate(task, frames, *, baseline=False, correction=True):
    """Task category, calibration and one or two raw depth frames only.

    Outputs a room for planning and diagnostics for offline analysis. The
    same rule processes repeated and opposite-post pairs.
    """
    if len(frames) not in (1, 2) or (baseline and len(frames) != 1):
        raise ValueError("Expected one or two optical observations")
    if baseline:
        frame = frames[0]
        room, info = depth_pose.estimate(task, frame.camera, frame.image)
        return side_view.include(frame.camera, frame.image, room), info
    views, clouds, notes = zip(*(prepare(f, correction) for f in frames))
    cloud = _Cloud(np.concatenate(clouds) if len(clouds) > 1 else clouds[0])
    room, info = depth_pose.estimate(task, cloud, None)
    room = side_view.include(cloud, None, room)
    info["calibration"] = notes
    info["observed"], ok = supported(views, probes(room))
    if not ok:
        raise depth_pose.Unseen("approach_unknown")
    if task == "mug":
        room, info["handle_votes"] = handle(room, cloud.points)
    return room, info
