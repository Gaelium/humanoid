"""A one-sided optical warning. Inputs are depth measurements and delayed robot encoders."""
from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np
from scipy.ndimage import minimum_filter

from . import fresh, selfview

DELTA_MM = 20
SELF_MM = 20
SELF_PX = 6
MINIMUM = 15


def forecast(first, last):
    """Bound a constant-velocity prediction to one more 50 ms observation interval."""
    if last.measured_ms-first.measured_ms != selfview.FRAME_MS:
        raise ValueError("Expected adjacent encoder packets")
    q = np.asarray(last.joint)
    step = q-np.asarray(first.joint)
    limit = np.tile([.020, .12, .12, .12, .12, .12], 2)
    gap = np.asarray(last.gap)
    result = selfview.Packet(last.measured_ms+selfview.FRAME_MS, tuple(q+np.clip(step, -limit, limit)),
                              tuple(np.clip(gap+np.clip(gap-first.gap, -.002, .002), 0., .060)), last.wheels)
    return result, bool(np.any(abs(step) > limit) or np.any(abs(gap-first.gap) > .002))


class Distances:
    """Discard CAD identifiers. Observe only depth in the separate nominal self-projection."""
    def __init__(self, caster):
        self.caster, self.z = caster, None

    def cast(self, model, state, eye, rays):
        self.z = self.caster.cast(model, state, eye, rays).distance
        return SimpleNamespace(distance=self.z)


class Projector(selfview.Projector):
    def __init__(self, caster):
        super().__init__(Distances(caster))
        self.cos = self.rays@self.camera.axes[2]

    def depth(self):
        if self.renderer.z is None:
            raise ValueError("Missing previous self-projection")
        z = self.renderer.z*self.cos
        return np.rint(np.clip(z*1000., 0., 6000.)).astype(np.uint16).reshape(self.camera.height, self.camera.width)


@dataclass(frozen=True)
class Query:
    earlier: np.ndarray
    latest: np.ndarray
    previous_self: np.ndarray
    predicted_self: np.ndarray
    axes: np.ndarray
    offset: np.ndarray
    clipped: bool

    def check(self, camera):
        for a in (self.earlier, self.latest, self.previous_self, self.predicted_self):
            if a.shape != (camera.height, camera.width) or a.dtype != np.uint16:
                raise ValueError("Expected calibrated integer depth")
        if (self.axes.shape != (3, 3) or self.offset.shape != (3,) or not np.isfinite(self.axes).all()
                or not np.isfinite(self.offset).all()):
            raise ValueError("Invalid camera motion")


def prepare(view, projector):
    """After M, the most recent masked posture is the last observed encoder sample."""
    if not view.valid() or view.a.camera != projector.camera:
        raise ValueError("Invalid camera, timing or feedback")
    motion = selfview.relative(view.first, view.last)
    if motion is None:
        raise ValueError("Invalid wheel motion")
    camera = projector.camera
    origin, rotation = motion
    axes = camera.axes@rotation
    offset = camera.axes@(origin+rotation@camera.eye-camera.eye)*1000.
    previous = projector.depth()
    predicted, clipped = forecast(view.first, view.last)
    projector.mask(predicted)
    q = Query(view.a.image, view.b.image, previous, projector.depth(), axes, offset, clipped)
    q.check(camera)
    return q


def expected_self(frames, y, x, depth):
    """Reject predicted self surfaces, while keeping depth behind a silhouette testable."""
    match = np.zeros(len(y), dtype=bool)
    for image in frames:
        pad = np.pad(image.astype(int), SELF_PX, constant_values=-100)
        for j in range(2*SELF_PX+1):
            for i in range(2*SELF_PX+1):
                range_mm = pad[y+j, x+i]
                match |= (range_mm > 0) & (abs(range_mm-depth) <= SELF_MM)
    return match


def reference(camera, query):
    """Independent NumPy reference for the integer foreground vote and its local count."""
    query.check(camera)
    a, b = query.earlier, query.latest
    good = (a > 0) & (a <= 3000)
    prior = minimum_filter(np.where(good, a, 65535), size=5, mode="constant", cval=65535)
    enough = np.rint(fresh.window_sum(good, 5)) >= MINIMUM
    support = (b > 0) & (b <= 3000) & enough & (b.astype(int)+DELTA_MM < prior)
    rays = camera.rays.reshape(camera.height, camera.width, 3)
    y, x = np.nonzero(support)
    z = b[y, x].astype(float)
    vectors = rays[y, x]*z[:, None]
    px, py, pz = (vectors+np.asarray(camera.eye)*1000.).T
    oldx, oldy, oldz = (vectors@query.axes.T+query.offset).T
    use = ((px > 373.) & (px < 1830.) & (abs(py) < 550.) & (pz > 365.) & (pz < 1623.)
           & (oldz > 0.) & (oldz <= 3000.))
    j = np.floor(camera.height*.5+camera.f*oldy/np.maximum(1., oldz)).astype(int)
    i = np.floor(camera.width*.5+camera.f*oldx/np.maximum(1., oldz)).astype(int)
    use &= (i >= 0) & (i < camera.width) & (j >= 0) & (j < camera.height)
    y, x, i, j, oldz = (v[use] for v in (y, x, i, j, oldz))
    valid = enough[j, i] & (oldz+DELTA_MM < prior[j, i])
    y, x = y[valid], x[valid]
    robot = expected_self((query.previous_self, query.predicted_self), y, x, b[y, x].astype(int))
    votes = np.zeros(a.shape, bool)
    votes[y[~robot], x[~robot]] = True
    return int(votes.sum()), int(np.rint(fresh.window_sum(votes, 5).max()))


def classify(votes, local):
    if not 0 <= local <= min(25, votes):
        raise ValueError("Impossible foreground count")
    return dict(result="changed" if local >= MINIMUM else "pass", votes=votes, local=local)


def check(view, masked, projector, engine):
    """Never reverse an unknown stop. No change evidence is not permission to move."""
    if masked["result"] == "unknown":
        return dict(result="unknown", reason=masked["reason"]), None
    if masked["result"] not in ("pass", "changed"):
        raise ValueError("Unexpected masked result")
    query = prepare(view, projector)
    answer = classify(*engine.vote(query))
    return dict(answer, clipped=query.clipped), query
