"""One-frame mug ablations and a bounded optical reobservation policy."""
from math import atan2, cos, pi, sin
import time

import numpy as np

from robot import depth_pose, side_view

from . import handle, policy

# Optical code, filtered estimation, handle sign inference.
FACTORS = {"S": (False, False), "D": (False, True), "F": (True, False), "FD": (True, True)}
EFFORT = {"native": None, "test12": 12.}
CHOICES = tuple(f"{name}_{effort}" for name in FACTORS for effort in EFFORT)


def fit(frame, filtered):
    """Return a view and a pose. Raw geometry uses the exact checkpoint S estimator."""
    if not filtered:
        room, note = policy.estimate("mug", (frame,), baseline=True)
        view = policy.View(frame.camera, frame.image, 1., np.eye(3))
        points = frame.camera.cloud(frame.image)
    else:
        view, points, calibration = policy.prepare(frame, True)
        cloud = policy._Cloud(points)
        room, note = depth_pose.estimate("mug", cloud, None)
        room = side_view.include(cloud, None, room)
        note["calibration"] = calibration
    # Observe this diagnostic without changing the frozen S acceptance gate.
    note["probe_count"], note["probe_gate"] = policy.supported((view,), policy.probes(room))
    return room, note, view, points


def estimate(task, frame, factor):
    """Change only the sign of the fitted axis in D. Leave grip assumptions unchanged."""
    if task != "mug":
        return policy.estimate(task, (frame,), baseline=True)
    filtered, directed = FACTORS[factor]
    room, note, view, points = fit(frame, filtered)
    note["direction"] = "axis_only" if room["yaw"] != 0. else "axis_prior"
    if not directed:
        return room, note
    try:
        signed, note["votes"] = policy.handle(room, points)
        note["direction"] = "signed_votes"
    except depth_pose.Unseen:
        signed, note["sectors"] = handle.exclude(view, room)
        note["direction"] = "inferred_sign_prior_axis"
    # Discard the previous pilot's size/mass and friction changes. Preserve
    # the exact floating point axis when the measured sign is unchanged.
    flipped = cos(signed["yaw"]-room["yaw"]) < 0.
    note["flipped"] = flipped
    if flipped:
        yaw = room["yaw"] + pi
        room = dict(room, yaw=atan2(sin(yaw), cos(yaw)))
    return room, note


def requested_effort(program, level):
    """Return a per-jaw command, with a simulation-only 12 N comparison."""
    native = float(program.effort)
    if not np.isfinite(native) or native <= 0.:
        raise ValueError("Missing native grip effort")
    if program.c["task"] != "mug":
        return native
    requested = EFFORT[level]
    return native if requested is None else requested


def stem_angle(points, room):
    """Recover a directed angle from visible vertical stem evidence only."""
    x, y, z = (points - [room["x"]+room["drive"], room["y"], room["z"]]).T
    r, h = room["dims"][0]/2., room["dims"][2]
    rho = np.hypot(x, y)
    take = ((rho > r+.025) & (rho < r+.058) & (z > .15*h) & (z < .85*h))
    if take.sum() < 12:
        raise depth_pose.Unseen("stem_missing")
    phi, heights = np.arctan2(y[take], x[take]), z[take]
    # Seventy-two fixed directions. Use a circular histogram instead of
    # quadratic point-pair tests. Five bins span a 25 degree sector.
    step = pi/36.
    index = np.rint(phi/step).astype(int) % 72
    hist = np.bincount(index, minlength=72)
    votes = sum(np.roll(hist, offset) for offset in range(-2, 3))
    best = int(np.argmax(votes))
    distance = lambda a: np.abs((a-best+36) % 72-36)
    use = distance(index) <= 2
    rival = votes[distance(np.arange(72)) >= 7].max()
    if votes[best] < max(12, 3*rival) or np.ptp(heights[use]) < .020:
        raise depth_pose.Unseen("stem_ambiguous")
    angles = phi[use]
    return atan2(np.sin(angles).sum(), np.cos(angles).sum()), int(votes[best])


def reobserve(frame, acquire=None):
    """Use one additional calibrated optical frame at most. Never infer sign from absence."""
    room, note = policy.estimate("mug", (frame,), baseline=True)
    note.update(second=False, extra_s=0.)
    try:
        yaw, votes = stem_angle(frame.camera.cloud(frame.image), room)
    except depth_pose.Unseen:
        if acquire is None:
            return None, dict(note, refusal="stem_unknown")
        other = acquire()
        start, cpu = time.perf_counter(), time.process_time()
        note["second"] = True
        try:
            yaw, votes = stem_angle(other.camera.cloud(other.image), room)
        except depth_pose.Unseen:
            return None, dict(note, refusal="stem_unknown", extra_s=time.perf_counter()-start,
                              extra_cpu_s=time.process_time()-cpu)
        note["extra_s"] = time.perf_counter()-start
        note["extra_cpu_s"] = time.process_time()-cpu
    note.update(direction="direct_stem", votes=votes)
    return dict(room, yaw=yaw), note
