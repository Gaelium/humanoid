"""Resolve a hidden mug-handle sign using optical evidence of empty space."""
from math import atan2, cos, pi, sin

import numpy as np

from robot import depth_pose, home_layout, side_view

from . import policy


def projected_gap(view, points):
    """Signed distance to the measured surface along the optical axis. NaN if unknown."""
    cam = view.camera
    local = ((points-np.asarray(cam.eye)) @ view.axes @ cam.axes.T)/view.scale
    z = local[:, 2]
    safe = np.where(z > 0., z, 1.)
    x = np.floor(local[:, 0]*cam.f/safe + .5*cam.width).astype(int)
    y = np.floor(local[:, 1]*cam.f/safe + .5*cam.height).astype(int)
    valid = (z > .28) & (x >= 0) & (x < cam.width) & (y >= 0) & (y < cam.height)
    measured = np.zeros_like(z)
    measured[valid] = view.image[y[valid], x[valid]] * .001
    return np.where(valid & (measured > 0.), measured-z, np.nan)


def evidence(view, room, sign):
    """Sample a narrow upright D-handle stem across a ±20 degree sector."""
    center = np.array([room["x"]+room["drive"], room["y"], room["z"]])
    radius = room["dims"][0]/2.
    h = room["dims"][2]
    x, y, z = np.meshgrid([radius+.038], [-.002, .002], h*np.linspace(.30, .68, 9))
    local = np.c_[x.ravel(), y.ravel(), z.ravel()]
    angles = room["yaw"] + np.deg2rad(np.arange(-20., 21., 5.))
    offsets = []
    for yaw in angles:
        xy = sign*(local[:, :2] @ depth_pose.rot(yaw).T)
        offsets.append(np.c_[xy, local[:, 2]])
    gaps = projected_gap(view, center + np.vstack(offsets)).reshape(len(angles), -1)
    contradicted = np.mean(gaps > .010, axis=1) >= .60
    occluded = np.mean(gaps < -.010, axis=1) >= .60
    return dict(contradicted=int(contradicted.sum()), occluded=int(occluded.sum()),
                excluded=bool(contradicted.all()), hidden=bool(occluded[len(angles)//2]))


def exclude(view, room):
    """A clear near sector and an occluded far sector can resolve sign, not exact yaw."""
    votes = [evidence(view, room, sign) for sign in (1, -1)]
    if votes[0]["excluded"] and votes[1]["hidden"]:
        yaw = room["yaw"] + pi
    elif votes[1]["excluded"] and votes[0]["hidden"]:
        yaw = room["yaw"]
    else:
        raise depth_pose.Unseen("ambiguous_handle")
    a, b, h, m = room["dims"]
    mass = m * max(1., a/home_layout.DIMS["mug"][0])**2
    out = dict(room, yaw=atan2(sin(yaw), cos(yaw)), mu=.25,
               material="assumed-slick", dims=[a, b, h, mass])
    return out, votes


def estimate(task, frames):
    """Keep the entire original decision unless ambiguity blocked an observed mug."""
    try:
        return policy.estimate(task, frames)
    except depth_pose.Unseen as exc:
        if task != "mug" or len(frames) != 1 or str(exc) != "ambiguous_handle":
            raise
    view, points, calibration = policy.prepare(frames[0], True)
    cloud = policy._Cloud(points)
    room, note = depth_pose.estimate(task, cloud, None)
    room = side_view.include(cloud, None, room)
    note["calibration"] = [calibration]
    note["observed"], ok = policy.supported((view,), policy.probes(room))
    if not ok:
        raise depth_pose.Unseen("approach_unknown")
    room, note["handle_exclusion"] = exclude(view, room)
    return room, note
