"""Conservative optical fusion. Keep one fitted target and union measured obstacles."""
from dataclasses import dataclass
from math import hypot

import numpy as np

from robot import depth_pose, side_view

from . import handle, policy

METHODS = {"H": ("R",), "T": ("R", "R2"), "V": ("R", "L"), "TV": ("R", "R2", "L")}


def motion_check(latest, preceding):
    """Check a distant high patch for coherent motion across same-post exposures."""
    if latest.camera != preceding.camera:
        raise ValueError("Motion evidence requires two exposures at one calibration")
    c = latest.camera
    # Sparse optical rays onto upper background. The identical pixel
    # coordinates are a deliberate static-platform hypothesis.
    i = np.arange(0, latest.image.size, 4)
    ray = c.rays[i]
    z = latest.image.ravel()[i]*.001
    previous_z = preceding.image.ravel()[i]*.001
    x, y, h = (c.eye + ray*z[:, None]).T
    dx = (previous_z-z)*ray[:, 0]
    use = ((previous_z > 0.) & (z > 0.) & (x > .60) & (x < 1.80)
           & (np.abs(y) < .40) & (h > 1.08) & (h < 1.65) & (np.abs(dx) < .04))
    if use.sum() < 150:
        raise depth_pose.Unseen("no_static_reference")
    # The median suppresses foreground edges and sparse specular returns.
    # Centred and split-band checks catch coherent translations and turns.
    shifts = [float(np.median(dx[use]))]
    for side in (-1, 1):
        on_side = use & (side*y > .12)
        if on_side.sum() >= 100:
            shifts.append(float(np.median(dx[on_side])))
    if max(abs(v) for v in shifts) > .004:
        raise depth_pose.Unseen("background_motion")
    return shifts


@dataclass(frozen=True)
class Fit:
    view: policy.View
    points: np.ndarray
    room: dict | None
    reason: str | None


def observe(task, frame):
    view, points, _ = policy.prepare(frame, True)
    try:
        room, _ = depth_pose.estimate(task, policy._Cloud(points), None)
        return Fit(view, points, room, None)
    except depth_pose.Unseen as exc:
        return Fit(view, points, None, str(exc))


def center(d):
    return np.array([d["x"]+d["drive"], d["y"], d["z"]])


def consistent(a, b):
    delta = center(a)-center(b)
    size = np.abs(np.subtract(a["dims"][:3], b["dims"][:3]))
    return (hypot(*delta[:2]) <= .015 and abs(delta[2]) <= .008
            and size.max() <= .015 and min(size[:2]) <= .009)


def panel_union(fits, room):
    """Retain a conservative envelope for each panel sign across observations."""
    front, back = room["front"]+room["drive"], room["wall"]+room["drive"]
    walls = {}
    for fit in fits:
        for panel in side_view.panels(fit.points, front, back):
            sign = panel["sign"]
            if sign not in walls:
                walls[sign] = dict(panel)
                continue
            seen = walls[sign]
            if abs(panel["inner"]-seen["inner"]) > .015:
                raise depth_pose.Unseen("panel_conflict")
            for k in ("start", "near", "inner", "clear"):
                seen[k] = min(seen[k], panel[k])
            for k in ("end", "height", "high"):
                seen[k] = max(seen[k], panel[k])
            seen["bounded"] = bool(seen["bounded"] and panel["bounded"])
            seen["points"] += panel["points"]
    if not walls:
        return room
    return dict(room, skirt=next(iter(walls)), observed_sides=list(walls.values()))


def clutter_union(rooms):
    primary = rooms[0]
    actual = []
    for room in rooms:
        for neighbor in room["neighbors"]:
            point = center(room) + neighbor
            if all(np.linalg.norm(point-p) > .035 for p in actual):
                actual.append(point)
    neighbors = [(p-center(primary)).tolist() for p in actual]
    return dict(primary, neighbors=neighbors, clutter=len(neighbors))


def estimate(task, frames):
    """Only calibrated images enter. A repeated post allows a stationarity check."""
    if len(frames) == 1:
        return handle.estimate(task, frames)
    if len(frames) not in (2, 3):
        raise ValueError("Expected one to three views")
    notes = {}
    if frames[0].camera == frames[1].camera:
        notes["shift_m"] = motion_check(*frames[:2])
    fits = [observe(task, frame) for frame in frames]
    candidates = [fit for fit in fits if fit.room is not None]
    if not candidates:
        raise depth_pose.Unseen("no_fitted_target")
    rooms = [fit.room for fit in candidates]
    if any(not consistent(rooms[0], other) for other in rooms[1:]):
        raise depth_pose.Unseen("target_conflict")
    room = panel_union(fits, clutter_union(rooms))
    notes["target_source"] = next(i for i, f in enumerate(fits) if f.room is not None)
    notes["observed"], ok = policy.supported([f.view for f in fits], policy.probes(room))
    if not ok:
        raise depth_pose.Unseen("approach_unknown")
    if task == "mug":
        # Count only positive returns in one shared axis. A fallback
        # exclusion comes from the view that supplied the chosen target.
        try:
            room, notes["handle_votes"] = policy.handle(room, np.concatenate([f.points for f in fits]))
        except depth_pose.Unseen:
            room, notes["handle_exclusion"] = handle.exclude(candidates[0].view, room)
    return room, notes
