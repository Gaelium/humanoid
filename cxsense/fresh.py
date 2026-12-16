"""Optical-only worktop comparison. A negative result cannot certify free space."""
from math import atan2, cos, degrees, hypot, sin

import numpy as np
from scipy.ndimage import uniform_filter
from scipy.optimize import linear_sum_assignment

from robot import depth_pose, side_view


def fit(task, frame):
    """Checkpoint S using only the right-hand depth frame and nominal calibration."""
    try:
        room, _ = depth_pose.estimate(task, frame.camera, frame.image)
        return side_view.include(frame.camera, frame.image, room), None
    except depth_pose.Unseen as exc:
        return None, str(exc)


def neighbors(room):
    return np.asarray([(room["x"]+room["drive"]+x, room["y"]+y, room["z"]+z)
                       for x, y, z in room.get("neighbors", [])], dtype=float).reshape(-1, 3)


def same_neighbors(first, second):
    a, b = neighbors(first), neighbors(second)
    if not len(a) or len(a) != len(b):
        return len(a) == len(b)
    delta = a[:, None, :] - b[None, :, :]
    close = (np.linalg.norm(delta[:, :, :2], axis=-1) <= .015) & (abs(delta[:, :, 2]) <= .010)
    return bool(close[linear_sum_assignment(~close)].all())


def difference(first, second):
    """Compare estimated poses without using a score or access to either environment."""
    if first is None or second is None:
        return dict(result="unknown", reason="unseen")
    dx = (second["x"]+second["drive"])-(first["x"]+first["drive"])
    xy = hypot(dx, second["y"]-first["y"])
    angle = 2.*(first["yaw"]-second["yaw"])
    angle = abs(.5*degrees(atan2(sin(angle), cos(angle))))
    sides = [{p["sign"]: p["inner"] for p in r.get("observed_sides", ())} for r in (first, second)]
    same = (sides[0].keys() == sides[1].keys() and
            all(abs(sides[0][k]-sides[1][k]) <= .005 for k in sides[0]))
    flags = {"center": xy > .010,
             "support": abs(second["z"]-first["z"]) > .005,
             "span": abs(second["dims"][1]-first["dims"][1]) > .005,
             "height": abs(second["dims"][2]-first["dims"][2]) > .006,
             "axis": first["item"] in depth_pose.LONG and angle > 6.,
             "side": not same, "clutter": not same_neighbors(first, second)}
    return dict(result="changed" if any(flags.values()) else "pass",
                reason=" ".join(k for k, value in flags.items() if value),
                center_mm=round(1000.*xy, 4), axis_deg=round(angle, 4))


def refit(task, first, frame):
    second, refusal = fit(task, frame)
    return dict(difference(first, second), refusal=refusal)


def window_sum(values, width):
    return uniform_filter(values, size=width, mode="constant", output=np.float64)*(width*width)


def region(frame):
    cam = frame.camera
    depth = frame.image.ravel()
    points = np.asarray(cam.eye)+cam.rays*(depth[:, None]*.001)
    x, y, z = points.T
    mask = ((depth > 0) & (depth <= 3000) & (x > .373) & (x < 1.83) &
            (abs(y) < .55) & (z > .365) & (z < 1.623))
    return mask.reshape(frame.image.shape)


def direct(earlier, latest):
    """Compare co-located *measured* returns. Unknown values only affect coverage."""
    if earlier.camera != latest.camera:
        return dict(result="unknown", reason="calibration")
    a, b = earlier.image, latest.image
    old = region(earlier)
    paired = old & (b > 0) & (b <= 3000)
    n, count = int(old.sum()), int(paired.sum())
    holes = int(np.rint(window_sum(old & ~paired, 7).max()))
    quality = dict(before=n, pairs=count, most_lost=holes)
    reason = ("few_pairs" if count < 1200 else "coverage" if count < .80*n else
              "local_gap" if holes >= 31 else "")
    if reason:
        return dict(result="unknown", reason=reason, **quality)
    prev = a[paired].astype(float)
    now = b[paired].astype(float)

    def variance(mm):
        return (1.2*(.5+.5*(mm*.001)**2))**2+1./12.

    signal = np.zeros(a.shape, float)
    signal[paired] = np.clip((now-prev)/np.sqrt(variance(prev)+variance(now)), -4., 4.)
    samples = np.rint(window_sum(paired, 5))
    valid = samples >= 15
    if not valid.any():
        return dict(result="unknown", reason="no_patch", **quality)
    peak = float(np.max(abs(window_sum(signal, 5)[valid])/np.sqrt(samples[valid])))
    return dict(result="changed" if peak > 8. else "pass", reason="depth" if peak > 8. else "",
                peak=peak, **quality)


def veto(fitted, direct_result):
    statuses = fitted["result"], direct_result["result"]
    if any(s not in ("pass", "changed", "unknown") for s in statuses):
        raise ValueError("Invalid optical response")
    return "changed" if "changed" in statuses else "unknown" if "unknown" in statuses else "pass"
